#!/usr/bin/env python3
"""Score one mission run against sim_results/mujoco_integrated/RULES.md (C1-C5 + pacing) and write results.json and
SUMMARY.md. Inputs (raw/, git-ignored): <run>_mission.json (state log, goals, targets), <run>_ros.npz (joint states,
ground truth, odom, cmd_vel), <run>_leaves.npz (/leaf_states), and the leaf_cut recording <run>.bin/.header.json/
.events.jsonl (time, qpos, eq_active at 100 Hz sim time).

  python3 tools/mujoco_mission/analyze.py <run> [--out sim_results/mujoco_integrated]"""
import argparse, json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(WS, "sim_results", "mujoco_integrated"); RAW = os.path.join(OUT, "raw")
sys.path.insert(0, HERE)
from mission import ALLOWED, STOW, wrap, yaw_of  # noqa: E402

TOL_STOW = np.array([0.002, math.radians(1), math.radians(1), math.radians(1)])


def load_rec(run):
    h = json.load(open(os.path.join(RAW, f"{run}.header.json")))
    a = np.fromfile(os.path.join(RAW, f"{run}.bin"), dtype="<f8")
    a = a[: (a.size // h["row_len"]) * h["row_len"]].reshape(-1, h["row_len"])
    ev = [json.loads(l) for l in open(os.path.join(RAW, f"{run}.events.jsonl")) if l.strip()]
    return h, a, ev


def intervals(log, start, stops):
    """[(t0, t1, entry)] from each `start` state to the next state in `stops`."""
    out = []
    for i, e in enumerate(log):
        if e["state"] == start:
            t1 = next((f["t"] for f in log[i + 1:] if f["state"] in stops), log[-1]["t"])
            out.append((e["t"], t1, e))
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("run"); ap.add_argument("--out", default=OUT); a = ap.parse_args()
    M = json.load(open(os.path.join(RAW, f"{a.run}_mission.json"))); log = M["state_log"]
    ros = np.load(os.path.join(RAW, f"{a.run}_ros.npz")); js, gt, cmd = ros["js"], ros["gt"], ros["cmd"]
    h, rec, ev = load_rec(a.run); nq = h["nq"]; eqn = h["equalities"]
    jadr = {j["name"]: j["qposadr"] for j in h["joints"]}
    man = json.load(open(M["manifest"]))
    tg_by_id = {t["id"]: t for ar in man["areas"] for s in ("left", "right") for t in ar["sides"][s]}
    t_m0, t_m1 = M["mission"]["t_start"], M["mission"]["t_end"]
    res = dict(run=a.run, rules="sim_results/mujoco_integrated/RULES.md", mission_status=M["mission"].get("status"))

    # ---------------- C1 flow conformance
    vocab_bad = [e["state"] for e in log if e["state"] not in ALLOWED]
    edge_bad = [dict(t=e["t"], prev=e["prev"], state=e["state"]) for e in log if not e["edge_ok"]]
    parked = []
    for A in M["areas"]:
        m = (gt[:, 0] >= A["t_hold"]) & (gt[:, 0] <= A["t_release"]); g = gt[m]
        p0 = g[0, 1:3]; y0 = yaw_of(*g[0, 4:8])
        disp = 1000 * float(np.max(np.linalg.norm(g[:, 1:3] - p0, axis=1)))
        dyaw = math.degrees(max(abs(wrap(yaw_of(*r[4:8]) - y0)) for r in g))
        c = cmd[(cmd[:, 0] >= A["t_hold"]) & (cmd[:, 0] <= A["t_release"])]
        parked.append(dict(area=A["index"], max_disp_mm=round(disp, 3), max_dyaw_deg=round(dyaw, 4),
                           nonzero_cmd=int(np.sum(np.abs(c[:, 1:]) > 1e-12)),
                           ok=bool(disp <= 5.0 and dyaw <= 0.5 and np.all(np.abs(c[:, 1:]) <= 1e-12))))
    stowed = []
    for t0, t1, e in intervals(log, "OperatorAlign", {"StartRow"}) + intervals(log, "DriveSegment", {"HoldChassis"}):
        q = js[(js[:, 0] >= t0) & (js[:, 0] <= t1)][:, 1:5]
        err = np.max(np.abs(q - STOW), axis=0)
        stowed.append(dict(state=e["state"], t0=t0, t1=t1, max_err=err.round(5).tolist(), ok=bool(np.all(err <= TOL_STOW))))
    sides = []
    for A in M["areas"]:
        o = [e["side"] for e in log if e["state"] == "OrientArmToRow" and A["t_hold"] <= e["t"] <= A["t_release"]]
        sides.append(dict(area=A["index"], order=o, ok=o == ["LEFT", "RIGHT"]))
    C1 = dict(vocabulary_bad=vocab_bad, edges_bad=edge_bad, base_parked=parked, stowed_while_driving=stowed,
              both_sides=sides)
    C1["pass"] = bool(not vocab_bad and not edge_bad and all(p["ok"] for p in parked) and all(s["ok"] for s in stowed)
                      and all(s["ok"] for s in sides))

    # ---------------- C2 per target
    t_rec = rec[:, 0]; eqa = rec[:, 1 + nq:]
    off_t = {}
    for k, n in enumerate(eqn):                                    # first time each equality goes inactive
        idx = np.where(eqa[:, k] < 0.5)[0]
        if idx.size: off_t[n] = float(t_rec[idx[0]])
    def leaf_z(tg):
        cand = [j for j in h["joints"] if j["type"] == 0 and tg["leaf_body"] in j["name"]] or \
               [j for j in h["joints"] if j["type"] == 0 and j["name"].startswith(tg["leaf_body"])]
        return rec[:, 1 + cand[0]["qposadr"] + 2] if cand else None
    ash = {e["target"]: (e["t"], next((f["t"] for f in log[i + 1:] if f["state"] != "ActuateShear"), log[-1]["t"]))
           for i, e in enumerate(log) if e["state"] == "ActuateShear"}
    per = []
    for T in M["targets"]:
        tg = tg_by_id[T["id"]]; r = dict(id=T["id"], area=T["area"], side=T["side"], result_mission=T["result"],
                                         cycle_s=round(T.get("cycle_s", float("nan")), 3))
        if T["result"] == "blacklisted":
            r.update(cut=False, reason=T.get("reason")); per.append(r); continue
        t_off = off_t.get(tg["weld_eq"]); r["t_detach"] = t_off
        win = ash.get(T["id"]); r["detach_in_own_shear"] = bool(t_off is not None and win and win[0] <= t_off <= win[1] + 0.05)
        z = leaf_z(tg); fell = False
        if z is not None and t_off is not None:
            i0 = int(np.searchsorted(t_rec, t_off)); i1 = int(np.searchsorted(t_rec, t_off + 5.0))
            drop = float(z[max(i0 - 1, 0)] - np.min(z[i0:i1 + 1])); r["drop_5s_m"] = round(drop, 4); fell = drop >= 0.10
            ig = i0 + int(np.argmax(z[i0:] <= np.min(z[i0:i1 + 1]) + 0.005)); r["t_leaf_landed"] = float(t_rec[ig])
        r["fell"] = bool(fell)
        gl = [T.get(k) for k in ("precut", "approach", "retract_line", "retract_safe")]
        r["goals_successful"] = bool(all(g is not None and g.get("code") == 0 for g in gl))
        r["approach_final_err"] = T["approach"]["err"] if T.get("approach") else None
        r["approach_err_within_cut_goal"] = bool(T.get("approach_err_ok"))
        r["t_cut_start"] = T["t_start"]; r["t_cut_end"] = T["t_end"]
        r["cut"] = bool(r["detach_in_own_shear"] and fell and r["goals_successful"] and r["approach_err_within_cut_goal"])
        per.append(r)
    target_weld = {tg_by_id[T["id"]]["weld_eq"]: T["id"] for T in M["targets"]}
    collateral = [dict(eq=n, t=t) for n, t in off_t.items() if n.startswith("leaf_weld_") and
                  (n not in target_weld or not any(p["id"] == target_weld[n] and p.get("detach_in_own_shear") for p in per))]
    skipped = [s for A in M["areas"] for s in A["skipped"]]
    att = [p for p in per]; ncut = sum(p["cut"] for p in per)
    C2 = dict(attempted=len(att), cut=ncut, blacklisted=sum(p["result_mission"] == "blacklisted" for p in per),
              skipped=len(skipped), skipped_list=skipped, collateral=collateral, targets=per,
              cut_rate=(ncut / len(att)) if att else 0.0)
    C2["pass"] = bool(att and C2["cut_rate"] >= 0.90 and not collateral)

    # ---------------- C3 stop accuracy
    stops = []
    for A in M["areas"]:
        e = A["stop_err"]; od = A["odom_at_stop"]; sm = A["stop_measured"]
        stops.append(dict(area=A["index"], along_mm=round(1000 * e["along"], 2), lateral_mm=round(1000 * e["lateral"], 2),
                          yaw_deg=round(e["yaw_deg"], 3),
                          odom_minus_gt_mm=[round(1000 * (od["x"] - sm["x"]), 2), round(1000 * (od["y"] - sm["y"]), 2)],
                          ok=bool(abs(e["along"]) <= 0.02 and abs(e["lateral"]) <= 0.02 and abs(e["yaw_deg"]) <= 2.0)))
    C3 = dict(stops=stops, pass_=all(s["ok"] for s in stops))

    # ---------------- C4 completion
    states = [e["state"] for e in log]
    n_areas_man = len(man["areas"])
    reach_skips_ok = all("IK" in s["reason"] for s in skipped)
    C4 = dict(ended=states[-2:] == ["ReportRow", "Idle"], safestop="SafeStop" in states,
              areas_done=len(M["areas"]), areas_manifest=n_areas_man,
              all_targets_accounted=len(per) + len(skipped) == len(tg_by_id))
    C4["pass"] = bool(C4["ended"] and not C4["safestop"] and C4["areas_done"] == n_areas_man >= 3 and
                      C4["all_targets_accounted"] and reach_skips_ok and C1["pass"] and C2["pass"])

    # ---------------- C5 RTF + recording
    rtf = (t_m1 - t_m0) / M["mission"]["wall_s"]
    dt = np.diff(t_rec); m = (t_rec >= t_m0 - 1) & (t_rec <= t_m1 + 1)
    rate = float(1.0 / np.median(dt)); gap = float(np.max(np.diff(t_rec[m]))) if m.sum() > 1 else float("inf")
    C5 = dict(rtf=round(rtf, 3), sim_s=round(t_m1 - t_m0, 2), wall_s=round(M["mission"]["wall_s"], 1),
              rec_rate_hz=round(rate, 2), rec_max_gap_s=round(gap, 4), rec_t=[float(t_rec[0]), float(t_rec[-1])],
              rec_covers=bool(t_rec[0] <= t_m0 - 1 and t_rec[-1] >= t_m1 + 1 - 0.02))
    C5["recording_pass"] = bool(rate >= 60 and gap <= 0.05 and C5["rec_covers"])

    # ---------------- pacing: idle gaps (no base, arm or blade motion)
    tj = js[:, 0]; moving_j = np.max(np.abs(js[:, 6:11] * np.array([25, 1, 1, 1, 1])), axis=1) > 0.01
    vb = np.interp(tj, gt[:, 0], np.hypot(gt[:, 8], gt[:, 9])); moving = moving_j | (vb > 0.005)
    gaps = []; t_last = None
    for t, mv in zip(tj, moving):
        if t < t_m0 or t > t_m1: continue
        if mv:
            if t_last is not None and t - t_last > 1.5: gaps.append([round(t_last, 2), round(t, 2)])
            t_last = t
        elif t_last is None: t_last = t
    # ---------------- per area + timeline
    per_area = []
    for A in M["areas"]:
        pa = [p for p in per if p["area"] == A["index"]]
        per_area.append(dict(area=A["index"], drive_s=A["drive_s"], t_hold=A["t_hold"], t_release=A["t_release"],
                             stop_err_mm=[s for s in stops if s["area"] == A["index"]][0],
                             attempted=len(pa), cut=sum(p["cut"] for p in pa),
                             skipped=len(A["skipped"]), cycle_s=[p["cycle_s"] for p in pa],
                             mean_cycle_s=round(float(np.mean([p["cycle_s"] for p in pa])), 2) if pa else None))
    # ---------------- shear (RULES A2 acceptance in Track A): stops, mimic, speed, cut forces
    qr, ql = rec[:, 1 + jadr["right_blade_joint"]], rec[:, 1 + jadr["left_blade_joint"]]
    shear = dict(past_closed_rad_js=float(-js[:, 5].min()), past_open_rad_js=float(js[:, 5].max() - 0.1745),
                 past_closed_rad_rec=float(-min(qr.min(), ql.min())), past_open_rad_rec=float(max(qr.max(), ql.max()) - 0.1745),
                 mimic_violation_max_rad=float(np.abs(qr - ql).max()), peak_speed_rad_s=float(np.abs(js[:, 10]).max()),
                 time_above_spec_speed_s=float(np.sum(np.abs(js[:, 10]) > 5.454) * np.median(np.diff(js[:, 0]))),
                 cut_forces_N=[[e["leaf"], e["F_left"], e["F_right"]] for e in ev])
    # ---------------- interesting moments for the video (sim time = recording time column 0)
    mom = []
    for t0, t1, e in intervals(log, "OperatorAlign", {"StartRow"}) + intervals(log, "DriveSegment", {"HoldChassis"}):
        mom.append(dict(kind="driving", t0=t0, t1=t1, what=e["state"] + (f" to area {e['to_area']}" if "to_area" in e else " to area 1")))
    for A in M["areas"]:
        mom.append(dict(kind="area_parked", t0=A["t_hold"], t1=A["t_release"], what=f"area {A['index']}: HoldChassis to StowArm end"))
    for p in per:
        if p["result_mission"] == "blacklisted": continue
        mom.append(dict(kind="cut", t0=p["t_cut_start"], t1=p["t_cut_end"], what=f"{p['id']}: MoveToPreCut to RetractToSafe end"))
        if p.get("t_detach") is not None:
            mom.append(dict(kind="leaf_fall", t0=p["t_detach"], t1=p.get("t_leaf_landed"), what=f"{p['id']}: weld released to leaf at rest height"))
    mom.sort(key=lambda m: m["t0"])
    res.update(C1=C1, C2=C2, C3=C3, C4=C4, C5=C5, idle_gaps_over_1p5s=gaps, per_area=per_area, moments=mom, shear=shear,
               timeline=[dict(t=e["t"], state=e["state"], **{k: v for k, v in e.items() if k not in ("t", "state", "prev", "edge_ok")})
                         for e in log],
               leaf_cut_events=ev, recording=dict(bin=f"raw/{a.run}.bin", header=f"raw/{a.run}.header.json",
                                                  mjcf=f"raw/{a.run}.mjcf.xml", events=f"raw/{a.run}.events.jsonl",
                                                  format=h["format"], rate_hz=h["rate_hz"], nq=nq, neq=h["neq"]))
    os.makedirs(a.out, exist_ok=True)
    json.dump(res, open(os.path.join(a.out, "results.json"), "w"), indent=1, default=float)
    write_summary(res, M, a.out)
    print(json.dumps(dict(C1=C1["pass"], C2=C2["pass"], C2_cut=f"{ncut}/{len(att)}", C3=C3["pass_"], C4=C4["pass"],
                          C5_rec=C5["recording_pass"], rtf=C5["rtf"]), indent=None))


def write_summary(r, M, out):
    P = lambda b: "PASS" if b else "FAIL"
    L = [f"# Integrated mission in MuJoCo: run `{r['run']}`", "",
         f"Rules: `RULES.md` (fixed before the runs). Mission: `tools/mujoco_mission/mission.py`; scoring: "
         f"`tools/mujoco_mission/analyze.py`. Sim time {r['C5']['sim_s']} s, wall {r['C5']['wall_s']} s, RTF {r['C5']['rtf']}.", "",
         "| Check | Result |", "|---|---|",
         f"| C1 flow-chart conformance | {P(r['C1']['pass'])} (bad states {len(r['C1']['vocabulary_bad'])}, bad edges {len(r['C1']['edges_bad'])}) |",
         f"| C2 per-target success | {P(r['C2']['pass'])}: {r['C2']['cut']}/{r['C2']['attempted']} cut, {r['C2']['blacklisted']} blacklisted, {r['C2']['skipped']} skipped (unreachable), collateral {len(r['C2']['collateral'])} |",
         f"| C3 stop accuracy | {P(r['C3']['pass_'])} |",
         f"| C4 mission completion | {P(r['C4']['pass'])} ({r['C4']['areas_done']}/{r['C4']['areas_manifest']} areas) |",
         f"| C5 recording (≥ 60 Hz, gaps ≤ 50 ms, coverage) | {P(r['C5']['recording_pass'])}: {r['C5']['rec_rate_hz']} Hz, max gap {r['C5']['rec_max_gap_s']} s |",
         "", "## Per area", "",
         "| Area | drive [s] | stop err along / lat [mm], yaw [°] | odom − gt [mm] | base drift while parked [mm] | attempted | cut | skipped | mean cycle / leaf [s] |",
         "|---|---|---|---|---|---|---|---|---|"]
    for pa, pk in zip(r["per_area"], r["C1"]["base_parked"]):
        s = pa["stop_err_mm"]
        L.append(f"| {pa['area']} | {pa['drive_s'] if pa['drive_s'] is None else round(pa['drive_s'], 1)} (OperatorAlign)"
                 .replace("None (OperatorAlign)", "OperatorAlign") if pa["drive_s"] is None else
                 f"| {pa['area']} | {round(pa['drive_s'], 1)}")
        L[-1] += (f" | {s['along_mm']} / {s['lateral_mm']}, {s['yaw_deg']} | {s['odom_minus_gt_mm']} | {pk['max_disp_mm']} |"
                  f" {pa['attempted']} | {pa['cut']} | {pa['skipped']} | {pa['mean_cycle_s']} |")
    L += ["", "## Per target", "", "| Target | area | side | result | t detach [s] | drop in 5 s [m] | goals OK | cycle [s] |",
          "|---|---|---|---|---|---|---|---|"]
    for p in r["C2"]["targets"]:
        L.append(f"| {p['id']} | {p['area']} | {p['side']} | {'cut' if p['cut'] else ('blacklisted: ' + str(p.get('reason')) if p['result_mission'] == 'blacklisted' else 'FAIL')} | "
                 f"{p.get('t_detach')} | {p.get('drop_5s_m')} | {p.get('goals_successful')} | {p['cycle_s']} |")
    if r["C2"]["skipped_list"]:
        L += ["", "Skipped (unreachable from the measured stop pose; base not moved):", ""]
        L += [f"- {s['id']} (area {s['area']}, {s['side']}): {s['reason']}" for s in r["C2"]["skipped_list"]]
    L += ["", "## Moments for the video (sim time = recording column 0)", "", "| kind | t0 [s] | t1 [s] | what |", "|---|---|---|---|"]
    L += [f"| {m['kind']} | {m['t0']:.2f} | {m['t1'] if m['t1'] is None else round(m['t1'], 2)} | {m['what']} |" for m in r["moments"]]
    L += ["", "## Flow-state timeline (sim time)", "", "```"]
    for e in r["timeline"]:
        d = {k: v for k, v in e.items() if k not in ("t", "state")}
        L.append(f"{e['t']:9.3f}  {e['state']:24s} {json.dumps(d, default=float) if d else ''}")
    L += ["```", "", f"Idle gaps > 1.5 s (no base, arm or blade motion): {r['idle_gaps_over_1p5s'] or 'none'}", ""]
    open(os.path.join(out, "SUMMARY.md"), "w").write("\n".join(L) + "\n")


if __name__ == "__main__":
    main()
