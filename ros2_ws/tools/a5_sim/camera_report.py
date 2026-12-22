#!/usr/bin/env python3
"""Verdicts K1-K8 of sim_results/a5_camera/RULES.md from one camera-guided run. Ground truth (the manifest) is read only here, after the run.

  python3 tools/a5_sim/camera_report.py <run_dir> [--graded] [--out <dir>]      # writes sim_results/a5_camera/<run>/results.json + SUMMARY.md

K6 and K8 use the checks of p3_report.py unchanged. Without --graded the report is headed DIAGNOSTIC. Unit test: test_camera_report.py."""
import argparse
import glob
import json
import math
import os
import re
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import p3_report as P  # noqa: E402

MATCH_M, MIN_LEAVES, COARSE_MM, REFINED_MM, MIN_STEM_M = 0.05, 10, 15.0, 2.39, 0.026          # RULES a5_camera K2-K5
RIGHT_MM = 4.0                                                          # a measured cut point this near the true stalk is right (outcomes)


def match(p, tg):
    """(target id, distance m) of the nearest true cut point; id None when farther than MATCH_M."""
    d, i = min((float(np.linalg.norm(np.asarray(p, float) - np.asarray(t["cut_point_world"], float))), k) for k, t in tg.items())
    return (i if d <= MATCH_M else None), d


def axis_mm(p, t):
    """Distance from the petiole capsule axis (a segment from the stem outwards), mm."""
    if "petiole_curve_world" in t:                                   # realistic scene (RULES a5_camera_real): distance to the bent centre line
        c, q = np.asarray(t["petiole_curve_world"], float), np.asarray(p, float); a, b = c[:-1], c[1:] - c[:-1]
        u = np.clip(np.einsum("ij,ij->i", q - a, b) / np.einsum("ij,ij->i", b, b), 0, 1); return 1e3 * float(np.linalg.norm(q - a - u[:, None] * b, axis=1).min())
    v, d = np.asarray(p, float) - np.asarray(t["petiole_base_world"], float), np.asarray(t["petiole_dir_world"], float)
    return 1e3 * float(np.linalg.norm(v - max(0.0, float(v @ d)) * d))


def world(R, e):
    """The logged cut point as the robot sees it (base_link), placed with the robot's true pose: /odom drifts 5-20 mm along the row (amendment 2)."""
    g = min(R["by"].get("gt", []), key=lambda x: abs(x["t_sim"] - e["t_sim"]), default=None)
    if g is None or not e.get("cut_bl"):
        return None
    w, x, y, z = g["q"]
    M = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return np.array([g["x"], g["y"], g["z"]]) + M @ np.asarray(e["cut_bl"], float)


def gateway(R, kind):
    return [e for e in R["by"].get("gateway", []) if e.get("kind") == kind]


# the arm's own planner said no (MoveArm error 1 = no joint angles, 2 = no path); a planner that did not run is a software fault, not a missing path
NO_PATH = re.compile(r"^(MoveToPreCut|CartesianApproach): MoveArm error [12]: (?!.*(not available|rejected the planning goal|unknown|needs 4 values|unsupported))")


def outcomes(R, tg, ids, cut):
    """What became of every sick leaf the robot chose (student 2026-12-19: a stalk that is seen but has no possible path is out of our control and is not a failure).
    "no path" is strict: a measured cut point was right (within RIGHT_MM of the true stalk), every right one ended with a refusal of the arm's planner, the blade never closed."""
    seq = sorted([("refine", e) for e in gateway(R, "refine")] + [("fail", e) for e in P.bt_events(R, "node_failure")] + [("blade", e) for e in P.bt_events(R, "jaws_through")], key=lambda x: x[1]["t_sim"])
    L = {i: dict(right=0, refused=0, blade=0, pictures=0) for i in set(ids.values())}
    now = None                                                           # (leaf, point right) of the last measured cut point
    for kind, e in seq:
        if kind == "refine":
            now, i = None, ids.get(e["leaf"])
            if i is None:
                continue
            L[i]["pictures"] += 1
            if e.get("ok") or e.get("no_path"):
                w = world(R, e)
                now = i, w is not None and match(w, tg)[0] == i and axis_mm(w, tg[i]) <= RIGHT_MM
                L[i]["right"] += now[1]
                L[i]["refused"] += bool(now[1] and e.get("no_path"))
        elif now is not None and kind == "fail" and NO_PATH.match(str(e.get("detail"))):
            L[now[0]]["refused"] += now[1]
            now = None
        elif now is not None and kind == "blade":
            L[now[0]]["blade"] += 1
    for i, x in L.items():
        x["outcome"] = ("cut" if i in cut else "no path" if x["right"] and x["refused"] >= x["right"] and not x["blade"] else
                        "blade closed, leaf still on" if x["blade"] else "stalk hidden or not found" if not x["right"] else "arm not in place")
    n = {k: sum(x["outcome"] == k for x in L.values()) for k in sorted({x["outcome"] for x in L.values()})}
    counted = len(L) - n.get("no path", 0)
    return dict(leaves={k: L[k] for k in sorted(L)}, totals=n, chosen=len(L), counted=counted, cut=n.get("cut", 0), yield_of_counted=round(n.get("cut", 0) / counted, 2) if counted else None)


def interval(k, n):
    """95 % interval (Clopper-Pearson) of a share k of n: how little a handful of cuts says."""
    if not n:
        return None
    from scipy.stats import beta
    return [float(beta.ppf(.025, k, n - k + 1)) if k else 0.0, float(beta.ppf(.975, k + 1, n - k)) if k < n else 1.0]


def cut_quality(k5, out=None):
    """Right = sick leaves cut. Wrong = the blade closed on a stalk that is not a target, or a leaf fell that was not the one aimed at; one closing counts once.
    still_on = closings at a sick leaf that did not cut it: beside the stalk, or on something else there, such as the main stem (real_c13). None = not recorded (older reports)."""
    stalk, leaf = k5.get("blade_on_other_stalk") or [], k5.get("collateral") or []
    wrong = len(stalk) + sum(all(abs(c["t"] - b["t"]) > 3.0 for b in stalk) for c in leaf)
    right, sick = len(k5["cut"]), len(k5["cut"]) + len(k5.get("missed") or [])
    still = None if not out else sum(x["blade"] for x in out["leaves"].values()) - sum(x["blade"] > 0 and x["outcome"] == "cut" for x in out["leaves"].values())
    return dict(right=right, wrong=wrong, still_on=still, wrong_per_right=round(wrong / right, 2) if right else None, sick=sick, share_of_sick_95=interval(right, sick), share_wrong_95=interval(wrong, right + wrong))


def waits(R, cuts):
    """W1-W3 of a5_camera_real/RULES.md amendment 30."""
    ev = lambda n: P.bt_events(R, n)
    W1, start = [], ev("shear_close_cmd")
    for e in ev("shear_load"):
        t0 = max((s["t_sim"] for s in start if s["t_sim"] <= e["t_sim"]), default=e["t_sim"])
        fell = [c["leaf"] for c in cuts if t0 - 0.1 <= c["t"] <= e["t_sim"] + 0.5]
        W1.append(dict(t=e["t_sim"], said=e["detail"], fell=fell, ok=e["detail"].startswith("unknown") or e["detail"].startswith("cut") == bool(fell)))
    bad = [w for w in W1 if not w["ok"]]
    closes = [e["t_sim"] for e in ev("jaws_through")]
    ends = closes[1:] + [math.inf]
    looks = [sum(a < e["t_sim"] < b for e in ev("verify_start")) for a, b in zip(closes, ends)]
    unseen = [e["t_sim"] - max((s["t_sim"] for s in ev("align_start") if s["t_sim"] <= e["t_sim"]), default=e["t_sim"]) for e in ev("align_end") if e.get("detail") == "unseen"]
    return dict(W1=dict(closes=len(W1), wrong=bad, verdict=P.verdict(not bad) if W1 else "NOT EVALUATED"),
                W2=dict(looks_per_close=looks, verdict=P.verdict(max(looks) <= 1) if looks else "NOT EVALUATED"),
                W3=dict(unseen_s=[round(x, 1) for x in unseen], verdict=P.verdict(max(unseen) <= 8.0) if unseen else "NOT EVALUATED"))


def outcomes_from_raw(run):
    """For reports written before the outcomes were saved; None when the recording is gone or cannot be read."""
    d = os.path.join(os.path.expanduser("~/.ros/a5_runs"), run)
    try:
        return evaluate(P.load_run(d))["outcomes"] if run and os.path.isdir(d) else None
    except (SystemExit, Exception):                                  # noqa: BLE001  old runs miss fields: the table then shows "-"
        return None


def table(root):
    """Right and wrong cuts of every graded mission, from the saved results.json files."""
    R = sorted((json.load(open(f)) for f in glob.glob(os.path.join(root, "*", "results.json"))), key=lambda r: [int(x) if x.isdigit() else x for x in re.split(r"(\d+)", r["run"])])
    with ProcessPoolExecutor(4) as ex:
        raw = dict(zip([r["run"] for r in R], ex.map(outcomes_from_raw, [r["run"] if not r.get("outcomes") else "" for r in R])))
    Q = [(r["run"], cut_quality(r["K5"], r.get("outcomes") or raw[r["run"]])) for r in R]
    row = lambda n, a, b, c: f"| {n} | {a} | {b} | {'-' if not a else round(b / a, 2)} | {'-' if c is None else c} |"
    total = lambda n, S: [row(n, sum(q["right"] for q in S), sum(q["wrong"] for q in S), sum(q["still_on"] or 0 for q in S))] if S else []
    L = ["# Right and wrong cuts of every camera mission", "", "Generated by `tools/a5_sim/camera_report.py --table`, simulation. Wrong = the blade closed on a stalk that is not a target, or a leaf fell that was not the one aimed at.",
         "Healthy stalks are only drawn in the simulator: there such a closing does no damage, on a real plant it cuts a healthy leaf.", "", "Last column: closings at a sick leaf that did not cut it (- = not recorded).", "",
         "| Mission | Right cuts | Wrong cuts | Wrong per right | Closed at a sick leaf, leaf still on |", "|---|---|---|---|---|"]
    return "\n".join(L + [row(n, q["right"], q["wrong"], q["still_on"]) for n, q in Q] + total("all, realistic scene", [q for n, q in Q if n.startswith("real_")]) +
                     total("all, clean scene", [q for n, q in Q if not n.startswith("real_")])) + "\n"


def time_from_raw(run):
    try:
        return evaluate(P.load_run(os.path.join(os.path.expanduser("~/.ros/a5_runs"), run)))["K7"]["time"]
    except (SystemExit, Exception):                                  # noqa: BLE001  recording gone or too old: the table then shows "-"
        return None


def time_table(root):
    """K7 times of every mission, from the saved reports; a report older than the rule is read again from its recording."""
    R = sorted((json.load(open(f)) for f in glob.glob(os.path.join(root, "*", "results.json"))), key=lambda r: [int(x) if x.isdigit() else x for x in re.split(r"(\d+)", r["run"])])
    with ProcessPoolExecutor(4) as ex:
        T = [(r["run"], r["K7"].get("time") or t) for r, t in zip(R, ex.map(time_from_raw, ["" if r["K7"].get("time") else r["run"] for r in R]))]
    L = ["# Time per cut leaf in every camera mission (rule K7)", "", "Generated by `tools/a5_sim/camera_report.py --table`, simulation. Rule: `RULES.md` amendment 5, median at most "
         f"{P.T_CUT_MEDIAN_S:g} s and no leaf over {P.T_CUT_MAX_S:g} s. It was written on 2026-12-22 with these missions known, so they are listed for information and not graded.", "",
         "`-` = nothing cut, or the recording can no longer be read. Not noticed = leaf cut, but the robot's look afterwards did not confirm it. Last column: all attempts of the mission divided by the leaves cut.", "",
         "| Mission | Leaves cut | Not noticed | Median, s | Longest, s | Attempts without a cut | Time in them, s | All attempts per cut leaf, s |", "|---|---|---|---|---|---|---|---|"]
    keys = ("leaves_cut", "not_noticed", "median_s", "max_s", "attempts_without_cut", "time_without_cut_s", "attempt_time_per_cut_leaf_s")
    return "\n".join(L + [f"| {n} | " + " | ".join("-" if t is None or t[k] is None else f"{t[k]:g}" for k in keys) + " |" for n, t in T]) + "\n"


def evaluate(R):
    tg = P.targets(R["manifest"])
    nxt = [e for e in gateway(R, "next_target") if e.get("found")]
    if any(world(R, e) is None for e in nxt):
        raise SystemExit("this run did not log cut_bl (runs before amendment 2): K2-K5 cannot be graded")
    ids, wrong, coarse = {}, [], {}
    for e in nxt:
        p = world(R, e)
        i, _ = match(p, tg)
        if i is None:
            wrong.append(dict(t=e["t_sim"], leaf=e["leaf"], cut_world=p.tolist()))
        else:
            ids[e["leaf"]] = i
            coarse.setdefault(i, 1e3 * float(np.linalg.norm(p - np.asarray(tg[i]["cut_point_world"]))))
    med = float(np.median(list(coarse.values()))) if coarse else None
    k2 = dict(selected=sorted(set(ids.values())), not_targets=wrong, verdict=P.verdict(len(set(ids.values())) >= MIN_LEAVES and not wrong))
    k3 = dict(per_leaf_mm={k: round(v, 1) for k, v in sorted(coarse.items())}, median_mm=None if med is None else round(med, 1),
              verdict=P.verdict(med is not None and med <= COARSE_MM))
    fine = {}
    for e in gateway(R, "refine"):                                       # the last accepted close-up of each leaf: the one the arm used
        p = world(R, e) if e.get("ok") else None
        i = match(p, tg)[0] if p is not None else None
        if i is not None:
            fine[i] = axis_mm(p, tg[i])
    good = [k for k, v in fine.items() if v <= REFINED_MM]
    k4 = dict(per_leaf_mm={k: round(v, 2) for k, v in sorted(fine.items())}, within=len(good), verdict=P.verdict(len(good) >= MIN_LEAVES))
    looks = [dict(e, detail=ids.get(e["detail"], e["detail"])) for e in P.bt_events(R, "look_done")]
    cuts = R["cuts"] or []
    cut = sorted({c["leaf"] for c in cuts if c["leaf"] in tg})
    stem = {}
    for c in cuts:
        p = P.nearest(R["by"].get("tcp", []), c["t"])
        if p is not None and c["leaf"] in tg:
            stem[c["leaf"]] = 1e3 * math.hypot(p["p"][0] - tg[c["leaf"]]["stem_xy_world"][0], p["p"][1] - tg[c["leaf"]]["stem_xy_world"][1])
    coll = P.collateral(cuts, looks, set(tg))
    near = [k for k, v in stem.items() if v < 1e3 * MIN_STEM_M]
    # healthy stalks are only drawn in the simulation, they never fall: a blade that closes on one shows up here, not in the cut list (found in real_c2)
    wrong_blade, fits = [], [e for e in gateway(R, "refine") if e.get("ok")]
    for j in P.bt_events(R, "jaws_through"):
        last = [e for e in fits if e["t_sim"] <= j["t_sim"]]
        p = world(R, last[-1]) if last else None
        if p is not None and match(p, tg)[0] is None:
            wrong_blade.append(dict(t=j["t_sim"], leaf=last[-1]["leaf"], cut_world=[round(float(v), 4) for v in p]))
    unseen = sum(e.get("detail") == "unseen" for e in P.bt_events(R, "align_end"))      # aligned without a fresh look at the stalk (amendment 16)
    k5 = dict(aligned_unseen=unseen, cut=cut, missed=sorted(set(tg) - set(cut)), collateral=coll, blade_on_other_stalk=wrong_blade, stem_distance_mm={k: round(v, 1) for k, v in sorted(stem.items())},
              verdict=P.verdict(len(cut) >= MIN_LEAVES and not coll and not wrong_blade and not near and len(stem) == len(cuts)))
    a2, a3, ch, va = P.check_a2(R), P.check_a3(R), P.check_chart(R), P.check_validity(R)
    parts = [a2.get("verdict"), a3.get("verdict"), ch.get("verdict")]
    k6 = dict(a2=a2, a3=a3, chart=ch, verdict="FAIL" if "FAIL" in parts else ("PASS" if parts == ["PASS"] * 3 else "NOT EVALUATED"))
    T = P.leaf_times(R) or []
    scan = {}
    st = 0
    for e in R["by"].get("gateway", []):
        st = e.get("station", st) if e.get("kind") == "station" else st
        if e.get("kind") == "capture":
            s = scan.setdefault(f"{st} {e['side']}", dict(views=0, camera_s=0.0))
            s["views"] += 1
            s["camera_s"] = round(s["camera_s"] + float(e.get("dt") or 0.0), 1)
    k7 = dict(leaves=[dict(r, leaf=ids.get(r["leaf"], r["leaf"])) for r in T], cutleaf_windows=P.cutleaf_windows(R), scan=scan)
    k7["time"] = P.cut_time(k7["cutleaf_windows"], [c["t"] for c in cuts if c["leaf"] in tg])
    k7["verdict"] = k7["time"]["verdict"]
    oc = outcomes(R, tg, ids, cut)
    return dict(run=R["name"], generator="ros2_ws/tools/a5_sim/camera_report.py", rules="ros2_ws/sim_results/a5_camera/RULES.md",
                K2=k2, K3=k3, K4=k4, K5=k5, K6=k6, K7=k7, K8=va, outcomes=oc, cuts=cut_quality(k5, oc), W=waits(R, cuts))


def summary(r, graded):
    k2, k3, k4, k5, k6, k7, v = (r["K%d" % i] for i in range(2, 9))
    q, w = r["cuts"], r["W"]
    ci = lambda x: "-" if x is None else f"{100 * x[0]:.0f} to {100 * x[1]:.0f} %"
    L = [f"# Camera-guided run `{r['run']}`" + ("" if graded else " (DIAGNOSTIC, not graded)"), "",
         f"Generated by `{r['generator']}`; rules: `{r['rules']}`. Simulation only: nothing here was measured on the real robot.", "",
         f"**Cuts: {q['wrong']} wrong, {q['right']} right" + (f" = {q['wrong_per_right']} wrong cuts per right cut**" if q["right"] else "**") + (f"; {q['still_on']} more closings at a sick leaf that did not cut it" if q["still_on"] else "") +
         f". Sick leaves cut: {q['right']} of {q['sick']} (95 % interval {ci(q['share_of_sick_95'])}); share of wrong cuts, 95 % interval {ci(q['share_wrong_95'])}.", "",
         "| Rule | Verdict | Evidence |", "|---|---|---|",
         "| K1 no ground truth in the loop | see unit test | `greenhouse_a5_bringup/test/test_cam_gateway_k1.py` |",
         f"| K2 leaf selection | {k2['verdict']} | {len(k2['selected'])} target leaves selected, {len(k2['not_targets'])} selections that are not targets |",
         f"| K3 coarse cut point | {k3['verdict']} | median {k3['median_mm']} mm |",
         f"| K4 refined cut point | {k4['verdict']} | {k4['within']} within {REFINED_MM} mm; per leaf {k4['per_leaf_mm']} |",
         f"| K5 end to end | {k5['verdict']} | {len(k5['cut'])} cut, missed {k5['missed'] or 'none'}, {len(k5['collateral'])} collateral, blade closed on {len(k5['blade_on_other_stalk'])} stalks that are not targets; distance to the stem {k5['stem_distance_mm']} mm |",
         f"| K6 mission integrity | {k6['verdict']} | row finished and no SafeStop: {k6['a2'].get('verdict')}; arm ownership: {k6['a3'].get('verdict')}; chart: {k6['chart'].get('verdict')} |",
         f"| K7 time per cut leaf | {k7['verdict']} | {P.cut_time_text(k7['time'])} |",
         f"| K8 validity | {v['verdict']} | real-time factor {v['rtf_run']}, processes died {v['processes_died']}, end: {v['stopped']} |",
         f"| W1 closing time tells the truth | {w['W1']['verdict']} | {w['W1']['closes']} closes, wrong: {w['W1']['wrong'] or 'none'} |",
         f"| W2 one look after a cut | {w['W2']['verdict']} | looks per closing {w['W2']['looks_per_close']} |",
         f"| W3 alignments that never saw the stalk | {w['W3']['verdict']} | s: {w['W3']['unseen_s']} |", "",
         "## K7 time", "", "The rule is on the attempts that cut a sick leaf (table above). The rest is reported, no rule.", "", "| Leaf | from the leaf before, s | camera part, s | motion and other, s |", "|---|---|---|---|"]
    L += [f"| {x['leaf']} | {x['T_leaf_s']} | {x['T_cam_s']} | {x['T_motor_s']} |" for x in k7["leaves"]]
    L += ["", f"Alignments without a fresh look at the stalk (hidden at the pre-cut pose, amendment 16): {k5['aligned_unseen']}"]
    o = r["outcomes"]
    L += ["", "## What became of each chosen sick leaf", "", f"Cut {o['cut']} of {o['counted']} counted leaves; {o['totals'].get('no path', 0)} not counted because the stalk was found but the arm's planner has no path to it "
          f"(student 2026-12-19). Out of all {len(k5['cut']) + len(k5['missed'])} sick leaves: {len(k5['cut'])} cut.", "", "| Leaf | Outcome | Pictures | Right cut points | Refused by the planner |", "|---|---|---|---|---|"]
    L += [f"| {i} | {x['outcome']} | {x['pictures']} | {x['right']} | {x['refused']} |" for i, x in o["leaves"].items()]
    L += ["", "CutLeaf windows, s: " + ", ".join(f"{w['dur_s']} ({w['status']})" for w in k7["cutleaf_windows"]), "",
          "| Stop and side | scan views | camera and fitting time, s |", "|---|---|---|"]
    L += [f"| {k} | {s['views']} | {s['camera_s']} |" for k, s in k7["scan"].items()]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", nargs="?")
    ap.add_argument("--table", action="store_true", help="right and wrong cuts and the times of every saved report -> sim_results/a5_camera/CUTS.md, CUT_TIMES.md")
    ap.add_argument("--graded", action="store_true")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    if a.table:
        root = os.path.join(P.WS, "sim_results", "a5_camera")
        for name, make in (("CUTS.md", table), ("CUT_TIMES.md", time_table)):
            text = make(root)
            open(os.path.join(root, name), "w").write(text)
            print(text)
        return
    r = evaluate(P.load_run(os.path.expanduser(a.run_dir)))
    out = a.out or os.path.join(P.WS, "sim_results", "a5_camera", r["run"])
    os.makedirs(out, exist_ok=True)
    json.dump(r, open(os.path.join(out, "results.json"), "w"), indent=1, default=float)
    md = summary(r, a.graded)
    open(os.path.join(out, "SUMMARY.md"), "w").write(md)
    print(md)


if __name__ == "__main__":
    main()
