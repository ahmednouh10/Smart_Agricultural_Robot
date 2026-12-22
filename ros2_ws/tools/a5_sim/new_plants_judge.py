#!/usr/bin/env python3
"""Cut points on the pictures of new_plants_pictures.py, as the robot would do it: angle after angle until a cut point is accepted. Every method gets the same pictures in the same order.
usage: new_plants_judge.py measure <pictures.pkl> <out.json> [method ...]      |      new_plants_judge.py table <out.json> ...      (workspace sourced)
Outcome of a leaf: "route unclear" = trial G: the scan's route to the stem was too costly, the record is not cut (counts as not found). "right" = between the stem surface and the first side branch and at most 4 mm beside the true stalk; "wrong"; "near stem" = skipped after two pictures with the
cut too near the main stem; "no path" = right cut point, but no joint angles for it (not a failure, student 2026-12-19); "not found". "hidden" = no angle showed 80 % of the cut place (truth)."""
import json, pickle, sys, time, zlib
import numpy as np

METHODS = dict(present={}, D=dict(stem_thin=True, piece_start=True, max_out=0.009), D6=dict(stem_thin=True, piece_start=True, max_out=0.007, max_out_room=0.012, start_gap=0.006, seed_min=3))
METHODS.update(G=dict(route_cost_max=0.30), D6G=dict(METHODS["D6"], route_cost_max=0.30), G0=dict(route_cost_max=0.0))   # trial G (RULES 2026-12-20); G0 = control: no route trusted


def place(t, c):
    """(mm to the ideal cut point, place on the stalk 0 = stem surface .. 1 = first side branch, mm beside the true stalk)"""
    cv = np.array(t["petiole_curve_world"]); q = np.array([np.linspace(u, v, 20, endpoint=False) for u, v in zip(cv[:-1], cv[1:])]).reshape(-1, 3); ar = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    at = lambda p: ar[np.argmin(np.linalg.norm(q - p, axis=1))]; e, b = at(np.array(t["stem_surface_world"])), at(np.array(t["first_branch_world"]))
    return 1e3 * float(np.linalg.norm(c - np.array(t["cut_point_world"]))), float((at(c) - e) / max(b - e, 1e-6)), 1e3 * float(np.min(np.linalg.norm(q - c, axis=1)))


def judge(B, L, m, kin, pl):
    """One record, one method: angle after angle until a cut point is accepted."""
    from dataclasses import replace
    from greenhouse_a5_bringup import cam_gateway_core as C
    T, intr = B["T"], B["intr"]
    room = lambda c: min(1e3 * float(np.hypot(np.interp(c[2], v[:, 0], v[:, 1]) - c[0], np.interp(c[2], v[:, 0], v[:, 2]) - c[1])) for v in B["stems"].values())
    cfg = C.CamConfig(stem_line_y=0.46, **METHODS[m]); row = dict(seed=B["seed"], stop=B["stop"], id=L["id"], leaf=L["leaf"], method=m, pictures=len(L["pictures"]), hidden=None if L["leaf"] == "healthy" else not any(p["shown"] >= 0.8 for p in L["pictures"]), outcome="not found", notes=[]); near, earlier, h = 0, [], time.time()
    if not L["track"].route_trusted(cfg): row.update(outcome="route unclear", angle=0, s=0.0); return row
    for k, p in enumerate(L["pictures"]):
        d = np.frombuffer(zlib.decompress(p["depth"]), np.uint16).reshape(480, 848) * 1e-4
        z = np.where(d > 0, d, np.nan); r, why, note = C.refine_cut_trace(z, intr, p["cam"], L["track"], cfg); row["angle"] = k + 1
        if why == "WINDOW_OR_B8_VIOLATION": near += 1
        if near >= cfg.near_stem_max: row["outcome"] = "near stem"; break
        if r is None: row["notes"].append(note); continue
        if not r["stem_seen"] and not C.second_view_agrees(earlier, r["cut"], p["cam"][:3, 3], cfg): row["notes"].append("stem not seen, one more angle"); continue
        tr = replace(L["track"], cut=r["cut"], dir=r["dir"], junction=r["junction"], stem_xy=r["stem_xy"], refined=True); tk = C.LeafTracker(cfg); tk.tracks = {tr.id: tr}; reach = pl.plan(tk.leaves(cfg)[0], B["base"])[0] is not None
        row.update(room=round(room(r["cut"]), 1), stem_seen=bool(r["stem_seen"]), branch_seen=bool(r["branch_seen"]), shown=p["shown"]); ok = None
        if L["leaf"] != "healthy": e, pos, side = place(T[L["leaf"]], r["cut"]); ok = 0.0 <= pos <= 1.0 and side <= 4.0; row.update(err=round(e, 1), pos=round(pos, 2), beside=round(side, 1), gap=T[L["leaf"]]["gap_mm"])
        if not reach: row["notes"].append("no path"); row["outcome"] = "no path" if ok is not False else "not found"; continue
        row["outcome"] = "healthy leaf" if ok is None else "right" if ok else "wrong"; break
    row["s"] = round(time.time() - h, 1); return row


def planner(B):
    from greenhouse_a5_bringup import cam_gateway_core as C
    from greenhouse_a5_bringup.gateway_core import GatewayConfig, Planner
    kin, _ = C.make_camera_fk(open(B["model"] + "/robot_mission.urdf").read()); return kin, Planner(kin, GatewayConfig())


def measure(src, dst, names):
    B, out = pickle.load(open(src, "rb")), []; kin, pl = planner(B)
    for L in B["leaves"]:
        for m in names:
            row = judge(B, L, m, kin, pl); out.append(row); print({k: v for k, v in row.items() if k != "notes"}, flush=True)
        json.dump(out, open(dst, "w"), indent=0)


def table(files):
    R = [r for f in files for r in json.load(open(f))]; S = {}
    for r in R:
        if r["outcome"] in ("right", "wrong"): r["outcome"] = "right" if 0.0 <= r["pos"] <= 1.0 and r["beside"] <= 4.0 else "wrong"
    for m in dict.fromkeys(r["method"] for r in R):
        Q = [r for r in R if r["method"] == m and r["leaf"] != "healthy"]; n = lambda o: sum(r["outcome"] == o for r in Q); acted = [r for r in R if r["method"] == m and r["outcome"] in ("right", "wrong", "healthy leaf")]
        S[m] = dict(sick_leaves=len(Q), right=n("right"), wrong=n("wrong"), near_stem=n("near stem"), no_path=n("no path"), not_found=n("not found"), route_unclear=n("route unclear"), healthy_cut=sum(r["method"] == m and r["outcome"] == "healthy leaf" for r in R), healthy_records=sum(r["method"] == m and r["leaf"] == "healthy" for r in R), not_found_hidden=sum(r["outcome"] == "not found" and r["hidden"] for r in Q), hidden=sum(r["hidden"] for r in Q),
                    nearer_than_9mm=sum(r["room"] < 9 for r in acted), median_angle=float(np.median([r["angle"] for r in Q if r["outcome"] == "right"] or [0])), right_leaves=[f"{r['seed']}:{r['leaf']}" for r in Q if r["outcome"] == "right"],
                    wrong_leaves=[f"{r['seed']}:{r['leaf']} err {r['err']} pos {r['pos']} beside {r['beside']} gap {r['gap']:.0f}" for r in Q if r["outcome"] == "wrong"])
    return S


if __name__ == "__main__":
    if sys.argv[1] == "measure": measure(sys.argv[2], sys.argv[3], sys.argv[4:] or ["present", "D"])
    else: print(json.dumps(table(sys.argv[2:]), indent=1))
