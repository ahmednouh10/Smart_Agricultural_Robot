#!/usr/bin/env python3
"""B2: planners on scene goals (start -> pre-cut), hybrid pipeline, and Pilz LIN approach (pre-cut -> cut).
Usage: python3 tools/stage_b/b2_plan.py [kinematics.yaml-variant for LIN, default kinematics_kdl_pitchlock.yaml]"""
import json, math, os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import common as C

N_GOALS, SEED_T = 30, 13
PLANNERS = [("Pilz PTP", "pilz_industrial_motion_planner", "PTP"), ("OMPL RRTConnect", "ompl", "RRTConnectkConfigDefault"),
            ("CHOMP", "chomp", ""), ("OMPL + CHOMP", "ompl_chomp", "RRTConnectkConfigDefault")]
HYBRID = ["Pilz PTP", "CHOMP", "OMPL + CHOMP", "OMPL RRTConnect"]


def lib_ok(name):
    out = subprocess.run(["ldd", f"/opt/ros/humble/lib/{name}"], capture_output=True, text=True).stdout
    return "not found" not in out


def direct(cl, start, goal):
    """Stage A method: straight joint line, synchronised trapezoid at the design limits; collision-checked."""
    sys.path.insert(0, os.path.join(C.TOOLS, "stage_a"))
    import run_stage_a as S
    pts = S.trapezoid(start, goal)
    tr = dict(T=np.array([0.0] + [p[0] for p in pts]), Q=np.array([start] + [p[1] for p in pts]),
              V=np.array([np.zeros(4)] + [p[2] for p in pts]), A=np.array([np.zeros(4)] + [p[3] for p in pts]))
    return dict(ok=True, plan_time=0.0, wall=0.0, **tr)


def lin_metrics(tr, q_pre, q_cut):
    p0, _ = C.tcp_bf(q_pre); p1, _ = C.tcp_bf(q_cut); u = (p1 - p0) / np.linalg.norm(p1 - p0)
    dev = max(float(np.linalg.norm((p - p0) - ((p - p0) @ u) * u)) for p in (C.tcp_bf(q)[0] for q in tr["Q"]))
    pitch = float(np.degrees(np.abs(tr["Q"][:, 3] - q_cut[3]).max()))
    yaw = [C.IK.tool_yaw(q) for q in tr["Q"]]
    return dict(max_dev_mm=1e3 * dev, pitch_drift_deg=pitch, yaw_change_deg=float(np.degrees(max(yaw) - min(yaw))),
                end_err_mm=1e3 * float(np.linalg.norm(C.tcp_bf(tr["Q"][-1])[0] - p1)))


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]; lin_only = "--lin-only" in sys.argv
    lin_kin = args[0] if args else "kinematics_kdl_pitchlock.yaml"
    have_adapter = lib_ok("libmoveit_chomp_optimizer_adapter.so")
    pipes = "ompl,chomp,pilz_industrial_motion_planner" + (",ompl_chomp" if have_adapter else "")
    path = os.path.join(C.OUT, "b2_plan.json"); res = json.load(open(path)) if os.path.exists(path) else {}
    p, _ = C.start_moveit(lin_kin, pipes, tag="b2_" + lin_kin.split(".")[0])
    try:
        cl = C.Clients(); objs, stems = C.scene_objects(); cl.apply_scene(objs)
        if lin_only:
            tg = res["targets"]
        else:
            tg, disc = C.cut_targets(stems, N_GOALS, SEED_T, cl.valid)
            res.update(scene=objs, targets=tg, discarded=disc, pipelines=pipes, adapter_available=have_adapter)
        print(f"scene: {len(objs)} objects; {len(tg)} targets ({res['discarded']} draws discarded)", flush=True)
        if not lin_only: res.update(plan_all(cl, tg, have_adapter))
        # ---- LIN approach: pre-cut -> cut, joint goal (Pilz interpolates the TCP on a straight line)
        lin = []
        for t in tg:
            r = cl.motion_plan(np.array(t["q_pre"]), np.array(t["q_cut"]), "pilz_industrial_motion_planner", "LIN")
            if r["ok"]: r.update(lin_metrics(r, np.array(t["q_pre"]), np.array(t["q_cut"]))); r["collision_free"] = C.dense_valid(cl, r["Q"], 0.005)
            lin.append(summ(r, keep=("max_dev_mm", "pitch_drift_deg", "yaw_change_deg", "end_err_mm", "collision_free")))
        res.setdefault("LIN", {})[lin_kin] = lin
        print("LIN", lin_kin, sum(r["ok"] for r in lin), "/", len(lin), flush=True)
        cl.close()
    finally:
        C.stop(p)
    json.dump(C.jsonable(res), open(path, "w")); print("saved", path)


def plan_all(cl, tg, have_adapter):
    start = C.HOME; plans = {n: [] for n, *_ in PLANNERS}; plans["Direct (IK + joint line)"] = []
    for i, t in enumerate(tg):
        goal = np.array(t["q_pre"])
        d = direct(cl, start, goal); d["collision_free"] = C.dense_valid(cl, d["Q"]); d["ok"] = d["collision_free"]
        plans["Direct (IK + joint line)"].append(summ(d))
        for name, pipe, pid in PLANNERS:
            if pipe == "ompl_chomp" and not have_adapter: plans[name].append(dict(ok=False, unavailable=True)); continue
            r1 = cl.motion_plan(start, goal, pipe, pid)
            if r1["ok"]:
                r1["collision_free"] = C.dense_valid(cl, r1["Q"]); r1["ok"] = r1["collision_free"]
                r2 = cl.motion_plan(start, goal, pipe, pid)
                if r2["ok"]:
                    l1, l2 = C.path_metrics(r1)["joint_len"], C.path_metrics(r2)["joint_len"]
                    r1["repeat_diff"] = abs(l1 - l2) / max(l1, 1e-9)
            plans[name].append(summ(r1))
        print(f"goal {i}: " + ", ".join(f"{n}={'ok' if plans[n][-1]['ok'] else 'x'}" for n in plans), flush=True)
    return {"B2": plans, "hybrid": [next((n for n in HYBRID if plans[n][i]["ok"]), None) for i in range(len(tg))]}


def summ(r, keep=()):
    out = {k: r[k] for k in ("ok", "plan_time", "wall", "code", "collision_free", "repeat_diff", "unavailable", *keep) if k in r}
    if r.get("T") is not None and r.get("ok") is not None and "Q" in r:
        out.update(C.path_metrics(r)); out["traj"] = dict(T=r["T"], Q=r["Q"], V=r["V"], A=r["A"])
    return out


if __name__ == "__main__":
    main()
