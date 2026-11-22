#!/usr/bin/env python3
"""Run one MuJoCo arm test group (sim_results/mujoco_arm/RULES.md) on arm_sim.launch.py and save the raw traces.

  python3 tools/mujoco_arm/run_tests.py steps|a2|a1|a3|task_M2b.2|task_M3d-cal|s2

Each call starts its own headless sim (own process group, ROS_DOMAIN_ID=64), runs the group, saves
sim_results/mujoco_arm/raw/<group>.npz (+ .json segments) and stops the sim. Metrics: analyze.py."""
import json, os, shutil, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import mjarm as M
import run_stage_a as S            # Gazebo Stage A definitions (trapezoid, poses, moves, targets): reused unchanged
import common as C                 # Stage B common (HOME)

CMP = json.load(open(os.path.join(M.WS, "sim_results", "comparison", "compare.json")))
STEP_POSE = {"lift_joint": (0.20, 0.0, 0.0, 0.0), "shoulder_joint": (0.20, 0.0, 0.2, 0.0),
             "elbow_joint": (0.20, 0.0, 0.0, 0.0), "wrist_pitch_joint": (0.20, 0.0, 0.5, 0.0)}
STEP_SIZE = {"small": {"lift_joint": 0.005, "rev": 0.05}, "large": {"lift_joint": 0.10, "rev": 0.5}}
STEP_WINDOW = 4.0


def move(R, q1, settle=2.0):
    time.sleep(0.05); return R.send(S.trapezoid(R.q(), q1), extra=settle)


def g_steps(R, seg):
    for k, j in enumerate(M.ARM):
        for size in ("small", "large"):
            qb = np.array(STEP_POSE[j]); move(R, qb, settle=2.5)
            d = STEP_SIZE[size][j if j == "lift_joint" else "rev"]
            for sign in (+1, -1):
                q0 = R.q(); q1 = q0.copy(); q1[k] = (qb[k] + d) if sign > 0 else qb[k]
                r = R.send([(0.001, q1, None, None)], extra=0.0)
                R.sleep_until(r["t_accept"] + STEP_WINDOW)
                seg.append(dict(kind="step", joint=j, size=size, direction="out" if sign > 0 else "back", q0=q0, q1=q1, **r))
                print(f"step {j} {size} {seg[-1]['direction']}: code {r['code']}", flush=True)


def g_a2(R, seg):
    moves = dict(S.A2_MOVES)
    for name, (qa, qb) in moves.items():
        move(R, qa, settle=2.5); pts = S.trapezoid(qa, qb)
        r = R.send(pts, extra=3.0)
        seg.append(dict(kind="a2", name=name, profile="trapezoid", qa=qa, qb=qb, traj=_tr(pts), **r))
        print(f"A2 {name}: code {r['code']}", flush=True)
    qa, qb = moves["all"]; move(R, qa, settle=2.5); pts = M.quintic(qa, qb, S.VMAX, S.AMAX, S.DT)
    r = R.send(pts, extra=3.0)
    seg.append(dict(kind="a2", name="all_quintic", profile="quintic", qa=qa, qb=qb, traj=_tr(pts), **r))
    print(f"A2 all quintic ({pts[-1][0]:.2f} s): code {r['code']}", flush=True)


def g_a1(R, seg):
    for q in S.A1_POSES["level"]:
        r = move(R, q, settle=3.0); t0 = R.now(); R.sleep_until(t0 + 1.5)
        seg.append(dict(kind="a1", q_cmd=q, t0=t0, t1=R.now(), move=r))
        print(f"A1 {q}: done", flush=True)


def g_a3(R, seg):
    for i, tg in enumerate(S.a3_targets()):
        sol = S.IK.best(tg["xyz"], tg["pitch"], branch=tg["branch"], min_sin_phi=0.2)
        r = move(R, sol["q"], settle=3.0); t0 = R.now(); R.sleep_until(t0 + 0.5)
        seg.append(dict(kind="a3", i=i, target=tg, q_goal=sol["q"], t_meas=R.now(), **r))
        print(f"A3 {i}: code {r['code']}", flush=True)


def run_target(R, seg, method, i, approach_path_tol=None, label="T5"):
    tg = CMP["targets"][i]; r1 = CMP[method]["S1"][i]
    h = move(R, C.HOME, settle=2.0)
    rm = R.send(M.traj_points(r1["move"]["traj"]), extra=1.0)
    ra = R.send(M.traj_points(r1["approach"]["traj"]), path_tol=approach_path_tol or M.CUT["path"], goal_tol=M.CUT["goal"], extra=3.0)
    seg.append(dict(kind=label, method=method, i=i, target=tg, home=h, move=rm, approach=ra,
                    move_traj=r1["move"]["traj"], approach_traj=r1["approach"]["traj"],
                    approach_path_tol=approach_path_tol or M.CUT["path"]))
    print(f"{label} {method} target {i}: move {rm['code']}, approach {ra['code']}", flush=True)


def feasible(method):
    return [i for i, r in enumerate(CMP[method]["S1"]) if r["move"].get("found") and r.get("approach", {}).get("found")]


def g_task(R, seg, method):
    if method == "M3d-cal":                                   # V3 positive control first (as tol_positive_control.py)
        run_target(R, seg, "M3d-cal", 3, label="V3_real")
        run_target(R, seg, "M3d-cal", 3, approach_path_tol={j: 1e-5 for j in M.ARM}, label="V3_impossible")
    for i in feasible(method): run_target(R, seg, method, i)


def g_s2(R, seg, method="M2b.2"):
    S1, S2 = CMP[method]["S1"], CMP[method]["S2"]
    move(R, C.HOME, settle=2.0); move(R, np.array(S1[0]["q_pre"]), settle=1.0)
    for i, tr in enumerate(S2):
        if tr.get("found"):
            r = R.send(M.traj_points(tr["traj"]), extra=1.0)
            seg.append(dict(kind="s2", method=method, i=i, q_goal=tr["traj"]["Q"][-1], traj=tr["traj"], **r))
            print(f"S2 {i}->{i + 1}: code {r['code']}", flush=True)
        else:
            # bridge goal: the start of the next planned transition, else this method's pre-cut pose, else the target's
            nxt = S2[i + 1] if i + 1 < len(S2) else {}
            qg = nxt["traj"]["Q"][0] if nxt.get("found") else S1[i + 1].get("q_pre", CMP["targets"][i + 1]["q_pre"])
            r = move(R, np.array(qg), settle=1.0)
            seg.append(dict(kind="s2_bridge", method=method, i=i, q_goal=qg, **r))
            print(f"S2 {i}->{i + 1}: not found in the plan, bridged (not scored)", flush=True)


def _tr(pts): return dict(T=[p[0] for p in pts], Q=[list(p[1]) for p in pts], V=[list(p[2]) for p in pts], A=[list(p[3]) for p in pts])


GROUPS = {"steps": g_steps, "a2": g_a2, "a1": g_a1, "a3": g_a3, "s2": g_s2,
          "task_M2b.2": lambda R, s: g_task(R, s, "M2b.2"), "task_M3d-cal": lambda R, s: g_task(R, s, "M3d-cal")}


def main():
    group = sys.argv[1]; fn = GROUPS[group]
    sim = M.Sim(group); seg = []; w0 = time.time()
    try:
        R = M.Rig(); s0 = R.now()
        shutil.copy(os.path.join(M.MODEL_DIR, "robot_arm.xml"), os.path.join(M.OUT, "logs", f"model_{group}.xml"))
        shutil.copy(os.path.join(M.MODEL_DIR, "controllers_arm.yaml"), os.path.join(M.OUT, "logs", f"controllers_{group}.yaml"))
        fn(R, seg)
        meta = dict(group=group, date=time.strftime("%Y-%m-%d %H:%M:%S"), sim_time_s=R.now() - s0, wall_time_s=time.time() - w0,
                    goal_tol=M.GOAL_TOL, cut=M.CUT)
        R.save(group, seg, meta); print(f"[{group}] saved; sim {meta['sim_time_s']:.0f} s, wall {meta['wall_time_s']:.0f} s", flush=True)
        R.close()
    finally:
        sim.stop()


if __name__ == "__main__":
    main()
