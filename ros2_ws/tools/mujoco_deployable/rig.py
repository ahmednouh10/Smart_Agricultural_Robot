#!/usr/bin/env python3
"""Arm campaign rig (RULES §4): replays the effort-PID record's trajectory set through the deployable stack
(deployable_sim.launch.py: real Pi side + simulated ESP32 with honest actuators) in wall-clock time and records what the Pi sees
(reported) and what the simulator knows (truth, 1 kHz log).

  python3 rig.py <group> [--tag T] [--monitor] [--sets 'a.b=c;...'] [--targets 0,12,18] [--brake] [--tank 0|1]
  groups: steps a2 a1 a3 task_M2b.2 task_M3d-cal s2

Group definitions are the ones of tools/mujoco_arm/run_tests.py (same compare.json, run_stage_a.py trapezoids and quintic). Tank empty, flat
world, base parked with zero command: the firmware drive axis holds the carrier (its position PI is part of the stack)."""
import argparse, json, math, os, sys, time
import numpy as np, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import dcommon as D
for p in (os.path.join(TOOLS, "stage_b"), os.path.join(TOOLS, "stage_a"), TOOLS):
    if p not in sys.path: sys.path.insert(0, p)
import run_stage_a as S            # Stage A definitions: trapezoid, poses, moves, targets (reused unchanged)
import common as C0                # Stage B common (HOME, tcp_bf)

ARM = D.ARM
CMP = json.load(open(os.path.join(D.WS, "sim_results", "comparison", "compare.json")))
CUT = yaml.safe_load(open(os.path.join(D.CFG, "cut_tolerances.yaml")))["approach"]
GOAL_TOL = {j: float(yaml.safe_load(open(os.path.join(D.CFG, "controllers.yaml")))["arm_controller"]["ros__parameters"]["constraints"][j]["goal"]) for j in ARM}
STEP_POSE = {"lift_joint": (0.20, 0.0, 0.0, 0.0), "shoulder_joint": (0.20, 0.0, 0.2, 0.0), "elbow_joint": (0.20, 0.0, 0.0, 0.0), "wrist_pitch_joint": (0.20, 0.0, 0.5, 0.0)}
STEP_SIZE = {"small": {"lift_joint": 0.005, "rev": 0.05}, "large": {"lift_joint": 0.10, "rev": 0.5}}
STEP_WINDOW = 4.0
MOTION = None
if os.environ.get("GH_MOTION") == "1":
    from greenhouse_arm_commander import path_monitor as PM, smooth_timing as SM
    MOTION = yaml.safe_load(open(os.path.join(D.WS, "src", "greenhouse_arm_commander", "config", "real_robot.yaml")))["move_arm_server"]["ros__parameters"]


class Rig:
    """the interface of tools/mujoco_arm/mjarm.Rig on top of the wall-clock recorder; every settle window starts LEAD (30 ms) after the trajectory end [P]"""
    def __init__(self, rec): self.r = rec
    def q(self): time.sleep(0.02); return self.r.q()
    def now(self): return time.time()
    def sleep_until(self, t): time.sleep(max(0.0, t - time.time()))
    def send(self, pts, path_tol=None, goal_tol=None, extra=1.0):
        if not MOTION: return self.r.send(pts, path_tol, goal_tol, extra=extra + D.LEAD)
        # step 5 (GH_MOTION=1): what move_arm_server does with config/real_robot.yaml, the same two modules and parameters
        mon = None
        if len(pts) > 1:
            time.sleep(0.04)                                                         # the controller's reference arrives every 20-30 ms
            q0 = self.q() if pts[0][0] > 1e-6 else pts[0][1]; ref = self.r.cs[-1][1:5]
            o = SM.retime(SM.start_at(dict(Q=np.array([q0] + [p[1] for p in pts], float)), ref), S.VMAX, S.AMAX, MOTION["smooth_window_s"])
            pts = [(float(t), q, v, a) for t, q, v, a in zip(o["T"], o["Q"], o["V"], o["A"])]
        if path_tol and len(pts) > 1:
            tol = [float(path_tol[j]) for j in ARM]; d = MOTION["reference_delay_s"]; mon = PM.PathMonitor(tol, d)
            path_tol = dict(zip(ARM, PM.backstop_tolerance(tol, [p[2] for p in pts], d)))
        r = self.r.send(pts, path_tol, goal_tol, extra=extra + D.LEAD, monitor=mon)
        if len(pts) > 1: r["sent"] = _tr(pts)
        return r


def traj_points(tr): return [(float(t), np.array(q), np.array(v), np.array(a)) for t, q, v, a in zip(tr["T"], tr["Q"], tr["V"], tr["A"]) if t > 1e-6]
def _tr(pts): return dict(T=[p[0] for p in pts], Q=[list(p[1]) for p in pts], V=[list(p[2]) for p in pts], A=[list(p[3]) for p in pts])


def quintic(q0, q1, vmax, amax, dt=0.02):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float); d = np.abs(q1 - q0)
    T = float(max(np.max(1.875 * d / vmax), np.max(np.sqrt(5.7735 * d / amax)))); T = math.ceil(T / dt) * dt; pts = []
    for t in np.arange(dt, T + 1e-9, dt):
        u = t / T; s = 10 * u**3 - 15 * u**4 + 6 * u**5; sd = (30 * u**2 - 60 * u**3 + 30 * u**4) / T; sdd = (60 * u - 180 * u**2 + 120 * u**3) / T**2
        pts.append((float(t), q0 + (q1 - q0) * s, (q1 - q0) * sd, (q1 - q0) * sdd))
    return pts


def move(R, q1, settle=2.0):
    time.sleep(0.05); return R.send(S.trapezoid(R.q(), q1), extra=settle)


def st(**kw): D.set_status(**kw)


def g_steps(R, seg, sel):
    for k, j in enumerate(ARM):
        for size in ("small", "large"):
            qb = np.array(STEP_POSE[j]); move(R, qb, settle=2.5)
            d = STEP_SIZE[size][j if j == "lift_joint" else "rev"]
            for sign in (+1, -1):
                q0 = R.q(); q1 = q0.copy(); q1[k] = (qb[k] + d) if sign > 0 else qb[k]
                st(group="T1 steps", target=f"{j} {size} {'out' if sign > 0 else 'back'}", step="step")
                r = R.send([(0.001, q1, None, None)], extra=0.0); R.sleep_until(r["t_accept"] + STEP_WINDOW)
                seg.append(dict(kind="step", joint=j, size=size, direction="out" if sign > 0 else "back", q0=q0, q1=q1, **r))
                print(f"step {j} {size} {seg[-1]['direction']}: code {r['code']}", flush=True)


def g_a2(R, seg, sel):
    for name, (qa, qb) in dict(S.A2_MOVES).items():
        st(group="T2 trajectories", target=name, step="move"); move(R, qa, settle=2.5); pts = S.trapezoid(qa, qb)
        r = R.send(pts, extra=3.0); seg.append(dict(kind="a2", name=name, profile="trapezoid", qa=qa, qb=qb, traj=_tr(pts), **r)); print(f"A2 {name}: code {r['code']}", flush=True)
    qa, qb = dict(S.A2_MOVES)["all"]; st(group="T2 trajectories", target="all (quintic)", step="move"); move(R, qa, settle=2.5)
    pts = quintic(qa, qb, S.VMAX, S.AMAX, S.DT); r = R.send(pts, extra=3.0)
    seg.append(dict(kind="a2", name="all_quintic", profile="quintic", qa=qa, qb=qb, traj=_tr(pts), **r)); print(f"A2 all quintic ({pts[-1][0]:.2f} s): code {r['code']}", flush=True)


def g_a1(R, seg, sel):
    for k, q in enumerate(S.A1_POSES["level"]):
        st(group="T3 static holding", target=f"pose {k + 1}/6", step="hold"); r = move(R, q, settle=3.0); t0 = R.now(); R.sleep_until(t0 + 1.5)
        seg.append(dict(kind="a1", q_cmd=q, t0=t0, t1=R.now(), move=r)); print(f"A1 {q}: done", flush=True)


def g_a3(R, seg, sel):
    tg_all = S.a3_targets()
    for i, tg in enumerate(tg_all):
        sol = S.IK.best(tg["xyz"], tg["pitch"], branch=tg["branch"], min_sin_phi=0.2); st(group="T4 tool to a point", target=f"{i + 1}/{len(tg_all)}", step="move")
        r = move(R, sol["q"], settle=3.0); t0 = R.now(); R.sleep_until(t0 + 0.5)
        seg.append(dict(kind="a3", i=i, target=tg, q_goal=sol["q"], t_meas=R.now(), **r)); print(f"A3 {i}: code {r['code']}", flush=True)


def run_target(R, seg, method, i, n_done, n_all, approach_path_tol=None, label="T5"):
    tg = CMP["targets"][i]; r1 = CMP[method]["S1"][i]
    st(group=f"{label} {method}", target=f"target {i} ({n_done + 1}/{n_all})", step="home"); h = move(R, C0.HOME, settle=2.0)
    st(step="move"); rm = R.send(traj_points(r1["move"]["traj"]), extra=1.0)
    st(step="approach")      # T5np (diagnostic, not a rule): the approach is sent WITHOUT the JTC path tolerance (goal tolerance kept), P4 is still evaluated on the truth
    ra = R.send(traj_points(r1["approach"]["traj"]), path_tol=None if label == "T5np" else (approach_path_tol or CUT["path"]), goal_tol=CUT["goal"], extra=3.0)
    seg.append(dict(kind=label, method=method, i=i, target=tg, home=h, move=rm, approach=ra, move_traj=rm.pop("sent", r1["move"]["traj"]), approach_traj=ra.pop("sent", r1["approach"]["traj"]),
                    approach_path_tol=approach_path_tol or CUT["path"]))
    print(f"{label} {method} target {i}: move {rm['code']}, approach {ra['code']}", flush=True)


def feasible(method, sel=None):
    f = [i for i, r in enumerate(CMP[method]["S1"]) if r["move"].get("found") and r.get("approach", {}).get("found")]
    return [i for i in f if sel is None or i in sel]


def g_task(R, seg, method, sel, label="T5"):
    idx = feasible(method, sel); n = len(idx) + (2 if method == "M3d-cal" and sel is None and label == "T5" else 0)
    if method == "M3d-cal" and sel is None and label == "T5":                   # V5 positive control first (tolerance control of the record, RULES V5)
        run_target(R, seg, "M3d-cal", 3, 0, n, label="V5_real")
        run_target(R, seg, "M3d-cal", 3, 1, n, approach_path_tol={j: 1e-5 for j in ARM}, label="V5_impossible")
    for k, i in enumerate(idx): run_target(R, seg, method, i, k, len(idx), label=label)


def g_s2(R, seg, sel, method="M2b.2"):
    S1, S2 = CMP[method]["S1"], CMP[method]["S2"]
    st(group="T6 sequential transit", target="start", step="move"); move(R, C0.HOME, settle=2.0); move(R, np.array(S1[0]["q_pre"]), settle=1.0)
    for i, tr in enumerate(S2):
        st(group="T6 sequential transit", target=f"transition {i}->{i + 1} ({i + 1}/{len(S2)})", step="transit")
        if tr.get("found"):
            r = R.send(traj_points(tr["traj"]), extra=1.0)
            seg.append(dict(kind="s2", method=method, i=i, q_goal=tr["traj"]["Q"][-1], traj=r.pop("sent", tr["traj"]), **r)); print(f"S2 {i}->{i + 1}: code {r['code']}", flush=True)
        else:
            nxt = S2[i + 1] if i + 1 < len(S2) else {}
            qg = nxt["traj"]["Q"][0] if nxt.get("found") else S1[i + 1].get("q_pre", CMP["targets"][i + 1]["q_pre"])
            r = move(R, np.array(qg), settle=1.0); seg.append(dict(kind="s2_bridge", method=method, i=i, q_goal=qg, **r)); print(f"S2 {i}->{i + 1}: bridged (not scored)", flush=True)


GROUPS = {"steps": g_steps, "a2": g_a2, "a1": g_a1, "a3": g_a3, "s2": g_s2,
          "task_M2b.2": lambda R, s, sel: g_task(R, s, "M2b.2", sel), "task_M3d-cal": lambda R, s, sel: g_task(R, s, "M3d-cal", sel),
          "task_M2b.2_nopath": lambda R, s, sel: g_task(R, s, "M2b.2", sel, "T5np"), "task_M3d-cal_nopath": lambda R, s, sel: g_task(R, s, "M3d-cal", sel, "T5np")}


def _js(o):
    if isinstance(o, np.ndarray): return o.tolist()
    if isinstance(o, (np.floating, np.integer)): return o.item()
    if isinstance(o, np.bool_): return bool(o)
    raise TypeError(type(o))


def run_group(group, tag=None, sets="", monitor=False, targets=None, tank=0, brake=False, out=None, env=None):
    """one run = one simulation + one group; returns the run directory. Invalid runs (V4, heat) are repeated by the campaign runner."""
    tag = tag or f"arm_{group}"; fn = GROUPS[group]; seg = []
    with D.SimRun(tag, world="flat", tank_fill=tank, sets=sets, monitor=monitor, drive_brake=brake, out=out, env=env) as s:
        R = D.Rec(); rig = Rig(R); w0 = time.time()
        try:
            fn(rig, seg, targets)
        finally:
            R.save(os.path.join(s.dir, "rec.npz")); R.close()
        wall = time.time() - w0
        meta = s.meta()
    meta.update(group=group, wall_s=wall, targets=targets, goal_tol=GOAL_TOL, cut=CUT, brake=brake, env=env or {})
    meta["V4"] = D.v4(meta["rtf_series"]); meta["valid"] = D.validity(s.dir)
    json.dump(dict(meta=meta, segments=seg), open(os.path.join(s.dir, "segments.json"), "w"), indent=1, default=_js)
    ok = meta["V4"]["PASS"] and not meta["heat_abort"]
    print(f"[{tag}] done, wall {wall:.0f} s, V4 {'PASS' if meta['V4']['PASS'] else 'FAIL'} (rtf_min {meta['V4'].get('rtf_min')}, lag_max {meta['V4'].get('lag_max_ms')}), "
          f"V6 {meta['valid']['V6']['PASS']}, V7 {meta['valid']['V7']['PASS']}", flush=True)
    return s.dir, ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("group"); ap.add_argument("--tag"); ap.add_argument("--monitor", action="store_true"); ap.add_argument("--sets", default="")
    ap.add_argument("--targets"); ap.add_argument("--tank", type=int, default=0); ap.add_argument("--brake", action="store_true"); ap.add_argument("--env", action="append", default=[]); a = ap.parse_args()
    run_group(a.group, a.tag, a.sets, a.monitor, [int(x) for x in a.targets.split(",")] if a.targets else None, a.tank, a.brake, env=dict(x.split("=", 1) for x in a.env))
