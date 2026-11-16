#!/usr/bin/env python3
"""Stage A in Gazebo (effort mode): A1 static holding, A2 trajectory response, A3 tool to a point.
Pass rules: STAGE_A_PLAN.md (fixed before the runs). Results: sim_results/stage_a/stage_a.json (+ npz traces).
Usage (ROS + workspace sourced):  python3 tools/stage_a/run_stage_a.py [A1 A2 A3]"""
import json, math, os, sys, time
import numpy as np, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import arm_model as A
import validate as V
from arm_ik import ArmIK, ARM

WS = A.WS; OUT = os.path.join(WS, "sim_results", "stage_a"); os.makedirs(OUT, exist_ok=True)
MOT = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "motors.yaml")))
IK = ArmIK(); LIM = IK.limits
_J = {x.get("name"): x for x in A.urdf_root().findall("joint")}
EFF = {n: float(_J[n].find("limit").get("effort")) for n in ARM}
DAMP = {n: float(_J[n].find("dynamics").get("damping")) for n in ARM}
VMAX = np.array([A.MOTION[k]["v"] for k in ("lift", "shoulder", "elbow", "pitch")])
AMAX = np.array([A.MOTION[k]["a"] for k in ("lift", "shoulder", "elbow", "pitch")])
DT = 0.02


# ------------------------------------------------------------------ world with the measurement-only state plugin
def bench_world():
    src = os.path.join(WS, "src", "greenhouse_robot_bringup", "worlds", "flat_30m.world")
    w = open(src).read().replace("</world>", '  <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">'
                                 '<ros><namespace>/gazebo</namespace></ros><update_rate>100</update_rate></plugin>\n  </world>')
    path = os.path.join(OUT, "arm_bench.world"); open(path, "w").write(w); return path


# ------------------------------------------------------------------ synchronised trapezoid (MR Ch. 9, time scaling s(t))
def trapezoid(q0, q1):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float); dq = q1 - q0; m = np.abs(dq) > 1e-9
    if not m.any(): return [(1.0, q1, np.zeros(4), np.zeros(4))]
    sd = float(np.min(VMAX[m] / np.abs(dq[m]))); sdd = float(np.min(AMAX[m] / np.abs(dq[m])))
    ta = sd / sdd
    if sd * ta > 1.0: ta = math.sqrt(1.0 / sdd); sd = sdd * ta; tc = 0.0          # triangular profile
    else: tc = (1.0 - sd * ta) / sd
    T = 2 * ta + tc; pts = []
    grid = np.arange(DT, T, DT); grid = grid[grid < T - 1e-6]
    for t in np.append(grid, T):
        if t < ta: s, v, a = 0.5 * sdd * t * t, sdd * t, sdd
        elif t < ta + tc: s, v, a = 0.5 * sdd * ta * ta + sd * (t - ta), sd, 0.0
        else:
            u = T - t; s, v, a = 1.0 - 0.5 * sdd * u * u, sdd * u, -sdd
        pts.append((float(t), q0 + dq * s, dq * v, dq * a))
    return pts


def send(P, pts, extra=1.0):
    from trajectory_msgs.msg import JointTrajectoryPoint
    gl = P.FJT.Goal(); gl.trajectory.joint_names = list(ARM)
    for t, q, qd, qdd in pts:
        p = JointTrajectoryPoint(); p.positions = [float(x) for x in q]; p.velocities = [float(x) for x in qd]
        p.accelerations = [float(x) for x in qdd]
        ns = int(round(t * 1e9)); p.time_from_start.sec = ns // 10**9; p.time_from_start.nanosec = ns % 10**9; gl.trajectory.points.append(p)
    f = P.arm.send_goal_async(gl)
    while not f.done(): P.rclpy.spin_once(P.n, timeout_sec=0.01)
    P.spin(pts[-1][0] + extra)


def q_now(P):
    m = P.js[-1][1]; return np.array([m.position[m.name.index(j)] for j in ARM])


def move(P, q1, settle=2.0):
    P.spin(0.2); send(P, trapezoid(q_now(P), q1), extra=settle)


# ------------------------------------------------------------------ ground truth
class Truth:
    def __init__(self, P):
        from gazebo_msgs.srv import GetEntityState
        self.P, self.T = P, GetEntityState
        self.c = P.n.create_client(GetEntityState, "/gazebo/get_entity_state"); assert self.c.wait_for_service(timeout_sec=20)
        self.bf_bl = np.array([float(v) for v in _J["base_footprint_joint"].find("origin").get("xyz").split()])

    def pose(self, name):
        rq = self.T.Request(); rq.name = name; rq.reference_frame = "world"; f = self.c.call_async(rq)
        while not f.done(): self.P.rclpy.spin_once(self.P.n, timeout_sec=0.01)
        p = f.result().state.pose; q = p.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return np.array([p.position.x, p.position.y, p.position.z]), R

    def tcp_in_base_link(self):
        pb, Rb = self.pose("greenhouse_robot::base_footprint"); pw, Rw = self.pose("greenhouse_robot::wrist_link")
        p_tcp_w = pw + Rw @ IK.p_t; a_w = Rw @ IK.R_t @ np.array([0, 0, 1.0])       # approach = TCP z axis
        p = Rb.T @ (p_tcp_w - pb) - self.bf_bl; a = Rb.T @ a_w
        return p, math.atan2(-a[2], math.hypot(a[0], a[1])), Rb


def world_gravity(tx, ty):
    ax, ay = math.radians(tx), math.radians(ty); g = A.g
    return np.array([-g * math.sin(ax), g * math.sin(ay) * math.cos(ax), -g * math.cos(ax) * math.cos(ay)])


def tol(model, j):
    return max(0.05 * abs(model), 0.01 * EFF[j])


# ------------------------------------------------------------------ A1 static holding
A1_POSES = dict(
    level=[(0.05, 0.6, 0.9, -1.0), (0.05, -0.4, 1.2, 0.0), (0.05, 0.3, -1.0, 1.0),
           (0.35, 0.6, 0.9, -1.0), (0.35, -0.4, 1.2, 0.0), (0.35, 0.3, -1.0, 1.0)],
    tilt=[(0.20, 0.0, 0.0, 0.0), (0.20, 1.2, 0.3, 0.0), (0.20, -1.2, -0.3, 0.5)])


def run_a1(P, truth):
    out = []
    for tag, tilt in (("level", (0, 0)), ("tilt +x 5°", (5, 0)), ("tilt +y 5°", (0, 5))):
        V.gravity(*tilt); gw = world_gravity(*tilt)
        for qc in A1_POSES["level" if tag == "level" else "tilt"]:
            move(P, qc, settle=3.0); P.clear(); P.spin(1.5)
            tau = {j: float(np.mean(P.joint(j, "effort")[1])) for j in ARM}
            q = np.array([float(np.mean(P.joint(j, "position")[1])) for j in ARM])
            _, _, Rb = truth.tcp_in_base_link()
            tm = A.inverse_dynamics(q, np.zeros(4), np.zeros(4), tuple(Rb.T @ gw))
            rows = {j: dict(sim=tau[j], model=float(tm[k]), tol=tol(tm[k], j), ok=bool(abs(tau[j] - tm[k]) <= tol(tm[k], j)))
                    for k, j in enumerate(ARM)}
            out.append(dict(case=tag, q=q.tolist(), joints=rows))
            print("A1", tag, np.round(q, 3), {j: (round(r["sim"], 4), round(r["model"], 4), r["ok"]) for j, r in rows.items()}, flush=True)
    V.gravity(0, 0); return out


# ------------------------------------------------------------------ A2 trajectory response
A2_MOVES = {"lift": ((0.02, 0, 0, 0), (0.40, 0, 0, 0)),
            "shoulder": ((0.20, -1.2, 0.2, 0), (0.20, 1.2, 0.2, 0)),
            "elbow": ((0.20, 0, -1.5, 0), (0.20, 0, 1.5, 0)),
            "pitch": ((0.20, 0, 0.5, -1.2), (0.20, 0, 0.5, 1.2)),
            "all": ((0.05, -1.0, -1.2, -1.0), (0.38, 1.0, 1.2, 1.0))}


def motor_side(j, tau, qdd):
    """Conservative motor-side torque [N m] of a stepper joint (|load|/(i eta) + rotor inertia)."""
    m = MOT[j]
    if j == "lift_joint":
        return np.abs(tau) * m["lead"] / (2 * math.pi * m["efficiency"]) + A.ROTOR_J * (2 * math.pi / m["lead"]) * np.abs(qdd)
    return np.abs(tau) / (m["ratio"] * m["efficiency"]) + A.ROTOR_J * m["ratio"] * np.abs(qdd)


def motor_rpm(j, qd):
    m = MOT[j]
    return np.abs(qd) / m["lead"] * 60 if j == "lift_joint" else np.abs(qd) * m["ratio"] * 60 / (2 * math.pi)


def run_a2(P):
    out = {}
    for name, (qa, qb) in A2_MOVES.items():
        move(P, qa, settle=2.5); pts = trapezoid(qa, qb)
        t0 = P.now(); P.clear(); send(P, pts, extra=3.0)
        tc = np.array([0.0] + [p[0] for p in pts]); Qc = np.array([qa] + [p[1] for p in pts])
        Qd = np.array([np.zeros(4)] + [p[2] for p in pts]); Qdd = np.array([np.zeros(4)] + [p[3] for p in pts])
        res = {}; trace = dict(tc=tc, Qc=Qc)
        for k, j in enumerate(ARM):
            t, q = P.joint(j, "position"); _, tau = P.joint(j, "effort"); _, v = P.joint(j, "velocity"); t = t - t0
            fs = 1 / np.median(np.diff(t)); tau_f = V.lowpass(tau, fs, 20.0)
            qref = np.interp(t, tc, Qc[:, k], right=qb[k]); err = q - qref
            # model torque along the commanded trajectory (level gravity) + URDF joint damping
            tm = np.array([A.inverse_dynamics(Qc[i], Qd[i], Qdd[i], (0, 0, -A.g))[k] for i in range(len(tc))]) + DAMP[j] * Qd[:, k]
            moving = abs(qb[k] - qa[k]) > 1e-9
            tm_peak = float(np.abs(tm).max()); ts_peak = float(np.abs(tau_f[(t >= 0) & (t <= tc[-1])]).max())
            d = dict(moving=moving, err_peak=float(np.abs(err[(t >= 0) & (t <= tc[-1])]).max()),
                     err_final=float(abs(np.mean(err[t > t[-1] - 0.5]))), tau_sim_peak=ts_peak, tau_model_peak=tm_peak,
                     model_ok=bool(abs(ts_peak - tm_peak) <= max(0.10 * tm_peak, 0.02 * EFF[j])))
            if moving:
                dq = qb[k] - qa[k]; over = (q[t > tc[-1]] - qb[k]) * np.sign(dq)
                d["overshoot"] = float(max(0.0, over.max())) if len(over) else 0.0
                band = 0.02 * abs(dq); outside = np.where(np.abs(q - qb[k]) > band)[0]
                d["settle_2pct_after_end"] = float(max(0.0, t[outside[-1]] - tc[-1])) if len(outside) else 0.0
            if j == "wrist_pitch_joint":
                stall = MOT[j]["torque"]; d.update(pct_stall_peak=100 * ts_peak / stall, ok=bool(ts_peak <= A.RULE["servo_peak"] * stall))
            else:
                qdd_s = np.interp(t, tc, Qdd[:, k]); tmot = motor_side(j, tau_f, qdd_s)[(t >= 0) & (t <= tc[-1])]
                rpm = float(motor_rpm(j, Qd[:, k]).max()); hold = MOT[j]["torque"]
                frac = float(tmot.max() / hold)
                d.update(tau_motor_peak=float(tmot.max()), pct_hold=100 * frac, rpm_cmd_peak=rpm,
                         rotor_lag_steps=math.asin(min(1.0, frac)) / 50 / (math.pi / 100),
                         ok=bool(frac <= A.RULE["stepper"] and rpm <= A.RULE["stepper_rpm"] + 1e-6))
            res[j] = d; trace[j] = dict(t=t, q=q, tau=tau_f, tm=tm)
        out[name] = res
        np.savez(os.path.join(OUT, f"A2_{name}.npz"), **{f"{j}_{key}": val for j, dd in trace.items() if isinstance(dd, dict)
                                                       for key, val in dd.items()}, tc=tc, Qc=Qc)
        print("A2", name, {j: {kk: (round(vv, 4) if isinstance(vv, float) else vv) for kk, vv in r.items()} for j, r in res.items() if r["moving"]}, flush=True)
    return out


# ------------------------------------------------------------------ A3 tool to a point
def a3_targets(n=12, seed=3):
    rng = np.random.default_rng(seed); out = []
    lo = np.array([0.05, LIM[1, 0], LIM[2, 0], -1.0]); hi = np.array([0.40, LIM[1, 1], LIM[2, 1], 1.0])
    while len(out) < n:
        q = lo + (hi - lo) * rng.random(4); p, _ = IK.fk(q); s = IK.solve(p, q[3])
        br = [x for x in s if np.allclose(x["q"], q, atol=1e-9)]
        if br and abs(br[0]["sin_phi"]) >= 0.2:
            out.append(dict(xyz=p.tolist(), pitch=float(q[3]), branch=br[0]["branch"]))
    return out


def run_a3(P, truth):
    out = []
    for i, tg in enumerate(a3_targets()):
        sol = IK.best(tg["xyz"], tg["pitch"], branch=tg["branch"], min_sin_phi=0.2)
        move(P, sol["q"], settle=3.0); P.spin(0.5)
        p, pitch, _ = truth.tcp_in_base_link(); e = float(np.linalg.norm(p - np.array(tg["xyz"])))
        ep = math.degrees(abs(pitch - tg["pitch"]))
        jerr = (q_now(P) - sol["q"]).tolist()
        out.append(dict(i=i, target=tg, q_goal=sol["q"].tolist(), tcp=p.tolist(), err_mm=1e3 * e, pitch_err_deg=ep,
                        joint_err=jerr, ok=bool(e <= 0.002 and ep <= 1.0)))
        print(f"A3 {i}: err {1e3 * e:.3f} mm, pitch {ep:.3f} deg, joint err {np.round(jerr, 5)}", flush=True)
    return out


def main():
    which = sys.argv[1:] or ["A1", "A2", "A3"]
    path = os.path.join(OUT, "stage_a.json"); res = json.load(open(path)) if os.path.exists(path) else {}
    p = V.start_sim(0.0, 0.5, extra=[f"world:={bench_world()}"])
    try:
        P = V.Probe(); truth = Truth(P); P.spin(2.0)
        if "A1" in which: res["A1"] = run_a1(P, truth); json.dump(res, open(path, "w"), indent=1)
        if "A2" in which: res["A2"] = run_a2(P); json.dump(res, open(path, "w"), indent=1)
        if "A3" in which: res["A3"] = run_a3(P, truth); json.dump(res, open(path, "w"), indent=1)
        P.close()
    finally:
        V.stop_sim(p)
    print("saved", path)


if __name__ == "__main__":
    main()
