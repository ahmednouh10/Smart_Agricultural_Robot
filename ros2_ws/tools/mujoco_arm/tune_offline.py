#!/usr/bin/env python3
"""Offline emulator of arm_controller on the logged MuJoCo arm model, for the shoulder/elbow retune
(sim_results/mujoco_arm_tuning/RULES.md §2-§3). Not a replacement for the Track A campaign: it selects the candidate,
the campaign confirms it.

Control law = joint_trajectory_controller 2.54.1 (effort) + control_toolbox 3.7.1 Pid (antiwindup off):
  u = p e + clamp(i * int(e dt), +-i_clamp) + d (qd_ref - qd), clipped to the actuator range, 1 kHz, one physics step
  per update. Reference = JTC sampling: from the measured state at goal acceptance; linear segment when a point has no
  velocities, cubic with velocities, quintic with velocities and accelerations; the last point (v = 0) after the end.
  Goal check: every joint within its goal tolerance and |qd| <= stopped_velocity_tolerance within goal_time after the
  end, else ABORTED (-5) and the controller holds the measured position.

  ~/venvs/mujoco4/bin/python tools/mujoco_arm/tune_offline.py e1|design|t1|grid|a2|slope  [--gains cand.yaml]
Output: sim_results/mujoco_arm_tuning/offline.json (one key per stage)."""
import argparse, copy, json, math, os
from concurrent.futures import ProcessPoolExecutor
import numpy as np, mujoco, yaml

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE))
SRC = os.path.join(WS, "sim_results", "mujoco_arm"); OUT = os.path.join(WS, "sim_results", "mujoco_arm_tuning")
XML = os.path.join(SRC, "logs", "model_steps.xml")
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]; K = {j: k for k, j in enumerate(ARM)}
CTRL = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "controllers_effort.yaml")))["arm_controller"]["ros__parameters"]
APPROVED = {j: dict(CTRL["gains"][j]) for j in ARM}   # current config; e1/slope_approved in offline.json were run with the pre-2026-11-22 gains
GOAL_TOL = np.array([CTRL["constraints"][j]["goal"] for j in ARM]); GOAL_TIME = CTRL["constraints"]["goal_time"]
STOP_VEL = CTRL["constraints"]["stopped_velocity_tolerance"]
# T1 definitions of tools/mujoco_arm/run_tests.py (same poses, sizes and window)
STEP_POSE = {"lift_joint": (0.20, 0.0, 0.0, 0.0), "shoulder_joint": (0.20, 0.0, 0.2, 0.0),
             "elbow_joint": (0.20, 0.0, 0.0, 0.0), "wrist_pitch_joint": (0.20, 0.0, 0.5, 0.0)}
STEP_SIZE = {"small": 0.05, "large": 0.5}; STEP_WINDOW = 4.0; SETTLE = 2.5
TUNED = ["shoulder_joint", "elbow_joint"]


# ------------------------------------------------------------------ reference (JTC sampling)
def _seg(t0, s0, t1, s1, t):
    """One JTC segment between states s = (q, v|None, a|None): linear / cubic / quintic, as the installed spline."""
    T = t1 - t0; u = min(max(t - t0, 0.0), T)
    q0, v0, a0 = s0; q1, v1, a1 = s1
    if v0 is None or v1 is None:
        return q0 + (q1 - q0) * u / T, (q1 - q0) / T
    if a0 is None or a1 is None:                                        # cubic Hermite
        c2 = (3 * (q1 - q0) - (2 * v0 + v1) * T) / T**2; c3 = (2 * (q0 - q1) + (v0 + v1) * T) / T**3
        return q0 + v0 * u + c2 * u**2 + c3 * u**3, v0 + 2 * c2 * u + 3 * c3 * u**2
    h = q1 - q0                                                          # quintic Hermite
    c3 = (20 * h - (8 * v1 + 12 * v0) * T - (3 * a0 - a1) * T**2) / (2 * T**3)
    c4 = (-30 * h + (14 * v1 + 16 * v0) * T + (3 * a0 - 2 * a1) * T**2) / (2 * T**4)
    c5 = (12 * h - 6 * (v1 + v0) * T - (a0 - a1) * T**2) / (2 * T**5)
    return (q0 + v0 * u + a0 / 2 * u**2 + c3 * u**3 + c4 * u**4 + c5 * u**5,
            v0 + a0 * u + 3 * c3 * u**2 + 4 * c4 * u**3 + 5 * c5 * u**4)


class Traj:
    def __init__(self, t_acc, q, qd, pts):
        self.t0 = t_acc; self.T = [0.0] + [p[0] for p in pts]
        self.S = [(q.copy(), qd.copy(), None)] + [(np.asarray(p[1], float), None if p[2] is None else np.asarray(p[2], float),
                                                     None if p[3] is None else np.asarray(p[3], float)) for p in pts]
        self.t_end = t_acc + self.T[-1]

    def sample(self, t):
        tr = t - self.t0
        if tr >= self.T[-1]: return self.S[-1][0], np.zeros(4)
        i = max(0, int(np.searchsorted(self.T, tr, side="right")) - 1)
        return _seg(self.T[i], self.S[i], self.T[i + 1], self.S[i + 1], tr)


# ------------------------------------------------------------------ plant + controller
class Emu:
    def __init__(self, gains, xml=XML, tilt=None):
        """tilt = (slope_deg, direction_deg): gravity tilted as on a ramp; the base is then welded to the world (parked
        on the ramp, brake assumed), so only the arm sees the slope."""
        if tilt:
            sp = mujoco.MjSpec.from_file(xml); w = sp.add_equality(); w.type = mujoco.mjtEq.mjEQ_WELD
            w.objtype = mujoco.mjtObj.mjOBJ_BODY; w.name1 = "base_link"; self.m = sp.compile()
            a, b = map(math.radians, tilt); g = np.linalg.norm(self.m.opt.gravity)
            self.m.opt.gravity[:] = (-g * math.sin(a) * math.cos(b), -g * math.sin(a) * math.sin(b), -g * math.cos(a))
        else:
            self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        mujoco.mj_resetDataKeyframe(self.m, self.d, mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_KEY, "home"))
        self.qa = np.array([self.m.jnt_qposadr[self.m.joint(j).id] for j in ARM])
        self.va = np.array([self.m.jnt_dofadr[self.m.joint(j).id] for j in ARM])
        self.act = np.array([self.m.actuator(j).id for j in ARM]); self.lim = self.m.actuator_ctrlrange[self.act, 1].copy()
        self.dt = self.m.opt.timestep
        g = [gains[j] for j in ARM]
        self.P, self.I, self.D, self.IC = (np.array([x[k] for x in g], float) for k in ("p", "i", "d", "i_clamp"))
        self.ierr = np.zeros(4); self.traj = None; self.hold = self.q()
        self.log = []

    def q(self): return self.d.qpos[self.qa].copy()
    def qd(self): return self.d.qvel[self.va].copy()

    def place(self, q):
        self.d.qpos[self.qa] = q; self.d.qvel[:] = 0; mujoco.mj_forward(self.m, self.d); self.hold = np.asarray(q, float).copy(); self.traj = None

    def goal(self, pts):
        """Send a goal now; returns the trajectory. pts: (t, q, qd|None, qdd|None)."""
        self.traj = Traj(self.d.time, self.q(), self.qd(), pts); self.result = None; return self.traj

    def update(self):
        t = self.d.time; q, qd = self.q(), self.qd()
        if self.traj is None: qr, vr = self.hold, np.zeros(4)
        else:
            qr, vr = self.traj.sample(t)
            if t >= self.traj.t_end and self.result is None:
                if np.all(np.abs(qr - q) <= GOAL_TOL) and np.all(np.abs(qd) <= STOP_VEL):
                    self.result = (0, t); self.hold = qr.copy(); self.traj = None
                elif t > self.traj.t_end + GOAL_TIME:                     # ABORTED: hold where it is
                    self.result = (-5, t); self.hold = q.copy(); self.traj = None; qr, vr = self.hold, np.zeros(4)
        e = qr - q; self.ierr += self.dt * e
        u = self.P * e + np.clip(self.I * self.ierr, -self.IC, self.IC) + self.D * (vr - qd)
        self.d.ctrl[self.act] = np.clip(u, -self.lim, self.lim)
        mujoco.mj_step(self.m, self.d)
        self.log.append((t, *q, *qr, *u))

    def run_until(self, t1):
        while self.d.time < t1 - 1e-9: self.update()

    def trace(self):
        a = np.array(self.log); return dict(t=a[:, 0], q=a[:, 1:5], ref=a[:, 5:9], u=a[:, 9:13])


# ------------------------------------------------------------------ T1 step metrics (= tools/mujoco_arm/analyze.t1)
def step_metrics(t, y, y0, y1, tol):
    sn = (y - y0) / (y1 - y0)
    def first(th):
        i = np.where(sn >= th)[0]; return float(t[i[0]]) if len(i) else math.nan
    out_band = np.where(np.abs(sn - 1) > 0.02)[0]
    settle = float(t[out_band[-1] + 1]) if len(out_band) and out_band[-1] + 1 < len(t) else (0.0 if not len(out_band) else math.nan)
    out_tol = np.where(np.abs(y - y1) > tol)[0]
    t_tol = float(t[out_tol[-1] + 1]) if len(out_tol) and out_tol[-1] + 1 < len(t) else (0.0 if not len(out_tol) else math.nan)
    return dict(rise_s=first(0.9) - first(0.1), overshoot_pct=float(max(0.0, (sn.max() - 1) * 100)), settle_2pct_s=settle,
                t_in_goal_tol_s=t_tol, ss_err=float(np.mean(y[t >= t[-1] - 0.5] - y1)))


def steps(gains, joint, pose=None, sizes=("small", "large"), xml=XML):
    """T1 for one joint: out and back step per size, each from SETTLE s of holding the pose (as run_tests.g_steps)."""
    k = K[joint]; pose = np.array(STEP_POSE[joint] if pose is None else pose, float); res = []
    for size in sizes:
        E = Emu(gains, xml); E.place(pose); E.run_until(SETTLE)
        for direction in ("out", "back"):
            q0 = E.q(); q1 = q0.copy(); q1[k] = pose[k] + STEP_SIZE[size] if direction == "out" else pose[k]
            tr = E.goal([(0.001, q1, None, None)]); t_acc = tr.t0; n0 = len(E.log); E.run_until(t_acc + STEP_WINDOW)
            L = np.array(E.log[n0:]); t = L[:, 0] - t_acc; y = L[:, 1 + k]
            r = step_metrics(t, y, q0[k], q1[k], GOAL_TOL[k])
            code = E.result[0] if E.result else None
            sat = float(np.sum(np.abs(np.clip(L[:, 9 + k], -E.lim[k], E.lim[k])) >= 0.999 * E.lim[k]) * E.dt)
            res.append(dict(joint=joint, size=size, direction=direction, pose=pose.tolist(), code=code, sat_time_s=sat,
                            PASS=bool(abs(r["ss_err"]) <= GOAL_TOL[k] and code == 0), t=t.tolist(), y=y.tolist(), **r))
    return res


def strip(rs): return [{k: v for k, v in r.items() if k not in ("t", "y")} for r in rs]


def with_gains(base, **kw):
    """kw: shoulder_d=1.6, elbow_p=12 ... -> copy of base with those fields."""
    g = copy.deepcopy(base)
    for key, v in kw.items():
        j, f = key.rsplit("_", 1); g[f"{j}_joint"][f] = float(v)
    return g


# ------------------------------------------------------------------ stages
def e1():
    """Validity check E1: approved gains vs the recorded Track A T1 traces (shoulder, elbow)."""
    rec = json.load(open(os.path.join(SRC, "results.json")))["T1"]
    raw = np.load(os.path.join(SRC, "raw", "steps.npz")); seg = json.load(open(os.path.join(SRC, "raw", "steps.json")))["segments"]
    js = raw["js"]; out = []
    for j in TUNED:
        emu = steps(APPROVED, j)
        for r in emu:
            R = next(x for x in rec if x["joint"] == j and x["size"] == r["size"] and x["direction"] == r["direction"])
            s = next(x for x in seg if x["joint"] == j and x["size"] == r["size"] and x["direction"] == r["direction"])
            m = (js[:, 0] >= s["t_accept"]) & (js[:, 0] <= s["t_accept"] + STEP_WINDOW)
            tr, yr = js[m, 0] - s["t_accept"], js[m, 1 + K[j]] - s["q0"][K[j]]
            ye = np.interp(tr, r["t"], np.array(r["y"]) - r["y"][0])
            rms = float(np.sqrt(np.mean((ye - yr) ** 2)))
            d_os = r["overshoot_pct"] - R["overshoot_pct"]; d_rise = r["rise_s"] - R["rise_s"]
            ok_code = (r["code"] == 0) == (R["code"] == 0)
            out.append(dict(joint=j, size=r["size"], direction=r["direction"],
                            emu=dict(overshoot_pct=r["overshoot_pct"], rise_s=r["rise_s"], settle_2pct_s=r["settle_2pct_s"], code=r["code"]),
                            rec=dict(overshoot_pct=R["overshoot_pct"], rise_s=R["rise_s"], settle_2pct_s=R["settle_2pct_s"], code=R["code"]),
                            d_overshoot_pp=d_os, d_rise_ms=1e3 * d_rise, trace_rms_deg=math.degrees(rms),
                            PASS=bool(abs(d_os) <= 3.0 and abs(d_rise) <= 0.015 and ok_code)))
    return dict(steps=out, PASS=all(x["PASS"] for x in out))


def inertia_grid(n_elbow=9, pitches=(-1.2, 0.0, 1.2)):
    m = mujoco.MjModel.from_xml_path(XML); d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0)
    qa = [m.jnt_qposadr[m.joint(j).id] for j in ARM]; va = [m.jnt_dofadr[m.joint(j).id] for j in ARM]
    arm = {b for b in range(m.nbody) if any(_ancestor(m, b, m.jnt_bodyid[m.joint(j).id]) for j in ARM)}
    def touching(q):                      # any contact of an arm body (self-collision or base) at q
        d.qpos[qa] = q; mujoco.mj_forward(m, d)
        return any(m.geom_bodyid[c.geom1] in arm or m.geom_bodyid[c.geom2] in arm for c in d.contact[:d.ncon])
    lo, hi = m.joint("elbow_joint").range; rows = []
    for e in np.linspace(lo + 0.1, hi - 0.1, n_elbow):
        for p in pitches:
            q = (0.20, 0.0, float(e), p)
            if touching(q) or any(touching(tuple(np.add(q, np.eye(4)[K[j]] * STEP_SIZE["small"]))) for j in TUNED): continue
            d.qpos[qa] = q; mujoco.mj_forward(m, d); M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, d, M)
            rows.append(dict(q=q, I={j: float(M[va[K[j]], va[K[j]]]) for j in TUNED}))
    return rows


def _ancestor(m, b, a):
    while b > 0:
        if b == a: return True
        b = m.body_parentid[b]
    return False


def design(target_zeta=0.7):
    """d per joint for zeta >= target at the largest inertia of the (collision-free) grid (2nd-order estimate, joint damping included)."""
    rows = inertia_grid(); m = mujoco.MjModel.from_xml_path(XML); out = {}
    for j in TUNED:
        I = [r["I"][j] for r in rows]; Imax, Imin = max(I), min(I); c = float(m.joint(j).damping[0]); p = APPROVED[j]["p"]
        z = lambda dd, II: (dd + c) / (2 * math.sqrt(p * II))
        dz = target_zeta * 2 * math.sqrt(p * Imax) - c
        out[j] = dict(I_max=Imax, I_min=Imin, q_I_max=rows[int(np.argmax(I))]["q"], q_I_min=rows[int(np.argmin(I))]["q"], p=p,
                      d_approved=APPROVED[j]["d"], zeta_approved_at_Imax=z(APPROVED[j]["d"], Imax),
                      zeta_approved_at_Imin=z(APPROVED[j]["d"], Imin), d_design=dz, zeta_design_at_Imin=z(dz, Imin),
                      f_n_hz_at_Imax=math.sqrt(p / Imax) / (2 * math.pi))
    return out


def _sweep_one(args):
    j, g = args; return dict(joint=j, gains=g[j], steps=strip(steps(g, j)))


def sweep(cands, base=APPROVED):
    """cands: {joint: [dict(p=..., d=...), ...]} -> T1 metrics for each candidate of that joint (others = base)."""
    jobs = []
    for j, lst in cands.items():
        for c in lst:
            g = copy.deepcopy(base); g[j].update({k: float(v) for k, v in c.items()}); jobs.append((j, g))
    with ProcessPoolExecutor(max_workers=min(8, os.cpu_count() or 1)) as ex: return list(ex.map(_sweep_one, jobs))


def _grid_one(args):
    g, j, q = args; return strip(steps(g, j, pose=q, sizes=("small",)))


def grid(g):
    """C5: small steps of shoulder and elbow at every collision-free grid pose (pose and pose + step)."""
    jobs = [(g, j, r["q"]) for r in inertia_grid() for j in TUNED]
    with ProcessPoolExecutor(max_workers=min(8, os.cpu_count() or 1)) as ex: res = [x for rs in ex.map(_grid_one, jobs) for x in rs]
    ok = lambda r: r["overshoot_pct"] <= 10.0 and r["code"] == 0
    return dict(steps=res, max_overshoot={j: max(r["overshoot_pct"] for r in res if r["joint"] == j) for j in TUNED},
                n_fail=sum(not ok(r) for r in res), PASS=all(ok(r) for r in res))


def a2(g):
    """T2 moves of the campaign (exact points sent, raw/a2.json): peak/RMS tracking error and final error."""
    seg = json.load(open(os.path.join(SRC, "raw", "a2.json")))["segments"]; out = {}
    for s in seg:
        tr = s["traj"]; pts = [(t, np.array(q), np.array(v), np.array(a)) for t, q, v, a in zip(tr["T"], tr["Q"], tr["V"], tr["A"])]
        E = Emu(g); E.place(np.array(s["qa"])); E.run_until(SETTLE); E.goal(pts); n0 = len(E.log); t_acc = E.traj.t0
        E.run_until(t_acc + pts[-1][0] + 3.0); L = E.trace(); L = {k: v[n0:] for k, v in L.items()}
        mv = L["t"] <= t_acc + pts[-1][0]; err = L["q"][mv] - L["ref"][mv]; qb = np.array(s["qb"])
        fin = np.abs(L["q"][L["t"] >= L["t"][-1] - 0.5].mean(axis=0) - qb)
        out[s["name"]] = {j: dict(err_peak=float(np.abs(err[:, K[j]]).max()), err_rms=float(np.sqrt(np.mean(err[:, K[j]] ** 2))),
                                  err_final=float(fin[K[j]]), final_ok=bool(fin[K[j]] <= GOAL_TOL[K[j]])) for j in ARM}
        out[s["name"]]["code"] = E.result[0] if E.result else None
    return out


SLOPE = (5.0, (0, 45, 90, 135, 180, 225, 270, 315))          # deg; design slope of arm_model (SLOPE, 8 directions)


def _slope_one(args):
    g, name, direction = args
    s = next(x for x in json.load(open(os.path.join(SRC, "raw", "a2.json")))["segments"] if x["name"] == name)
    tr = s["traj"]; pts = [(t, np.array(q), np.array(v), np.array(a)) for t, q, v, a in zip(tr["T"], tr["Q"], tr["V"], tr["A"])]
    E = Emu(g, tilt=(SLOPE[0], direction)); E.place(np.array(s["qa"])); E.run_until(5.0)   # integrator learns the slope
    E.goal(pts); n0 = len(E.log); t_acc = E.traj.t0; t_end = t_acc + pts[-1][0]; E.run_until(t_end + GOAL_TIME + 0.5)
    L = E.trace(); t = L["t"][n0:]; q = L["q"][n0:]; qb = np.array(s["qb"])
    at = lambda tt: q[int(np.searchsorted(t, tt))]
    e1 = np.abs(at(t_end + 1.0) - qb)                                    # the T5/T6 margin after the end (+1.0 s)
    out = np.where(np.any(np.abs(q - qb) > GOAL_TOL, axis=1))[0]
    t_in = float(t[out[-1] + 1] - t_end) if len(out) and out[-1] + 1 < len(t) else math.nan
    return dict(move=name, direction=direction, code=E.result[0] if E.result else None, t_in_tol_after_end_s=t_in,
                err_at_end_plus_1s={j: float(e1[K[j]]) for j in ARM}, ok_at_1s=bool(np.all(e1 <= GOAL_TOL)),
                PASS=bool((E.result or (None,))[0] == 0 and np.all(e1 <= GOAL_TOL)))


def slope(g):
    """Disturbance check: the A2 shoulder and elbow moves on a 5 deg slope (8 directions), after 5 s of holding."""
    jobs = [(g, n, b) for n in ("shoulder", "elbow", "all") for b in SLOPE[1]]
    with ProcessPoolExecutor(max_workers=min(8, os.cpu_count() or 1)) as ex: res = list(ex.map(_slope_one, jobs))
    return dict(runs=res, n_fail=sum(not r["PASS"] for r in res), PASS=all(r["PASS"] for r in res))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("stage"); ap.add_argument("--gains", help="candidate gains yaml {joint: {p,i,d,i_clamp}}")
    ap.add_argument("--tag", default=None); a = ap.parse_args()
    g = copy.deepcopy(APPROVED)
    if a.gains:
        for j, v in yaml.safe_load(open(a.gains)).items(): g[j].update({k: float(x) for k, x in v.items()})
    os.makedirs(OUT, exist_ok=True); path = os.path.join(OUT, "offline.json")
    R = json.load(open(path)) if os.path.exists(path) else {}
    tag = a.tag or a.stage
    if a.stage == "e1": R[tag] = e1()
    elif a.stage == "design": R[tag] = design()
    elif a.stage == "grid": R[tag] = dict(gains=g, **grid(g))
    elif a.stage == "slope": R[tag] = dict(gains=g, **slope(g))
    elif a.stage == "a2": R[tag] = dict(gains=g, moves=a2(g))
    elif a.stage == "t1": R[tag] = dict(gains=g, steps=[x for j in TUNED for x in strip(steps(g, j))])
    else: raise SystemExit(f"unknown stage {a.stage}")
    json.dump(R, open(path, "w"), indent=1)
    print(json.dumps(R[tag], indent=1, default=str)[:6000])


if __name__ == "__main__":
    main()
