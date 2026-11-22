#!/usr/bin/env python3
"""Analysis of the MuJoCo base runs (RULES.md): raw/<scenario>_<tank>.npz -> results.json + CSV + figures.
Every rule and limit is the one fixed in RULES.md before the runs. Usage: ~/venvs/mujoco4/bin/python analyse.py"""
import os, sys, json, math, csv
import numpy as np, yaml

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.abspath(os.path.join(HERE, "..", ".."))
RES = os.path.join(WS, "sim_results", "mujoco_base"); RAW = os.path.join(RES, "raw")
sys.path.insert(0, os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts"))
from steering_linkage import Linkage, bicycle  # noqa: E402

CFG = os.path.join(WS, "src", "greenhouse_robot_bringup", "config")
MOT = yaml.safe_load(open(os.path.join(CFG, "motors.yaml")))
DRV = MOT["drive_options"][MOT["default_drive"]]; STM = MOT["steering"]
CTL = yaml.safe_load(open(os.path.join(CFG, "controllers_effort.yaml")))
ACK = CTL["ackermann_steering_controller"]["ros__parameters"]
DEC = CTL["differential_effort_controller"]["ros__parameters"]
SCTL = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "steering_controller.yaml")))
MJM = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "mujoco_model.yaml")))
LK = Linkage(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "steering_linkage.yaml"))
LKA = json.load(open(os.path.join(WS, "tools", "steering_linkage", "linkage_analysis.json")))

G = 9.81; R_W = ACK["rear_wheels_radius"]; L = ACK["wheelbase"]; W_TRACK = ACK["front_wheel_track"]
N_FD, ETA = DRV["ratio"], DRV["efficiency"]; T_STALL, W0 = DRV["torque"], DRV["max_speed"]; T_RATED = DRV["rated"]
CRR = MJM["contact"]["crr"]; A_MODEL = DEC["max_wheel_accel"] * R_W        # 0.4 m/s^2 (math model)
WM = 1.560                                  # rear wheel mass [kg] (MASS_AND_DRIVETRAIN.md §1), for the FT load formula
REAR_X = -0.19999                           # rear axle x in base_link (URDF), the Ackermann reference point
# math-model mass properties (VALIDATION_PLAN.md §2): M, X (CoM ahead of the rear axle), H (CoM height)
MP = {"empty": dict(M=35.6, X=0.167, H=0.317), "full": dict(M=47.92, X=0.111, H=0.333)}
THETA = math.radians(5.0)
K_TR = 2 * math.pi * STM["belt_ratio"] / STM["screw_lead"]     # motor rad per m of nut travel
STEADY = 3.0                                # s: steady window at the end of each 8 s turn segment
FULL_STEP_M = STM["screw_lead"] / STM["belt_ratio"] / (360.0 / STM["step_deg"])


# ---------------------------------------------------------------- math model (Eq. 1-2, Table 4)
def T_axle(tank, theta=0.0, a=0.0):
    m = MP[tank]["M"]; return (m * G * math.sin(theta) + CRR * m * G * math.cos(theta) + m * a) * R_W


def N_rear(tank, theta=0.0, a=0.0):
    p = MP[tank]; return p["M"] * G * (math.cos(theta) * (L - p["X"]) / L + math.sin(theta) * p["H"] / L) + p["M"] * a * p["H"] / L


def motor_line(w_m): return T_STALL * np.clip(1 - np.asarray(w_m) / W0, 0, 1)


# ---------------------------------------------------------------- data
def quat_R(q):                              # q = (x, y, z, w) -> rotation matrices (N, 3, 3)
    x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


def uniq(t, *cols):
    t, i = np.unique(t, return_index=True); return (t,) + tuple(c[i] for c in cols)


class Run:
    def __init__(self, scen, tank):
        z = np.load(os.path.join(RAW, f"{scen}_{tank}.npz")); self.meta = json.loads(str(z["meta"]))
        self.tank, self.scen = tank, scen
        self.lkj = json.load(open(os.path.join(RAW, f"{scen}_{tank}.linkage.json")))
        js = z["js"]; names = self.meta["js_names"]; nj = len(names)
        tj, js = uniq(js[:, 0], js)
        self.t = tj                                            # master clock: joint_states stamps (1 kHz)
        col = lambda k, n: js[:, 1 + k * nj + names.index(n)]
        self.q = {n: col(0, n) for n in names}; self.qd = {n: col(1, n) for n in names}; self.ef = {n: col(2, n) for n in names}
        gt = z["gt"]; tg, gt = uniq(gt[:, 0], gt)
        I = lambda c: np.interp(self.t, tg, c)
        p = np.stack([I(gt[:, k]) for k in (1, 2, 3)], 1); qq = np.stack([I(gt[:, k]) for k in (4, 5, 6, 7)], 1)
        qq /= np.linalg.norm(qq, axis=1, keepdims=True); Rm = quat_R(qq)
        v = np.stack([I(gt[:, k]) for k in (8, 9, 10)], 1); wb = np.stack([I(gt[:, k]) for k in (11, 12, 13)], 1)
        ww = np.einsum("nij,nj->ni", Rm, wb)                     # free-joint angular velocity is in the body frame
        rr = np.einsum("nij,j->ni", Rm, np.array([REAR_X, 0.0, 0.0]))
        self.p_base = p; self.p_rear = p + rr; self.v_rear = v + np.cross(ww, rr); self.wz = ww[:, 2]
        self.fwd = Rm[:, :, 0]; self.yaw = np.arctan2(Rm[:, 1, 0], Rm[:, 0, 0]); self.pitch = -np.arcsin(np.clip(Rm[:, 2, 0], -1, 1))
        self.v = np.einsum("ni,ni->n", self.v_rear, self.fwd)   # signed path speed of the rear-axle centre
        self.vh = np.hypot(self.v_rear[:, 0], self.v_rear[:, 1])
        self.x = p[:, 0]
        od = z["od"]; to, od = uniq(od[:, 0], od)
        self.od_xy = np.stack([np.interp(self.t, to, od[:, 1]), np.interp(self.t, to, od[:, 2])], 1)
        self.od_yaw = np.unwrap(np.interp(self.t, to, np.unwrap(2 * np.arctan2(od[:, 3], od[:, 4]))))
        self.od_valid = (self.t >= to[0]) & (self.t <= to[-1])
        self.wl, self.wr = self.qd["rear_left_wheel_joint"], self.qd["rear_right_wheel_joint"]
        self.wbar = 0.5 * (self.wl + self.wr)
        self.axle = self.ef["rear_left_wheel_joint"] + self.ef["rear_right_wheel_joint"]
        self.Tm = self.axle / (N_FD * ETA); self.wm = N_FD * self.wbar
        Nr = np.zeros_like(self.t)
        for side, key in (("left", "ft_left"), ("right", "ft_right")):
            f = z[key]; tf, f = uniq(f[:, 0], f); fx, fz = np.interp(self.t, tf, f[:, 1]), np.interp(self.t, tf, f[:, 3])
            a = self.q[f"rear_{side}_wheel_joint"]
            Nr += WM * G * np.cos(self.pitch) + (-np.sin(a) * fx + np.cos(a) * fz)
        self.Nr = Nr
        self.kl, self.kr = self.q["front_left_steering_joint"], self.q["front_right_steering_joint"]
        self.has_nut = "steering_nut_joint" in names
        if self.has_nut: self.nut, self.nutv, self.nutF = self.q["steering_nut_joint"], self.qd["steering_nut_joint"], self.ef["steering_nut_joint"]
        cs = z["cs"]
        if len(cs):
            tc, cs = uniq(cs[:, 0], cs); self.cs_t, self.cs = tc, cs
        cm = z["cmd"]; self.cmd_t, self.cmd = cm[:, 0], cm[:, 1:]
        self.seg = {s["name"]: s for s in self.meta["segments"]}

    def win(self, t0, t1): return (self.t >= t0) & (self.t <= t1)

    def segw(self, name, lead=0.0, tail=0.0):
        s = self.seg[name]; return self.win(s["t0"] + lead, s["t1"] - tail)


def movmean(y, n):
    if n <= 1: return y
    c = np.cumsum(np.insert(y, 0, 0.0)); out = (c[n:] - c[:-n]) / n
    return np.concatenate([np.full(n - 1, out[0]), out])


CHECKS = []


def check(cid, case, quantity, sim, ref=None, rule=None, unit="", label="independent", ok=None, source=""):
    """Record one result. rule: ('pct', tol) |ref - sim| / ref; ('le', lim); ('ge', lim); ('abs', tol); None = reported."""
    diff = None
    if ref is not None and isinstance(ref, (int, float)) and ref != 0: diff = 100.0 * (sim - ref) / abs(ref)
    if ok is None and rule is not None:
        k, v = rule
        ok = {"pct": lambda: abs(diff) <= v, "le": lambda: sim <= v, "ge": lambda: sim >= v,
              "abs": lambda: abs(sim - ref) <= v}[k]()
    CHECKS.append(dict(id=cid, case=case, quantity=quantity, sim=float(sim), ref=None if ref is None else float(ref),
                       diff_pct=None if diff is None else float(diff), unit=unit, rule=None if rule is None else list(rule),
                       label=label, source=source, result=("PASS" if ok else "FAIL") if ok is not None else "reported"))


# ---------------------------------------------------------------- A, B, C, E1, F: drive runs
def step_metrics(r, seg, vc):
    s = r.seg[seg]; w = r.win(s["t0"], s["t1"]); t = r.t[w] - s["t0"]; v = r.v[w] * np.sign(vc); a = abs(vc)
    i10 = np.argmax(v >= 0.1 * a); i90 = np.argmax(v >= 0.9 * a)
    t10, t90 = t[i10], t[i90]; acc = 0.8 * a / (t90 - t10)
    out_band = np.abs(v - a) > 0.05 * a; idx = np.nonzero(out_band)[0]
    ts = t[idx[-1] + 1] if len(idx) and idx[-1] + 1 < len(t) else (t[-1] if len(idx) else 0.0)
    ss = (v[t >= t[-1] - 2.0].mean() - a) / a
    accw = (t >= t10) & (t <= t90)
    return dict(t10=t10, t90=t90, rise=t90 - t10, accel=acc, overshoot=max(0.0, v.max() / a - 1), settle=ts, ss_err=ss,
                axle_acc=np.abs(r.axle[w][accw]).mean(), Nr_acc=r.Nr[w][accw].mean(), t=t, v=v * np.sign(vc))


def rest_time(r, t_from, thr=0.005, hold=0.2):
    """First time >= t_from after which |v| < thr for at least `hold` s."""
    w = r.t >= t_from; t, v = r.t[w], np.abs(r.v[w]); below = v < thr
    for i in np.nonzero(below)[0]:
        j = np.searchsorted(t, t[i] + hold)
        if j < len(t) and below[i:j].all(): return t[i]
    return math.nan


def along(r, i0, i1):                        # rear-axle displacement along the heading at i0
    return float(np.dot(r.p_rear[i1] - r.p_rear[i0], r.fwd[i0]))


def odom_err(r, t0, t1):
    """Relative pose error over [t0, t1]: both trajectories expressed in their own start frame."""
    i0, i1 = np.searchsorted(r.t, t0), min(np.searchsorted(r.t, t1), len(r.t) - 1)
    def rel(xy, yaw):
        d = xy[i1] - xy[i0]; c, s = math.cos(yaw[i0]), math.sin(yaw[i0])
        return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]]), yaw[i1] - yaw[i0]
    gxy = r.p_rear[:, :2]; dg, yg = rel(gxy, np.unwrap(r.yaw)); do, yo = rel(r.od_xy, r.od_yaw)
    path = float(np.sum(np.linalg.norm(np.diff(gxy[i0:i1 + 1], axis=0), axis=1)))
    return dict(path=path, pos_err=float(np.linalg.norm(do - dg)), yaw_err_deg=math.degrees(yo - yg),
                gt_disp=dg.tolist(), od_disp=do.tolist())


def analyse_drive(r, F):
    tk = r.tank; out = {"rtf": r.meta["rtf"]}
    # A7 static loads (end of settle)
    s = r.seg["settle"]; w = r.win(s["t1"] - 1.0, s["t1"])
    check("A7", tk, "rear axle load at rest, flat", r.Nr[w].mean(), N_rear(tk), ("pct", 10), "N", source="[MM]")
    out["Nr_static_flat"] = float(r.Nr[w].mean())
    steps = {}
    for seg, vc in (("step_fwd_0p2", 0.2), ("step_rev_0p2", -0.2), ("step_fwd_0p3", 0.3), ("step_rev_0p3", -0.3)):
        m = step_metrics(r, seg, vc); case = f"{tk}, {vc:+.1f} m/s"
        check("A1", case, "mean acceleration 10-90 %", m["accel"], A_MODEL, ("pct", 10), "m/s^2", source="[MM]")
        check("A2", case, "steady-state speed error", 100 * abs(m["ss_err"]), None, ("le", 2.0), "%", source="[P]")
        check("A3", case, "overshoot", 100 * m["overshoot"], None, ("le", 10.0), "%", source="[P]")
        check("A4", case, "settling time (5 %)", m["settle"], None, ("le", abs(vc) / A_MODEL + 1.0), "s", source="[P]")
        check("A5", case, "rise time 10-90 %", m["rise"], 0.8 * abs(vc) / A_MODEL, None, "s", "reported")
        a_meas = m["accel"]; Tm = T_axle(tk, 0.0, a_meas)
        check("A6", case, "mean axle torque while accelerating", m["axle_acc"], Tm, ("pct", 10), "N m", source="[MM] at measured a")
        steps[seg] = {k: (float(v) if np.isscalar(v) else None) for k, v in m.items() if k not in ("t", "v")}
        F.setdefault("steps", {})[(tk, seg)] = (m["t"], m["v"], vc)
        # C1 / C2 / B7 / B8: steady part of the step (last 4 s)
        ws = r.segw(seg, lead=r.seg[seg]["t1"] - r.seg[seg]["t0"] - 4.0)
        ax = np.abs(r.axle[ws]).mean(); slip = 1 - np.abs(r.v[ws]).mean() / (np.abs(r.wbar[ws]).mean() * R_W)
        steps[seg].update(axle_steady=float(ax), slip=float(slip), Tm_steady=float(np.abs(r.Tm[ws]).mean()),
                          rpm_steady=float(np.abs(r.wm[ws]).mean() * 60 / (2 * math.pi)), v_steady=float(np.abs(r.v[ws]).mean()))
        if abs(vc) == 0.2:
            check("C1", case, "axle torque, flat cruise", ax, T_axle(tk), ("pct", 10), "N m", "by construction", source="[MM]")
        check("C2", case, "slip, flat cruise", 100 * abs(slip), None, ("le", 5.0), "%", source="[P]")
        if seg == "step_fwd_0p2":
            Tm_c = steps[seg]["Tm_steady"]; rpm = steps[seg]["rpm_steady"]
            check("B7", tk, "continuous motor torque (flat cruise 0.2 m/s)", Tm_c, T_RATED, ("le", T_RATED) if tk == "full" else None,
                  "N m", "independent" if tk == "full" else "reported", source="[T4]")
            check("B8", tk, "motor speed at the continuous load", rpm, 37.1, ("ge", 37.1), "rpm", source="[T4]")
            check("B8", tk, "speed the SG775 line allows at that torque (margin)", W0 * (1 - Tm_c / T_STALL) * 60 / 2 / math.pi, 37.1, None,
                  "rpm", "reported", source="[SG]")
            kt = T_RATED / (DRV["rated_current"] - DRV["no_load_current"])
            check("B7", tk, "motor current estimate I0 + T/kt, continuous", DRV["no_load_current"] + Tm_c / kt, DRV["rated_current"], None,
                  "A", "reported", source="[MM] Eq. 4")
        # E1 straight odometry: the step and its stop
        stop = seg.replace("step", "stop"); e = odom_err(r, r.seg[seg]["t0"], r.seg[stop]["t1"])
        check("E1", case, "odometry position error / distance, straight", 100 * e["pos_err"] / e["path"], None, ("le", 2.0), "%", source="[P]")
        steps[seg]["odom"] = e
        # F1 stop distance with a zero command
        st = r.seg[stop]; i0 = np.searchsorted(r.t, st["t0"]); tr = rest_time(r, st["t0"]); i1 = np.searchsorted(r.t, tr)
        d = abs(along(r, i0, i1)); dm = vc ** 2 / (2 * A_MODEL)
        check("F1", case, "stop distance, zero command", d, dm, ("pct", 10), "m", source="[CFG]")
        steps[seg].update(stop_dist=d, stop_time=float(tr - st["t0"]))
    out["steps"] = steps
    # F2 command loss
    s1 = r.seg["cmdloss_silent"]; tl = r.cmd_t[r.cmd_t <= s1["t0"]].max(); w = r.win(tl, s1["t1"])
    tt = r.t[w]; vv = np.abs(r.v[w]); j = np.nonzero(vv >= 0.01)[0]
    t_stop = tt[j[-1] + 1] - tl if len(j) and j[-1] + 1 < len(tt) else math.nan
    lim = ACK["reference_timeout"] + 0.2 / A_MODEL + 0.5
    check("F2", tk, "command loss: time from last command to |v| < 0.01 m/s", t_stop, None, ("le", lim), "s", source="[CFG]")
    out["cmdloss"] = dict(t_stop=float(t_stop), dist=abs(along(r, np.searchsorted(r.t, tl), np.searchsorted(r.t, tl + t_stop))))
    F.setdefault("cmdloss", {})[tk] = (tt - tl, r.v[w])
    # B1/B2/C2: steady climb, base_link x 4.5-6.0 m in the climb segment
    wc = r.segw("climb") & (r.x >= 4.5) & (r.x <= 6.0)
    vcl = r.v[wc].mean(); axc = r.axle[wc].mean(); slc = 1 - r.v[wc].mean() / (r.wbar[wc].mean() * R_W)
    check("B1", tk, "ground speed, steady 5 deg climb", vcl, 0.2, ("pct", 10), "m/s", source="[SG]")
    wt = r.segw("climb") & (r.x > 2.0) & (r.x < 4.5); it = int(np.argmin(r.v[wt]))
    check("B1", tk, "minimum speed at the ramp toe (x 2.0-4.5 m)", float(r.v[wt][it]), 0.2, None, "m/s", "reported")
    out["ramp_toe"] = dict(t_below_95pct_s=float(np.sum(np.diff(r.t, append=r.t[-1])[wt & (r.v < 0.19)])), v_min=float(r.v[wt][it]), x=float(r.x[wt][it]), Tm=float(r.Tm[wt][it]), T_line=float(motor_line(abs(r.wm[wt][it]))))
    check("B2", tk, "axle torque, steady 5 deg climb", axc, T_axle(tk, THETA), ("pct", 10), "N m", source="[MM]")
    check("C2", f"{tk}, climb", "slip, steady 5 deg climb", 100 * abs(slc), None, ("le", 5.0), "%", source="[P]")
    out["climb"] = dict(v=float(vcl), axle=float(axc), slip=float(slc), Nr=float(r.Nr[wc].mean()), pitch_deg=float(np.degrees(r.pitch[wc].mean())),
                        Tm=float(r.Tm[wc].mean()), rpm=float(r.wm[wc].mean() * 60 / 2 / math.pi))
    # F3 hold on the ramp, B9 static ramp load
    h = r.seg["ramp_hold"]; tr = rest_time(r, h["t0"]); i0 = np.searchsorted(r.t, tr); wh = r.win(tr, h["t1"])
    disp = np.array([along(r, i0, i) for i in np.nonzero(wh)[0]]); roll = max(0.0, -disp.min())
    check("F3", tk, "roll-back during the 4 s zero command on 5 deg", 1e3 * roll, None, ("le", 5.0), "mm", source="[P]")
    wsr = r.win(h["t1"] - 1.0, h["t1"])
    check("B9", f"{tk}, static", "rear axle load, static on 5 deg", r.Nr[wsr].mean(), N_rear(tk, THETA), ("pct", 10), "N", source="[MM]")
    out["ramp_hold"] = dict(rollback_mm=1e3 * roll, stop_dist=abs(along(r, np.searchsorted(r.t, h["t0"]), i0)), Nr=float(r.Nr[wsr].mean()),
                            axle_hold=float(r.axle[wsr].mean()))
    # B3/B4/B9: hill start
    m = step_metrics(r, "hill_start", 0.2); a_meas = m["accel"]
    hs = r.seg["hill_start"]; whs = r.win(hs["t0"], hs["t0"] + 3.0)
    pk = movmean(r.axle, 50)[whs].max()
    check("A1", f"{tk}, hill start", "mean acceleration 10-90 %, 5 deg", a_meas, A_MODEL, ("pct", 10), "m/s^2", source="[MM]")
    check("B3", tk, "hill start: mean axle torque while accelerating", m["axle_acc"], T_axle(tk, THETA, a_meas), ("pct", 10), "N m", source="[MM] at measured a")
    check("B4", tk, "hill start: peak axle torque (50 ms mean)", pk, T_axle(tk, THETA, A_MODEL), ("pct", 10), "N m", "consistency", source="[MM] a = 0.4")
    check("B9", f"{tk}, hill start", "rear axle load while accelerating on 5 deg", m["Nr_acc"], N_rear(tk, THETA, a_meas), ("pct", 10), "N", source="[MM] at measured a")
    out["hill_start"] = {k: float(v) for k, v in m.items() if np.isscalar(v)}; out["hill_start"]["axle_peak50"] = float(pk)
    # B5/B6 operating points over the whole run (50 ms means)
    Tm50, wm50 = movmean(r.Tm, 50), movmean(r.wm, 50); moving = np.abs(r.wbar) > 0.05
    drive_q = np.sign(Tm50) == np.sign(wm50)
    marg = (motor_line(np.abs(wm50)) - np.abs(Tm50))[moving & drive_q]
    check("B5", tk, "smallest margin to the SG775 line (driving, 50 ms)", float(marg.min()), None, ("ge", -1e-6), "N m", "by construction", source="[SG]")
    pk_drive = float(np.abs(Tm50[drive_q]).max()); pk_all = float(np.abs(Tm50).max())
    check("B6", tk, "peak motor torque, driving quadrant (50 ms)", pk_drive, None, ("le", 0.8 * T_STALL), "N m", source="[T4]")
    check("B6", f"{tk}, braking incl.", "peak motor torque, any quadrant (50 ms)", pk_all, None, ("le", 0.8 * T_STALL), "N m", source="[T4]")
    out["motor"] = dict(peak_drive=pk_drive, peak_any=pk_all, min_margin=float(marg.min()), peak_fraction_of_stall=pk_drive / T_STALL)
    kt = T_RATED / (DRV["rated_current"] - DRV["no_load_current"])
    check("B6", tk, "motor current estimate at the peak, I0 + T/kt", DRV["no_load_current"] + pk_drive / kt, None, None, "A", "reported", source="[MM] Eq. 4")
    sub = slice(None, None, 20)
    F.setdefault("op", {})[tk] = dict(Tm=Tm50[sub], rpm=(wm50 * 60 / 2 / math.pi)[sub], x=r.x[sub], seg=r)
    F.setdefault("ramp", {})[tk] = r
    # E3 odometry on the climb
    e = odom_err(r, r.seg["climb"]["t0"], r.seg["ramp_stop"]["t1"])
    i0, i1 = np.searchsorted(r.t, r.seg["climb"]["t0"]), np.searchsorted(r.t, r.seg["ramp_stop"]["t1"]) - 1
    p3 = float(np.sum(np.linalg.norm(np.diff(r.p_rear[i0:i1 + 1], axis=0), axis=1)))
    od_path = float(np.sum(np.linalg.norm(np.diff(r.od_xy[i0:i1 + 1], axis=0), axis=1)))
    check("E3", tk, "odometry path vs true 3-D path, climb (planar odometry)", od_path, p3, None, "m", "reported")
    out["odom_climb"] = dict(od_path=od_path, gt_path3d=p3, gt_path2d=e["path"], pos_err_2d=e["pos_err"])
    out["Nr_series"] = None
    return out


# ---------------------------------------------------------------- D, E2: steer runs
def nut_reference(r):
    """The controller's trapezoidal nut reference, rebuilt offline with its formulas (C++ update_steering_nut)."""
    ta, ts = np.array(r.lkj["table_angle"]), np.array(r.lkj["table_position"])
    v_lim = SCTL["max_speed_fraction"] * STM["max_speed"] / K_TR
    amax = SCTL["accel_torque_fraction"] * r.lkj["nut_force_max"] / r.lkj["nut_armature"]
    cs_t, cs = r.cs_t, r.cs; dr_c, dl_c = cs[:, 1], cs[:, 2]                 # steering_angle_command [right, left]
    t = r.t; sr = np.zeros_like(t); vn = 0.0; s = r.nut[0]; k = 0; dt = np.diff(t, prepend=t[0])
    tgt = np.zeros_like(t)
    for i in range(len(t)):
        while k + 1 < len(cs_t) and cs_t[k + 1] <= t[i]: k += 1
        dl, dr = (dl_c[k], dr_c[k]) if np.isfinite(dl_c[k]) else (0.0, 0.0)
        d = float(np.clip(bicycle(dl, dr), ta[0], ta[-1])); st = float(np.interp(d, ta, ts)); tgt[i] = st
        e = st - s; vdes = math.copysign(min(v_lim, math.sqrt(2 * amax * abs(e))), e)
        vn += float(np.clip(vdes - vn, -amax * dt[i], amax * dt[i]))
        if abs(e) <= abs(vn) * dt[i]: s, vn = st, 0.0
        else: s += vn * dt[i]
        sr[i] = s
    return sr, tgt, v_lim, amax


def analytic_kingpins(r, stride=10):
    s0 = r.lkj["nut_straight_y"]; idx = np.arange(0, len(r.t), stride); dl, dr = np.full(len(idx), np.nan), np.full(len(idx), np.nan)
    prev = LK.pose(s0)
    for j, i in enumerate(idx):
        q = LK.pose(s0 + r.nut[i], prev)
        if q is None: continue
        dl[j], dr[j] = q["delta"]["left"], q["delta"]["right"]; prev = q
    return idx, dl, dr


def analyse_steer(r, F):
    tk = r.tank; out = {"rtf": r.meta["rtf"], "turns": {}}
    sr, tgt, v_lim, amax = nut_reference(r)
    idx, adl, adr = analytic_kingpins(r)
    dev = np.degrees(np.maximum(np.abs(adl - r.kl[idx]), np.abs(adr - r.kr[idx])))
    s0 = r.lkj["nut_straight_y"]; dead = r.lkj["dead_point_rel"]; ta = np.array(r.lkj["table_angle"]); tsn = np.array(r.lkj["table_position"])
    db = np.array([bicycle(a, b) for a, b in zip(r.kl, r.kr)])
    m_a = r.lkj["nut_armature"]; acc = np.gradient(movmean(r.nutv, 5), r.t)
    T_up = np.abs(r.nutF) / (K_TR * STM["efficiency"])
    T_split = np.abs(m_a * acc / K_TR + (r.nutF - m_a * acc) / (K_TR * STM["efficiency"]))
    F["steer"] = F.get("steer", {}); F["steer"][tk] = dict(r=r, sr=sr, tgt=tgt, db=db)
    torque_rows = []
    for d in (5, -5, 10, -10, 15, -15, 20, -20, 30, -30):
        res = {}
        for dirn in ("fwd", "rev"):
            seg = r.seg[f"turn_{dirn}_{d:+d}"]; w = r.win(seg["t1"] - STEADY, seg["t1"])
            R_gt = float(np.mean(r.vh[w]) / abs(np.mean(r.wz[w])))
            dbm = float(np.mean(db[w])); R_kp = L / math.tan(abs(dbm))
            dc = math.radians(abs(d)); R_c = L / math.tan(dc)
            nut_m = float(np.mean(r.nut[w])); q = LK.pose(s0 + nut_m, LK.pose(s0))
            kl, kr = float(np.mean(r.kl[w])), float(np.mean(r.kr[w]))
            inner, outer = (kl, kr) if d > 0 else (-kr, -kl)
            ideal_outer = math.atan(1 / (1 / math.tan(inner) + W_TRACK / L))
            res[dirn] = dict(R_gt=R_gt, R_cmd=R_c, R_kp=R_kp, delta_bicycle_deg=math.degrees(dbm), nut_mm=1e3 * nut_m,
                             kl_deg=math.degrees(kl), kr_deg=math.degrees(kr), inner_deg=math.degrees(inner), outer_deg=math.degrees(outer),
                             ack_err_deg=math.degrees(outer - ideal_outer), v=float(np.mean(r.vh[w])))
            case = f"{tk}, {d:+d} deg, {dirn}"
            if abs(d) <= 20:
                check("D1", case, "turn radius vs L/tan(delta_cmd)", R_gt, R_c, ("pct", 10), "m", source="[ACK]")
                check("D2", case, "turn radius vs L/tan(delta_kingpins)", R_gt, R_kp, None, "m", "reported")
                check("D4", case, "outer-wheel error vs ideal Ackermann (MuJoCo)", abs(res[dirn]["ack_err_deg"]), None, ("le", 1.0), "deg", source="[P]")
        # D5 step response of the single-track angle (forward turn start), D6 nut tracking, D7 torque
        seg = r.seg[f"turn_fwd_{d:+d}"]; wpre = r.win(seg["t0"] - 0.05, seg["t1"]); i_pre = np.argmax(wpre)
        i_on = i_pre + int(np.argmax(np.abs(tgt[wpre] - tgt[i_pre]) > 1e-7))   # command onset: the nut target changes
        t_on = r.t[i_on]; w = r.win(t_on, seg["t1"]); t = r.t[w] - t_on; y = db[w] * np.sign(d)
        yf = float(np.mean(y[t >= t[-1] - STEADY])); y0 = float(y[0])
        i10 = np.argmax(y >= y0 + 0.1 * (yf - y0)); i90 = np.argmax(y >= y0 + 0.9 * (yf - y0))
        band = max(0.02 * abs(yf), math.radians(0.2)); bad = np.nonzero(np.abs(y - yf) > band)[0]
        ts = float(t[bad[-1] + 1]) if len(bad) and bad[-1] + 1 < len(t) else float(t[-1])
        reached = np.nonzero(np.abs(sr[w] - tgt[w]) < 1e-9)[0]                  # trapezoidal reference at the target
        t_prof = float(t[reached[0]]) if len(reached) else math.nan
        os_ = max(0.0, (y.max() - yf) / abs(yf - y0))
        err = (sr - r.nut)[w]
        ipk = int(np.argmax(T_split[w])); res["step_torque"] = dict(T_split_max=float(T_split[w][ipk]), t_peak=float(t[ipk]),
                                                                    T_split_median=float(np.median(T_split[w])))
        res["step"] = dict(t_onset_after_segment=float(t_on - seg["t0"]), rise=float(t[i90] - t[i10]), overshoot=100 * os_, settle=ts, t_profile=t_prof, final_deg=math.degrees(yf),
                           nut_err_max_mm=1e3 * float(np.abs(err).max()), nut_err_steps=float(np.abs(err).max() / FULL_STEP_M))
        case = f"{tk}, {d:+d} deg"
        check("D5", case, "steering step overshoot", res["step"]["overshoot"], None, ("le", 5.0), "%", source="[P]")
        check("D5", case, "steering step settling time", ts, None, ("le", t_prof + 0.3), "s", source="[P] t_profile + 0.3 s")
        check("D5", case, "steering step rise time 10-90 %", res["step"]["rise"], None, None, "s", "reported")
        check("D6", case, "nut tracking error, max (vs rebuilt reference)", res["step"]["nut_err_max_mm"], None, None, "mm", "reported")
        # torque over the whole turn block (step in, stop, reverse, step out)
        wb = r.win(r.seg[f"pre_{d:+d}"]["t0"], r.seg[f"stop_b_{d:+d}"]["t1"])
        res["stepper"] = dict(T_upper=float(T_up[wb].max()), T_split=float(T_split[wb].max()))
        torque_rows.append(res["stepper"]["T_split"])
        # D3 kingpins vs analytic over the block
        jb = wb[idx]; res["kingpin_vs_analytic_max_deg"] = float(np.nanmax(dev[jb])) if np.isfinite(dev[jb]).any() else math.nan
        js_ = r.win(r.seg[f"turn_fwd_{d:+d}"]["t1"] - STEADY, r.seg[f"turn_fwd_{d:+d}"]["t1"])[idx]
        res["kingpin_vs_analytic_steady_deg"] = float(np.nanmean(dev[js_]))
        jmax = int(np.nanargmax(np.where(jb, dev, np.nan))); res["kingpin_dev_at"] = dict(
            t=float(r.t[idx[jmax]]), segment=next(k for k, v in r.seg.items() if v["t0"] <= r.t[idx[jmax]] <= v["t1"]),
            nut_mm=1e3 * float(r.nut[idx[jmax]]), nut_force_N=float(r.nutF[idx[jmax]]))
        check("D3", case, "kingpins vs analytic linkage at the measured nut (max)", res["kingpin_vs_analytic_max_deg"], None, ("le", 0.5), "deg", source="[P]")
        out["turns"][d] = res
    check("D7", tk, "stepper torque peak, all through the screw (upper bound)", float(T_up.max()), None, None, "N m", "reported")
    check("D7", tk, "stepper torque peak, rotor inertia without screw loss", float(T_split.max()), None, ("le", 0.5 * STM["torque"]), "N m", source="[T4]")
    in20 = max(v["stepper"]["T_split"] for d, v in out["turns"].items() if abs(d) <= 20)
    check("D7", f"{tk}, |delta| <= 20 deg", "stepper torque peak, rotor inertia without screw loss", in20, None, None, "N m", "reported")
    over = T_split > 0.5 * STM["torque"]; i_pk = int(np.argmax(T_split))
    t_over = float(np.sum(np.diff(r.t, append=r.t[-1])[over]))
    out["stepper"] = dict(T_upper=float(T_up.max()), T_split=float(T_split.max()), holding=STM["torque"], T_split_within_20deg=in20,
                          time_above_50pct_s=t_over, samples_above_50pct=int(over.sum()), peak_t=float(r.t[i_pk]),
                          peak_segment=next(k for k, v in r.seg.items() if v["t0"] <= r.t[i_pk] <= v["t1"]),
                          peak_nut_mm=1e3 * float(r.nut[i_pk]), peak_nut_force_N=float(r.nutF[i_pk]),
                          p999=float(np.percentile(T_split, 99.9)))
    check("D7", tk, "time with stepper torque above 50 % of holding", t_over, None, None, "s", "reported")
    # D8 dead point guard
    wr = r.win(r.seg["pre_-30"]["t0"], r.seg["stop_b_-30"]["t1"]); nmin = float(r.nut[wr].min())
    check("D8", f"{tk}, -30 deg", "branch kept: kingpins vs analytic linkage during the -30 deg block (max)",
          out["turns"][-30]["kingpin_vs_analytic_max_deg"], None, ("le", 0.5), "deg", source="[LK], [P]")
    check("D8", tk, "nut minimum during the -30 deg command vs dead point (rel. straight)", 1e3 * nmin, 1e3 * dead, None, "mm", "independent",
          ok=bool(nmin > dead), source="[LK]")
    q_end = LK.pose(s0 + tsn[0], LK.pose(s0)); d_end = bicycle(q_end["delta"]["left"], q_end["delta"]["right"])
    for dirn in ("fwd", "rev"):
        check("D8", f"{tk}, -30 deg, {dirn}", "right-turn radius at the stroke end vs [LK]", out["turns"][-30][dirn]["R_gt"],
              L / math.tan(abs(d_end)), ("pct", 10), "m", source="[LK]")
        check("D8", f"{tk}, +30 deg, {dirn}", "left-turn radius at +30 deg vs L/tan(30 deg)", out["turns"][30][dirn]["R_gt"],
              L / math.tan(math.radians(30)), ("pct", 10), "m", source="[ACK]")
    st = r.seg["stop_a_+20"]; out["stop_returns_straight"] = dict(nut_mm_at_stop_start=1e3 * float(r.nut[r.segw("stop_a_+20")][0]),
        nut_mm_at_stop_end=1e3 * float(r.nut[r.segw("stop_a_+20")][-1]),
        steer_cmd_deg_at_stop_end=[math.degrees(x) for x in r.cs[np.searchsorted(r.cs_t, st["t1"]) - 1, 1:3]])
    s30 = out["turns"][-30]["step"]; out["minus30_start_deg"] = float(math.degrees(db[np.searchsorted(r.t, r.seg["turn_fwd_-30"]["t0"])]))
    out["dead_point"] = dict(nut_min_mm=1e3 * nmin, dead_mm=1e3 * dead, stroke_end_mm=1e3 * tsn[0], stroke_end_bicycle_deg=math.degrees(d_end),
                             table_range_deg=[math.degrees(ta[0]), math.degrees(ta[-1])], v_lim=v_lim, amax=amax)
    # E2 odometry over the turn sequence
    e = odom_err(r, r.seg["pre_+5"]["t0"], r.seg["stop_b_-30"]["t1"])
    check("E2", tk, "odometry position error / path, turn sequence", 100 * e["pos_err"] / e["path"], None, ("le", 5.0), "%", source="[P]")
    check("E2", tk, "odometry heading error, turn sequence", e["yaw_err_deg"], None, None, "deg", "reported")
    out["odom_turns"] = e
    # odometry of the reverse straight (rev_room) as an extra E1 case
    e1 = odom_err(r, r.seg["rev_room"]["t0"], r.seg["stop_rev_room"]["t1"])
    check("E1", f"{tk}, -0.2 m/s (steer run)", "odometry position error / distance, straight", 100 * e1["pos_err"] / e1["path"], None, ("le", 2.0), "%", source="[P]")
    return out


def analytic_ackermann():
    q0, dead, lo, hi, sw = LK.stroke(0.7, MJM["steering"]["dead_point_margin"])
    dl = np.array([q["delta"]["left"] for q in sw]); dr = np.array([q["delta"]["right"] for q in sw])
    inner = np.where(dl >= 0, dl, -dr); outer = np.where(dl >= 0, dr, -dl); side = np.where(dl >= 0, 1, -1)
    ideal = np.arctan(1 / (1 / np.tan(np.maximum(inner, 1e-9)) + W_TRACK / L)); err = np.degrees(outer - ideal)
    m20 = np.degrees(inner) <= 20.0
    worst = float(np.abs(err[m20]).max())
    check("D4", "analytic, |delta_i| <= 20 deg", "outer-wheel error of the CAD linkage vs ideal Ackermann (max)", worst, None, ("le", 1.0), "deg", "analytic", source="[P]")
    return dict(inner_deg=np.degrees(inner).tolist(), err_deg=err.tolist(), side=side.tolist(), worst_20=worst,
                dead_rel_mm=1e3 * dead, stroke_mm=[1e3 * lo, 1e3 * hi])


def gazebo_comparison(results):
    """MuJoCo vs Gazebo (VALIDATION.md §6.13, values read from that file): reported, not a gate."""
    rows = {}
    for line in open(os.path.join(WS, "VALIDATION.md")):
        c = [x.strip() for x in line.split("|")]
        if len(c) > 5 and c[1] in ("T1", "T2", "T3", "T7"): rows[c[2]] = (c[1], c[3], c[4])
    num = lambda s: float(s.split()[0])
    out = []
    for tk, lab in (("empty", "empty"), ("full", "full tanks")):
        d = results["runs"][f"drive_{tk}"]; st = d["steps"]["step_fwd_0p2"]
        pairs = [(f"N_r flat, static, {lab}", d["Nr_static_flat"]), (f"N_r 5°, static, {lab}", d["ramp_hold"]["Nr"]),
                 (f"axle torque, flat cruise, {lab}", st["axle_steady"]), (f"axle torque, 5° steady climb, {lab}", d["climb"]["axle"]),
                 (f"SG775 ground speed reached, flat, {lab}", st["v_steady"]), (f"SG775 ground speed reached, 5° climb, {lab}", d["climb"]["v"])]
        for key, sim in pairs:
            t, model, gz = rows[key]; out.append(dict(test=t, quantity=key, model=num(model), gazebo=num(gz), mujoco=float(sim),
                                                      diff_vs_gazebo_pct=100 * (sim - num(gz)) / num(gz)))
        for prefix, sim, a in ((f"N_r 5° start", d["hill_start"]["Nr_acc"], d["hill_start"]["accel"]),
                               (f"axle torque, flat start (mean", st["axle_acc"], st["accel"]),
                               (f"axle torque, 5° start (mean", d["hill_start"]["axle_acc"], d["hill_start"]["accel"]),
                               (f"axle torque, 5° start, peak", d["hill_start"]["axle_peak50"], A_MODEL)):
            key = next(k for k in rows if k.startswith(prefix) and k.endswith(lab))
            t, model, gz = rows[key]
            out.append(dict(test=t, quantity=key, model=num(model), gazebo=num(gz), mujoco=float(sim), mujoco_accel=float(a),
                            diff_vs_gazebo_pct=100 * (sim - num(gz)) / num(gz)))
    return out


def mjcf_mass(tank):
    try:
        import mujoco
        m = mujoco.MjModel.from_xml_path(os.path.join(RAW, f"drive_{tank}.xml")); return float(m.body_subtreemass[0])
    except Exception as e:  # noqa: BLE001
        return f"not loaded: {e}"


def main():
    F = {}; results = dict(date="2026-11-22", rules="RULES.md (commits 8c9a27b, bd6dbfe)", runs={}, model={})
    results["constants"] = dict(T_stall=T_STALL, T_rated=T_RATED, w0=W0, n=N_FD, eta=ETA, crr=CRR, a=A_MODEL, L=L, w=W_TRACK, r=R_W,
                                stepper_holding=STM["torque"], full_step_m=FULL_STEP_M)
    for tk in ("empty", "full"):
        results["model"][tk] = dict(M=MP[tk]["M"], mjcf_mass=mjcf_mass(tk), T_flat=T_axle(tk), T_flat_acc=T_axle(tk, 0, A_MODEL),
                                    T_climb=T_axle(tk, THETA), T_start=T_axle(tk, THETA, A_MODEL), N_r_flat=N_rear(tk),
                                    N_r_ramp=N_rear(tk, THETA), N_r_start=N_rear(tk, THETA, A_MODEL))
    for tk in ("empty", "full"):
        r = Run("drive", tk); results["runs"][f"drive_{tk}"] = dict(meta={k: r.meta[k] for k in ("git", "rtf", "tank")}, **analyse_drive(r, F))
    for tk in ("full", "empty"):
        r = Run("steer", tk); results["runs"][f"steer_{tk}"] = dict(meta={k: r.meta[k] for k in ("git", "rtf", "tank")}, **analyse_steer(r, F))
    results["ackermann_analytic"] = analytic_ackermann()
    for k in ("drive_empty", "drive_full", "steer_full", "steer_empty"):
        p = os.path.join(RAW, f"{k}.mjcf.sha256")
        if os.path.exists(p): results["runs"][k]["mjcf_sha256"] = open(p).read().split()[0]
    results["gazebo"] = gazebo_comparison(results)
    results["checks"] = CHECKS
    n = {s: sum(c["result"] == s for c in CHECKS) for s in ("PASS", "FAIL", "reported")}; results["count"] = n
    json.dump(results, open(os.path.join(RES, "results.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    with open(os.path.join(RES, "checks.csv"), "w", newline="") as f:
        wr = csv.writer(f); wr.writerow(["id", "case", "quantity", "sim", "ref", "diff_pct", "unit", "rule", "label", "source", "result"])
        for c in CHECKS: wr.writerow([c["id"], c["case"], c["quantity"], c["sim"], c["ref"], c["diff_pct"], c["unit"], c["rule"], c["label"], c["source"], c["result"]])
    print(n); [print(c["id"], c["case"], c["quantity"], round(c["sim"], 4), c["ref"] and round(c["ref"], 4), c["result"]) for c in CHECKS]
    import figures; figures.make(F, results, RES)


if __name__ == "__main__":
    main()
