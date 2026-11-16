#!/usr/bin/env python3
"""Gazebo tests of the single-motor rear drive (VALIDATION_PLAN.md, section 5). Headless, resumable.

    python3 tools/validate_single_motor.py              # run every test not yet in results.json
    python3 tools/validate_single_motor.py T4 T8        # run only these groups (T123, T4, T5, T6, T7, T8, C1, C2, C3, T9, T10)

Results: sim_results/single_motor/results.json (scalars) and <run>.npz (time series, t = 0 at the start of the
command). Predictions: tools/single_motor_model.py. Figures and tables: tools/plot_single_motor.py.

Durations are SIMULATION time (the real-time factor may be below 1). Slopes are made by tilting gravity, as in
the earlier study. T1-T4 and C1-C3 use the ideal torque source (motors.yaml drive "ideal"), T5-T8 the selected motor.
"""
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import single_motor_model as S                       # noqa: E402
import traction_model as TM                          # noqa: E402
import validate as V                                 # noqa: E402  (start_sim, stop_sim, gravity, lowpass)

OUT = os.path.join(V.WS, "sim_results", "single_motor"); os.makedirs(OUT, exist_ok=True); V.OUT = OUT
RES = os.path.join(OUT, "results.json")
FLAT = "world:=" + os.path.join(V.WS, "src", "greenhouse_robot_bringup", "worlds", "flat_30m.world")
MU_SWEEP = [round(0.40 - 0.02 * k, 2) for k in range(16)]          # 0.40 ... 0.10
r = S.P["r"]


class Rec:
    """Rear wheel states, ground truth and the four wheel force-torque sensors, in simulation time."""
    WHEELS = ("rear_left", "rear_right", "front_left", "front_right")

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Twist, WrenchStamped
        self.rclpy = rclpy; rclpy.init(); self.n = Node("validate_single_motor")
        self.Twist = Twist; self.cmd = self.n.create_publisher(Twist, "/cmd_vel", 10)
        self.js, self.gt, self.ft, self.idx, self.t_sim = [], [], {w: [] for w in self.WHEELS}, None, 0.0
        st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.n.create_subscription(JointState, "/joint_states", lambda m: self.on_js(st(m), m), 1000)
        self.n.create_subscription(Odometry, "/ground_truth", lambda m: self.gt.append(
            (st(m), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, m.twist.twist.linear.y)), 200)
        for w in self.WHEELS:
            self.n.create_subscription(WrenchStamped, f"/ft/{w}_wheel_joint", lambda m, w=w: self.ft[w].append(
                (st(m), m.wrench.force.x, m.wrench.force.z)), 200)
        from gazebo_msgs.srv import ApplyLinkWrench, LinkRequest
        self.ALW, self.LR = ApplyLinkWrench, LinkRequest
        self.wrench = self.n.create_client(ApplyLinkWrench, "/apply_link_wrench")
        self.clear_w = self.n.create_client(LinkRequest, "/clear_link_wrenches")
        self.pulls = []                                            # (sim time, drawbar pull [N])

    def _call(self, cli, req):
        cli.wait_for_service(timeout_sec=10); f = cli.call_async(req)
        while not f.done(): self.rclpy.spin_once(self.n, timeout_sec=0.005)

    LINK = "greenhouse_robot::base_footprint"   # Gazebo lumps base_link and the tank-liquid links into base_footprint
    hitch_from_com = (0.0, 0.0, 0.0)

    def pull(self, F):
        """Horizontal rearward pull F [N] at the hitch. The force plugin applies the force at the link centre of mass in
        world axes, plus the torque r x F (r = hitch - CoM), i.e. a force at the hitch. It replaces earlier wrenches."""
        self._call(self.clear_w, self.LR.Request(link_name=self.LINK))
        if F > 0:
            q = self.ALW.Request(); q.link_name = self.LINK; q.reference_frame = ""
            q.reference_point.x, q.reference_point.y, q.reference_point.z = self.hitch_from_com
            q.wrench.force.x = -float(F); q.duration.sec = -1
            self._call(self.wrench, q)
        self.pulls.append((self.t_sim, float(F)))

    def on_js(self, t, m):
        if self.idx is None:
            self.idx = [m.name.index(f"{w}_wheel_joint") for w in self.WHEELS]
        a, b, c, d = self.idx
        self.js.append((t, m.position[a], m.velocity[a], m.effort[a], m.position[b], m.velocity[b], m.effort[b],
                        m.position[c], m.position[d]))
        self.t_sim = t

    def clear(self):
        self.js.clear(); self.gt.clear(); [l.clear() for l in self.ft.values()]; self.pulls.clear()

    def drive(self, secs, v, stop=None):
        """Publish /cmd_vel v until `secs` of SIM time have passed (or stop(self) is true)."""
        while self.t_sim == 0.0: self.rclpy.spin_once(self.n, timeout_sec=0.1)
        end, last = self.t_sim + secs, 0.0
        while self.t_sim < end:
            if time.time() - last > 0.05:
                m = self.Twist(); m.linear.x = float(v); self.cmd.publish(m); last = time.time()
                if stop and stop(self): break
            self.rclpy.spin_once(self.n, timeout_sec=0.005)

    def close(self):
        self.n.destroy_node(); self.rclpy.shutdown()

    def arrays(self, tilt_deg=0.0):
        """Signals from t = 0 at the first recorded sample. Normal force from each wheel FT (wheel frame rotated
        by the wheel angle) plus the wheel's own weight."""
        js = np.array(self.js); gt = np.array(self.gt); t0 = js[0, 0]
        out = dict(t=js[:, 0] - t0, q_l=js[:, 1], w_l=js[:, 2], tau_l=js[:, 3], w_r=js[:, 5], tau_r=js[:, 6],
                   tg=gt[:, 0] - t0, x=gt[:, 1] - gt[0, 1], y=gt[:, 2] - gt[0, 2], v=np.hypot(gt[:, 3], gt[:, 4]) * np.sign(gt[:, 3]))
        cols = {"rear_left": 1, "rear_right": 4, "front_left": 7, "front_right": 8}
        ft = {w: np.array(self.ft[w]) for w in self.WHEELS if len(self.ft[w]) > 5}
        if "rear_left" in ft:                                      # all wheel normals on the rear-left FT time base
            tn = ft["rear_left"][:, 0]; out["tn"] = tn - t0
            for w, f in ft.items():
                q = np.interp(f[:, 0], js[:, 0], js[:, cols[w]])
                mass = S.P["wheel_mass_rear"] if w.startswith("rear") else S.P["wheel_mass_front"]
                N = mass * S.g * math.cos(math.radians(tilt_deg)) + (-np.sin(q) * f[:, 1] + np.cos(q) * f[:, 2])
                out[f"N_{w}"] = np.interp(tn, f[:, 0], N)
        return out


# ---------------------------------------------------------------- helpers
def save(name, D):
    np.savez(os.path.join(OUT, f"{name}.npz"), **D)


def lp(t, y, fc=5.0):
    return V.lowpass(y, 1.0 / np.median(np.diff(t)), fc) if len(t) > 20 else y


def window(t, a, b):
    return (t >= a) & (t <= b)


def motor_signals(D, n):
    """Motor torque and speed from the two rear wheel joints (open differential: T_m = (tau_l + tau_r) / (n eta))."""
    Tm = (D["tau_l"] + D["tau_r"]) / (n * S.P["eta"]); wm = 0.5 * (D["w_l"] + D["w_r"]) * n
    return Tm, wm


def slope_start(rec, name, tilt, secs, n, v=0.2):
    """Hold still on the slope, then drive v from rest for `secs`; returns the recorded arrays."""
    V.gravity(tilt, 0); rec.drive(4.0, 0.0)
    rec.clear(); rec.drive(0.5, 0.0); t_cmd = rec.t_sim; rec.drive(secs, v)
    D = rec.arrays(tilt); D["t_cmd"] = t_cmd - (rec.js[0][0]); D["tilt"] = tilt
    V.gravity(0, 0); rec.drive(3.0, 0.0)
    return D


def accel_phase(D):
    """Window of the start-up acceleration (ground speed between 10 % and 90 % of 0.2 m/s) and its mean acceleration."""
    v = lp(D["tg"], D["v"], 5.0); tc = D["t_cmd"]
    i1 = np.argmax((D["tg"] > tc) & (v > 0.02)); i2 = np.argmax((D["tg"] > tc) & (v > 0.18))
    if i2 <= i1: return None
    a = (v[i2] - v[i1]) / (D["tg"][i2] - D["tg"][i1])
    return D["tg"][i1], D["tg"][i2], float(a)


def summarize_slope(D, n, m, fill, tilt):
    """Scalars of a start-from-rest run: start, steady, normal forces, motor operating point, slip."""
    t = D["t"]; Tm, wm = motor_signals(D, n); Tm_f = lp(t, Tm); axle = lp(t, D["tau_l"] + D["tau_r"])
    end = t[-1]; st = window(t, end - 4.0, end)
    res = dict(fill=fill, tilt=tilt)
    ap = accel_phase(D)
    if ap:
        t1, t2, a = ap; acc = window(t, t1, t2)
        res.update(a_meas=a, axle_accel_mean=float(axle[acc].mean()), axle_peak=float(np.abs(axle[t > D["t_cmd"]]).max()),
                   Tm_peak=float(np.abs(Tm_f[t > D["t_cmd"]]).max()))
        if "tn" in D and D["tn"] is not None:
            Nr = lp(D["tn"], D["N_rear_left"] + D["N_rear_right"], 5.0)
            res["Nr_accel_mean"] = float(Nr[window(D["tn"], t1, t2)].mean())
    if "tn" in D and D["tn"] is not None:
        Nr = lp(D["tn"], D["N_rear_left"] + D["N_rear_right"], 5.0); Nf = lp(D["tn"], D["N_front_left"] + D["N_front_right"], 5.0)
        res["Nr_before"] = float(Nr[window(D["tn"], 0.0, D["t_cmd"])].mean())
        res["Nf_before"] = float(Nf[window(D["tn"], 0.0, D["t_cmd"])].mean())
        res["Nr_steady"] = float(Nr[window(D["tn"], end - 4.0, end)].mean())
    vg = np.interp(t, D["tg"], lp(D["tg"], D["v"], 5.0)); vw = 0.5 * (D["w_l"] + D["w_r"]) * r
    res.update(axle_steady=float(axle[st].mean()), Tm_steady=float(Tm_f[st].mean()), wm_steady=float(wm[st].mean()),
               v_steady=float(vg[st].mean()), vw_steady=float(vw[st].mean()),
               climbed=float(np.interp(end, D["tg"], D["x"]) - np.interp(D["t_cmd"], D["tg"], D["x"])),
               w_left_steady=float(D["w_l"][st].mean()), w_right_steady=float(D["w_r"][st].mean()))
    res["slip_steady"] = float((res["vw_steady"] - res["v_steady"]) / res["vw_steady"]) if res["vw_steady"] > 0.01 else 0.0
    if m.get("k_t"):
        res["I_steady"] = float(S.motor_current(res["Tm_steady"], m)); res["I_peak"] = float(S.motor_current(res.get("Tm_peak", 0.0), m))
    res["Tm_at_limit_pct"] = float(100 * np.mean(np.abs(Tm_f[st]) >= 0.97 * S.motor_torque_limit(wm[st], m)))
    return res


# ---------------------------------------------------------------- test groups
def T123(res, fill, drive="ideal", key=None, extra=()):
    """T1 static wheel loads (flat, 5°), T2 load transfer at the 5° start, T3 required torque (flat cruise, flat
    start, 5° start and steady climb). Ideal torque source, mu 0.5."""
    key = key or f"T123_fill{fill}"
    p = V.start_sim(float(fill), 0.5, extra=[FLAT, f"drive:={drive}", *extra]); rec = Rec(); m = S.motor(drive); n = m["ratio"]
    try:
        rec.drive(3.0, 0.0); rec.clear(); rec.drive(0.5, 0.0); t_cmd = rec.t_sim; rec.drive(8.0, 0.2)
        D = rec.arrays(0.0); D["t_cmd"] = t_cmd - rec.js[0][0]; D["tilt"] = 0.0; save(f"{key}_flat", D)
        res[f"{key}_flat"] = summarize_slope(D, n, m, fill, 0.0)
        rec.drive(3.0, 0.0)
        D = slope_start(rec, f"{key}_slope", 5.0, 10.0, n); save(f"{key}_slope", D)
        res[f"{key}_slope"] = summarize_slope(D, n, m, fill, 5.0)
    finally:
        rec.close(); V.stop_sim(p)


def T4(res, fill, mu, kp=None, key=None):
    """Traction limit: start from rest on 5° at friction mu (ideal torque source, so only grip can limit)."""
    key = key or f"T4_fill{fill}_mu{mu:.2f}" + (f"_kp{kp:g}" if kp else "")
    extra = [FLAT, "drive:=ideal"] + ([f"kp:={kp}"] if kp else [])
    p = V.start_sim(float(fill), mu, extra=extra); rec = Rec(); m = S.motor("ideal")
    try:
        rec.drive(2.0, 0.0)
        D = slope_start(rec, key, 5.0, 10.0, m["ratio"]); save(key, D)
        s = summarize_slope(D, m["ratio"], m, fill, 5.0); s.update(mu=mu, kp=kp or 500000)
        s["climbs"] = bool(s["v_steady"] >= 0.10 and s["climbed"] >= 0.5)
        res[key] = s
    finally:
        rec.close(); V.stop_sim(p)


def T5(res, fill, mu=0.4):
    """Paper test E1: constant wheel speed 2V/d (cmd 0.2 m/s) for 120.8 s on flat ground, selected motor."""
    key = f"T5_fill{fill}_mu{mu}"
    p = V.start_sim(float(fill), mu, extra=[FLAT]); rec = Rec(); m = S.motor(); n = m["ratio"]
    try:
        rec.drive(3.0, 0.0); rec.clear(); rec.drive(0.2, 0.0); t_cmd = rec.t_sim; rec.drive(120.8, 0.2)
        D = rec.arrays(0.0); D["t_cmd"] = t_cmd - rec.js[0][0]; save(key, D)
        s = summarize_slope(D, n, m, fill, 0.0); t = D["t"]
        s.update(distance=float(D["x"][-1]), lateral=float(D["y"][-1]), duration=float(D["tg"][-1] - D["t_cmd"]),
                 tau_l_mean=float(D["tau_l"][t > D["t_cmd"] + 2].mean()), w_l_mean_deg=float(np.degrees(D["w_l"][t > D["t_cmd"] + 2].mean())),
                 N_rl_mean=float(D["N_rear_left"].mean()))
        res[key] = s
    finally:
        rec.close(); V.stop_sim(p)


def T6(res, mu, fill=0):
    """Paper test E2: constant motor torque (= rated) on flat ground, selected motor, until 120.8 s or x = 22 m."""
    key = f"T6_fill{fill}_mu{mu}"; m = S.motor()
    p = V.start_sim(float(fill), mu, extra=[FLAT, "drive_input:=torque", f"motor_torque:={m['T_rated']}"]); rec = Rec(); n = m["ratio"]
    try:
        rec.drive(3.0, 0.0); rec.clear(); rec.drive(0.2, 0.0); t_cmd = rec.t_sim
        rec.drive(120.8, 0.2, stop=lambda R: len(R.gt) > 0 and R.gt[-1][1] - R.gt[0][1] >= 22.0)
        D = rec.arrays(0.0); D["t_cmd"] = t_cmd - rec.js[0][0]; save(key, D)
        Tm, wm = motor_signals(D, n); vw = 0.5 * (D["w_l"] + D["w_r"]) * r; vg = np.interp(D["t"], D["tg"], D["v"])
        st = D["t"] > D["t"][-1] - 5
        res[key] = dict(mu=mu, fill=fill, T_cmd=m["T_rated"], duration=float(D["tg"][-1] - D["t_cmd"]), distance=float(D["x"][-1]),
                        v_end=float(lp(D["tg"], D["v"], 1.0)[-50:].mean()), Tm_end=float(Tm[st].mean()),
                        slip_end=float(((vw - vg) / np.maximum(vw, 1e-3))[st].mean()), N_rl_mean=float(D["N_rear_left"].mean()))
    finally:
        rec.close(); V.stop_sim(p)


def T7(res, fill, mu=0.4):
    """Ramp with the selected motor: flat cruise, then start from rest on 5° and climb for 10 s."""
    key = f"T7_fill{fill}_mu{mu}"; m = S.motor(); n = m["ratio"]
    p = V.start_sim(float(fill), mu, extra=[FLAT]); rec = Rec()
    try:
        rec.drive(3.0, 0.0); rec.clear(); rec.drive(0.5, 0.0); t_cmd = rec.t_sim; rec.drive(8.0, 0.2)
        D = rec.arrays(0.0); D["t_cmd"] = t_cmd - rec.js[0][0]; save(f"{key}_flat", D)
        res[f"{key}_flat"] = summarize_slope(D, n, m, fill, 0.0)
        rec.drive(3.0, 0.0)
        D = slope_start(rec, key, 5.0, 10.0, n); save(f"{key}_slope", D)
        res[f"{key}_slope"] = summarize_slope(D, n, m, fill, 5.0)
    finally:
        rec.close(); V.stop_sim(p)


def T8(res, mu_low, fill=1, mu=0.5):
    """Open differential, unequal grip: rear-left tyre mu_low, the rest mu. Flat start, then 5° start. Selected motor."""
    key = f"T8_fill{fill}_muL{mu_low}"; m = S.motor(); n = m["ratio"]
    p = V.start_sim(float(fill), mu, extra=[FLAT, f"mu_rear_left:={mu_low}"]); rec = Rec()
    try:
        rec.drive(3.0, 0.0); rec.clear(); rec.drive(0.5, 0.0); t_cmd = rec.t_sim; rec.drive(8.0, 0.2)
        D = rec.arrays(0.0); D["t_cmd"] = t_cmd - rec.js[0][0]; save(f"{key}_flat", D)
        s = summarize_slope(D, n, m, fill, 0.0); s["mu_low"] = mu_low; res[f"{key}_flat"] = s
        rec.drive(3.0, 0.0)
        D = slope_start(rec, key, 5.0, 10.0, n); save(f"{key}_slope", D)
        s = summarize_slope(D, n, m, fill, 5.0); s["mu_low"] = mu_low; res[f"{key}_slope"] = s
    finally:
        rec.close(); V.stop_sim(p)


def C1(res):
    """Step-size check: T123 full at 0.5 ms (gz physics -s), compared with the 1 ms run."""
    key = "C1_fill1_step0.5ms"
    p = V.start_sim(1.0, 0.5, extra=[FLAT, "drive:=ideal"]); rec = Rec(); m = S.motor("ideal"); n = m["ratio"]
    try:
        subprocess.run(["gz", "physics", "-s", "0.0005"], check=True); rec.drive(3.0, 0.0)
        D = slope_start(rec, key, 5.0, 10.0, n); save(key, D)
        res[key] = summarize_slope(D, n, m, 1, 5.0)
    finally:
        rec.close(); V.stop_sim(p)


def C2(res, k):
    """Repeatability: the 5° full start of T123 again (run k)."""
    key = f"C2_fill1_rep{k}"
    p = V.start_sim(1.0, 0.5, extra=[FLAT, "drive:=ideal"]); rec = Rec(); m = S.motor("ideal"); n = m["ratio"]
    try:
        rec.drive(3.0, 0.0)
        D = slope_start(rec, key, 5.0, 10.0, n); save(key, D)
        res[key] = summarize_slope(D, n, m, 1, 5.0)
    finally:
        rec.close(); V.stop_sim(p)


HITCH = np.array([-0.2, 0.0, 0.103])             # rear axle centre at axle height, base_footprint frame [m]


def lumped_com(fill):
    """Centre of mass of the Gazebo link base_footprint = base_link + the 4 tank-liquid links (fixed joints are lumped)."""
    import xml.etree.ElementTree as ET
    desc = subprocess.run(["ros2", "pkg", "prefix", "greenhouse_robot_description"], capture_output=True, text=True).stdout.strip()
    x = subprocess.run(["xacro", os.path.join(desc, "share", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"),
                        "sim_mode:=gazebo_effort", *[f"tank_fill_{k}:={fill}" for k in (1, 2, 3, 4)]], capture_output=True, text=True, check=True).stdout
    r_ = ET.fromstring(x); kids = {}
    for j in r_.findall("joint"):
        if j.get("type") == "fixed": kids.setdefault(j.find("parent").get("link"), []).append(j)
    tot, mom = 0.0, np.zeros(3)
    def walk(link, T):
        nonlocal tot, mom
        i = r_.find(f"link[@name='{link}']").find("inertial")
        if i is not None:
            m_ = float(i.find("mass").get("value")); c = np.array([float(v) for v in i.find("origin").get("xyz").split()])
            tot += m_; mom += m_ * (T + c)
        for j in kids.get(link, []):
            walk(j.find("child").get("link"), T + np.array([float(v) for v in j.find("origin").get("xyz").split()]))
    walk("base_footprint", np.zeros(3))
    return mom / tot


def drawbar(res, key, fill, mu, drive="ideal", slip=0.0, rate=4.0, F_cap=320.0):
    """T9/T10 drawbar test: cruise at 0.2 m/s on flat ground, then raise a rearward pull at the hitch at `rate` N/s
    (0.1 s steps) until the robot stops (ground speed < 0.03 m/s for 1 s) or F_cap."""
    extra = [FLAT, f"drive:={drive}"] + ([f"wheel_slip:={slip:.3e}"] if slip else [])
    com = lumped_com(fill)
    p = V.start_sim(float(fill), mu, extra=extra); rec = Rec(); m = S.motor(drive); n = m["ratio"]
    rec.hitch_from_com = tuple(float(v) for v in HITCH - com)
    try:
        rec.drive(3.0, 0.0); rec.clear(); rec.drive(0.5, 0.0); t_cmd = rec.t_sim; rec.drive(4.0, 0.2)
        t_pull = rec.t_sim; F, slow = 0.0, 0.0
        while F < F_cap:
            F += rate * 0.1; rec.pull(F); rec.drive(0.1, 0.2)
            v = rec.gt[-1][3] if rec.gt else 0.0
            slow = slow + 0.1 if v < 0.03 else 0.0
            if slow >= 1.0: break
        rec.pull(0.0); rec.drive(0.5, 0.0)
        D = rec.arrays(0.0); t0 = rec.js[0][0]; D["t_cmd"] = t_cmd - t0; D["t_pull"] = t_pull - t0
        P = np.array(rec.pulls); D["tp"] = P[:, 0] - t0; D["dp"] = P[:, 1]
        save(key, D)
        # signals on the joint-state time base
        t = D["t"]; dp = np.interp(t, D["tp"], D["dp"], left=0.0); vg = np.interp(t, D["tg"], lp(D["tg"], D["v"], 3.0))
        ww = 0.5 * (D["w_l"] + D["w_r"]); vw = ww * r; axle = lp(t, D["tau_l"] + D["tau_r"], 3.0)
        on = (t > D["t_pull"]) & (t < D["tp"][-1] - 0.6)
        moving = on & (vg > 0.1)
        sl = np.where(vw > 0.02, (vw - vg) / np.maximum(vw, 1e-6), 0.0)
        M, _, _ = S.case(fill)
        out = dict(fill=fill, mu=mu, drive=drive, slip_coef=slip, W=M * S.g, hitch_from_com=list(rec.hitch_from_com),
                   dp_max=float(dp[moving].max()) if moving.any() else 0.0, dp_end=float(D["dp"].max()))
        for s_ in (0.05, 0.1, 0.2):                                  # pull at given slip (first crossing)
            k = np.argmax(on & (lp(t, sl, 3.0) >= s_)); out[f"dp_at_s{s_}"] = float(dp[k]) if k else None
        # drawbar load transfer: rear normal force vs pull (linear fit over the moving part)
        tn = D["tn"]; Nr = lp(tn, D["N_rear_left"] + D["N_rear_right"], 3.0); dpn = np.interp(tn, D["tp"], D["dp"], left=0.0)
        mn = (tn > D["t_pull"]) & (np.interp(tn, D["tg"], D["v"]) > 0.1) & (dpn > 5)
        if mn.sum() > 20:
            c = np.polyfit(dpn[mn], Nr[mn], 1); out["dNr_dDP"] = float(c[0]); out["Nr_at_0"] = float(c[1])
        # tractive efficiency at 50 % and 90 % of DP_max (moving)
        te = np.where(moving & (axle * ww > 0.05), dp * vg / np.maximum(axle * ww, 1e-6), np.nan)
        for frac in (0.5, 0.9):
            k = np.argmin(np.abs(np.where(moving, dp, -1e9) - frac * out["dp_max"])); out[f"TE_at_{frac}"] = float(te[k])
        if drive != "ideal":
            k = np.argmin(np.abs(np.where(moving, dp, -1e9) - 0.5 * out["dp_max"])); out["v_at_half_dpmax"] = float(vg[k])
        res[key] = out
    finally:
        rec.close(); V.stop_sim(p)


MU_SWEEP_FDS = [round(0.30 - 0.02 * k, 2) for k in range(11)]       # 0.30 ... 0.10


def T4_fds(res, fill, mu):
    """T10: the 5° traction sweep again with force-dependent slip (k calibrated per fill)."""
    key = f"T10_sweep_fill{fill}_mu{mu:.2f}"; k = TM.fds_coefficient(fill)
    p = V.start_sim(float(fill), mu, extra=[FLAT, "drive:=ideal", f"wheel_slip:={k:.3e}"]); rec = Rec(); m = S.motor("ideal")
    try:
        rec.drive(2.0, 0.0)
        D = slope_start(rec, key, 5.0, 10.0, m["ratio"]); save(key, D)
        s = summarize_slope(D, m["ratio"], m, fill, 5.0); s.update(mu=mu, slip_coef=k)
        s["climbs"] = bool(s["v_steady"] >= 0.10 and s["climbed"] >= 0.5)
        res[key] = s
    finally:
        rec.close(); V.stop_sim(p)


# ---------------------------------------------------------------- driver
def threshold(res, fill, kp=None):
    """Lowest mu of the sweep at which the robot climbs, if every higher mu also climbs."""
    suf = f"_kp{kp:g}" if kp else ""
    climbs = [(mu, res[f"T4_fill{fill}_mu{mu:.2f}{suf}"]["climbs"]) for mu in MU_SWEEP if f"T4_fill{fill}_mu{mu:.2f}{suf}" in res]
    ok = None
    for mu, c in sorted(climbs, reverse=True):
        if not c: break
        ok = mu
    return ok


def main():
    res = json.load(open(RES)) if os.path.exists(RES) else {}
    groups = [a for a in sys.argv[1:] if not a.startswith("-")] or ["T123", "T4", "T5", "T6", "T7", "T8", "C1", "C2", "C3", "T9", "T10"]
    jobs = []
    if "T123" in groups: jobs += [(f"T123_fill{f}_slope", T123, (f,)) for f in (0, 1)]
    if "T4" in groups: jobs += [(f"T4_fill{f}_mu{mu:.2f}", T4, (f, mu)) for f in (0, 1) for mu in MU_SWEEP]
    if "T5" in groups: jobs += [(f"T5_fill{f}_mu0.4", T5, (f,)) for f in (0, 1)]
    if "T6" in groups: jobs += [(f"T6_fill0_mu{mu}", T6, (mu,)) for mu in (0.5, 0.4, 0.3)]
    if "T7" in groups: jobs += [(f"T7_fill{f}_mu0.4_slope", T7, (f,)) for f in (0, 1)]
    if "T8" in groups: jobs += [(f"T8_fill1_muL{ml}_slope", T8, (ml,)) for ml in (0.15, 0.10)]
    if "C1" in groups: jobs += [("C1_fill1_step0.5ms", C1, ())]
    if "C2" in groups: jobs += [(f"C2_fill1_rep{k}", C2, (k,)) for k in (1, 2)]
    if "T9" in groups:
        jobs += [(f"T9_fill{f}_mu{mu}", drawbar, (f"T9_fill{f}_mu{mu}", f, mu)) for f in (0, 1) for mu in (0.3, 0.4, 0.5)]
        jobs += [(f"T9_sg775_fill{f}_mu0.4", drawbar, (f"T9_sg775_fill{f}_mu0.4", f, 0.4, "sg775")) for f in (0, 1)]
    if "T10" in groups:
        jobs += [(f"T10_dp_fill{f}_mu{mu}", drawbar, (f"T10_dp_fill{f}_mu{mu}", f, mu, "ideal", TM.fds_coefficient(f)))
                 for f in (0, 1) for mu in (0.3, 0.4)]
        jobs += [(f"T10_sweep_fill{f}_mu{mu:.2f}", T4_fds, (f, mu)) for f in (0, 1) for mu in MU_SWEEP_FDS]
    for key, fn, args in jobs:
        if key in res: continue
        print(f"== {key}", flush=True); t0 = time.time()
        try:
            fn(res, *args)
        except Exception as e:                                         # record and continue with the next run
            print(f"   FAILED: {e!r}", flush=True); res.setdefault("_failed", {})[key] = repr(e)
        json.dump(res, open(RES, "w"), indent=1); print(f"   {time.time() - t0:.0f} s", flush=True)
    if "C3" in groups:                                                 # contact stiffness: threshold at kp/2 and 2 kp
        thr = threshold(res, 0)
        if thr is None: print("C3 skipped: no T4 threshold for the empty robot"); return
        for kp in (250000, 1000000):
            for mu in sorted({round(thr - 0.02, 2), thr, round(thr + 0.02, 2)}):
                key = f"T4_fill0_mu{mu:.2f}_kp{kp:g}"
                if key in res or mu < 0.05: continue
                print(f"== {key}", flush=True)
                try: T4(res, 0, mu, kp)
                except Exception as e: print(f"   FAILED: {e!r}", flush=True); res.setdefault("_failed", {})[key] = repr(e)
                json.dump(res, open(RES, "w"), indent=1)


if __name__ == "__main__":
    main()
