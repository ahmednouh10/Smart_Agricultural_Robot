#!/usr/bin/env python3
"""Motor comparison with the reference paper's procedure (Atwa et al., sections 4.1-4.2, Figs. 10-11, Table 2).

OLD drive: one 32GP-31ZY 30 rpm, final drive 1:1.   NEW drive: two 36GP-555 118 rpm on the differential, 5:1.
(SUPERSEDED study of 2026-11-09; motors.yaml drive_options 32gp31zy_30rpm and twin_36gp555). Flat world flat_30m.world, kp 500 kN/m, kd 3 kN s/m, C_rr 0.10.

  E1  constant wheel angular velocity 2V/d = 1.942 rad/s (cmd 0.2 m/s through the speed PID + motor curve), 120.8 s,
      mu 0.5, empty and full tanks; then a short 5 deg climb (tilted gravity) for the dominance figure.
  E2  constant motor torque = the drive's RATED torque (drive_input:=torque), 120.8 s, mu 0.5 / 0.4 / 0.3, empty.

Run in a sourced shell (ROS 2 + workspace + /usr/share/gazebo/setup.sh):
    python3 tools/compare_motors.py            # all simulations (~35 min headless, resumes), then the report
    python3 tools/compare_motors.py --report   # tables + plots + animation from saved data only
    python3 tools/compare_motors.py --video    # Gazebo camera recording of E1 full tanks, old | new side by side
                                               # (needs DISPLAY; add --compose to only rebuild the MP4 from the frames)
Output: sim_results/motor_comparison/ (results.json, *.npz, PNGs, MP4, tables.md)
"""
import json, math, os, subprocess, sys, time
import numpy as np
import yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as V                  # start_sim / stop_sim / gravity / lowpass / math-model formulas

OUT = os.path.join(V.WS, "sim_results", "motor_comparison"); os.makedirs(OUT, exist_ok=True)
V.OUT = OUT                           # launch.log goes here
RES = os.path.join(OUT, "results.json")
MOT = yaml.safe_load(open(os.path.join(V.WS, "src", "greenhouse_robot_bringup", "config", "motors.yaml")))["drive_options"]
ALIAS = {"old": "32gp31zy_30rpm", "new": "twin_36gp555"}   # SUPERSEDED study (2026-11-09); motors.yaml names since 2026-11-11
MOT = {**MOT, **{k: MOT[v] for k, v in ALIAS.items()}}
DRIVES = ("old", "new")
LABEL = {"old": "OLD 32GP-31ZY 30 rpm, 1:1", "new": "NEW 2x 36GP-555 118 rpm, 5:1"}
COLOR = {"old": "#eb6834", "new": "#2a78d6"}       # categorical slots 2 and 1 of the reference palette
g, r, d = 9.81, 0.103, 0.206
T_RUN, V_ROW, ROW = 120.8, 0.2, 24.16              # paper: 24.16 m row at 0.2 m/s = 120.8 s
W_WHEEL = 2 * V_ROW / d                            # 1.942 rad/s = 111.25 deg/s
FC = 1.0                                           # low-pass cut-off [Hz]: 2nd order, = 0.02 x Nyquist at 100 Hz (paper)
M_E, M_F = 35.6, 35.6 + 4 * 3.08
WHEEL_MASS = 1.560


# ------------------------------------------------------------------ recorder (sim time)
class Recorder:
    """Rear-left wheel joint state, rear-right effort/velocity, ground truth and the rear-left wheel FT."""

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Twist, WrenchStamped
        self.rclpy = rclpy; rclpy.init(); self.n = Node("compare_motors")
        self.Twist = Twist; self.cmd = self.n.create_publisher(Twist, "/cmd_vel", 10)
        self.js, self.gt, self.ft, self.idx = [], [], [], None
        st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.n.create_subscription(JointState, "/joint_states", lambda m: self.on_js(st(m), m), 1000)
        self.n.create_subscription(Odometry, "/ground_truth", lambda m: self.gt.append(
            (st(m), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, m.twist.twist.linear.y)), 100)
        self.n.create_subscription(WrenchStamped, "/ft/rear_left_wheel_joint", lambda m: self.ft.append(
            (st(m), m.wrench.force.x, m.wrench.force.z)), 100)
        self.t_sim = 0.0

    def on_js(self, t, m):
        if self.idx is None:
            self.idx = [m.name.index(j) for j in ("rear_left_wheel_joint", "rear_right_wheel_joint")]
        a, b = self.idx
        self.js.append((t, m.position[a], m.velocity[a], m.effort[a], m.velocity[b], m.effort[b]))
        self.t_sim = t

    def clear(self):
        self.js.clear(); self.gt.clear(); self.ft.clear()

    def drive(self, secs, v, on_step=None):
        """Publish /cmd_vel v (20 Hz wall) until `secs` of SIM time have passed."""
        while self.t_sim == 0.0: self.rclpy.spin_once(self.n, timeout_sec=0.1)
        end, last = self.t_sim + secs, 0.0
        while self.t_sim < end:
            if time.time() - last > 0.05:
                m = self.Twist(); m.linear.x = float(v); self.cmd.publish(m); last = time.time()
                if on_step: on_step(self)
            self.rclpy.spin_once(self.n, timeout_sec=0.005)

    def arrays(self):
        return np.array(self.js), np.array(self.gt), np.array(self.ft)

    def close(self):
        self.n.destroy_node(); self.rclpy.shutdown()


def save_run(key, rec, drive):
    """Paper signals of one run, as arrays from t = 0 (start of the command)."""
    js, gt, ft = rec.arrays()
    t0 = js[0, 0]; n, eta = MOT[drive]["ratio"], MOT[drive]["efficiency"]
    q = np.interp(ft[:, 0], js[:, 0], js[:, 1])            # FT is in the spinning wheel frame: rotate by the wheel angle
    N = WHEEL_MASS * g + (-np.sin(q) * ft[:, 1] + np.cos(q) * ft[:, 2])
    np.savez(os.path.join(OUT, f"{key}.npz"),
             t=js[:, 0] - t0, torque=js[:, 3], w_deg=np.degrees(js[:, 2]),
             Tm=(js[:, 3] + js[:, 5]) / (n * eta), w_m=0.5 * (js[:, 2] + js[:, 4]) * n,
             tg=gt[:, 0] - t0, x=gt[:, 1] - gt[0, 1], y=gt[:, 2] - gt[0, 2], v=gt[:, 3],
             tn=ft[:, 0] - t0, N=N)


def metrics(key, drive):
    D = np.load(os.path.join(OUT, f"{key}.npz")); m = MOT[drive]
    fs_j, fs_g = 1 / np.median(np.diff(D["t"])), 1 / np.median(np.diff(D["tg"]))
    Tm = V.lowpass(D["Tm"], fs_j, FC); P = Tm * V.lowpass(D["w_m"], fs_j, FC)
    return dict(distance=float(D["x"][-1]), lateral=float(D["y"][-1]), mean_v=float(D["x"][-1] / D["tg"][-1]),
                max_v=float(V.lowpass(D["v"], fs_g, FC).max()), mean_N=float(D["N"].mean()),
                mean_torque=float(D["torque"].mean()), peak_torque=float(np.abs(V.lowpass(D["torque"], fs_j, FC)).max()),
                mean_w_deg=float(D["w_deg"].mean()), mean_Tm=float(D["Tm"].mean()),
                Tm_pct_rated=float(100 * D["Tm"].mean() / m["rated"]), mean_P=float(P.mean()))


# ------------------------------------------------------------------ simulations
def climb(rec, res, key, drive):
    """Short 5 deg climb at 0.2 m/s (tilted gravity) for the dominance figure: steady speed and motor torque."""
    rec.drive(2.0, 0.0); V.gravity(5.0, 0); rec.drive(3.0, 0.0)
    rec.clear(); rec.drive(15.0, V_ROW)
    js, gt, _ = rec.arrays(); n = MOT[drive]["ratio"]; eta = MOT[drive]["efficiency"]
    sj, sg = js[:, 0] > js[-1, 0] - 5, gt[:, 0] > gt[-1, 0] - 5
    Tm = ((js[:, 3] + js[:, 5]) / (n * eta))[sj].mean(); w_m = (0.5 * (js[:, 2] + js[:, 4]) * n)[sj].mean()
    res[key] = dict(v=float(np.hypot(gt[sg, 3], gt[sg, 4]).mean()), Tm=float(Tm), w_m=float(w_m), P=float(Tm * w_m),
                    Tm_pct_rated=float(100 * Tm / MOT[drive]["rated"]))
    V.gravity(0, 0)


def run_all(res):
    jobs = [("E1", dr, fill, 0.5) for fill in (0, 1) for dr in DRIVES] + \
           [("E2", dr, 0, mu) for mu in (0.5, 0.4, 0.3) for dr in DRIVES]
    for exp, dr, fill, mu in jobs:
        key = f"{exp}_{dr}_fill{fill}_mu{mu}"
        if key in res: continue                                  # resume after an interruption
        extra = [f"drive:={ALIAS[dr]}", "world:=" + os.path.join(V.WS, "src/greenhouse_robot_bringup/worlds/flat_30m.world")]
        if exp == "E2": extra += ["drive_input:=torque", f"motor_torque:={MOT[dr]['rated']}"]
        print(f"== {key}", flush=True)
        p = V.start_sim(float(fill), mu, extra=extra); rec = Recorder()
        try:
            rec.drive(3.0, 0.0); rec.clear()
            rec.drive(T_RUN, V_ROW)                              # E1: speed loop at 0.2 m/s; E2: constant torque
            save_run(key, rec, dr); res[key] = metrics(key, dr)
            if exp == "E1": climb(rec, res, f"C5_{dr}_fill{fill}", dr)
            json.dump(res, open(RES, "w"), indent=1)
        finally:
            rec.close(); V.stop_sim(p)


# ------------------------------------------------------------------ math model (dominance)
def mass(fill):
    return M_E + fill * (M_F - M_E)


def drive_model(drive, fill, slope_deg, v=V_ROW):
    """Steady driving: motor torque needed, speed the drive can hold (cmd v), motor power needed at v."""
    m = MOT[drive]; M = mass(fill); th = math.radians(slope_deg)
    T_axle = (M * g * math.sin(th) + 0.10 * M * g * math.cos(th)) * r           # Eq. 5 with a = 0
    Tm = T_axle / (m["ratio"] * m["efficiency"])
    v_max = max(0.0, (1 - Tm / m["torque"]) * m["max_speed"] / m["ratio"] * r)   # on the linear torque-speed line
    return dict(Tm=Tm, pct_rated=100 * Tm / m["rated"], v=min(v, v_max), P_need=T_axle * v / r / m["efficiency"])


def motor_power(drive):
    m = MOT[drive]
    w_rated = m["max_speed"] * (1 - m["rated"] / m["torque"])                    # linear model at rated torque
    return dict(rated=m["rated"] * w_rated, peak=m["torque"] * m["max_speed"] / 4)


# ------------------------------------------------------------------ report
def fig_paper(keys, title, fname, res):
    """The paper's five signals (Figs. 10/11), OLD and NEW overlaid: raw (light) + 2nd-order low-pass (bold)."""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 2, figsize=(13, 10)); ax = ax.flatten()
    panels = [("tn", "N", "normal force, rear-left wheel [N]"), ("tg", "x", "displacement [m]"),
              ("tg", "v", "linear velocity (ground truth) [m/s]"), ("t", "torque", "rear-left wheel torque [N·m]"),
              ("t", "w_deg", "rear-left wheel angular velocity [deg/s]")]
    for dr, key in keys.items():
        D = np.load(os.path.join(OUT, f"{key}.npz"))
        for a, (tk, yk, lab) in zip(ax, panels):
            t, y = D[tk], D[yk]; fs = 1 / np.median(np.diff(t)); k = max(1, len(t) // 20000)
            if yk != "x": a.plot(t[::k], y[::k], color=COLOR[dr], lw=0.5, alpha=0.25)
            a.plot(t, V.lowpass(y, fs, FC) if yk != "x" else y, color=COLOR[dr], lw=2, label=LABEL[dr])
            a.set_ylabel(lab)
    ax[1].axhline(ROW, color="0.3", ls=":", lw=1, label="row length 24.16 m")
    ax[4].axhline(math.degrees(W_WHEEL), color="0.3", ls=":", lw=1, label="2V/d = 111.25 deg/s")
    for a in ax[:5]: a.grid(lw=0.3, color="0.85"); a.set_xlabel("time [s]"); a.legend(fontsize=8, loc="best")
    ax[5].axis("off")
    summary = ["faint = raw data, bold = 2nd-order low-pass (1 Hz)", ""]
    for dr, key in keys.items():
        s = res[key]
        summary += [LABEL[dr], f"   displacement {s['distance']:.2f} m in {T_RUN} s (row 24.16 m)",
                    f"   mean speed {s['mean_v']:.3f} m/s, max {s['max_v']:.3f} m/s",
                    f"   motor torque {s['mean_Tm']:.2f} N·m = {s['Tm_pct_rated']:.0f} % of rated", ""]
    ax[5].text(0, 0.95, "\n".join(summary), va="top", fontsize=10, family="monospace")
    fig.suptitle(title, fontsize=12); plt.tight_layout(); plt.savefig(os.path.join(OUT, fname), dpi=90); plt.close()


def fig_dominance(res):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fill = np.linspace(0, 1, 41)
    fig, ax = plt.subplots(1, 3, figsize=(17, 6.8))
    for dr in DRIVES:
        for sl, ls in ((0.0, "-"), (2.5, "--"), (5.0, ":")):
            mdl = [drive_model(dr, f, sl) for f in fill]
            ax[0].plot(100 * fill, [m["v"] for m in mdl], ls, color=COLOR[dr], lw=2, label=f"{dr}, {sl:g}°")
            ax[1].plot(100 * fill, [m["pct_rated"] for m in mdl], ls, color=COLOR[dr], lw=2, label=f"{dr}, {sl:g}°")
        for f in (0, 1):                                    # simulation points: flat (E1) and 5 deg climb
            e1, c5 = res.get(f"E1_{dr}_fill{f}_mu0.5"), res.get(f"C5_{dr}_fill{f}")
            if e1:
                ax[0].plot(100 * f, e1["mean_v"], "o", ms=9, color=COLOR[dr], mec="white", mew=2)
                ax[1].plot(100 * f, e1["Tm_pct_rated"], "o", ms=9, color=COLOR[dr], mec="white", mew=2)
                ax[2].plot(100 * f, e1["mean_P"], "o", ms=9, color=COLOR[dr], mec="white", mew=2)
            if c5:
                ax[0].plot(100 * f, c5["v"], "s", ms=9, color=COLOR[dr], mec="white", mew=2)
                ax[1].plot(100 * f, c5["Tm_pct_rated"], "s", ms=9, color=COLOR[dr], mec="white", mew=2)
                ax[2].plot(100 * f, c5["P"], "s", ms=9, color=COLOR[dr], mec="white", mew=2)
        pw = motor_power(dr)
        ax[2].axhline(pw["rated"], color=COLOR[dr], lw=2, label=f"{dr}: continuous (at rated torque) {pw['rated']:.1f} W")
        ax[2].axhline(pw["peak"], color=COLOR[dr], lw=1, ls="-.", label=f"{dr}: peak T_stall·ω0/4 {pw['peak']:.1f} W")
    ax[2].axhline(2 * 1.08 * 96 * math.pi / 30, color=COLOR["new"], lw=1, ls=":",
                  label="new: datasheet rated point 2 × 1.08 N·m @ 96 rpm = 21.7 W")
    for sl, ls in ((0.0, "-"), (5.0, ":")):
        ax[2].plot(100 * fill, [drive_model("new", f, sl)["P_need"] for f in fill], ls, color="0.2", lw=2,
                   label=f"needed at 0.2 m/s, {sl:g}°")
    ax[2].plot([], [], "o", color="0.5", label="sim: flat (E1)"); ax[2].plot([], [], "s", color="0.5", label="sim: 5° climb")
    ax[1].axhline(100, color="0.3", lw=1); ax[1].text(1, 103, "rated (continuous) torque", fontsize=8)
    ax[0].set_ylabel("speed held with cmd 0.2 m/s [m/s]"); ax[0].set_ylim(0, 0.22)
    ax[1].set_ylabel("motor torque, % of rated"); ax[2].set_ylabel("motor shaft power [W]")
    ax[0].set_title("Speed each drive can hold"); ax[1].set_title("Motor load vs rating"); ax[2].set_title("Power: available vs needed")
    for a in ax: a.set_xlabel("tank fill [%] (35.6 → 47.9 kg)"); a.grid(lw=0.3, color="0.85")
    ax[0].legend(fontsize=7, ncol=2, title="line = math model, dot = sim flat, square = sim 5°", title_fontsize=7)
    ax[1].legend(fontsize=7, ncol=2); ax[2].set_ylim(0, 25)
    ax[2].legend(fontsize=7, ncol=2, loc="upper center", bbox_to_anchor=(0.5, -0.13))
    plt.tight_layout(); plt.savefig(os.path.join(OUT, "dominance.png"), dpi=90); plt.close()


def animation(res):
    """Animated plots, 4x speed: top-down robot position on the 30 m lane + speed, OLD vs NEW (E1 full and E2 mu 0.5)."""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    cases = [("E1 constant wheel speed, FULL tanks", "E1_{}_fill1_mu0.5"), ("E2 constant RATED torque, μ 0.5", "E2_{}_fill0_mu0.5")]
    data = {(c, dr): np.load(os.path.join(OUT, k.format(dr) + ".npz")) for c, k in cases for dr in DRIVES
            if os.path.exists(os.path.join(OUT, k.format(dr) + ".npz"))}
    if len(data) < 4: return
    fig, ax = plt.subplots(2, 2, figsize=(12.8, 7.2), gridspec_kw=dict(height_ratios=[1, 1.4]))
    art = {}
    for col, (c, _) in enumerate(cases):
        lane, sp = ax[0, col], ax[1, col]
        for yy in (0.4, -0.4): lane.add_patch(plt.Rectangle((0, yy - 0.2), 30, 0.4, color="#e3d9cc"))
        lane.axvline(ROW, color="0.3", ls=":"); lane.text(ROW, 0.62, "24.16 m", ha="center", fontsize=8)
        lane.set_xlim(-0.5, 30.5); lane.set_ylim(-0.9, 0.9); lane.set_yticks([0.4, -0.4], ["new", "old"])
        lane.set_title(c); lane.set_xlabel("x [m]")
        sp.set_xlim(0, T_RUN); sp.set_ylim(0, 0.3); sp.axhline(V_ROW, color="0.3", ls=":")
        sp.set_xlabel("time [s]"); sp.set_ylabel("linear velocity [m/s]"); sp.grid(lw=0.3, color="0.85")
        for dr, yy in (("new", 0.4), ("old", -0.4)):
            D = data[(c, dr)]
            art[(c, dr)] = (lane.add_patch(plt.Rectangle((-0.25, yy - 0.15), 0.5, 0.3, color=COLOR[dr])),
                            sp.plot([], [], color=COLOR[dr], lw=2, label=LABEL[dr])[0],
                            lane.text(0, yy - 0.32, "", fontsize=8, color="0.2"), yy,
                            D["tg"], D["x"], V.lowpass(D["v"], 1 / np.median(np.diff(D["tg"])), FC))
        sp.legend(fontsize=8, loc="upper left")
    clock = fig.text(0.5, 0.97, "", ha="center", fontsize=12)
    plt.tight_layout(rect=(0, 0, 1, 0.95))
    w = FFMpegWriter(fps=20, bitrate=3000)
    with w.saving(fig, os.path.join(OUT, "motor_comparison_plots.mp4"), dpi=100):
        for ts in np.arange(0, T_RUN + 0.01, 0.2):          # 0.2 s of sim per frame at 20 fps = 4x speed
            for (c, dr), (box, ln, txt, yy, tg, x, v) in art.items():
                i = min(np.searchsorted(tg, ts), len(tg) - 1)
                box.set_x(x[i] - 0.25); ln.set_data(tg[:i:10], v[:i:10]); txt.set_position((x[i], yy - 0.32))
                txt.set_text(f"{x[i]:.1f} m")
            clock.set_text(f"sim time {ts:5.1f} s  (4x speed)"); w.grab_frame()
    plt.close()


def report(res):
    rows1 = ["| drive | tanks | distance in 120.8 s (vs 24.16 m) | mean speed [m/s] | mean / peak wheel torque [N·m] | motor torque, % of rated | mean normal force RL [N] | mean wheel ang. vel. [deg/s] |",
             "|---|---|---|---|---|---|---|---|"]
    for fill in (0, 1):
        for dr in DRIVES:
            s = res.get(f"E1_{dr}_fill{fill}_mu0.5")
            if s: rows1.append(f"| {LABEL[dr]} | {'empty' if fill == 0 else 'full'} | {s['distance']:.2f} m ({100 * (s['distance'] / ROW - 1):+.1f} %) | "
                               f"{s['mean_v']:.3f} | {s['mean_torque']:.2f} / {s['peak_torque']:.2f} | {s['mean_Tm']:.2f} N·m = {s['Tm_pct_rated']:.0f} % | "
                               f"{s['mean_N']:.1f} | {s['mean_w_deg']:.1f} |")
    rows2 = ["| drive (constant rated motor torque) | μs (sim μ) | displacement [m] | max linear velocity [m/s] | normal force [N] | wheel torque [N·m] | angular velocity [deg/s] |",
             "|---|---|---|---|---|---|---|"]
    for dr in DRIVES:
        for mu in (0.5, 0.4, 0.3):
            s = res.get(f"E2_{dr}_fill0_mu{mu}")
            if s: rows2.append(f"| {LABEL[dr]}, T_m = {MOT[dr]['rated']} N·m | {mu} | {s['distance']:.3f} | {s['max_v']:.3f} | {s['mean_N']:.1f} | {s['mean_torque']:.3f} | {s['mean_w_deg']:.1f} |")
    rows3 = ["| drive | fill | sim speed on 5° [m/s] | model [m/s] | sim motor torque, % rated | model % rated |", "|---|---|---|---|---|---|"]
    for dr in DRIVES:
        for f in (0, 1):
            s = res.get(f"C5_{dr}_fill{f}")
            if s:
                p = drive_model(dr, f, 5.0)
                rows3.append(f"| {dr} | {'empty' if f == 0 else 'full'} | {s['v']:.3f} | {p['v']:.3f} | {s['Tm_pct_rated']:.0f} % | {p['pct_rated']:.0f} % |")
    txt = "\n".join(["### E1", *rows1, "", "### E2", *rows2, "", "### 5° climb (dominance check)", *rows3]) + "\n"
    open(os.path.join(OUT, "tables.md"), "w").write(txt); print(txt)
    for fill in (0, 1):
        if all(f"E1_{dr}_fill{fill}_mu0.5" in res for dr in DRIVES):
            fig_paper({dr: f"E1_{dr}_fill{fill}_mu0.5" for dr in DRIVES},
                      f"E1: constant wheel speed 111.25 deg/s (0.2 m/s), 120.8 s, μ 0.5, {'empty' if fill == 0 else 'full'} tanks",
                      f"E1_{'empty' if fill == 0 else 'full'}.png", res)
    for mu in (0.5, 0.4, 0.3):
        if all(f"E2_{dr}_fill0_mu{mu}" in res for dr in DRIVES):
            fig_paper({dr: f"E2_{dr}_fill0_mu{mu}" for dr in DRIVES},
                      f"E2: constant RATED motor torque (old 3.34, new 2.16 N·m), 120.8 s, μ {mu}, empty", f"E2_mu{mu}.png", res)
    fig_dominance(res)
    animation(res)


# ------------------------------------------------------------------ Gazebo camera video
def video(record=True):
    """E1 full tanks for each drive in worlds/flat_30m_camera.world: a camera sensor (5 Hz sim time) that follows the
    robot saves frames (rendering needs a display: DISPLAY/XAUTHORITY). Then one MP4, 4x speed: both camera views on
    top, both robots on one top-down lane below."""
    import shutil
    world = os.path.join(V.WS, "src/greenhouse_robot_bringup/worlds/flat_30m_camera.world")
    for dr in DRIVES if record else ():
        frames = f"/tmp/gh_frames_{dr}"; shutil.rmtree(frames, ignore_errors=True); shutil.rmtree("/tmp/gh_frames", ignore_errors=True)
        p = V.start_sim(1.0, 0.5, extra=[f"drive:={ALIAS[dr]}", f"world:={world}"]); rec = Recorder()
        from gazebo_msgs.srv import SetEntityState
        cli = rec.n.create_client(SetEntityState, "/set_entity_state"); cli.wait_for_service(timeout_sec=20)

        def follow(rc):                                  # camera 2.6 m beside and 1.4 m above the robot, looking at it
            x = rc.gt[-1][1] if rc.gt else 0.0
            q = SetEntityState.Request(); q.state.name = "follow_cam"
            q.state.pose.position.x, q.state.pose.position.y, q.state.pose.position.z = x + 0.3, -2.6, 1.4
            yaw, pitch = math.pi / 2, 0.42
            cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
            q.state.pose.orientation.w, q.state.pose.orientation.x = cy * cp, -sy * sp
            q.state.pose.orientation.y, q.state.pose.orientation.z = cy * sp, sy * cp
            cli.call_async(q)
        try:
            rec.drive(3.0, 0.0, follow); rec.clear(); t_cmd = rec.t_sim
            rec.drive(T_RUN, V_ROW, follow); t_end = rec.t_sim
            gt = np.array(rec.gt)
        finally:
            rec.close(); V.stop_sim(p)
        shutil.move("/tmp/gh_frames", frames)                  # the world's camera saves to /tmp/gh_frames
        np.savez(os.path.join(frames, "meta.npz"), t_cmd=t_cmd, t_end=t_end, tg=gt[:, 0] - t_cmd, x=gt[:, 1] - gt[0, 1], v=gt[:, 3])

    import glob
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    img, meta = {}, {}
    for dr in DRIVES:
        img[dr] = sorted(glob.glob(f"/tmp/gh_frames_{dr}/*.jpg"), key=lambda f: int(f.rsplit("-", 1)[1][:-4]))
        meta[dr] = np.load(f"/tmp/gh_frames_{dr}/meta.npz")
    fig = plt.figure(figsize=(12.8, 7.2))
    cam = {dr: fig.add_axes((0.01 + 0.5 * k, 0.33, 0.48, 0.6)) for k, dr in enumerate(DRIVES)}
    lane = fig.add_axes((0.06, 0.08, 0.9, 0.18))
    for yy in (0.4, -0.4): lane.add_patch(plt.Rectangle((0, yy - 0.2), 30, 0.4, color="#e3d9cc"))
    lane.axvline(ROW, color="0.3", ls=":"); lane.set_xlim(-0.5, 30.5); lane.set_ylim(-0.8, 0.8)
    lane.set_yticks([0.4, -0.4], ["old", "new"]); lane.set_xlabel("x [m]  (dotted: end of the 24.16 m row)")
    art = {}
    for dr, yy in (("old", 0.4), ("new", -0.4)):
        cam[dr].axis("off")
        art[dr] = (cam[dr].imshow(plt.imread(img[dr][0])), cam[dr].set_title("", fontsize=11),
                   lane.add_patch(plt.Rectangle((-0.25, yy - 0.15), 0.5, 0.3, color=COLOR[dr])))
    head = fig.text(0.5, 0.965, "", ha="center", fontsize=12)
    out = os.path.join(OUT, "motor_comparison_gazebo.mp4"); w = FFMpegWriter(fps=20, bitrate=4000)
    with w.saving(fig, out, dpi=100):
        for ts in np.arange(0, T_RUN + 0.01, 0.2):            # camera frame k is taken at sim time 0.2 (k + 1)
            for dr in DRIVES:
                m = meta[dr]; k = min(int(round((m["t_cmd"] + ts) / 0.2)) - 1, len(img[dr]) - 1)
                i = min(np.searchsorted(m["tg"], ts), len(m["tg"]) - 1)
                im, title, box = art[dr]
                im.set_data(plt.imread(img[dr][k])); box.set_x(m["x"][i] - 0.25)
                title.set_text(f"{LABEL[dr]}:  x = {m['x'][i]:5.2f} m,  v = {m['v'][i]:.3f} m/s")
            head.set_text(f"E1 full tanks (47.9 kg), command 0.2 m/s = 111.25 deg/s wheel speed.  sim time {ts:5.1f} s  (4x speed)")
            w.grab_frame()
    plt.close(); print("wrote", out)


def main():
    res = json.load(open(RES)) if os.path.exists(RES) else {}
    if "--video" in sys.argv: video(record="--compose" not in sys.argv); return
    if "--report" not in sys.argv: run_all(res)
    report(res)


if __name__ == "__main__":
    main()
