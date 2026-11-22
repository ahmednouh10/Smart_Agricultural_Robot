"""Figures of the MuJoCo base validation (called by analyse.py). Academic style: serif, SI units, no titles,
Okabe-Ito colours, vector PDF + PNG 300 dpi."""
import os, math
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

OI = dict(blue="#0072B2", orange="#E69F00", green="#009E73", red="#D55E00", purple="#CC79A7", sky="#56B4E9", grey="#666666", black="#000000")
TANK_C = {"empty": OI["blue"], "full": OI["red"]}
plt.rcParams.update({"font.family": "serif", "font.size": 9, "axes.labelsize": 9, "legend.fontsize": 7.5, "xtick.labelsize": 8,
                     "ytick.labelsize": 8, "axes.grid": True, "grid.alpha": 0.3, "lines.linewidth": 1.2, "figure.dpi": 100,
                     "savefig.dpi": 300, "pdf.fonttype": 42, "axes.spines.top": False, "axes.spines.right": False})


def save(fig, res, name):
    d = os.path.join(res, "figures"); os.makedirs(d, exist_ok=True)
    for ext in ("pdf", "png"): fig.savefig(os.path.join(d, f"{name}.{ext}"), bbox_inches="tight")
    plt.close(fig)


def make(F, R, res):
    import analyse as A
    # 1. speed steps
    fig, axs = plt.subplots(1, 2, figsize=(6.6, 2.5), layout="constrained", sharey=False)
    for ax, segs in zip(axs, (("step_fwd_0p2", "step_rev_0p2"), ("step_fwd_0p3", "step_rev_0p3"))):
        for tk in ("empty", "full"):
            for seg, ls in zip(segs, ("-", "--")):
                t, v, vc = F["steps"][(tk, seg)]
                ax.plot(t, v * np.sign(vc), ls, color=TANK_C[tk], label=f"{tk}, {'forward' if vc > 0 else 'reverse'}")
        vc = abs(F["steps"][("empty", segs[0])][2]); tt = np.linspace(0, 4, 400)
        ax.plot(tt, np.minimum(vc, A.A_MODEL * tt), ":", color=OI["black"], label=r"reference ramp, $a$ = 0.4 m/s$^2$")
        ax.set_xlim(0, 3); ax.set_xlabel("time from step [s]"); ax.set_ylabel(r"$|v|$ rear axle [m/s]")
    axs[0].legend(loc="lower right"); save(fig, res, "fig_speed_step")

    # 2. motor operating points on the SG775 line
    fig, ax = plt.subplots(figsize=(3.4, 2.7), layout="constrained")
    rpm = np.linspace(0, A.W0 * 60 / 2 / math.pi, 100)
    ax.plot(rpm, A.motor_line(rpm * 2 * math.pi / 60), color=OI["black"], label="SG775 line (12 V)")
    ax.axhline(0.8 * A.T_STALL, color=OI["grey"], ls=":", label="80 % of stall")
    ax.plot([63], [A.T_RATED], "s", mfc="none", color=OI["black"], label="rated point (2.79 N m, 63 rpm)")
    for tk, mk in (("empty", "o"), ("full", "^")):
        op = F["op"][tk]; m = (np.abs(op["rpm"]) > 2) & (np.sign(op["Tm"]) == np.sign(op["rpm"]))
        ax.plot(np.abs(op["rpm"][m]), np.abs(op["Tm"][m]), ".", ms=1.5, color=TANK_C[tk], alpha=0.35, rasterized=True)
        mod = R["model"][tk]; w = 2 * 0.2 / A.R_W * 60 / 2 / math.pi
        for key in ("T_flat", "T_climb", "T_start"):
            ax.plot([w], [mod[key] / (A.N_FD * A.ETA)], "x", color=TANK_C[tk], ms=6)
        ax.plot([], [], ".", color=TANK_C[tk], label=f"MuJoCo, {tk} (50 ms means)")
    ax.plot([], [], "x", color=OI["grey"], label="math model: flat, climb, 5° start")
    ax.set_xlabel("motor output speed [rpm]"); ax.set_ylabel("motor output torque [N m]"); ax.set_xlim(0, 90); ax.set_ylim(0, 12)
    ax.legend(loc="upper right", fontsize=6.5); save(fig, res, "fig_motor_operating_points")

    # 3. ramp time series: climb, hold, hill start
    fig, axs = plt.subplots(3, 1, figsize=(6.6, 4.6), layout="constrained", sharex=True)
    for tk in ("empty", "full"):
        r = F["ramp"][tk]; t0 = r.seg["climb"]["t0"]; w = r.win(t0, r.seg["ramp_stop"]["t1"]); t = r.t[w] - t0
        axs[0].plot(t, r.v[w], color=TANK_C[tk], label=tk)
        axs[1].plot(t, A.movmean(r.axle, 50)[w], color=TANK_C[tk])
        axs[2].plot(t, A.movmean(r.Nr, 50)[w], color=TANK_C[tk])
        mod = R["model"][tk]
        axs[1].axhline(mod["T_climb"], color=TANK_C[tk], ls=":", lw=0.9); axs[1].axhline(mod["T_start"], color=TANK_C[tk], ls="--", lw=0.9)
        axs[2].axhline(mod["N_r_ramp"], color=TANK_C[tk], ls=":", lw=0.9)
        for s in ("ramp_hold", "hill_start"): axs[0].axvline(r.seg[s]["t0"] - t0, color=TANK_C[tk], lw=0.6, alpha=0.5)
    axs[0].set_ylabel("speed [m/s]"); axs[1].set_ylabel("axle torque [N m]"); axs[2].set_ylabel(r"$N_r$ [N]"); axs[2].set_xlabel("time from climb command [s]")
    axs[1].plot([], [], "k:", lw=0.9, label="model, steady climb"); axs[1].plot([], [], "k--", lw=0.9, label="model, 5° start (a = 0.4)")
    axs[0].legend(loc="lower left", ncol=2); axs[1].legend(loc="upper left", ncol=2); save(fig, res, "fig_ramp_climb")

    # 4. turn radius
    fig, ax = plt.subplots(figsize=(3.4, 3.0), layout="constrained")
    rr = np.linspace(0, 5, 10); ax.plot(rr, rr, "k-", lw=0.8, label="measured = commanded"); ax.fill_between(rr, 0.9 * rr, 1.1 * rr, color=OI["grey"], alpha=0.15, label="±10 %")
    for tk, mk in (("full", "^"), ("empty", "o")):
        T = R["runs"][f"steer_{tk}"]["turns"]
        for d, v in T.items():
            d = int(d)
            if abs(d) > 20: continue
            for dirn, fill in (("fwd", True), ("rev", False)):
                c = OI["green"] if d > 0 else OI["purple"]
                ax.plot(v[dirn]["R_cmd"], v[dirn]["R_gt"], mk, color=c, mfc=c if fill else "none", ms=4)
    for lab, c in (("left", OI["green"]), ("right", OI["purple"])): ax.plot([], [], "s", color=c, label=f"{lab} turns")
    ax.plot([], [], "^", color=OI["grey"], label="full (filled fwd, open rev)"); ax.plot([], [], "o", color=OI["grey"], label="empty")
    ax.set_xlabel(r"commanded radius $L/\tan\delta$ [m]"); ax.set_ylabel("measured radius, rear axle [m]"); ax.legend(fontsize=6.5)
    ax.set_xlim(0, 5); ax.set_ylim(0, 5); ax.set_aspect("equal"); save(fig, res, "fig_turn_radius")

    # 5. Ackermann error of the linkage
    fig, ax = plt.subplots(figsize=(3.4, 2.5), layout="constrained")
    a = R["ackermann_analytic"]; inner = np.array(a["inner_deg"]); err = np.array(a["err_deg"]); side = np.array(a["side"])
    for s, c, lab in ((1, OI["green"], "left turns (analytic)"), (-1, OI["purple"], "right turns (analytic)")):
        m = side == s; o = np.argsort(inner[m]); ax.plot(inner[m][o], err[m][o], color=c, label=lab)
    for tk, mk in (("full", "^"), ("empty", "o")):
        for d, v in R["runs"][f"steer_{tk}"]["turns"].items():
            c = OI["green"] if int(d) > 0 else OI["purple"]
            ax.plot(v["fwd"]["inner_deg"], v["fwd"]["ack_err_deg"], mk, color=c, mfc="none", ms=4)
    ax.plot([], [], "o", mfc="none", color=OI["grey"], label="MuJoCo steady turns")
    ax.axhspan(-1, 1, color=OI["grey"], alpha=0.12); ax.axvline(20, color=OI["grey"], ls=":", lw=0.8)
    ax.set_xlabel(r"inner wheel angle $\delta_i$ [°]"); ax.set_ylabel(r"$\delta_o - \delta_{o,\mathrm{ideal}}$ [°]"); ax.legend(fontsize=6.5)
    save(fig, res, "fig_ackermann_error")

    # 6. steering steps: single-track angle, nut vs rebuilt reference, stepper torque (full tanks)
    S = F["steer"]["full"]; r = S["r"]
    fig, axs = plt.subplots(3, 1, figsize=(6.6, 4.8), layout="constrained", sharex=True)
    for d, c in ((20, OI["green"]), (-20, OI["purple"]), (-30, OI["red"]), (30, OI["orange"])):
        sg = r.seg[f"turn_fwd_{d:+d}"]; w = r.win(sg["t0"] - 0.2, sg["t0"] + 3.0); t = r.t[w] - sg["t0"]
        axs[0].plot(t, np.degrees(S["db"][w]), color=c, label=f"command {d:+d}°")
        axs[1].plot(t, 1e3 * r.nut[w], color=c); axs[1].plot(t, 1e3 * S["sr"][w], ":", color=OI["black"], lw=0.9)
        m_a = r.lkj["nut_armature"]; acc = np.gradient(A.movmean(r.nutv, 5), r.t)
        Ts = np.abs(m_a * acc / A.K_TR + (r.nutF - m_a * acc) / (A.K_TR * A.STM["efficiency"]))
        axs[2].plot(t, Ts[w], color=c)
    axs[1].axhline(R["runs"]["steer_full"]["dead_point"]["dead_mm"], color=OI["red"], ls="--", lw=0.8, label="coupler–crank dead point")
    axs[1].plot([], [], "k:", lw=0.9, label="trapezoidal reference (rebuilt)")
    axs[2].axhline(0.5 * A.STM["torque"], color=OI["grey"], ls="--", lw=0.8, label="50 % of holding torque")
    axs[0].set_ylabel(r"single-track $\delta$ [°]"); axs[1].set_ylabel("nut position [mm]"); axs[2].set_ylabel("stepper torque [N m]")
    axs[2].set_xlabel("time from steering command [s]"); axs[0].legend(ncol=4, fontsize=6.5, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False); axs[1].legend(fontsize=6.5, loc="center right"); axs[2].legend(fontsize=6.5)
    save(fig, res, "fig_steering_step")

    # 7. odometry vs ground truth, turn sequence (full)
    fig, ax = plt.subplots(figsize=(3.4, 3.0), layout="constrained")
    for tk, c in (("full", OI["red"]), ("empty", OI["blue"])):
        r = F["steer"][tk]["r"]; t0 = r.seg["pre_+5"]["t0"]; t1 = r.seg["stop_b_-30"]["t1"]; w = r.win(t0, t1)
        i0 = np.argmax(w); g = r.p_rear[w, :2] - r.p_rear[i0, :2]; o = r.od_xy[w] - r.od_xy[i0]
        cg, sg_ = math.cos(-r.yaw[i0]), math.sin(-r.yaw[i0]); co, so = math.cos(-r.od_yaw[i0]), math.sin(-r.od_yaw[i0])
        g = g @ np.array([[cg, sg_], [-sg_, cg]]); o = o @ np.array([[co, so], [-so, co]])
        ax.plot(g[:, 0], g[:, 1], color=c, label=f"ground truth, {tk}"); ax.plot(o[:, 0], o[:, 1], "--", color=c, lw=0.9, label=f"/odom, {tk}")
    ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.legend(fontsize=6.5)
    save(fig, res, "fig_odometry_turns")
