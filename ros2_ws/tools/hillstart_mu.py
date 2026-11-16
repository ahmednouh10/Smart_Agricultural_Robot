#!/usr/bin/env python3
"""Hill start on the real 5 deg ramp (worlds/ramp_5deg.world), new drive (2 x 36GP-555), full tanks, for two friction
coefficients. The robot drives up to x = 6.5 m (on the ramp), stops 4 s (inspection station), then restarts uphill
from rest. Records speed, wheel speed, slip, wheel torque and rear normal force; plots both mu side by side.

Run in a sourced shell (ROS 2 + workspace + /usr/share/gazebo/setup.sh):
    python3 tools/hillstart_mu.py            # simulate (headless) + plot
    python3 tools/hillstart_mu.py --plot     # plot only, from sim_results/hillstart/*.npz
"""
import math, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as V

MUS = (0.4, 0.15)
OUT = os.path.join(V.WS, "sim_results", "hillstart"); os.makedirs(OUT, exist_ok=True)
R, N, ETA, SLOPE = 0.103, 5.0, 0.85, 5.0          # wheel radius, new drive ratio, efficiency, ramp angle
X_STOP = 6.5                                       # stop position on the ramp (ramp: x = 3 .. 11 m)


def run(mu):
    from ament_index_python.packages import get_package_share_directory
    world = os.path.join(get_package_share_directory("greenhouse_robot_bringup"), "worlds", "ramp_5deg.world")
    p = V.start_sim(1.0, mu, extra=["drive:=twin_36gp555", f"world:={world}"])   # SUPERSEDED study (twin 36GP-555)
    P = V.Probe()
    try:
        P.spin(2.0, v=0.0); P.clear()
        end = time.time() + 90
        while time.time() < end and not (P.gt and P.gt[-1][1].pose.pose.position.x >= X_STOP):
            P.spin(0.2, v=0.2)                     # approach and start of the climb
        P.spin(4.0, v=0.0)                         # inspection stop on the slope
        t_restart = P.now()
        P.spin(20.0, v=0.2)                        # restart uphill from rest
        t, el = P.joint("rear_left_wheel_joint", "effort"); _, er = P.joint("rear_right_wheel_joint", "effort")
        _, wl = P.joint("rear_left_wheel_joint", "velocity"); _, wr = P.joint("rear_right_wheel_joint", "velocity")
        tg = np.array([s for s, _ in P.gt])
        xg = np.array([m.pose.pose.position.x for _, m in P.gt])
        vg = np.array([math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.z) * np.sign(m.twist.twist.linear.x) for _, m in P.gt])
        tn, nl = P.normal("rear_left", SLOPE); tn2, nr = P.normal("rear_right", SLOPE)
        k = min(len(tn), len(nl), len(nr)); tn, nl, nr = tn[:k], nl[:k], nr[:k]
        np.savez(os.path.join(OUT, f"hillstart_mu{mu}.npz"), t=t, el=el, er=er, wl=wl, wr=wr, tg=tg, xg=xg, vg=vg,
                 tn=tn, nl=nl, nr=nr, t_restart=t_restart)
    finally:
        P.close(); V.stop_sim(p)


def plot():
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(5, 2, figsize=(13, 13), sharex="col", sharey="row")
    summary = []
    for c, mu in enumerate(MUS):
        d = np.load(os.path.join(OUT, f"hillstart_mu{mu}.npz"))
        t0 = float(d["t_restart"])
        t = d["t"] - t0; tg = d["tg"] - t0; tn = d["tn"] - t0
        fs = 1 / np.median(np.diff(d["t"])); fsg = 1 / np.median(np.diff(d["tg"])); fsn = 1 / np.median(np.diff(d["tn"]))
        vw = V.lowpass(0.5 * (d["wl"] + d["wr"]) * R, fs, 2.0)               # wheel speed x r
        v = V.lowpass(d["vg"], fsg, 2.0); v_on_t = np.interp(t, tg, v)
        slip = np.where(np.abs(vw) > 0.02, (vw - v_on_t) / np.maximum(np.abs(vw), 1e-6), 0.0)
        torque = V.lowpass(d["el"], fs, 2.0)
        motor = V.lowpass((d["el"] + d["er"]) / (N * ETA), fs, 2.0)
        n_rear = V.lowpass(d["nl"] + d["nr"], fsn, 2.0)
        a = ax[:, c]
        a[0].plot(tg, d["xg"], "k"); a[0].axhline(3.0, color="0.6", ls=":", lw=1)
        a[1].plot(tg, v, "k", label="true speed"); a[1].plot(t, vw, color="C0", label="wheel speed × r")
        a[2].plot(t, np.clip(slip, -0.2, 1.05), color="C3")
        a[3].plot(t, torque, color="C0", label="rear-left wheel torque"); a[3].plot(t, motor, color="0.5", ls="--", label="motor torque (both)")
        a[4].plot(tn, n_rear, color="C0")
        for ai in a:
            ai.axvline(0, color="0.3", lw=0.8, ls="--"); ai.grid(lw=0.3)
        a[0].set_title(f"μ = {mu}", fontsize=13, fontweight="bold")
        after = (t > 1.0) & (t < 19.0); after_g = (tg > 0) & (tg < 19.5)
        x_gain = float(d["xg"][after_g][-1] - d["xg"][after_g][0]) if after_g.any() else 0.0
        summary.append((mu, float(np.mean(v_on_t[after])), float(np.mean(vw[after])), float(np.mean(np.clip(slip[after], 0, 1))), x_gain))
        a[0].text(0.02, 0.9, f"after restart: +{x_gain:.2f} m in 19 s\nmean slip {100*summary[-1][3]:.0f} %",
                  transform=a[0].transAxes, fontsize=9, va="top", bbox=dict(fc="w", ec="0.7"))
    ax[0, 0].set_ylabel("position x [m]\n(ramp from x = 3 m)"); ax[1, 0].set_ylabel("speed [m/s]")
    ax[2, 0].set_ylabel("slip ratio [-]\n(ωr − v)/ωr"); ax[3, 0].set_ylabel("torque [N·m]"); ax[4, 0].set_ylabel("rear normal force [N]")
    ax[1, 0].legend(fontsize=8); ax[3, 0].legend(fontsize=8)
    for a in ax[-1]: a.set_xlabel("time from restart on the slope [s]  (dashed line = restart)")
    fig.suptitle("Hill start on a 5° ramp, full tanks, new drive (2 × 36GP-555, 5:1): stop at x = 6.5 m, restart uphill", fontsize=12)
    plt.tight_layout(rect=(0, 0, 1, 0.97))
    out = os.path.join(OUT, "hillstart_mu0.4_vs_mu0.15.png"); plt.savefig(out, dpi=110); plt.close()
    print(out)
    for mu, v, vw, s, x in summary:
        print(f"mu {mu}: true speed {v:.3f} m/s, wheel speed x r {vw:.3f} m/s, mean slip {100*s:.0f} %, gain {x:+.2f} m in 19 s")


if __name__ == "__main__":
    if "--plot" not in sys.argv:
        for mu in MUS:
            print(f"== hill start, full tanks, mu {mu}", flush=True); run(mu)
    plot()
