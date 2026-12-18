#!/usr/bin/env python3
"""Picture of step 6b from the recordings: true path, wheel + gyro estimate, wheels alone. Writes sim_results/base_ekf/position_estimate.png"""
import json, math, os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import base_ekf_live as B
INK, MUTED, TRUE, EST, WHEEL = "#191919", "#666666", "#b5b5b5", "#257de0", "#f47230"; C = (0, 1, 2, 3); LEVER = 0.20
plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED, "axes.edgecolor": "#d0d0d0"})
fig, ax = plt.subplots(1, 3, figsize=(12.5, 4.4), sharex=True, sharey=True)
for a, (k, name) in zip(ax, (("zero", "Steering correct"), ("plus", "Steering sensors 1° wrong (+)"), ("minus", "Steering sensors 1° wrong (−)"))):
    d = f"{B.OUT}/runs/ekf_{k}/"; j = json.load(open(d + "segments.json")); z = np.load(d + "ekf.npz"); g = np.load(d + "rec.npz")["gt"]; q = g[:, 4:8]
    yaw = np.unwrap(np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)))
    P = {"true": np.c_[g[:, :3], yaw]} | {n: np.c_[z[s][:, 0], z[s][:, 2], z[s][:, 3], np.unwrap(z[s][:, 4])] for n, s in (("est", "est"), ("wheel", "odo"))}
    w = P["wheel"]; w[:, 1] += LEVER * np.cos(w[:, 3]); w[:, 2] += LEVER * np.sin(w[:, 3])      # wheel odometry is at the rear axle: move it to the robot centre
    s0, s1 = j["segs"][0]["t0"], j["segs"][2]["t1"]; end = {}
    for n, col, lw in (("true", TRUE, 7), ("wheel", WHEEL, 2), ("est", EST, 2)):
        p0 = B.pose(P[n], s0 - 1.5, s0 - 0.2, C); seg = P[n][(P[n][:, 0] >= s0) & (P[n][:, 0] <= s1 + 3)]; r = np.array([B.rel(p0, x[1:4]) for x in seg])
        a.plot(r[:, 0], 1e3 * r[:, 1], color=col, lw=lw, solid_capstyle="round", label={"true": "true path", "est": "estimate: wheels + gyro", "wheel": "wheels alone"}[n]); end[n] = r[-1]
    err = {n: 1e3 * math.hypot(*(end[n][:2] - end["true"][:2])) for n in ("est", "wheel")}
    a.set_title(name, loc="left", fontsize=11, color=INK); a.text(0.02, 0.03, f"error of the known position at the end\nwheels + gyro {err['est']:.0f} mm,  wheels alone {err['wheel']:.0f} mm", transform=a.transAxes, fontsize=9, color=INK)
    a.grid(color="#ececec", lw=0.8); a.set_axisbelow(True); [a.spines[s].set_visible(False) for s in ("top", "right")]; a.set_xlabel("driven along the row [m]"); print(k, {n: round(v, 1) for n, v in err.items()}, end["true"].round(3))
ax[0].set_ylabel("sideways [mm]"); lo, hi = ax[0].get_ylim(); ax[0].set_ylim(lo - 0.20 * (hi - lo), hi); h, l = ax[0].get_legend_handles_labels(); fig.legend([h[0], h[2], h[1]], [l[0], l[2], l[1]], loc="upper right", ncol=3, frameon=False, fontsize=10)
fig.suptitle("Where the robot thinks it is after three 1.8 m drives (simulation)", x=0.01, ha="left", fontsize=13, color=INK); fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(f"{B.OUT}/position_estimate.png", dpi=150)
