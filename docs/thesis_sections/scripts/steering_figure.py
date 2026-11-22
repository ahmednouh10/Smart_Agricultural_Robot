#!/usr/bin/env python3
"""Thesis figure of the CAD steering linkage (Section 3.3): (a) plan-view schematic at straight ahead and at a left
turn, (b) kingpin angles against nut travel with the usable stroke. Geometry: greenhouse_robot_mujoco/config/
steering_linkage.yaml via steering_linkage.Linkage; usable stroke and dead point: tools/steering_linkage/linkage_analysis.json.
    python3 docs/thesis_sections/scripts/steering_figure.py
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
WS = os.path.join(REPO, "ros2_ws")
sys.path.insert(0, os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts"))
from steering_linkage import Linkage  # noqa: E402

FIG = os.path.join(os.path.dirname(HERE), "figures")
lk = Linkage(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "steering_linkage.yaml"))
J = json.load(open(os.path.join(WS, "tools", "steering_linkage", "linkage_analysis.json")))
plt.rcParams.update({"font.family": "STIXGeneral", "mathtext.fontset": "stix", "font.size": 9, "axes.linewidth": 0.6})

q0 = lk.straight(); s0 = q0["s"]
sw = lk.sweep(s0 - 0.07, s0 + 0.07, 6001)
s = 1e3 * (np.array([q["s"] for q in sw]) - s0)
dl = np.degrees([q["delta"]["left"] for q in sw]); dr = np.degrees([q["delta"]["right"] for q in sw])
lo, hi = J["usable_nut_travel_mm"]; dead = J["coupler_crank_dead_point_mm"]
qt = lk.pose(s0 + 0.025, None)
prev = q0
for x in np.linspace(s0, s0 + 0.025, 200): prev = lk.pose(x, prev)
qt = prev

fig, (A, B) = plt.subplots(1, 2, figsize=(7.2, 3.0), gridspec_kw=dict(width_ratios=[1.2, 1.0], wspace=0.25))


def draw(ax, q, style, alpha, label=False):
    P, N, Apin, C, K = q["P"], q["N"], q["A"], q["C"], q["K"]
    kw = dict(color="0.1", lw=2.0, alpha=alpha, ls=style, solid_capstyle="round")
    ax.plot([N[1], Apin[1]], [N[0], Apin[0]], **kw)                       # coupler
    ax.plot([Apin[1], C[1]], [Apin[0], C[0]], **kw)                       # bell-crank A-P-C
    for sd in ("left", "right"):
        ax.plot([C[1], K[sd][1]], [C[0], K[sd][0]], **kw)                 # tie rods
        ax.plot([K[sd][1], lk.KP[sd][1]], [K[sd][0], lk.KP[sd][0]], **kw)  # knuckle arms
        d = q["delta"][sd]; c = lk.KP[sd]
        u = np.array([math.cos(d), math.sin(d)]) * 0.05                  # wheel heading (x forward)
        ax.plot([c[1] - u[1], c[1] + u[1]], [c[0] - u[0], c[0] + u[0]], color="#1f4e9c", lw=4.5, alpha=0.35 * alpha + 0.1,
                solid_capstyle="butt")
    if label:
        for name, p, off in (("N", N, (-0.017, 0.0)), ("A", Apin, (0.010, 0.0)), ("P", P, (0.012, -0.004)),
                             ("C", C, (-0.004, -0.016)), (r"$K_L$", K["left"], (0.004, 0.012)),
                             (r"$K_R$", K["right"], (-0.004, -0.018))):
            ax.text(p[1] + off[0], p[0] + off[1], name, fontsize=8.5, ha="center", va="center")
        for sd in ("left", "right"):
            ax.add_patch(Circle((lk.KP[sd][1], lk.KP[sd][0]), 0.006, fc="white", ec="black", lw=0.9, zorder=5))
        ax.add_patch(Circle((P[1], P[0]), 0.005, fc="white", ec="black", lw=0.9, zorder=5))
        ax.plot([N[1] - 0.04, N[1] + 0.055], [N[0], N[0]], color="0.4", lw=0.8, ls=(0, (4, 2)))   # screw axis
        ax.add_patch(plt.Rectangle((N[1] - 0.007, N[0] - 0.007), 0.014, 0.014, fc="white", ec="black", lw=0.9, zorder=5))
        ax.text(N[1] + 0.0, N[0] + 0.03, "M8 lead screw (stepper)", fontsize=7.5, ha="center", va="center")


draw(A, qt, "--", 0.45)
draw(A, q0, "-", 1.0, label=True)
A.text(lk.KP["left"][1], lk.KP["left"][0] + 0.065, "left\nkingpin", fontsize=7.5, ha="center", va="bottom")
A.text(lk.KP["right"][1], lk.KP["right"][0] + 0.065, "right\nkingpin", fontsize=7.5, ha="center", va="bottom")
A.annotate("", xy=(-0.205, 0.25), xytext=(-0.205, 0.20), arrowprops=dict(arrowstyle="-|>", lw=0.8))
A.text(-0.21, 0.225, "forward\n" + r"($+\hat{x}_B$)", fontsize=7.5, va="center", ha="left")
A.set_xlim(0.19, -0.26); A.set_ylim(0.09, 0.305); A.set_aspect("equal"); A.axis("off")
A.set_title("(a) plan view: straight (solid), nut +25 mm (dashed)", fontsize=8.5)

B.axvspan(lo, hi, fc="0.90", ec="0.7", lw=0.4, zorder=0, label="usable stroke")
B.plot(s, dl, color="#1f4e9c", lw=1.3, label=r"left kingpin $\delta_L$")
B.plot(s, dr, color="#b2182b", lw=1.3, label=r"right kingpin $\delta_R$")
B.axvline(dead, color="0.2", lw=0.8, ls=":")
B.text(dead + 0.8, 32, f"dead point\n{dead:.1f} mm", fontsize=7.5, va="top")
B.axhline(40.1, color="0.5", lw=0.5, ls="--"); B.axhline(-40.1, color="0.5", lw=0.5, ls="--")
B.set_xlim(-20, 45); B.set_ylim(-45, 50)
B.set_xlabel("nut travel from straight ahead [mm]"); B.set_ylabel(r"steer angle [$^\circ$]")
B.grid(lw=0.3, color="0.85"); B.legend(fontsize=7.5, loc="lower right", frameon=False)
B.set_title("(b) kingpin angles against nut travel", fontsize=8.5)
for e in ("pdf", "png"):
    fig.savefig(os.path.join(FIG, f"steering_linkage.{e}"), dpi=300, bbox_inches="tight")
print("written")
