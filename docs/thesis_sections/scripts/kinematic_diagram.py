#!/usr/bin/env python3
"""Kinematic schematic of the current 4-DOF arm (thesis Fig. 3.x), drawn to scale from the URDF constants.

Reads scripts/kin_check.json (written by arm_kinematics.py) and writes figures/arm_kinematic_diagram.{pdf,png}.
(a) side elevation at q = (d, 0, 0, 0); (b) plan view at an example pose. Joint symbols follow the usual
mechanism-schematic convention: prismatic = carriage on a guide, revolute = circle (axis normal to the page) or
cylinder (axis in the page).
    python3 docs/thesis_sections/scripts/arm_kinematics.py && python3 docs/thesis_sections/scripts/kinematic_diagram.py
"""
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle, FancyArrowPatch, Polygon, Rectangle
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(os.path.dirname(HERE), "figures")
K = json.load(open(os.path.join(HERE, "kin_check.json")))

plt.rcParams.update({"font.family": "STIXGeneral", "mathtext.fontset": "stix", "font.size": 9,
                     "axes.linewidth": 0.6})
LINK = dict(color="0.15", lw=3.2, solid_capstyle="round", zorder=3)
THIN = dict(color="0.35", lw=0.7)
AXC = "#1f4e9c"          # frame axes
DIMC = "0.25"
ACC = "#b2182b"          # joint variables

ZG = K["z_ground"]
a, b0, beta0, gamma = K["a"], K["b0"], K["beta0"], K["gamma"]
p_w, p_t, p_el, p_cam = map(np.array, (K["p_w"], K["p_t"], K["p_el"], K["p_cam"]))
q_s, q_e, q_wr = map(np.array, (K["q_s"], K["q_e"], K["q_wr"]))
p_lift = q_s - np.array([0.11071, 0.000176, 0.011537])   # lift joint origin (shoulder origin minus its offset)


def arrow(ax, p0, p1, color, lw=0.9, ms=7, style="-|>", **kw):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=ms, color=color, lw=lw, shrinkA=0, shrinkB=0, **kw))


def frame(ax, o, ex, ey, lx, ly, L=0.07, name=None, off=(-0.03, -0.03)):
    o = np.asarray(o)
    for e, lab in ((ex, lx), (ey, ly)):
        e = np.asarray(e) / np.linalg.norm(e)
        arrow(ax, o, o + L * e, AXC, lw=1.0)
        ax.text(*(o + (L + 0.018) * e), lab, color=AXC, ha="center", va="center", fontsize=8.5)
    if name: ax.text(o[0] + off[0], o[1] + off[1], name, color=AXC, ha="center", va="center", fontsize=9)


def dim(ax, p0, p1, text, off, rot=None, fs=8):
    """Dimension line between p0 and p1, shifted by the vector off."""
    p0, p1, off = np.asarray(p0), np.asarray(p1), np.asarray(off)
    for p in (p0, p1): ax.plot(*zip(p, p + off * 1.15), color=DIMC, lw=0.4)
    arrow(ax, p0 + off, p1 + off, DIMC, lw=0.5, ms=5, style="<|-|>")
    m = (p0 + p1) / 2 + off
    d = p1 - p0
    ang = math.degrees(math.atan2(d[1], d[0])) if rot is None else rot
    if ang > 90: ang -= 180
    if ang < -90: ang += 180
    n = np.array([-d[1], d[0]]) / (np.linalg.norm(d) + 1e-12)
    if np.dot(n, off) < 0: n = -n
    ax.text(*(m + 0.022 * n), text, rotation=ang, ha="center", va="center", fontsize=fs, color=DIMC,
            bbox=dict(fc="white", ec="none", pad=0.4))


def rev_normal(ax, c, r=0.016):        # revolute joint, axis normal to the page
    ax.add_patch(Circle(c, r, fc="white", ec="black", lw=1.0, zorder=5))
    ax.add_patch(Circle(c, r * 0.25, fc="black", ec="black", zorder=6))


def rev_inplane(ax, c, direction, length=0.05, width=0.022):   # revolute joint, axis in the page (cylinder)
    d = np.asarray(direction, float); d /= np.linalg.norm(d); n = np.array([-d[1], d[0]])
    c = np.asarray(c)
    pts = [c - d * length / 2 - n * width / 2, c + d * length / 2 - n * width / 2,
           c + d * length / 2 + n * width / 2, c - d * length / 2 + n * width / 2]
    ax.add_patch(Polygon(pts, closed=True, fc="white", ec="black", lw=1.0, zorder=5))
    ax.plot(*zip(c - d * length * 1.2, c + d * length * 1.2), color="black", lw=0.6, ls=(0, (6, 2, 1, 2)), zorder=6)


def angle_arc(ax, c, r, a0, a1, label, lr=None, color=ACC, fs=9):
    t0, t1 = sorted((a0, a1))
    ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=math.degrees(t0), theta2=math.degrees(t1), color=color, lw=0.8))
    tip = a1
    p = np.asarray(c) + r * np.array([math.cos(tip), math.sin(tip)])
    tang = np.array([-math.sin(tip), math.cos(tip)]) * (1 if a1 > a0 else -1)
    arrow(ax, p - 0.004 * tang, p, color, lw=0.8, ms=6)
    m = (a0 + a1) / 2; lr = lr or r + 0.022
    ax.text(c[0] + lr * math.cos(m), c[1] + lr * math.sin(m), label, color=color, ha="center", va="center", fontsize=fs)


fig, (A, B) = plt.subplots(1, 2, figsize=(7.2, 3.9), gridspec_kw=dict(width_ratios=[1.12, 1.0], wspace=0.06))

# ================================================================ (a) side elevation, x-z, q = (d, 0, 0, 0)
d = 0.20
X = lambda p3: p3[0]
Zg = lambda p3, add=0.0: p3[2] + ZG + add
# ground, wheels, chassis (context, light)
A.plot([-0.36, 0.86], [0, 0], color="black", lw=0.8)
for xg in np.arange(-0.36, 0.86, 0.03): A.plot([xg, xg - 0.02], [0, -0.02], color="0.4", lw=0.4)
for xw in (-0.20, 0.19):
    A.add_patch(Circle((xw, 0.103), 0.103, fc="0.93", ec="0.55", lw=0.7))
    A.add_patch(Circle((xw, 0.103), 0.008, fc="0.55", ec="none"))
A.add_patch(Rectangle((-0.33, 0.135), 0.64, 0.17, fc="0.95", ec="0.6", lw=0.7, hatch="////", zorder=1))
A.text(-0.30, 0.29, "chassis", fontsize=7.5, color="0.4", va="top")
# lift guide (column) and carriage
xl = p_lift[0]
A.plot([xl, xl], [0.305, 1.016], color="0.3", lw=1.0)
A.plot([xl - 0.012, xl - 0.012], [0.305, 1.016], color="0.3", lw=0.5)
A.plot([xl + 0.012, xl + 0.012], [0.305, 1.016], color="0.3", lw=0.5)
zc = p_lift[2] + ZG + d
A.add_patch(Rectangle((xl - 0.028, zc - 0.03), 0.056, 0.06, fc="white", ec="black", lw=1.0, zorder=5))
A.plot([xl - 0.028, xl + 0.028], [zc - 0.03, zc + 0.03], color="black", lw=0.5, zorder=6)
A.plot([xl - 0.028, xl + 0.028], [zc + 0.03, zc - 0.03], color="black", lw=0.5, zorder=6)
# d dimension (prismatic variable): from the lower stop to the carriage
z_stop = p_lift[2] + ZG
A.plot([xl - 0.06, xl - 0.02], [z_stop, z_stop], color=ACC, lw=0.6, ls="--")
arrow(A, (xl - 0.045, z_stop), (xl - 0.045, zc), ACC, lw=0.9, ms=7)
A.text(xl - 0.062, (z_stop + zc) / 2, r"$d$", color=ACC, ha="right", va="center", fontsize=10)
A.text(xl - 0.035, 1.03, "lift guide", fontsize=7.5, ha="center", color="0.3")
# joints
S3 = q_s + [0, 0, d]; E3 = q_e + [0, 0, d]; W3 = q_wr + [0, 0, d]
T3 = W3 + np.array([[math.cos(gamma), -math.sin(gamma), 0], [math.sin(gamma), math.cos(gamma), 0], [0, 0, 1]]) @ p_t
C3 = W3 + np.array([[math.cos(gamma), -math.sin(gamma), 0], [math.sin(gamma), math.cos(gamma), 0], [0, 0, 1]]) @ p_cam
S, E, W, T, C = [(X(p), Zg(p)) for p in (S3, E3, W3, T3, C3)]
A.plot([xl + 0.028, S[0]], [zc, S[1]], **LINK)
A.plot([S[0], E[0]], [S[1], E[1]], **LINK)
A.plot([E[0], E[0]], [E[1], W[1] + 0.012], **LINK)
A.plot([E[0], W[0]], [W[1] + 0.012, W[1] + 0.012], **LINK)
A.plot([W[0], W[0]], [W[1] + 0.012, W[1]], **LINK)
# shear (wrist -> TCP), camera
A.add_patch(Polygon([(W[0], W[1] + 0.012), (T[0] + 0.012, T[1] + 0.003), (T[0] + 0.012, T[1] - 0.003), (W[0], W[1] - 0.012)],
                    closed=True, fc="0.75", ec="0.15", lw=0.8, zorder=3))
A.add_patch(Rectangle((C[0] - 0.012, C[1] - 0.012), 0.024, 0.024, fc="#d9e6f5", ec="0.15", lw=0.7, zorder=4))
A.text(C[0], C[1] + 0.03, "D405", fontsize=7.5, ha="center")
rev_inplane(A, S, (0, 1)); rev_inplane(A, E, (0, 1))
rev_normal(A, W, 0.017)
A.plot(*T, marker="o", ms=3.5, color=ACC, zorder=7)
# frames
frame(A, (0, ZG), (1, 0), (0, 1), r"$\hat{x}_B$", r"$\hat{z}_B$", L=0.08, name=r"$\{B\}$", off=(-0.045, -0.03))
frame(A, T, (0, -1), (1, 0), r"$\hat{x}_T$", r"$\hat{z}_T$", L=0.06, name=r"$\{T\}$", off=(0.065, -0.045))
# pitch variable
angle_arc(A, W, 0.055, 0.0, -0.55, r"$q_4$", lr=0.075)
# dimensions
dim(A, S, (E[0], S[1]), f"{1000 * a:.1f}", (0, 0.10))
dim(A, (E[0], S[1]), (W[0], S[1]), f"{1000 * p_w[0]:.1f}", (0, 0.10))
xh = T[0] + 0.11
dim(A, (xh, 0), (xh, T[1]), "", (0.0, 0.0))
A.text(xh - 0.015, 0.30, rf"$h_\mathrm{{TCP}}$ = {K['tcp_ground_min']:.3f}–{K['tcp_ground_max']:.3f} m" + "\n" + r"($q_4=0$, $d$ = 0–0.42 m)",
       fontsize=7.5, ha="right", va="center", color=DIMC, bbox=dict(fc="white", ec="none", pad=0.5))
A.text(S[0] + 0.02, S[1] + 0.055, r"$q_1$", color=ACC, fontsize=10)
A.text(E[0] + 0.02, E[1] + 0.055, r"$q_2$", color=ACC, fontsize=10)
A.text(W[0] - 0.035, W[1] - 0.05, r"$\hat{\omega}_4\perp$ page", fontsize=7.5, ha="center", va="top")
A.text(T[0] - 0.01, T[1] + 0.03, "TCP", fontsize=7.5, ha="center", color=ACC)
A.set_xlim(-0.37, 0.87); A.set_ylim(-0.04, 1.08); A.set_aspect("equal"); A.axis("off")
A.set_title(r"(a) side elevation, $q=(d,0,0,0)$", fontsize=9)

# ================================================================ (b) plan view, x-y, example pose
q1, q2 = math.radians(40), math.radians(-75)
Rz = lambda t: np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
s = np.array(K["s_xy"]); Lp = p_lift[:2]
e = s + Rz(q1) @ p_el[:2]
w = e + Rz(q1 + q2) @ p_w[:2]
psi = q1 + q2 + gamma
wr = Rz(psi)
off = w + wr @ [0, p_t[1]]
tcp = w + wr @ p_t[:2]
hdg = np.array([math.cos(psi), math.sin(psi)])
B.plot([Lp[0], s[0]], [Lp[1], s[1]], **LINK)
B.plot(*zip(s, e), **LINK)
B.plot(*zip(e, w), **LINK)
B.plot(*zip(w, off), color="0.15", lw=2.0, solid_capstyle="round", zorder=3)
B.add_patch(Polygon([off + wr @ [0.0, 0.012], off + wr @ [0.0, -0.012], tcp + wr @ [0.01, 0]], closed=True,
                    fc="0.75", ec="0.15", lw=0.8, zorder=3))
B.add_patch(Rectangle((Lp[0] - 0.022, Lp[1] - 0.022), 0.044, 0.044, fc="white", ec="black", lw=1.0, zorder=5))
B.plot([Lp[0] - 0.022, Lp[0] + 0.022], [Lp[1] - 0.022, Lp[1] + 0.022], color="black", lw=0.5, zorder=6)
B.plot([Lp[0] - 0.022, Lp[0] + 0.022], [Lp[1] + 0.022, Lp[1] - 0.022], color="black", lw=0.5, zorder=6)
rev_normal(B, s); rev_normal(B, e)
rev_inplane(B, w, wr @ [0, 1], length=0.04, width=0.02)
B.plot(*tcp, marker="o", ms=3.5, color=ACC, zorder=7)
# composite link b (elbow -> TCP) and reference lines
B.plot(*zip(e, tcp), color=ACC, lw=0.9, ls="--", zorder=4)
B.plot(*zip(e, e + 0.12 * np.array([math.cos(q1), math.sin(q1)])), **THIN, ls=":")
B.plot(*zip(e, e + 0.30 * np.array([math.cos(q1 + q2), math.sin(q1 + q2)])), **THIN, ls=":")
B.plot(*zip(s, s + [0.12, 0]), **THIN, ls=":")
arrow(B, tcp, tcp + 0.08 * hdg, "#2b7a2b", lw=1.1)
B.text(*(tcp + 0.10 * hdg + [0.03, 0.0]), r"$\hat{z}_T$", color="#2b7a2b", fontsize=9, ha="center", va="center")
# angles
angle_arc(B, s, 0.065, 0.0, q1, r"$q_1$", lr=0.085)
angle_arc(B, e, 0.055, q1, q1 + q2, r"$q_2$", lr=0.075)
bm = q1 + q2 + beta0 / 2
angle_arc(B, e, 0.25, q1 + q2, q1 + q2 + beta0, "", lr=0.27)
B.text(*(e + 0.275 * np.array([math.cos(q1 + q2 + 0.08), math.sin(q1 + q2 + 0.08)])), r"$\beta$", color=ACC, fontsize=9,
       ha="center", va="center")
# labels and dimensions
dim(B, s, e, f"{1000 * a:.1f}", -0.05 * np.array([-math.sin(q1), math.cos(q1)]) * -1)
mid = (e + tcp) / 2; nrm = np.array([-math.sin(q1 + q2 + beta0), math.cos(q1 + q2 + beta0)])
B.text(*(e + 0.38 * (tcp - e) - 0.04 * nrm), r"$b(q_4)$", color=ACC, fontsize=9, ha="center", va="center")
B.text(Lp[0], Lp[1] + 0.035, "lift", fontsize=7.5, ha="center", va="bottom")
B.text(s[0] + 0.005, s[1] - 0.03, "shoulder", fontsize=7.5, ha="center", va="top")
B.text(e[0], e[1] + 0.03, "elbow", fontsize=7.5, ha="center", va="bottom")
B.text(w[0] + 0.035, w[1] + 0.012, "wrist pitch", fontsize=7.5, ha="left", va="bottom")
B.text(tcp[0] - 0.02, tcp[1] - 0.012, "TCP", fontsize=7.5, color=ACC, ha="right", va="top")
frame(B, (-0.04, -0.30), (1, 0), (0, 1), r"$\hat{x}_B$", r"$\hat{y}_B$", L=0.06)
B.text(-0.04, -0.33, r"$\{B\}$ axes", fontsize=7.5, color=AXC, ha="left", va="top")
B.text(0.12, -0.37, rf"$\psi=q_1+q_2+\gamma$, $\gamma={math.degrees(gamma):.2f}^\circ$" + "\n"
       + rf"$\varphi=q_2+\beta$, $b(0)={1000 * b0:.1f}$ mm, $\beta(0)={math.degrees(beta0):.2f}^\circ$",
       fontsize=7.5, va="bottom")
B.set_xlim(-0.08, 0.72); B.set_ylim(-0.39, 0.42); B.set_aspect("equal"); B.axis("off")
B.set_title(r"(b) plan view, $q_1=40^\circ$, $q_2=-75^\circ$, $q_4=0$", fontsize=9)
fig.text(0.5, 0.015, "Dimensions in mm, drawn to scale from the URDF.", ha="center", fontsize=7.5, color="0.3")

for ext_ in ("pdf", "png"):
    fig.savefig(os.path.join(FIG, f"arm_kinematic_diagram.{ext_}"), dpi=300, bbox_inches="tight")
print("written", os.path.join(FIG, "arm_kinematic_diagram.{pdf,png}"))
