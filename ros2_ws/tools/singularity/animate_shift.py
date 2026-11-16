#!/usr/bin/env python3
"""Animation: the same cut (target 18) with the base as planned vs shifted along the row. Top view of the arm, the straight 30 mm
approach at the Pilz limits, the velocity ellipse, and the elbow acceleration the approach demands vs the joint limit.
All motion from the analytic IK (tools/arm_ik.py); shift dx from sim_results/singularity/results.json.
Output: sim_results/singularity/shift_animation.{gif,mp4}"""
import json, math, os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter, FFMpegWriter
from matplotlib.patches import Ellipse, Rectangle, Circle
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
sys.argv = sys.argv[:1]
import manip as M
ik, TG, OUT = M.ik, M.TG, M.OUT
R = json.load(open(os.path.join(OUT, "results.json")))
K = 18; t = TG[K]; DX = {d["i"]: d for d in R["approach_fixes"]}[K]["dx"]
VMAX, AMAX = M.CART["max_trans_vel"], M.CART["max_trans_acc"]; EL_AMAX = float(M.AMAX[2])
BF = M.BF_BL; SH = ik.shoulder_xy


def approach(dx):
    """Joint path of the straight approach, triangular/trapezoidal Pilz profile; elbow acceleration by finite differences."""
    P = np.array(t["pre"]) - BF - [dx, 0, 0]; C = np.array(t["cut"]) - BF - [dx, 0, 0]; L = float(np.linalg.norm(C - P))
    ta = VMAX / AMAX; v = VMAX
    if AMAX * ta * ta > L: ta = math.sqrt(L / AMAX); v = AMAX * ta; tc = 0.0
    else: tc = (L - AMAX * ta * ta) / v
    T = 2 * ta + tc; ts = np.linspace(0, T, 160); Q = []; seed = np.array(t["q_pre"])
    for tt in ts:
        if tt < ta: s = 0.5 * AMAX * tt * tt
        elif tt < ta + tc: s = 0.5 * AMAX * ta * ta + v * (tt - ta)
        else: u = T - tt; s = L - 0.5 * AMAX * u * u
        sol = ik.best(P + (C - P) * s / L, t["pitch"], seed=seed, branch=t["branch"]); seed = sol["q"]; Q.append(seed)
    Q = np.array(Q); qd = np.gradient(Q[:, 2], ts); qdd = np.gradient(qd, ts)
    return ts, Q, np.abs(qdd) / EL_AMAX


def chain_xy(q, dx):
    """Planar points in the world (base at x = dx): shoulder, elbow, wrist axis, TCP."""
    Rz = lambda a: np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    off = BF[:2] + [dx, 0]; s = SH + off; e = s + Rz(q[1]) @ ik.p_el[:2]; w = e + Rz(q[1] + q[2]) @ ik.p_w[:2]
    p, _ = ik.fk(q); return s, e, w, p[:2] + off


CASES = [("As planned: arm almost stretched", 0.0), (f"Base shifted {DX:+.2f} m along the row", DX)]
DATA = [approach(dx) for _, dx in CASES]
N_DRIVE, N_APP, N_HOLD = 40, 110, 30; NF = N_DRIVE + N_APP + N_HOLD
fig = plt.figure(figsize=(11, 6.8)); gs = fig.add_gridspec(2, 2, height_ratios=[2.3, 1], hspace=0.38)
axt = [fig.add_subplot(gs[0, k]) for k in range(2)]; axb = [fig.add_subplot(gs[1, k]) for k in range(2)]
stems = [o for o in M.SCENE if o["type"] == "cylinder"]; cut = np.array(t["cut"][:2]); pre = np.array(t["pre"][:2])
art = []
for k, (title, dx) in enumerate(CASES):
    ax = axt[k]; ax.set_title(title, fontsize=10, fontweight="bold", color="#D55E00" if k == 0 else "#009E73")
    for o in stems: ax.add_patch(Circle(o["pos"][:2], 0.012, color="#2e6b1f", zorder=2))
    ax.plot(*cut, "r*", ms=11, zorder=6); ax.plot([pre[0], cut[0]], [pre[1], cut[1]], ":", color="grey", lw=1)
    body = Rectangle((-0.30, -0.245), 0.60, 0.49, fc="#d9d9d9", ec="k", lw=0.8, zorder=1); ax.add_patch(body)
    reach = Circle((0, 0), ik.a + M.b_len(t["pitch"]), fill=False, ls="--", lw=0.8, ec="#999")
    best = Circle((0, 0), math.hypot(ik.a, M.b_len(t["pitch"])), fill=False, ls=":", lw=0.8, ec="#0072B2"); ax.add_patch(reach); ax.add_patch(best)
    l1, = ax.plot([], [], "-", color="#0072B2", lw=5, solid_capstyle="round", zorder=4)
    l2, = ax.plot([], [], "-", color="#56B4E9", lw=4, solid_capstyle="round", zorder=4)
    l3, = ax.plot([], [], "-", color="#E69F00", lw=3, zorder=4); jts, = ax.plot([], [], "ko", ms=5, zorder=5)
    ell = Ellipse((0, 0), 0.01, 0.01, fill=False, ec="#CC79A7", lw=1.6, zorder=6); ax.add_patch(ell)
    rl, = ax.plot([], [], "--", color="#CC79A7", lw=0.8, zorder=3)
    txt = ax.text(0.02, 0.03, "", transform=ax.transAxes, fontsize=8.5, va="bottom", bbox=dict(fc="w", ec="#ccc", alpha=0.9))
    ax.set_xlim(-0.35, 0.95); ax.set_ylim(-0.30, 0.62); ax.set_aspect("equal"); ax.set_xlabel("x along the row [m]"); ax.set_ylabel("y across the aisle [m]")
    ts, Q, acc = DATA[k]; b = axb[k]
    b.axhline(1.0, color="k", ls="--", lw=1); b.text(ts[-1], 1.04, "elbow acceleration limit", ha="right", fontsize=7.5)
    b.plot(ts, acc, color="#ddd", lw=1); live, = b.plot([], [], color="#D55E00" if acc.max() > 1 else "#009E73", lw=2)
    b.set_xlim(0, ts[-1]); b.set_ylim(0, max(3.2, acc.max() * 1.1)); b.set_xlabel("time in the 30 mm approach [s]")
    b.set_ylabel("elbow acceleration\n[× limit]")
    b.text(0.01, 0.95, f"peak demand {acc.max():.2f}× the limit  →  " + ("NOT feasible: the planner rejects it" if acc.max() > 1 else "feasible"),
           transform=b.transAxes, va="top", fontsize=8.5, fontweight="bold", color="#D55E00" if acc.max() > 1 else "#009E73",
           bbox=dict(fc="w", ec="none", alpha=0.85))
    art.append(dict(body=body, reach=reach, best=best, l1=l1, l2=l2, l3=l3, jts=jts, ell=ell, rl=rl, txt=txt, live=live))
fig.suptitle(f"Why shifting the base fixes the straight approach (target {K}, required pitch {math.degrees(t['pitch']):+.0f}°)",
             fontsize=11.5, fontweight="bold")
fig.text(0.5, 0.005, "blue rings: dashed = maximum reach (singular, arm straight), dotted = best reach (elbow 90°).  "
         "Pink ellipse: how easily the tool can move in each direction (short axis = weak direction).", ha="center", fontsize=8)


def pose_at(k, f):
    ts, Q, acc = DATA[k]; dx = CASES[k][1]
    if f < N_DRIVE:
        base = dx * (f / (N_DRIVE - 1)) if k == 1 else 0.0; i = 0
    else:
        base = dx; i = min(len(ts) - 1, int((f - N_DRIVE) / (N_APP - 1) * (len(ts) - 1)))
    # before the base arrives, the arm holds its pre-cut pose relative to the base
    return base, Q[i], i


def update(f):
    for k in range(2):
        a = art[k]; base, q, i = pose_at(k, f); ts, Q, acc = DATA[k]
        a["body"].set_x(-0.30 + base); s, e, w, p = chain_xy(q, base)
        a["reach"].center = tuple(s); a["best"].center = tuple(s)
        a["l1"].set_data([s[0], e[0]], [s[1], e[1]]); a["l2"].set_data([e[0], w[0]], [e[1], w[1]]); a["l3"].set_data([w[0], p[0]], [w[1], p[1]])
        a["jts"].set_data([s[0], e[0], w[0]], [s[1], e[1], w[1]])
        S, U = M.ellipse_axes(M.J2(q)); kk = 0.35
        a["ell"].set_center(tuple(p)); a["ell"].width = 2 * kk * S[0]; a["ell"].height = 2 * kk * S[1]
        a["ell"].angle = math.degrees(math.atan2(U[1, 0], U[0, 0])); a["rl"].set_data([s[0], p[0]], [s[1], p[1]])
        sp = abs(M.sin_phi(q)); r = float(np.linalg.norm(p - s))
        a["txt"].set_text(f"reach r = {r:.3f} m\nelbow |sin φ| = {sp:.2f}\nradial gain = {ik.a * M.b_len(q[3]) * sp / r:.3f} m/rad")
        a["live"].set_data(ts[:i + 1] if f >= N_DRIVE else [], acc[:i + 1] if f >= N_DRIVE else [])
    return []


anim = FuncAnimation(fig, update, frames=NF, interval=60, blit=False)
fig.subplots_adjust(left=0.07, right=0.98, top=0.90, bottom=0.10, wspace=0.18)
gif = os.path.join(OUT, "shift_animation.gif"); anim.save(gif, writer=PillowWriter(fps=16), dpi=80)
try:
    anim.save(os.path.join(OUT, "shift_animation.mp4"), writer=FFMpegWriter(fps=16, bitrate=1800), dpi=110)
except Exception as ex:
    print("mp4 skipped:", ex)
print("wrote", gif, "frames", NF, "| peak demand as planned %.2f, shifted %.2f" % (DATA[0][2].max(), DATA[1][2].max()))
