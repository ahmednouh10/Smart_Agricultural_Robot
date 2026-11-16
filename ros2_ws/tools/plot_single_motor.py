#!/usr/bin/env python3
"""Figures F1-F12 and the results table of the single-motor drive validation (VALIDATION.md).

    python3 tools/plot_single_motor.py

Reads sim_results/single_motor/results.json + *.npz (tools/validate_single_motor.py) and the predictions of
tools/single_motor_model.py. Writes sim_results/single_motor/figures/F*.png (300 dpi) + .pdf (vector) and
sim_results/single_motor/results_table.md. A figure whose data are missing is skipped with a message.
Style: Okabe-Ito colour-blind-safe palette, SI units, model = lines, simulation = markers / thin lines, no titles
(captions are in VALIDATION.md). System matplotlib (3.5.1) on purpose: do not upgrade it (ROS 2 Humble uses it).
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt          # noqa: E402
import numpy as np                       # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import single_motor_model as S           # noqa: E402
import traction_model as TM              # noqa: E402

OUT = os.path.join(S.WS, "sim_results", "single_motor"); FIG = os.path.join(OUT, "figures"); os.makedirs(FIG, exist_ok=True)
RES = json.load(open(os.path.join(OUT, "results.json"))) if os.path.exists(os.path.join(OUT, "results.json")) else {}
M = S.motor(); n, eta, r = S.P["n"], S.P["eta"], S.P["r"]
OI = dict(black="#000000", orange="#E69F00", sky="#56B4E9", green="#009E73", yellow="#F0E442", blue="#0072B2",
          red="#D55E00", purple="#CC79A7")
FILL_C = {0: OI["blue"], 1: OI["red"], 0.5: OI["green"]}
FILL_L = {0: "empty", 1: "full tanks", 0.5: "half full"}
plt.rcParams.update({"font.size": 9, "axes.labelsize": 9, "legend.fontsize": 7.5, "xtick.labelsize": 8, "ytick.labelsize": 8,
                     "axes.grid": True, "grid.alpha": 0.3, "grid.linewidth": 0.5, "lines.linewidth": 1.4,
                     "axes.spines.top": False, "axes.spines.right": False, "savefig.dpi": 300, "figure.dpi": 100,
                     "pdf.fonttype": 42})
W1, W2 = 3.5, 7.2                         # single / double column width [in]


def npz(name):
    f = os.path.join(OUT, f"{name}.npz")
    return dict(np.load(f)) if os.path.exists(f) else None


def lp(t, y, fc=2.0):
    from scipy.signal import butter, filtfilt
    if len(t) < 20: return y
    fs = 1.0 / np.median(np.diff(t)); b, a = butter(2, min(0.99, fc / (fs / 2))); return filtfilt(b, a, y)


def save(fig, name):
    fig.savefig(os.path.join(FIG, f"{name}.png"), dpi=300); fig.savefig(os.path.join(FIG, f"{name}.pdf")); plt.close(fig)
    print("saved", name)


def panel(ax, k):
    ax.text(-0.14, 1.02, f"({k})", transform=ax.transAxes, fontweight="bold", va="bottom")


def figure(fn):
    def run():
        try: fn()
        except Exception as e: print(f"skipped {fn.__name__}: {e!r}")
    return run


def rel(t, D):
    """Time from the start of the drive command."""
    return t - float(D["t_cmd"])


# ---------------------------------------------------------------- F1 required motor torque vs slope
@figure
def F1():
    th = np.linspace(0, 6, 61)
    fig, ax = plt.subplots(figsize=(W1, 2.8), constrained_layout=True)
    for fill in (0, 0.5, 1):
        ax.plot(th, [S.motor_torque(fill, t) for t in th], color=FILL_C[fill], label=f"{FILL_L[fill]}, steady")
        ax.plot(th, [S.motor_torque(fill, t, S.P["a"]) for t in th], color=FILL_C[fill], ls="--", label=f"{FILL_L[fill]}, a = 0.4 m/s²")
    for fill in (0, 1):
        for tilt, key in ((0.0, f"T123_fill{fill}_flat"), (5.0, f"T123_fill{fill}_slope")):
            s = RES.get(key)
            if not s: continue
            ax.plot(tilt, s["axle_steady"] / (n * eta), "o", mfc="white", mec=FILL_C[fill], ms=5, clip_on=False, zorder=5)
            if "axle_accel_mean" in s:
                ax.plot(tilt, s["axle_accel_mean"] / (n * eta), "s", mfc="white", mec=FILL_C[fill], ms=5, clip_on=False, zorder=5)
    ax.axhline(M["T_rated"], color=OI["black"], lw=0.9, ls=":"); ax.text(3.6, M["T_rated"] - 0.38, f"SG775 rated {M['T_rated']} N·m", fontsize=7)
    ax.axhline(0.8 * M["T_stall"], color=OI["black"], lw=0.9, ls="-."); ax.text(3.6, 0.8 * M["T_stall"] + 0.12, "80 % of stall (estimate)", fontsize=7)
    ax.plot([], [], "o", mfc="white", mec="0.3", label="Gazebo, steady"); ax.plot([], [], "s", mfc="white", mec="0.3", label="Gazebo, start (mean)")
    ax.set_xlabel("slope θ [°]"); ax.set_ylabel("motor torque T_m [N·m]"); ax.set_xlim(0, 6); ax.set_ylim(0, 9.5)
    ax.legend(ncol=2, loc="lower right", fontsize=6, frameon=True, framealpha=0.9, edgecolor="none")
    save(fig, "F1_required_torque")


# ---------------------------------------------------------------- F2 motor map
@figure
def F2():
    rpm = lambda w: np.asarray(w) * 30 / math.pi
    w = np.linspace(0, M["w0"], 100); w_v = S.motor_speed()
    fig, ax = plt.subplots(figsize=(W1, 3.7), constrained_layout=True)
    T_alt = M["T_rated"] / (1 - (63 * math.pi / 30) / M["w0"])          # line through the no-load and rated points
    ax.fill_between(rpm(w), M["T_stall"] * (1 - w / M["w0"]), T_alt * (1 - w / M["w0"]), color="0.85", lw=0, label="stall-torque estimate range")
    ax.plot(rpm(w), M["T_stall"] * (1 - w / M["w0"]), color=OI["black"], label="SG775 torque-speed line, 12 V")
    ax.plot(63, M["T_rated"], "D", color=OI["black"], ms=5, label="rated point (store data)")
    ax.axhline(M["T_rated"], color=OI["black"], lw=0.8, ls=":", label="rated torque 2.79 N·m")
    ax.axhline(0.8 * M["T_stall"], color=OI["black"], lw=0.8, ls="-.", label="80 % of stall (estimate)")
    ax.axvline(rpm(w_v), color="0.5", lw=0.8, ls="--"); ax.text(rpm(w_v) + 1, 0.3, "0.2 m/s", fontsize=7, color="0.3")
    for fill in (0, 1):
        c = FILL_C[fill]
        ax.plot(rpm(w_v), S.motor_torque(fill), "x", color=c, ms=6)
        ax.plot(rpm(w_v), S.motor_torque(fill, 5.0), "x", color=c, ms=6)
        ax.plot([0, rpm(w_v)], [S.motor_torque(fill, 5.0, 0.4)] * 2, color=c, lw=2.2, alpha=0.5, solid_capstyle="butt")
        f, sl = RES.get(f"T7_fill{fill}_mu0.4_flat"), RES.get(f"T7_fill{fill}_mu0.4_slope")
        if f: ax.plot(rpm(f["wm_steady"]), f["Tm_steady"], "o", mfc="white", mec=c, ms=6)
        if sl: ax.plot(rpm(sl["wm_steady"]), sl["Tm_steady"], "^", mfc="white", mec=c, ms=6)
        D = npz(f"T7_fill{fill}_mu0.4_slope")
        if D is not None:
            t = D["t"]; Tm = lp(t, (D["tau_l"] + D["tau_r"]) / (n * eta), 5.0); wm = 0.5 * (D["w_l"] + D["w_r"]) * n
            k = np.argmax(np.where(t > float(D["t_cmd"]), np.abs(Tm), 0)); ax.plot(rpm(wm[k]), Tm[k], "*", mfc="white", mec=c, ms=9)
    for fill in (0, 1): ax.plot([], [], "s", color=FILL_C[fill], ms=5, label=FILL_L[fill])
    ax.plot([], [], "x", color="0.3", label="model: flat / 5° steady (Eq. 5)")
    ax.plot([], [], color="0.3", lw=2.2, alpha=0.5, label="model: 5° start, a = 0.4 m/s²")
    ax.plot([], [], "o", mfc="white", mec="0.3", label="Gazebo: flat cruise"); ax.plot([], [], "^", mfc="white", mec="0.3", label="Gazebo: 5° climb")
    ax.plot([], [], "*", mfc="white", mec="0.3", ms=8, label="Gazebo: 5° start, peak")
    ax.set_xlabel("motor speed [rpm]"); ax.set_ylabel("motor torque [N·m]"); ax.set_xlim(0, 90); ax.set_ylim(0, 12.5)
    ax.legend(fontsize=6, loc="upper center", bbox_to_anchor=(0.5, -0.17), ncol=2, frameon=False)
    save(fig, "F2_motor_map")


# ---------------------------------------------------------------- F3-F5 paper test E1 (T5)
def e1_prediction(t):
    a = S.P["a"]; tr = S.P["V"] / a
    v = np.where(t < 0, 0, np.where(t < tr, a * t, S.P["V"])); x = np.where(t < 0, 0, np.where(t < tr, 0.5 * a * t ** 2, S.P["V"] * (t - tr / 2)))
    return x, v


@figure
def F3():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.5), constrained_layout=True)
    for fill in (0, 1):
        D = npz(f"T5_fill{fill}_mu0.4")
        if D is None: continue
        tg = rel(D["tg"], D)
        ax[0].plot(tg, D["x"], color=FILL_C[fill], lw=1.0, label=f"Gazebo, {FILL_L[fill]}")
        ax[1].plot(tg, D["v"], color=FILL_C[fill], lw=0.4, alpha=0.5); ax[1].plot(tg, lp(D["tg"], D["v"], 1.0), color=FILL_C[fill], lw=1.2, label=f"Gazebo, {FILL_L[fill]}")
    t = np.linspace(-1, 121, 2000); x, v = e1_prediction(t)
    ax[0].plot(t, x, color=OI["black"], ls="--", lw=1, label="model"); ax[1].plot(t, v, color=OI["black"], ls="--", lw=1, label="model")
    ax[0].set_ylabel("displacement x [m]"); ax[1].set_ylabel("speed v [m/s]"); ax[1].set_ylim(0, 0.26)
    for a, k in zip(ax, "ab"): a.set_xlabel("time [s]"); a.set_xlim(0, 122); a.legend(frameon=False); panel(a, k)
    save(fig, "F3_E1_displacement_speed")


@figure
def F4():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.5), constrained_layout=True)
    for fill in (0, 1):
        D = npz(f"T5_fill{fill}_mu0.4")
        if D is None: continue
        t = rel(D["t"], D)
        ax[0].plot(t, D["tau_l"], color=FILL_C[fill], lw=0.3, alpha=0.4); ax[0].plot(t, lp(D["t"], D["tau_l"], 1.0), color=FILL_C[fill], label=f"Gazebo, {FILL_L[fill]}")
        ax[0].axhline(S.axle_torque(fill) / 2, color=FILL_C[fill], ls="--", lw=0.9)
        ax[1].plot(t, np.degrees(D["w_l"]), color=FILL_C[fill], lw=0.8, label=f"Gazebo, {FILL_L[fill]}")
    ax[0].plot([], [], color="0.3", ls="--", label="model T_axle / 2 (Eq. 5)")
    ax[1].axhline(math.degrees(2 * S.P["V"] / (2 * r)), color=OI["black"], ls="--", lw=0.9, label="2V/d = 111.25 °/s")
    ax[0].set_ylabel("rear-left wheel torque [N·m]"); ax[1].set_ylabel("rear-left wheel speed [°/s]"); ax[0].set_ylim(0, 4.5); ax[1].set_ylim(0, 140)
    for a, k in zip(ax, "ab"): a.set_xlabel("time [s]"); a.set_xlim(0, 122); a.legend(frameon=False, loc="lower right"); panel(a, k)
    save(fig, "F4_E1_wheel_torque_speed")


@figure
def F5():
    fig, ax = plt.subplots(figsize=(W1, 2.4), constrained_layout=True)
    for fill in (0, 1):
        D = npz(f"T5_fill{fill}_mu0.4")
        if D is None: continue
        t = rel(D["tn"], D)
        ax.plot(t, D["N_rear_left"], color=FILL_C[fill], lw=0.3, alpha=0.4); ax.plot(t, lp(D["tn"], D["N_rear_left"], 1.0), color=FILL_C[fill], label=f"Gazebo, {FILL_L[fill]}")
        ax.axhline(S.axle_loads(fill)[1] / 2, color=FILL_C[fill], ls="--", lw=0.9)
    ax.plot([], [], color="0.3", ls="--", label="model N_r / 2 (Eq. 6)")
    ax.set_xlabel("time [s]"); ax.set_ylabel("normal force, rear-left wheel [N]"); ax.set_xlim(0, 122); ax.legend(frameon=False, fontsize=6.5)
    save(fig, "F5_E1_normal_force")


# ---------------------------------------------------------------- F6 paper test E2 (T6)
@figure
def F6():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.5), constrained_layout=True)
    cols = {0.5: OI["blue"], 0.4: OI["green"], 0.3: OI["orange"]}; ls = {0.5: "-", 0.4: "--", 0.3: ":"}
    for mu in (0.5, 0.4, 0.3):
        D = npz(f"T6_fill0_mu{mu}")
        if D is None: continue
        tg = rel(D["tg"], D)
        ax[0].plot(tg, D["x"], color=cols[mu], ls=ls[mu], label=f"Gazebo, μ = {mu}"); ax[1].plot(tg, lp(D["tg"], D["v"], 1.0), color=cols[mu], ls=ls[mu], label=f"Gazebo, μ = {mu}")
    t, x, v = S.constant_torque_run(0, M["T_rated"], M, x_stop=22.0)
    ax[0].plot(t, x, color=OI["black"], lw=0.9, label="model (any μ)"); ax[1].plot(t, v, color=OI["black"], lw=0.9, label="model (any μ)")
    ax[0].set_ylabel("displacement x [m]"); ax[1].set_ylabel("speed v [m/s]")
    for a, k in zip(ax, "ab"): a.set_xlabel("time [s]"); a.legend(frameon=False, loc="lower right"); panel(a, k)
    save(fig, "F6_E2_constant_torque")


# ---------------------------------------------------------------- F7 / F8 traction limit (T4)
def thresh(fill, suf=""):
    from validate_single_motor import MU_SWEEP
    ok, failed = None, False
    for mu in sorted(MU_SWEEP, reverse=True):
        s = RES.get(f"T4_fill{fill}_mu{mu:.2f}{suf}")
        if s is None: continue
        if not s["climbs"]: failed = True; break
        ok = mu
    return ok if failed else None          # only a threshold once a lower mu has been seen to fail


@figure
def F7():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.5), constrained_layout=True)
    thr = thresh(0)
    mus = [0.40] + ([round(thr, 2), round(thr - 0.02, 2)] if thr else []) + [0.10]
    cols = [OI["blue"], OI["green"], OI["orange"], OI["red"]]
    for mu, c in zip(mus, cols):
        D = npz(f"T4_fill0_mu{mu:.2f}")
        if D is None: continue
        t = rel(D["t"], D); vw = 0.5 * (D["w_l"] + D["w_r"]) * r; vg = np.interp(D["t"], D["tg"], lp(D["tg"], D["v"], 5.0))
        s = np.where(vw > 0.02, (vw - vg) / np.maximum(vw, 1e-6), 0.0); m = t >= 0
        ax[0].plot(t[m], lp(D["t"][m], s[m], 3.0), color=c, label=f"μ = {mu:.2f}")
        tg = rel(D["tg"], D); x0 = np.interp(0.0, tg, D["x"]); ax[1].plot(tg[tg >= 0], D["x"][tg >= 0] - x0, color=c, label=f"μ = {mu:.2f}")
    ax[0].set_ylabel("slip ratio s = (ωr − v)/(ωr)"); ax[0].set_ylim(-0.05, 1.05); ax[1].set_ylabel("distance up the 5° slope [m]")
    for a, k in zip(ax, "ab"): a.set_xlabel("time from start command [s]"); a.legend(frameon=False); panel(a, k)
    save(fig, "F7_slip_vs_time")


@figure
def F8():
    from validate_single_motor import MU_SWEEP
    fig, ax = plt.subplots(figsize=(W1, 2.7), constrained_layout=True)
    for fill in (0, 1):
        mus = [mu for mu in MU_SWEEP if f"T4_fill{fill}_mu{mu:.2f}" in RES]
        d = [RES[f"T4_fill{fill}_mu{mu:.2f}"]["climbed"] for mu in mus]
        ax.plot(mus, d, "o-", color=FILL_C[fill], ms=4, label=f"Gazebo, {FILL_L[fill]}")
        p = S.mu_needed(fill, 5.0, S.P["a"])
        ax.axvline(p["traction_only"], color=FILL_C[fill], ls="--", lw=0.9); ax.axvline(p["design"], color=FILL_C[fill], ls=":", lw=0.9)
    ax.plot([], [], color="0.3", ls="--", label="model, traction-only μ_min"); ax.plot([], [], color="0.3", ls=":", label="model, design μ_min")
    ax.set_xlabel("tyre–soil friction μ"); ax.set_ylabel("distance climbed in 10 s [m]")
    ax.legend(frameon=True, framealpha=0.95, edgecolor="none", fontsize=6.5, loc="center right")
    save(fig, "F8_distance_vs_mu")


# ---------------------------------------------------------------- F9 normal forces, model vs simulation
@figure
def F9():
    pts = []
    for fill in (0, 1):
        f, s = RES.get(f"T123_fill{fill}_flat"), RES.get(f"T123_fill{fill}_slope")
        if f: pts += [(S.axle_loads(fill)[1], f["Nr_before"], "o", fill), (S.axle_loads(fill)[0], f["Nf_before"], "v", fill)]
        if s:
            pts += [(S.axle_loads(fill, 5.0)[1], s["Nr_before"], "s", fill)]
            if "Nr_accel_mean" in s: pts += [(S.axle_loads(fill, 5.0, s["a_meas"])[1], s["Nr_accel_mean"], "^", fill)]
    fig, ax = plt.subplots(figsize=(W1, 3.0), constrained_layout=True)
    lim = [80, 420]; xx = np.array(lim)
    ax.plot(xx, xx, color=OI["black"], lw=0.8); ax.fill_between(xx, 0.9 * xx, 1.1 * xx, color="0.9", lw=0, label="±10 %")
    for p, q, mk, fill in pts: ax.plot(p, q, mk, mfc="white", mec=FILL_C[fill], ms=6)
    for mk, lab in (("o", "rear axle, flat, static"), ("v", "front axle, flat, static"), ("s", "rear axle, 5°, static"), ("^", "rear axle, 5° start (measured a)")):
        ax.plot([], [], mk, mfc="white", mec="0.3", label=lab)
    for fill in (0, 1): ax.plot([], [], "s", color=FILL_C[fill], ms=5, label=FILL_L[fill])
    ax.set_xlim(lim); ax.set_ylim(lim); ax.set_aspect("equal"); ax.set_xlabel("model, Eq. 6 [N]"); ax.set_ylabel("Gazebo [N]")
    ax.legend(frameon=False, fontsize=6.3, loc="upper left")
    save(fig, "F9_normal_forces_parity")


# ---------------------------------------------------------------- F10 unequal grip (T8)
@figure
def F10():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.5), constrained_layout=True, sharey=True)
    for a, ml, k in zip(ax, (0.15, 0.10), "ab"):
        D = npz(f"T8_fill1_muL{ml}_slope")
        if D is None: continue
        t = rel(D["t"], D); tg = rel(D["tg"], D); m = t >= -0.5
        a.plot(t[m], lp(D["t"][m], D["w_l"][m] * r, 3.0), color=OI["red"], label=f"rear-left wheel ωr (μ = {ml})")
        a.plot(t[m], lp(D["t"][m], D["w_r"][m] * r, 3.0), color=OI["blue"], label="rear-right wheel ωr (μ = 0.5)")
        g = tg >= -0.5; a.plot(tg[g], lp(D["tg"][g], D["v"][g], 3.0), color=OI["black"], ls="--", label="robot speed (ground truth)")
        u = S.unequal_grip(1, 5.0, ml)
        a.text(0.02, 0.97, f"available 2μN = {u['F_avail']:.0f} N\nneeded: traction-only {u['need_traction']:.0f} N, design {u['need_design']:.0f} N",
               transform=a.transAxes, fontsize=6.5, va="top")
        a.set_xlabel("time from start command [s]"); a.set_ylim(-0.03, 0.5)
        a.legend(frameon=False, fontsize=6.3, loc="upper right", bbox_to_anchor=(1.0, 0.76)); panel(a, k)
    ax[0].set_ylabel("speed [m/s]")
    save(fig, "F10_unequal_grip")


# ---------------------------------------------------------------- F11 sensitivity
@figure
def F11():
    crr = np.linspace(0.05, 0.15, 51); base = S.P["C_rr"]
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.5), constrained_layout=True, sharey=False)
    for e, ls in ((0.75, ":"), (0.85, "-"), (0.95, "--")):
        cont, peak = [], []
        for c in crr:
            S.P["C_rr"] = c
            cont.append(S.motor_torque(1, 0.0, 0.0, eta=e)); peak.append(S.motor_torque(1, 5.0, 0.4, eta=e))
        S.P["C_rr"] = base
        ax[0].plot(crr, cont, color=OI["blue"], ls=ls, label=f"η = {e}"); ax[1].plot(crr, peak, color=OI["red"], ls=ls, label=f"η = {e}")
    ax[0].axhline(M["T_rated"], color=OI["black"], lw=0.8, ls="-."); ax[0].text(0.051, M["T_rated"] + 0.05, "SG775 rated", fontsize=7)
    ax[1].axhline(0.8 * M["T_stall"], color=OI["black"], lw=0.8, ls="-."); ax[1].text(0.051, 0.8 * M["T_stall"] + 0.1, "80 % of stall (estimate)", fontsize=7)
    for a in ax: a.axvline(base, color="0.5", lw=0.7)
    ax[0].set_ylabel("continuous: full, flat [N·m]"); ax[1].set_ylabel("peak: full, 5° start [N·m]")
    for a, k in zip(ax, "ab"): a.set_xlabel("rolling resistance C_rr"); a.legend(frameon=False, fontsize=6.5); panel(a, k)
    save(fig, "F11_sensitivity")


# ---------------------------------------------------------------- F12 numerical checks
@figure
def F12():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.5), constrained_layout=True)
    runs = [("T123_fill1_slope", "1 ms (reference)", OI["black"], "-"), ("C1_fill1_step0.5ms", "0.5 ms", OI["orange"], "--"),
            ("C2_fill1_rep1", "1 ms, repeat 1", OI["sky"], ":"), ("C2_fill1_rep2", "1 ms, repeat 2", OI["green"], ":")]
    for key, lab, c, ls in runs:
        D = npz(key)
        if D is None: continue
        t = rel(D["t"], D); m = (t > -0.5) & (t < 6)
        ax[0].plot(t[m], lp(D["t"][m], (D["tau_l"] + D["tau_r"])[m], 5.0), color=c, ls=ls, label=lab)
        tn = rel(D["tn"], D); mn = (tn > -0.5) & (tn < 6)
        ax[1].plot(tn[mn], lp(D["tn"][mn], (D["N_rear_left"] + D["N_rear_right"])[mn], 5.0), color=c, ls=ls, label=lab)
    ax[0].set_ylabel("rear axle torque [N·m]"); ax[1].set_ylabel("rear normal force N_r [N]")
    for a, k in zip(ax, "ab"): a.set_xlabel("time from start command [s]"); a.legend(frameon=False, fontsize=6.5); panel(a, k)
    save(fig, "F12_numerical_checks")


# ---------------------------------------------------------------- traction criteria (T9-T11)
def dp_curve(D, fc=2.0):
    """Drawbar test signals while pulling and still moving (v > 0.05): pull, slip, speed, NTR, TE."""
    t = D["t"]; dp = np.interp(t, D["tp"], D["dp"], left=0.0); vg = np.interp(t, D["tg"], lp(D["tg"], D["v"], fc))
    ww = lp(t, 0.5 * (D["w_l"] + D["w_r"]), fc); vw = ww * r; axle = lp(t, D["tau_l"] + D["tau_r"], fc)
    sl = np.where(vw > 0.02, (vw - vg) / np.maximum(vw, 1e-6), 0.0)
    m = (t > float(D["t_pull"])) & (t < D["tp"][-1] - 0.15) & (vg > 0.05) & (dp > 0)      # pulling, before the release
    te = dp * vg / np.maximum(axle * ww, 1e-6)
    return dict(dp=dp[m], s=sl[m], v=vg[m], te=te[m], axle=axle[m])


MU_C = {0.3: OI["orange"], 0.4: OI["green"], 0.5: OI["blue"]}


@figure
def F13():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.7), constrained_layout=True)
    for fill, ls in ((0, "-"), (1, "--")):
        for mu in (0.3, 0.4, 0.5):
            D = npz(f"T9_fill{fill}_mu{mu}")
            if D is None: continue
            c = dp_curve(D); ax[0].plot(c["s"], c["dp"], color=MU_C[mu], ls=ls, lw=1.2)
            ax[0].axhline(TM.dp_max_coulomb(fill, mu)["traction_only"], color=MU_C[mu], ls=ls, lw=0.6, alpha=0.7)
        D = npz(f"T9_fill{fill}_mu0.5")
        if D is not None:
            tn = D["tn"]; Nr = lp(tn, D["N_rear_left"] + D["N_rear_right"], 2.0); dpn = np.interp(tn, D["tp"], D["dp"], left=0.0)
            mv = (tn > float(D["t_pull"])) & (tn < D["tp"][-1] - 0.15) & (np.interp(tn, D["tg"], D["v"]) > 0.1) & (dpn > 2)
            ax[1].plot(dpn[mv][::20], Nr[mv][::20], "o", mfc="white", mec=FILL_C[fill], ms=3, label=f"Gazebo, {FILL_L[fill]}")
            x = np.linspace(0, dpn[mv].max(), 10); ax[1].plot(x, [TM.axle_loads_dp(fill, v)[1] for v in x], color=FILL_C[fill], lw=1, label=f"model, {FILL_L[fill]}")
    for mu in (0.3, 0.4, 0.5): ax[0].plot([], [], color=MU_C[mu], label=f"μ = {mu}")
    ax[0].plot([], [], color="0.3", ls="-", label="empty"); ax[0].plot([], [], color="0.3", ls="--", label="full tanks")
    ax[0].plot([], [], color="0.3", lw=0.6, label="model DP_max (traction-only)")
    ax[0].set_xlabel("travel reduction (slip) s"); ax[0].set_ylabel("drawbar pull DP [N]"); ax[0].set_xlim(-0.02, 0.6)
    ax[0].legend(frameon=False, fontsize=6, loc="lower right", ncol=2)
    ax[1].set_xlabel("drawbar pull DP [N]"); ax[1].set_ylabel("rear axle normal force N_r [N]"); ax[1].legend(frameon=False, fontsize=6.5)
    for a, k in zip(ax, "ab"): panel(a, k)
    save(fig, "F13_drawbar_pull_coulomb")


@figure
def F14():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.6), constrained_layout=True)
    sv = np.linspace(0, 0.6, 200)
    for fill, ls in ((0, "-"), (1, "--")):
        D = npz(f"T9_fill{fill}_mu0.4")
        if D is not None:
            c = dp_curve(D); W = S.case(fill)[0] * S.g
            ax[0].plot(c["s"], c["dp"] / W, color=OI["green"], ls=ls, label=f"Gazebo stick/slide μ 0.4, {FILL_L[fill]}")
            ok = c["dp"] > 3; ax[1].plot(c["dp"][ok] / W, c["te"][ok], color=OI["green"], ls=ls, label=f"Gazebo μ 0.4, {FILL_L[fill]}")
        W = S.case(fill)[0] * S.g; dpb = TM.brixius_robot_dp(fill, TM.CI_REF, sv)
        ax[0].plot(sv, dpb / W, color=OI["black"], ls=ls, label=f"Brixius, CI 600 kPa, {FILL_L[fill]}")
        w = TM.wheel_loads(fill); br = TM.brixius(w["rear"], TM.CI_REF, sv)
        te_b = np.where(br["GTR"] > 0, (dpb / (2 * w["rear"])) / br["GTR"] * (1 - sv), np.nan)   # TE = (NT/GT)(1 - s)
        ax[1].plot(dpb / W, te_b, color=OI["black"], ls=ls, label=f"Brixius, {FILL_L[fill]}")
    ax[0].set_xlabel("travel reduction (slip) s"); ax[0].set_ylabel("net traction ratio DP / W"); ax[0].set_xlim(-0.02, 0.6)
    ax[1].set_xlabel("net traction ratio DP / W"); ax[1].set_ylabel("tractive efficiency TE"); ax[1].set_ylim(0, 1); ax[1].set_xlim(0, 0.6)
    for a, k in zip(ax, "ab"): a.legend(frameon=False, fontsize=6); panel(a, k)
    save(fig, "F14_ntr_te")


@figure
def F15():
    fig, ax = plt.subplots(1, 2, figsize=(W2, 2.6), constrained_layout=True, sharey=True)
    sv = np.linspace(0, 0.6, 200)
    for a, fill, k in zip(ax, (0, 1), "ab"):
        for mu in (0.3, 0.4):
            for key, ls, lab in ((f"T10_dp_fill{fill}_mu{mu}", "-", "gradual slip"), (f"T9_fill{fill}_mu{mu}", ":", "stick/slide")):
                D = npz(key)
                if D is None: continue
                c = dp_curve(D); a.plot(c["s"], c["dp"], color=MU_C[mu], ls=ls, label=f"Gazebo {lab}, μ {mu}")
        a.plot(sv, TM.brixius_robot_dp(fill, TM.CI_REF, sv), color=OI["black"], lw=1.2, label="Brixius, CI 600 kPa")
        a.set_xlabel("travel reduction (slip) s"); a.set_xlim(-0.02, 0.6); a.set_title(FILL_L[fill], fontsize=8); a.legend(frameon=False, fontsize=6); panel(a, k)
    ax[0].set_ylabel("drawbar pull DP [N]")
    save(fig, "F15_gradual_slip_vs_brixius")


@figure
def F16():
    fig, ax = plt.subplots(figsize=(W1, 3.5), constrained_layout=True)
    for fill in (0, 1):
        D = npz(f"T9_sg775_fill{fill}_mu0.4")
        if D is not None:
            c = dp_curve(D); ax.plot(c["dp"], c["v"], color=FILL_C[fill], lw=1.0, label=f"Gazebo SG775, {FILL_L[fill]}")
        x = np.linspace(0, 160, 200); ax.plot(x, [TM.speed_at_dp(fill, v, M) for v in x], color=FILL_C[fill], ls="--", lw=0.9, label=f"model (motor line), {FILL_L[fill]}")
        ax.axvline(TM.dp_max_coulomb(fill, 0.4)["traction_only"], color=FILL_C[fill], ls=":", lw=0.9)
    ax.axvline(0.5 * 25 * 0.14 * S.g, color=OI["black"], lw=0.8, ls="-."); ax.text(0.5 * 25 * 0.14 * S.g + 1, 0.02, "dragged 25 m cable", fontsize=6.5, rotation=90)
    ax.plot([], [], color="0.3", ls=":", label="traction limit μ 0.4 (model)")
    ax.set_xlabel("drawbar pull DP [N]"); ax.set_ylabel("ground speed [m/s]"); ax.set_xlim(0, 160); ax.set_ylim(0, 0.24)
    ax.legend(frameon=False, fontsize=6, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2)
    save(fig, "F16_sg775_drawbar_speed")


@figure
def F17():
    CI = np.linspace(*TM.CI_RANGE, 100)
    fig, ax = plt.subplots(figsize=(W1, 2.7), constrained_layout=True)
    for fill in (0, 1):
        ax.plot(CI / 1e3, [TM.robot_crr_brixius(fill, c) for c in CI], color=FILL_C[fill], label=f"Brixius, {FILL_L[fill]}")
        for soil, mk in zip(TM.BEKKER_SOILS, ("s", "D")):
            ax.plot(1640 + 60 * fill, TM.robot_crr_bekker(fill, soil), mk, mfc="white", mec=FILL_C[fill], ms=5, clip_on=False)
    for soil, mk in zip(TM.BEKKER_SOILS, ("s", "D")): ax.plot([], [], mk, mfc="white", mec="0.3", label=f"Bekker, {soil.split(' (')[0]}")
    ax.axhline(S.P["C_rr"], color=OI["black"], lw=0.9, ls="--", label="assumed C_rr = 0.10")
    ax.axhline(0.098, color=OI["red"], lw=0.8, ls=":", label="SG775 rating limit (full, η 0.85)")
    ax.axvspan(1560, 1760, color="0.93", lw=0); ax.text(1660, 0.005, "Bekker\n(soil constants,\nno CI)", fontsize=5.5, ha="center")
    ax.set_xlabel("soil cone index CI [kPa] (Brixius)"); ax.set_ylabel("rolling resistance coefficient"); ax.set_xlim(300, 1760); ax.set_ylim(0, 0.2)
    ax.set_xticks([400, 800, 1200, 1500])
    ax.legend(frameon=False, fontsize=6, loc="upper center")
    save(fig, "F17_rolling_resistance_estimates")


@figure
def F18():
    from validate_single_motor import MU_SWEEP, MU_SWEEP_FDS
    fig, ax = plt.subplots(figsize=(W1, 2.6), constrained_layout=True)
    for fill in (0, 1):
        mus = [mu for mu in MU_SWEEP if f"T4_fill{fill}_mu{mu:.2f}" in RES]
        ax.plot(mus, [RES[f"T4_fill{fill}_mu{mu:.2f}"]["climbed"] for mu in mus], "o:", color=FILL_C[fill], ms=3, label=f"stick/slide, {FILL_L[fill]}")
        mus = [mu for mu in MU_SWEEP_FDS if f"T10_sweep_fill{fill}_mu{mu:.2f}" in RES]
        ax.plot(mus, [RES[f"T10_sweep_fill{fill}_mu{mu:.2f}"]["climbed"] for mu in mus], "s-", color=FILL_C[fill], ms=3, label=f"gradual slip, {FILL_L[fill]}")
    ax.set_xlabel("tyre–soil friction μ"); ax.set_ylabel("distance climbed in 10 s [m]"); ax.set_xlim(0.09, 0.41)
    ax.legend(frameon=True, framealpha=0.95, edgecolor="none", fontsize=6, loc="center right")
    save(fig, "F18_sweep_slip_models")


# ---------------------------------------------------------------- results table
def table():
    rows = []
    def add(test, qty, pred, sim, label, tol=0.10, unit="", fmt="{:.2f}"):
        if sim is None: return
        d = 100 * (sim - pred) / pred if pred else float("nan")
        ok = abs(d) <= 100 * tol if label == "independent" else None
        rows.append((test, qty, fmt.format(pred) + unit, fmt.format(sim) + unit, f"{d:+.1f} %", label,
                     "PASS" if ok else ("FAIL" if ok is False else "(consistency)")))
    for fill in (0, 1):
        tag = FILL_L[fill]; f = RES.get(f"T123_fill{fill}_flat"); s = RES.get(f"T123_fill{fill}_slope")
        if f:
            add("T1", f"N_r flat, static, {tag}", S.axle_loads(fill)[1], f["Nr_before"], "independent", unit=" N", fmt="{:.1f}")
            add("T1", f"N_f flat, static, {tag}", S.axle_loads(fill)[0], f["Nf_before"], "independent", unit=" N", fmt="{:.1f}")
            add("T3", f"axle torque, flat cruise, {tag}", S.axle_torque(fill), f["axle_steady"], "by construction", unit=" N·m")
            if "axle_accel_mean" in f:
                add("T3", f"axle torque, flat start (mean, a = {f['a_meas']:.3f} m/s²), {tag}", S.axle_torque(fill, 0, f["a_meas"]), f["axle_accel_mean"], "independent", unit=" N·m")
        if s:
            add("T1", f"N_r 5°, static, {tag}", S.axle_loads(fill, 5.0)[1], s["Nr_before"], "independent", unit=" N", fmt="{:.1f}")
            if "Nr_accel_mean" in s:
                add("T2", f"N_r 5° start (a = {s['a_meas']:.3f} m/s²), {tag}", S.axle_loads(fill, 5.0, s["a_meas"])[1], s["Nr_accel_mean"], "independent", unit=" N", fmt="{:.1f}")
                add("T3", f"axle torque, 5° start (mean, a = {s['a_meas']:.3f} m/s²), {tag}", S.axle_torque(fill, 5.0, s["a_meas"]), s["axle_accel_mean"], "independent", unit=" N·m")
                add("T3", f"axle torque, 5° start, peak (vs Eq. 5 at a = 0.4), {tag}", S.axle_torque(fill, 5.0, 0.4), s["axle_peak"], "sizing value", unit=" N·m")
            add("T3", f"axle torque, 5° steady climb, {tag}", S.axle_torque(fill, 5.0), s["axle_steady"], "by construction", unit=" N·m")
        thr = thresh(fill)
        if thr is not None:
            p = S.mu_needed(fill, 5.0, S.P["a"])
            rows.append(("T4", f"lowest μ that climbs 5° from rest, {tag}", f"{p['traction_only']:.2f} (traction-only); {p['design']:.2f} (design)",
                         f"{thr:.2f} (sweep step 0.02)", f"{thr - p['traction_only']:+.2f}", "independent",
                         "PASS" if abs(thr - p["traction_only"]) <= 0.02 + 1e-9 else "FAIL"))
        e1 = RES.get(f"T5_fill{fill}_mu0.4")
        if e1:
            x_pred = S.P["V"] * (e1["duration"] - S.P["V"] / S.P["a"] / 2)
            add("T5", f"E1 distance in {e1['duration']:.1f} s, {tag}", x_pred, e1["distance"], "independent", unit=" m")
            add("T5", f"E1 rear-left wheel torque (mean), {tag}", S.axle_torque(fill) / 2, e1["tau_l_mean"], "by construction", unit=" N·m")
            add("T5", f"E1 rear-left wheel speed (mean), {tag}", math.degrees(S.P["V"] / r), e1["w_l_mean_deg"], "by construction", unit=" °/s", fmt="{:.1f}")
            add("T5", f"E1 rear-left normal force (mean), {tag}", S.axle_loads(fill)[1] / 2, e1["N_rl_mean"], "independent", unit=" N", fmt="{:.1f}")
        for kind in ("flat", "slope"):
            t7 = RES.get(f"T7_fill{fill}_mu0.4_{kind}")
            if not t7: continue
            th = 0.0 if kind == "flat" else 5.0
            add("T7", f"SG775 motor torque, {'flat cruise' if kind == 'flat' else '5° climb'}, {tag}", S.motor_torque(fill, th), t7["Tm_steady"], "by construction", unit=" N·m")
            add("T7", f"SG775 ground speed reached, {'flat' if kind == 'flat' else '5° climb'}, {tag}", min(S.P["V"], S.ground_speed_limit(fill, th, M)), t7["v_steady"], "independent", unit=" m/s", fmt="{:.3f}")
    T6p = {}
    for mu in (0.5, 0.4, 0.3):
        e2 = RES.get(f"T6_fill0_mu{mu}")
        if not e2: continue
        if not T6p:
            t, x, v = S.constant_torque_run(0, M["T_rated"], M, t_end=e2["duration"] + 1e-3)
            T6p = dict(x=x[-1], v=v[-1])
        add("T6", f"E2 constant torque {M['T_rated']} N·m, distance in {e2['duration']:.1f} s, μ {mu}", T6p["x"], e2["distance"], "independent", unit=" m")
        add("T6", f"E2 constant torque, end speed, μ {mu}", T6p["v"], e2["v_end"], "independent", unit=" m/s", fmt="{:.3f}")
    for ml in (0.15, 0.10):
        s = RES.get(f"T8_fill1_muL{ml}_slope")
        if not s: continue
        u = S.unequal_grip(1, 5.0, ml)
        sim = "climbs" if s["v_steady"] > 0.05 and s["climbed"] > 0.3 else "does not climb"
        pred = f"traction-only: {'climbs' if u['drives_traction'] else 'does not climb'}; design: {'climbs' if u['drives_design'] else 'does not climb'}"
        rows.append(("T8", f"5° start, full, rear-left μ {ml}, rear-right 0.5", pred,
                     f"{sim} (v {s['v_steady']:.3f} m/s; ω_L r {s['w_left_steady'] * r:.3f}, ω_R r {s['w_right_steady'] * r:.3f} m/s)", "-", "independent",
                     "PASS" if (sim == "climbs") == u["drives_traction"] else "FAIL"))
    ref, c1 = RES.get("T123_fill1_slope"), RES.get("C1_fill1_step0.5ms")
    if ref and c1:
        for q in ("axle_peak", "Nr_accel_mean"):
            if q in ref and q in c1:
                d = 100 * (c1[q] - ref[q]) / ref[q]
                rows.append(("C1", f"step 0.5 ms vs 1 ms: {q}", f"{ref[q]:.2f}", f"{c1[q]:.2f}", f"{d:+.2f} %", "numerical", "PASS" if abs(d) < 2 else "FAIL"))
    reps = [RES.get(k) for k in ("T123_fill1_slope", "C2_fill1_rep1", "C2_fill1_rep2")]
    if all(reps):
        for q in ("axle_peak", "Nr_accel_mean", "axle_steady"):
            v = np.array([x[q] for x in reps]); spread = 100 * (v.max() - v.min()) / v.mean()
            rows.append(("C2", f"3 repeats: {q}", f"{v.mean():.2f}", f"{v.min():.2f} – {v.max():.2f}", f"{spread:.2f} % spread", "numerical", "PASS" if spread < 2 else "FAIL"))
    t0 = thresh(0)
    for kp in (250000, 1000000):
        t = thresh(0, f"_kp{kp:g}")
        if t is not None and t0 is not None:
            rows.append(("C3", f"μ threshold (empty) at kp = {kp:g} N/m", f"{t0:.2f} (kp 5e5)", f"{t:.2f}", f"{t - t0:+.2f}", "numerical", "PASS" if abs(t - t0) <= 0.02 + 1e-9 else "FAIL"))
    for fill in (0, 1):
        tag = FILL_L[fill]
        for mu in (0.3, 0.4, 0.5):
            s9 = RES.get(f"T9_fill{fill}_mu{mu}")
            if not s9: continue
            add("T9", f"drawbar pull limit (stick/slide), μ {mu}, {tag}", TM.dp_max_coulomb(fill, mu)["traction_only"], s9["dp_max"], "independent", unit=" N", fmt="{:.1f}")
            if "dNr_dDP" in s9:
                add("T9", f"drawbar load transfer dN_r/dDP, μ {mu}, {tag}", TM.H_HITCH / S.P["L"], s9["dNr_dDP"], "independent", fmt="{:.3f}")
        s9 = RES.get(f"T9_sg775_fill{fill}_mu0.4")
        if s9:
            cap = TM.dp_max_coulomb(fill, 0.4)["traction_only"]; mot = TM.dp_motor(fill, 0.1, M)
            add("T9", f"SG775 pull held at ≥ 0.1 m/s, μ 0.4, {tag} ({'traction' if cap < mot else 'motor'}-limited)", min(cap, mot), s9["dp_max"],
                "independent" if cap < mot else "by construction", unit=" N", fmt="{:.1f}")
        for mu in (0.3, 0.4):
            s10 = RES.get(f"T10_dp_fill{fill}_mu{mu}")
            if not s10: continue
            for sv in (0.05, 0.1):
                b = float(TM.brixius_robot_dp(fill, TM.CI_REF, sv)); g_ = s10.get(f"dp_at_s{sv}")
                if g_ is not None:
                    rows.append(("T10", f"pull at slip {sv}, gradual slip, μ {mu}, {tag}", f"{b:.1f} N (Brixius, CI 600 kPa)", f"{g_:.1f} N",
                                 f"{100 * (g_ - b) / b:+.0f} %", "calibrated", "(report)"))
            add("T10", f"drawbar pull limit, gradual slip, μ {mu}, {tag}", TM.dp_max_coulomb(fill, mu)["traction_only"], s10["dp_max"], "independent", unit=" N", fmt="{:.1f}")
        from validate_single_motor import MU_SWEEP_FDS
        ok, failed = None, False
        for mu in sorted(MU_SWEEP_FDS, reverse=True):
            s10 = RES.get(f"T10_sweep_fill{fill}_mu{mu:.2f}")
            if s10 is None: continue
            if not s10["climbs"]: failed = True; break
            ok = mu
        if ok is not None and failed and thresh(fill) is not None:
            rows.append(("T10", f"lowest μ that climbs 5°, gradual slip vs stick/slide, {tag}", f"{thresh(fill):.2f} (stick/slide)", f"{ok:.2f}",
                         f"{ok - thresh(fill):+.2f}", "comparison", "(report)"))
        lo, hi = TM.robot_crr_brixius(fill, TM.CI_RANGE[1]), TM.robot_crr_brixius(fill, TM.CI_RANGE[0])
        rows.append(("T11", f"rolling resistance, Brixius CI 300–1500 kPa, {tag}", "0.10 (assumed)", f"{lo:.3f} – {hi:.3f}", "-", "analytical", "(report)"))
        for soil in TM.BEKKER_SOILS:
            rows.append(("T11", f"rolling resistance, Bekker {soil}, {tag}", "0.10 (assumed)", f"{TM.robot_crr_bekker(fill, soil):.3f}", "-", "analytical", "(report)"))
    with open(os.path.join(OUT, "results_table.md"), "w") as f:
        f.write("| test | quantity | model | Gazebo | difference | evidence | result |\n|---|---|---|---|---|---|---|\n")
        for row in rows: f.write("| " + " | ".join(row) + " |\n")
    print(open(os.path.join(OUT, "results_table.md")).read())


if __name__ == "__main__":
    for fn in (F1, F2, F3, F4, F5, F6, F7, F8, F9, F10, F11, F12, F13, F14, F15, F16, F17, F18): fn()
    table()
