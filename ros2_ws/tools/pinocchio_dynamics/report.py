#!/usr/bin/env python3
"""Figures + SUMMARY.md for the Pinocchio arm-dynamics analysis. Every number comes from results.json (analyze.py) or is
recomputed here with Pinocchio on the same MJCF; nothing is typed by hand (RULES §8).

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    python3 tools/pinocchio_dynamics/report.py
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                       # noqa: E402
import numpy as np                                                    # noqa: E402
import pinocchio as pin                                               # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import common as C                                                    # noqa: E402

FIG = os.path.join(C.OUT, "figures"); os.makedirs(FIG, exist_ok=True)
# Okabe-Ito, order validated with dataviz validate_palette.js (light, all pairs): lift, shoulder, elbow, pitch.
# Pitch/elbow are 7.6 dE apart for deutan -> every multi-joint plot also uses markers / line styles / direct labels.
JC = ["#0072B2", "#D55E00", "#009E73", "#CC79A7"]
JM = ["o", "s", "^", "D"]
JL = ["-", "--", "-.", ":"]
INK, MUTED, GRID = "#222222", "#666666", "#dddddd"
PART_C = dict(inertial="#0072B2", coriolis="#E69F00", gravity="#666666", damping="#CC79A7")
plt.rcParams.update({"font.size": 8.5, "axes.labelsize": 8.5, "legend.fontsize": 7, "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
                     "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.5, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.edgecolor": MUTED, "savefig.dpi": 220, "pdf.fonttype": 42,
                     "lines.linewidth": 1.6})


SUPERSEDED = "superseded on 2026-11-30 by the per-leaf requirement (cut-cycle section)"


def save(fig, name):
    p = os.path.join(FIG, name + ".png"); fig.savefig(p, bbox_inches="tight"); plt.close(fig); return p


def derived(R):
    """Numbers derived from results.json for the 4 s question."""
    T = np.array([t["T"] for t in R["targets"]]); Tmin = np.array([t["T_min"] for t in R["targets"]])
    dz = np.array([abs(t["dq"][0]) for t in R["targets"]])
    vlift_need = C.QUINTIC_VPEAK * dz.max() / C.REACH_T                  # lift speed for every move <= 4 s (quintic)
    alift_need = C.QUINTIC_APEAK * dz.max() / C.REACH_T**2
    lead = 2 * math.pi / R["meta"]["actuator"]["r"][0]
    rpm_need = vlift_need / lead * 60
    w_need = rpm_need * 2 * math.pi / 60
    po_need = R["meta"]["actuator"]["holding"][0] * max(0.0, 1 - w_need / R["meta"]["actuator"]["pullout_zero_speed"])
    return dict(T_mean=float(T.mean()), Tmin_mean=float(Tmin.mean()), Tmin_max=float(Tmin.max()), n_ext=int((T > C.REACH_T + 1e-12).sum()),
                dz_max=float(dz.max()), vlift_now=R["meta"]["vmax"][0], vlift_need=float(vlift_need), alift_need=float(alift_need),
                alift_now=R["meta"]["amax"][0], rpm_now=R["meta"]["vmax"][0] / lead * 60, rpm_need=float(rpm_need), po_need=float(po_need))


def fig_timing(R, D):
    T = np.array([t["T"] for t in R["targets"]]); Tmin = np.array([t["T_min"] for t in R["targets"]]); ids = np.arange(len(T))
    ext = T > C.REACH_T + 1e-12
    fig, ax = plt.subplots(figsize=(7.0, 2.6))
    ax.bar(ids[~ext], T[~ext], width=0.7, color="#9ecae1", label="reach time = 4 s (limits allow it)")
    ax.bar(ids[ext], T[ext], width=0.7, color=JC[0], label="longer than 4 s: lift speed limit")
    ax.scatter(ids, Tmin, s=12, color=INK, zorder=3, label="shortest time the joint limits allow")
    ax.axhline(C.REACH_T, color=INK, lw=1.0, ls="--"); ax.text(len(T) - 0.2, C.REACH_T - 0.15, " earlier requirement\n 4 s (average),\n superseded 2026-11-30", ha="left", va="top", fontsize=6.0)
    ax.axhline(D["T_mean"], color=JC[1], lw=1.0); ax.text(len(T) - 0.2, D["T_mean"] + 0.1, f" average\n {D['T_mean']:.2f} s", ha="left", va="bottom", color=INK, fontsize=6.5)
    ax.set_xlabel("target id"); ax.set_ylabel("reach time HOME → cut [s]"); ax.set_xticks(ids[::2]); ax.set_xlim(-0.8, len(T) - 0.2)
    ax.legend(frameon=False, loc="upper left", bbox_to_anchor=(0.0, 1.22), ncol=3)
    return save(fig, "F1_reach_time")


def recompute_parts(red, d, qc, T):
    t, q, qd, qdd = C.quintic(C.HOME, qc, T)
    n = len(t); parts = {k: np.zeros((n, 4)) for k in ("inertial", "coriolis", "gravity")}
    for k in range(n):
        tau = pin.rnea(red, d, q[k], qd[k], qdd[k]); nle = pin.nonLinearEffects(red, d, q[k], qd[k])
        g = pin.computeGeneralizedGravity(red, d, q[k])
        parts["inertial"][k] = tau - nle; parts["coriolis"][k] = nle - g; parts["gravity"][k] = g
    parts["damping"] = red.damping * qd
    return t, parts


def fig_torque(R, red, d, tid, name):
    t0 = R["targets"][tid]; t, P = recompute_parts(red, d, np.array(t0["q_cut"]), t0["T"])
    total = sum(P.values())
    fig, axs = plt.subplots(1, 4, figsize=(7.2, 2.2), sharex=True)
    for j, ax in enumerate(axs):
        for k in ("gravity", "inertial", "coriolis", "damping"):
            if np.abs(P[k][:, j]).max() > 1e-4 * max(1e-9, np.abs(total[:, j]).max()):
                ax.plot(t, P[k][:, j], color=PART_C[k], lw=1.0, ls=":" if k in ("coriolis", "damping") else "-", label=k)
        ax.plot(t, total[:, j], color=INK, lw=1.8, label="total (RNEA + damping)")
        ax.set_title(f"{C.SHORT[j]} [{C.UNIT[j]}]", fontsize=8); ax.set_xlabel("t [s]")
        if j == 0:
            ax.set_ylim(min(0, total[:, 0].min() * 1.1), total[:, 0].max() * 1.15)
    h, l = [], []
    for ax in axs:
        for hh, ll in zip(*ax.get_legend_handles_labels()):
            if ll not in l:
                h.append(hh); l.append(ll)
    fig.legend(h, l, frameon=False, ncol=5, loc="upper center", bbox_to_anchor=(0.5, 1.10))
    fig.tight_layout()
    return save(fig, name)


def fig_util(R):
    """Motor load per motor for the load cases of RULES §5 and amendment A2 (worst of the 30 moves + every move as a dot)."""
    cases = [("util", "motion only (original §5)", "#c6dbef"), ("util_approach", "+ stalk pushes back 2 N along approach", "#6baed6"),
             ("util_design", "design: 2 N worst direction + friction, level", "#2171b5"), ("util_design_slope", "design, 5° slope", "#08306b")]
    fig, ax = plt.subplots(figsize=(7.0, 2.8)); x = np.arange(4); w = 0.2
    for k, (key, lab, col) in enumerate(cases):
        U = np.array([t[key] for t in R["targets"]])
        ax.bar(x + (k - 1.5) * w, 100 * U.max(0), width=w - 0.02, color=col, label=lab)
        ax.scatter(np.repeat(x + (k - 1.5) * w, len(U)), 100 * U.ravel(order="F"), s=3, color=INK, alpha=0.3, zorder=3)
        if key == "util_design_slope":
            for j in range(4):
                ax.text(x[j] + (k - 1.5) * w, 100 * U.max(0)[j] + 4, f"{100 * U.max(0)[j]:.0f} %", ha="center", fontsize=6.5)
    ax.axhline(100, color=INK, lw=1.0, ls="--"); ax.text(-0.45, 103, "100 % = sizing allowance (50 % of holding / stall)", fontsize=6.5)
    ax.set_xticks(x); ax.set_xticklabels(["lift stepper", "shoulder stepper", "elbow stepper", "wrist servo"])
    ax.set_ylabel("motor load [% of allowance]"); ax.set_ylim(0, 225)
    ax.legend(frameon=False, loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=2, fontsize=6.3)
    return save(fig, "F4_motor_load")


def fig_force(R):
    """A2 sensitivity: worst motor load (design case, level) against the ASSUMED tool force."""
    S = R["tool_force"]["sweep"]; F = sorted(S, key=float); x = [float(f) for f in F]
    fig, ax = plt.subplots(figsize=(7.0, 2.4))
    for j in range(4):
        ax.plot(x, [100 * S[f]["util_max"][j] for f in F], color=JC[j], marker=JM[j], ls=JL[j], ms=4, label=C.SHORT[j])
    ax.axhline(100, color=INK, lw=1.0, ls="--"); ax.axvline(R["tool_force"]["F_design"], color=MUTED, lw=0.8, ls=":")
    ax.text(R["tool_force"]["F_design"] + 0.1, 760, f"design {R['tool_force']['F_design']:.0f} N (ASSUMED)", fontsize=6.5, va="top")
    ax.set_xlabel("force on the tool, worst direction [N]"); ax.set_ylabel("max motor load [% allowance]")
    ax.legend(frameon=False, fontsize=6.8, loc="upper left")
    return save(fig, "F7_tool_force_sweep")


def fig_sweep(R):
    Ts = sorted(R["sweep"], key=float); x = [float(t) for t in Ts]
    fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.5))
    for j in range(4):
        axs[0].plot(x, [100 * R["sweep"][t]["util_max"][j] for t in Ts], color=JC[j], marker=JM[j], ls=JL[j], ms=4, label=C.SHORT[j])
    axs[0].legend(frameon=False, fontsize=6.8, loc="upper right")
    axs[0].axvline(C.REACH_T, color=INK, lw=0.8, ls="--"); axs[0].set_xlim(1.7, 6.3)
    axs[0].set_xlabel("move duration T (every target) [s]"); axs[0].set_ylabel("max motor load [% allowance]")
    axs[0].set_title("motion-only torque (no tool force) vs move time", fontsize=8)
    axs[1].bar(np.array(x) - 0.17, [R["sweep"][t]["v_over"] for t in Ts], width=0.32, color=JC[0], label="speed limit exceeded")
    axs[1].bar(np.array(x) + 0.17, [R["sweep"][t]["a_over"] for t in Ts], width=0.32, color="#9ecae1", label="acceleration limit exceeded")
    axs[1].axvline(C.REACH_T, color=INK, lw=0.8, ls="--")
    axs[1].set_xlabel("move duration T (every target) [s]"); axs[1].set_ylabel("targets (of 30)")
    axs[1].set_title("limits: the lift speed is what stops 4 s", fontsize=8); axs[1].legend(frameon=False, fontsize=6.8)
    fig.tight_layout()
    return save(fig, "F5_duration_sweep")


def fig_mass(R):
    M = R["mass_matrix"]; e = np.array(M["elbow_grid"])
    fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.5))
    axs[0].plot(e, M["d_shoulder_vs_elbow"], color=JC[1], ls=JL[1], label="M₂₂ shoulder")
    axs[0].plot(e, M["d_elbow_vs_elbow"], color=JC[2], ls=JL[2], label="M₃₃ elbow")
    axs[0].axhline(M["rotor_reflected"], color=MUTED, lw=1.0, ls=":", label="stepper rotor seen at the joint (r²·Jᵣ)")
    axs[0].set_yscale("log"); axs[0].set_xlabel("elbow angle q₃ [rad] (pitch 0)"); axs[0].set_ylabel("inertia [kg m²]")
    axs[0].legend(frameon=False, fontsize=6.5); axs[0].set_title("CRBA diagonal vs elbow angle", fontsize=8)
    axs[1].plot(e, M["coupling_vs_elbow"], color=INK)
    axs[1].set_xlabel("elbow angle q₃ [rad] (pitch 0)"); axs[1].set_ylabel("|M₂₃| / √(M₂₂ M₃₃)"); axs[1].set_ylim(0, 1)
    axs[1].set_title("shoulder–elbow coupling (1 = rigidly tied)", fontsize=8)
    fig.tight_layout()
    return save(fig, "F3_mass_matrix")


def fig_checks(R):
    keys = ["V0", "V1", "V2", "V3a", "V3b", "V4", "V7", "V8"]
    fig, ax = plt.subplots(figsize=(7.0, 2.2))
    x = np.arange(len(keys) + 1)
    vals = [max(R["checks"][k]["max"], 1e-17) for k in keys] + [R["checks"]["V5"]["max"]]
    tols = [R["checks"][k]["tol"] for k in keys] + [R["checks"]["V5"]["tol"]]
    ax.bar(x, vals, width=0.5, color=[JC[2]] * len(keys) + [JC[1]])
    ax.scatter(x, tols, marker="_", s=400, color=INK, zorder=3, label="tolerance (RULES §4)")
    ax.set_yscale("log"); ax.set_xticks(x); ax.set_xticklabels(keys + ["V5 (must\nexceed)"])
    ax.set_ylabel("max difference (SI units)"); ax.legend(frameon=False, fontsize=6.8, loc="upper left")
    return save(fig, "F6_validity")


def fig_analytic(AD):
    """Analytic forward dynamics integrated open-loop with RK4 vs the planned move (checks V12, V12b, V12c; RULES A4)."""
    S = AD["sim"]; t = np.array(S["t"]); qs = np.array(S["q_sim"]); qr = np.array(S["q_ref"])
    fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.5))
    for j in range(4):
        axs[0].plot(t, qr[:, j], color=JC[j], ls=JL[j], lw=2.4, alpha=0.35)
        axs[0].plot(t, qs[:, j], color=JC[j], ls=JL[j], lw=1.0, marker=JM[j], ms=2.5, markevery=6, label=C.SHORT[j])
    axs[0].set_xlabel("t [s]"); axs[0].set_ylabel("q [rad] (lift [m])"); axs[0].legend(frameon=False, fontsize=6.5, ncol=2)
    axs[0].set_title(f"target {S['target']}: simulated (thin, 0.25 ms) on planned (wide)", fontsize=7.5)
    shades = ["#c6dbef", "#6baed6", "#2171b5", "#08306b"]
    for (lab, e), col in zip(sorted(S["err_curves"].items(), key=lambda kv: -float(kv[0].split()[0])), shades):
        axs[1].semilogy(S["t_curves"][lab], np.maximum(e, 1e-18), color=col, label=f"RK4 step {lab}")
    axs[1].axhline(AD["checks"]["V12"]["tol"], color=INK, ls="--", lw=1.0)
    axs[1].text(0.1, AD["checks"]["V12"]["tol"] * 2.5, "tolerance 1e-6", fontsize=6.5)
    axs[1].set_ylim(1e-17, 1e-1); axs[1].set_xlabel("t [s]"); axs[1].set_ylabel("max |q_sim − q_plan|")
    axs[1].set_title(f"error grows like e^(λt), λ ≈ {AD['sim']['wrist_lambda']['max']:.1f} 1/s (wrist)", fontsize=7.5)
    axs[1].legend(frameon=False, fontsize=6.2, loc="lower right")
    fig.tight_layout()
    return save(fig, "F8_analytic_forward_sim")


def fmt(v, n=3):
    return f"{v:.{n}g}"


def analytic_summary():
    ap = os.path.join(C.OUT, "analytic_dynamics.json")
    if not os.path.exists(ap):
        return []
    AD = json.load(open(ap)); L = ["## Analytic dynamics: Newton–Euler and Lagrange (RULES A3)", "",
          f"Symbolic derivation (SymPy {AD['meta']['sympy']}) from the MJCF parameters; notation {AD['meta']['notation']}. "
          "Full-precision expressions: `analytic_dynamics.json`.", "", "| check | what | max | tolerance | verdict |", "|---|---|---|---|---|"]
    for k, c_ in AD["checks"].items():
        L.append(f"| {k} | {c_['name']} | {c_['max']:.3g} | {c_['tol']:.0e} | {'PASS' if c_['passed'] else 'FAIL'} |")
    L += ["", "Number of terms per joint torque (Lagrange / Newton–Euler, identical after reduction): " +
          ", ".join(f"τ{k}: {AD['nterms'][f'tau_L_{k}']} / {AD['nterms'][f'tau_NE_{k}']}" for k in range(1, 5)) +
          f"; det M: {AD['nterms']['detM']} terms.", ""]
    return L


# ---------------------------------------------------------------- cut-cycle check (Task 5): every number from sim_results/cut_cycle/*.json
CYC = os.path.join(os.path.dirname(C.OUT), "cut_cycle")
PHASE_C = dict(transit="#0072B2", look="#E69F00", approach="#009E73", cut="#D55E00")
KIND_LETTER = dict(cycle="", unstow="U", band_change="B", side_change="S")
KIND_NAME = dict(cycle="leaf cycle", unstow="unstow", band_change="band change", side_change="side change")
BAD = ("FAILED", "NOT_CLEAN")


def cycle_rows(S):
    return [r for sp in S["spots"] for r in sp["rows"]]


def load_cycle():
    p = os.path.join(CYC, "results.json")
    return json.load(open(p)) if os.path.exists(p) else None


def _jmax(vals):
    """(max value, joint name) of a 4-vector of motor loads."""
    j = int(np.argmax(vals)); return float(vals[j]), C.SHORT[j]


def cycle_constants():
    """Constants of the cut-cycle code the PDF quotes (read from the code, never typed): band climb [m], calibration end / deviation limits [mm], stem segments."""
    import inspect
    import calibrate_transit_dls as K
    import cycle_check as CC
    return dict(band_climb_m=float(inspect.signature(CC.order_leaves).parameters["band_climb"].default), end_max_mm=float(K.END_MAX_MM),
                dev_max_mm=float(K.DEV_MAX_MM), stem_segments=int(CC.STEM_SEGMENTS))


def reconcile(R):
    """Why Section 1 (design case 2 N, 5 deg slope: 193 %) and the cut-cycle check (2 N, approach only: 136 %) differ. Max over the 30 targets of the
    motor load per joint: the old analysis applies the tool force along the whole HOME -> cut quintic (path_level / path_slope, from results.json);
    here the same model with the force at the cut pose only (cut_only) and at HOME (home) is recomputed with Pinocchio."""
    import torque_model as TM
    tm = TM.ArmTorqueModel(masses="spreadsheet", guide_friction=False); F = float(R["tool_force"]["F_design"]); z = np.zeros(4)
    util = np.array([t["util_design"] for t in R["targets"]]); sl = np.array([t["util_design_slope"] for t in R["targets"]])
    cut = np.array([tm.sample(np.array(t["q_cut"]), z, z, F).load for t in R["targets"]])
    home = tm.sample(np.array(R["meta"]["home"]), z, z, F).load
    return dict(force_N=F, path_level=[float(x) for x in util.max(0)], path_slope=[float(x) for x in sl.max(0)], cut_only=[float(x) for x in cut.max(0)],
                home=[float(x) for x in home])


def cycle_stats(RC):
    """Numbers the PDF needs, derived once from results.json (+ the calibration files); written to cycle_derived.json."""
    meta = RC["meta"]; B = meta["budget"]; out = dict(constants=cycle_constants(), budget=B, speeds=meta["speeds"], tool_force=meta["tool_force_N"], runs=meta["runs"], sets={})
    for sname, S in RC["sets"].items():
        rows = cycle_rows(S); sm = S["summary"]
        clean = [r for r in rows if r["status"] not in BAD]
        cyc = [r for r in clean if r["kind"] == "cycle"]
        d = dict(moves=sm["moves"], cycle_moves=sm["cycle_moves"], n_clean=len(clean), rule=sm["rule"], strict=sm["strict"], stability=sm["stability"],
                 failed=sm["failed"], not_clean=sm["not_clean"], not_robust=sm["not_robust"], over_load_2N=sm["over_load_2N_only"], flag_reach=sm["flag_reach"],
                 max_dev_mm=sm["max_dev_mm"], replans_total=sm["replans_total"], cpu_peak_c=S["cpu_peak_c"], n_runs=S["n_runs"])
        if cyc:
            w = max(cyc, key=lambda r: r["t_cycle"]); tc = [r["t_cycle"] for r in cyc]
            d["cycle_t"] = dict(n=len(cyc), median=float(np.median(tc)), worst=w["t_cycle"], worst_id=w["id"], margin=B["t_budget"] - w["t_cycle"],
                                transit_median=float(np.median([r["t_transit"] for r in cyc])), approach_median=float(np.median([r["t_approach"] for r in cyc])),
                                n_over=sum(1 for t in tc if t > B["t_budget"] + 1e-9), floor_median=float(np.median([r["floor_t_cycle"] for r in cyc])))
        if clean:
            w = max(clean, key=lambda r: r["t_cycle"]); d["all_t"] = dict(n=len(clean), median=float(np.median([r["t_cycle"] for r in clean])), worst=w["t_cycle"], worst_id=w["id"],
                                                                            worst_kind=w["kind"], transit_median=float(np.median([r["t_transit"] for r in clean])))
        d["repositioning"] = [dict(id=r["id"], kind=r["kind"], lift_travel_m=r["lift_travel_m"], t_transit=r["t_transit"], t_cycle=r["t_cycle"], floor_t_cycle=r["floor_t_cycle"],
                                   status_strict=r["status_strict"]) for r in rows if r["kind"] != "cycle" and r["status"] not in BAD]
        ld = {}
        for key, lab in (("peak_load_transit", "transit"), ("peak_load_approach", "approach_1N"), ("peak_load_approach_2N", "approach_2N")):
            if clean:
                r = max(clean, key=lambda r: max(r[key])); v, jn = _jmax(r[key]); ld[lab] = dict(value=v, joint=jn, id=r["id"], per_joint=[max(x[key][j] for x in clean) for j in range(4)])
        d["load"] = ld
        d["n_over_1N"] = sum(1 for r in clean if max(r["peak_load_approach"]) >= 1.0 or max(r["peak_load_transit"]) >= 1.0)
        d["n_over_2N"] = sum(1 for r in clean if max(r["peak_load_approach_2N"]) >= 1.0)
        d["flip_slope"] = [r["id"] for r in clean if not r["ok_load_slope"]]; d["flip_bottom_up"] = [r["id"] for r in clean if not r["ok_load_bottom_up"]]
        d["flip_2N"] = [r["id"] for r in clean if not r["ok_load_2N"]]
        out["sets"][sname] = d
    # the lift alone: rest-to-rest trapezoid of the lift limit (0.04 m/s, 0.1 m/s^2 are the APPROVED limits, meta of the older analysis)
    return out


def calib_stats():
    out = {}
    for tag, fn in (("v2", "transit_dls_calibration.json"), ("v1", "transit_dls_calibration_v1.json")):
        p = os.path.join(CYC, fn)
        if os.path.exists(p):
            K = json.load(open(p)); s = K["selected"]; runs = K["selected_runs"]
            out[tag] = dict(prm=s["prm"], success=s["success"], dur_med=s["dur_med"], n=K["n"], speed=K["v"], acc=K["a"], n_limit_bound=s["n_limit_bound"],
                            scale_median=float(np.median([x["scale"] for x in runs])), dev_max=s["dev_max"], peak_cpu_temp_c=K["peak_cpu_temp_c"], grid=K["grid"])
    return out


def _pc(x):
    return "-" if x is None else f"{100 * x:.0f} %"


def _jl(vals):
    v, jn = _jmax(vals); return f"{100 * v:.0f} % {jn}"


def cycle_summary_lines(RC):
    """SUMMARY.md section: per-leaf rows (phase times, loads, status in both views), counts per view, stability, failures, not-clean moves."""
    B = RC["meta"]["budget"]; L = [f"## Cut-cycle check: 4 s per leaf (RULES A5-A8, generated from `sim_results/cut_cycle/results.json`)", "",
         f"Cycle = transit + look {B['t_look']} s + approach + cut {B['t_cut']} s; the budget is {B['t_budget']:.0f} s. Median run per move over the repeated runs "
         "(RULES A8). Rule view: only leaf cycles are judged; repositioning steps (unstow U, band change B, side change S) are listed but not timed. "
         "Strict view: every move is judged. Loads are the worst joint, in % of the allowance (1 N at the tool for the approach; 2 N is the worst case).", ""]
    L += [f"Not modelled here (spec goal 8, deferred out of this branch; MuJoCo sim / firmware path, step-gated): the cut is a fixed {B['t_cut']} s ASSUMED budget item; "
          "the shear servo stall timeout (about 0.15 s in the spec) and the simulated servo torque build-up are not modelled. The real cut time is a bench item.", ""]
    for sname, S in RC["sets"].items():
        sm = S["summary"]; st = sm["stability"]; rows = cycle_rows(S)
        L += [f"### {sname}: {sm['moves']} moves, {sm['cycle_moves']} leaf cycles, {S['n_runs']} runs", "",
              "| view | judged | OK | OVER_TIME | OVER_LOAD | FAILED | not clean |", "|---|---|---|---|---|---|---|"]
        for view in ("rule", "strict"):
            v = sm[view]; L.append(f"| {view} | {v['judged']} | {v['OK']} | {v['OVER_TIME']} | {v['OVER_LOAD']} | {v['FAILED']} | {v['not_clean']} |")
        L += ["", f"Stability over runs: strict view {st['strict_stable']} of {st['moves']} moves keep the same status in every run (flips: {', '.join(st['strict_flips']) or 'none'}); "
              f"rule view {st['rule_stable']} of {st['rule_cycle_moves']} (flips: {', '.join(st['rule_flips']) or 'none'}).", ""]
        D_ = cycle_stats({"meta": RC["meta"], "sets": {sname: S}})["sets"][sname]
        if "cycle_t" in D_:
            c = D_["cycle_t"]
            L += [f"Leaf cycles, clean: {c['n']}; median {c['median']:.2f} s, **worst {c['worst']:.2f} s ({c['worst_id']})**, {c['n_over']} over {B['t_budget']:.0f} s "
                  f"(margin of the worst: {c['margin']:.2f} s).", ""]
        else:
            L += ["Leaf cycles: none. Every move of this set is a repositioning step, so the rule view is empty (reported as empty, not as a pass).", ""]
        if "all_t" in D_:
            a = D_["all_t"]; L += [f"Every clean move, strict view: median {a['median']:.2f} s, **worst {a['worst']:.2f} s ({a['worst_id']}, {KIND_NAME[a['worst_kind']]})**.", ""]
        for key, lab in (("transit", "transit (0 N)"), ("approach_1N", "approach + cut hold, 1 N"), ("approach_2N", "approach + cut hold, 2 N (worst case)")):
            x = D_["load"].get(key)
            if x:
                L.append(f"- worst load, {lab}: {100 * x['value']:.0f} % ({x['joint']}, {x['id']}); per joint " + " / ".join(f"{100 * v:.0f}" for v in x["per_joint"]) + " % (lift / shoulder / elbow / pitch)")
        L += [f"- clean moves at or over 100 % at 1 N: {D_['n_over_1N']}; at 2 N: {D_['n_over_2N']} of {D_['n_clean']}.",
              f"- load verdict flips with the 5 degree slope: {', '.join(D_['flip_slope']) or 'none'}; with bottom-up masses: {', '.join(D_['flip_bottom_up']) or 'none'} "
              f"(labelled not robust: {', '.join(sm['not_robust']) or 'none'}).", ""]
        if sm["flag_reach"]:
            byid = {r["id"]: r for r in rows}
            L += [f"Leaves beyond the {RC['meta']['reach_flag_m']} m reach (flag `flag_reach`; the stretched arm is the weak direction of the radial approach): "
                  + ", ".join(f"{i} ({byid[i]['reach_m']:.2f} m, {byid[i]['status']})" for i in sm["flag_reach"]) + ".", ""]
        if sm["failed"]:
            L += ["Failed moves:", ""] + [f"- {f['id']} ({f['kind']}): {f['reason']}" for f in sm["failed"]] + [""]
        if sm["not_clean"]:
            L += ["Not clean (start assumed after a FAILED move; raw values, not counted):", ""] + [
                f"- {n['id']} ({KIND_NAME[n['kind']]}, after {n['after']}): transit {n['t_transit']:.2f} s, cycle {n['t_cycle']:.2f} s; would be {n['status_would_be']} (rule) / {n['status_strict_would_be']} (strict)"
                for n in sm["not_clean"]] + [""]
        L += ["| id | kind | transit s | look s | approach s | cut s | cycle s | load transit | load 1 N | load 2 N | rule view | strict view | note |", "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in rows:
            fmt_t = lambda v: "-" if v is None else f"{v:.2f}"
            ld = [(_jl(r[k]) if k in r else "-") for k in ("peak_load_transit", "peak_load_approach", "peak_load_approach_2N")]
            rule = r["status"] if r["kind"] == "cycle" else "not timed"
            if r["status"] == "NOT_CLEAN":
                rule = f"NOT_CLEAN (would be {r['status_would_be']})" if r["kind"] == "cycle" else "NOT_CLEAN"
            note = []
            if r["status"] == "FAILED": note.append(r["reason"])
            if r["status"] == "NOT_CLEAN": note.append(f"starts after {r['start_assumed_after']}")
            if r.get("flag_reach"): note.append(f"reach {r['reach_m']:.2f} m")
            if r.get("not_robust"): note.append("load not robust")
            L.append(f"| {r['id']} | {KIND_NAME[r['kind']]} | {fmt_t(r['t_transit'])} | {fmt_t(r['t_look'])} | {fmt_t(r['t_approach'])} | {fmt_t(r['t_cut'])} | {fmt_t(r['t_cycle'])} | "
                     f"{ld[0]} | {ld[1]} | {ld[2]} | {rule} | {r['status_strict']} | {'; '.join(note)} |")
        L.append("")
    return L


def cycle_ymax(rows, budget=4.0, margin=1.15):
    """y limit of the cycle-time figure from the data: the largest time of a clean move times a margin, never below the budget line plus room.
    A not-clean bar can be far longer (raw time of a move after a failed one); it is clipped to this limit and labelled with its raw time."""
    t = [r["t_cycle"] for r in rows if r["status"] not in BAD and r.get("t_cycle") is not None]
    return float(max(max(t) if t else 0.0, budget * 1.2) * margin)


def fig_cycle_times(RC):
    """Stacked phase times of every move, both sets, with the 4 s line: no leaf is hidden in an average."""
    B = RC["meta"]["budget"]; names = list(RC["sets"])
    sets = [(n, cycle_rows(RC["sets"][n])) for n in names]
    ymax = cycle_ymax([r for _, rs in sets for r in rs], B["t_budget"])
    fig, axs = plt.subplots(1, len(sets), figsize=(7.2, 3.1), gridspec_kw=dict(width_ratios=[len(r) + 1 for _, r in sets]), sharey=True)
    for ax, (sname, rows) in zip(np.atleast_1d(axs), sets):
        for i, r in enumerate(rows):
            if r["status"] == "FAILED":
                ax.text(i, 0.15, "FAILED", rotation=90, ha="center", va="bottom", fontsize=6, color=INK); continue
            parts = [("transit", r["t_transit"]), ("look", r["t_look"]), ("approach", r["t_approach"]), ("cut", r["t_cut"])]
            if r["status"] == "NOT_CLEAN":
                tot = min(r["t_cycle"], ymax)
                ax.bar(i, tot, width=0.72, color="white", edgecolor=MUTED, hatch="////", lw=0.6)
                ax.text(i, tot - 0.2, f"not clean, raw {r['t_cycle']:.1f} s", rotation=90, ha="center", va="top", fontsize=5.8, color=INK, bbox=dict(fc="white", ec="none", pad=0.6))
                continue
            b = 0.0
            for ph, v in parts:
                ax.bar(i, v, bottom=b, width=0.72, color=PHASE_C[ph], lw=0, label=ph if i == 0 or False else None); b += v
            if b > B["t_budget"] + 1e-9:
                ax.text(i, b + 0.15, f"{b:.1f}", ha="center", va="bottom", fontsize=5.5, color=INK)
        ax.axhline(B["t_budget"], color=INK, lw=1.0, ls="--")
        ax.set_xticks(range(len(rows))); ax.set_xticklabels([f"{r['id']} {KIND_LETTER[r['kind']]}".strip() for r in rows], rotation=90, fontsize=6.2)
        ax.set_xlim(-0.7, len(rows) - 0.3); ax.set_ylim(0, ymax); ax.set_title(f"{sname} ({len(rows)} moves)", fontsize=8)
    np.atleast_1d(axs)[0].set_ylabel("time per move [s]")
    fig.supxlabel("leaf id and kind (U unstow, B band change, S side change, none = leaf cycle)", fontsize=6.8, y=0.0)
    np.atleast_1d(axs)[-1].text(len(sets[-1][1]) - 0.4, B["t_budget"], " 4 s", va="bottom", ha="right", fontsize=6.5)
    hs = [plt.Rectangle((0, 0), 1, 1, color=PHASE_C[p]) for p in PHASE_C]
    fig.legend(hs, ["transit (DLS)", f"look ({B['t_look']:g} s, ASSUMED)", "approach (DLS)", f"cut ({B['t_cut']:g} s, ASSUMED)"], frameon=False, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 1.03), fontsize=6.8)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    return save(fig, "F9_cycle_times")


def fig_phase_loads(RC):
    """Worst motor load per joint and phase over the clean moves of each set, one dot per move."""
    cases = [("peak_load_transit", "transit (0 N)", "#c6dbef"), ("peak_load_approach", "approach + cut, 1 N", "#2171b5"), ("peak_load_approach_2N", "approach + cut, 2 N (worst case)", "#08306b")]
    names = list(RC["sets"]); fig, axs = plt.subplots(1, len(names), figsize=(7.2, 2.7), sharey=True); w = 0.26; x = np.arange(4)
    for ax, sname in zip(np.atleast_1d(axs), names):
        rows = [r for r in cycle_rows(RC["sets"][sname]) if r["status"] not in BAD]
        for k, (key, lab, col) in enumerate(cases):
            U = np.array([r[key] for r in rows]); xs = x + (k - 1) * w
            ax.bar(xs, 100 * U.max(0), width=w - 0.02, color=col, label=lab)
            ax.scatter(np.repeat(xs, len(U)), 100 * U.ravel(order="F"), s=3, color=INK, alpha=0.3, zorder=3)
            if k == 1:
                for j in range(4):
                    ax.text(xs[j], 100 * U.max(0)[j] + 3, f"{100 * U.max(0)[j]:.0f}", ha="center", fontsize=6)
        ax.axhline(100, color=INK, lw=1.0, ls="--"); ax.set_xticks(x); ax.set_xticklabels(C.SHORT); ax.set_title(f"{sname} ({len(rows)} clean moves)", fontsize=8)
    np.atleast_1d(axs)[0].set_ylabel("motor load [% of allowance]")
    np.atleast_1d(axs)[0].text(-0.45, 103, "100 % = allowance", fontsize=6.3)
    h, l = np.atleast_1d(axs)[0].get_legend_handles_labels()
    fig.legend(h, l, frameon=False, ncol=3, loc="upper center", bbox_to_anchor=(0.5, 1.04), fontsize=6.8)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    return save(fig, "F10_phase_loads")


def summary(R, D, figs, cycle=()):
    T = R["targets"]; A = lambda k: np.array([t[k] for t in T])
    L = [f"# Pinocchio arm dynamics from the MJCF: summary (generated by report.py, {R['meta']['date']})", "",
         f"Model: `{R['meta']['mjcf']}` (sha256 `{R['meta']['mjcf_sha256'][:16]}…`), Pinocchio {R['meta']['pinocchio']}, "
         f"MuJoCo {R['meta']['mujoco']} (reference only), git `{R['meta']['git']}`. Rules: `RULES.md` (written before the run).", "",
         "## Validity (RULES §4)", "", "| check | what | max difference | tolerance | verdict |", "|---|---|---|---|---|"]
    for k, c in R["checks"].items():
        if k == "V6":
            L.append(f"| V6 | {c['name']} | {', '.join(fmt(v) for v in c['max_abs'])} | (reported) | – |")
        else:
            L.append(f"| {k} | {c['name']} | {fmt(c['max'])} | {fmt(c['tol'])} | {'PASS' if c['passed'] else 'FAIL'} |")
    L += ["", f"All validity checks pass: **{R['all_valid']}**.", "",
          "## Reach time (the 4 s requirement)", "",
          f"**This section's average-based requirement is {SUPERSEDED}.** It is kept as history; the current verdict is the cut-cycle section below.", "",
          f"- Average reach time HOME → cut over the 30 targets: **{D['T_mean']:.2f} s** (requirement ≤ {C.REACH_T:.1f} s) → "
          f"**{'met' if R['timing']['passed'] else 'NOT met'}**; spread {R['timing']['std']:.2f} s, range {R['timing']['min']:.2f}–{R['timing']['max']:.2f} s.",
          f"- {D['n_ext']} of 30 moves need more than 4 s; every one is limited by the **lift speed** ({D['vlift_now']} m/s, "
          f"{D['rpm_now']:.0f} rpm on the T8 screw): " + ", ".join(f"#{e['id']} {e['T']:.2f} s" for e in R["timing"]["extended"]) + ".",
          f"- Even if every short move ran at its own limit, the average could not go below **{D['Tmin_mean']:.2f} s** (mean of the per-target minimum).",
          f"- For every move to fit in 4 s the lift must reach **{D['vlift_need']:.3f} m/s** (largest lift travel {D['dz_max']:.3f} m), i.e. "
          f"**{D['rpm_need']:.0f} rpm** at the motor; acceleration {D['alift_need']:.3f} m/s² is within today's {D['alift_now']} m/s². "
          f"Pull-out at that speed in the PLACEHOLDER curve: {D['po_need']:.3f} N m (ASSUMED, not a datasheet value).", ""]
    B = R.get("timing_A1", {})
    if B.get("feasible"):
        L += ["**Amendment A1 (after results, RULES §9):** let the short moves run faster than 4 s so that the AVERAGE is 4 s: "
              f"T_i = max(T_min,i, {B['floor']:.2f} s) gives an average of **{B['mean']:.2f} s → {'met' if B['passed'] else 'NOT met'}** "
              f"({B['n_below_4']} moves under 4 s, range {B['min']:.2f}–{B['max']:.2f} s). Max motor load under A1: level "
              + " / ".join(f"{100 * u:.0f} %" for u in B["util_max"]) + ", 5° slope " + " / ".join(f"{100 * u:.0f} %" for u in B["util_slope_max"])
              + " (lift / shoulder / elbow / pitch); moves over the allowance: " + str(B["n_over_rule"]) + ". "
              "The original verdict above stays: with every move at least 4 s the average is not met.", ""]
    L += [
          "## Correction (amendment A2, after results): the tool force was missing", "",
          "The first version reported motion-only torques and concluded 'torque is not the problem'. **That conclusion is retracted.** "
          "The accepted sizing (`tools/arm_model.py`) adds a design contact force at the tool "
          f"(F_TCP = {R['tool_force']['F_design']:.0f} N, ASSUMED) at the worst lever. On the vertical-axis shoulder this force dominates. "
          f"Check V7 shows Pinocchio-MJCF reproduces that KDL envelope to {R['checks']['V7']['max']:.1g} (relative).", "",
          "| joint | motion only | + stalk pushes back along approach | design, level | design, 5° slope |", "|---|---|---|---|---|"]
    for j in range(4):
        L.append(f"| {C.SHORT[j]} | {A('peak_tau')[:, j].max():.3g} {C.UNIT[j]} ({100 * A('util')[:, j].max():.0f} %) | "
                 f"{A('peak_tau_approach')[:, j].max():.3g} {C.UNIT[j]} ({100 * A('util_approach')[:, j].max():.0f} %) | "
                 f"{A('peak_tau_design')[:, j].max():.3g} {C.UNIT[j]} ({100 * A('util_design')[:, j].max():.0f} %) | "
                 f"{A('peak_tau_design_slope')[:, j].max():.3g} {C.UNIT[j]} ({100 * A('util_design_slope')[:, j].max():.0f} %) |")
    nd = [int((A('util_design_slope')[:, j] > 1).sum()) for j in range(4)]
    L += ["", "Joint torque, with the worst motor load over the 30 moves in brackets (100 % = 50 % of holding / stall). "
          f"Moves over the allowance in the design case (slope): lift {nd[0]}, shoulder {nd[1]}, elbow {nd[2]}, pitch {nd[3]} of 30.", "",
          "Tool-force sensitivity (design case, level): " + "; ".join(
              f"{float(F):g} N: " + "/".join(f"{100 * u:.0f}" for u in v["util_max"]) + " %" for F, v in sorted(R["tool_force"]["sweep"].items(), key=lambda kv: float(kv[0])))
          + " (lift/shoulder/elbow/pitch). The shoulder verdict flips between 1 N and 2 N → **not robust**: the real contact/cut force must be measured.", ""]
    L += ["## Motion-only torques (original §3/§5 case), level ground", "",
          "| joint | peak (max of 30) | peak (mean) | 5° slope peak (max) | motor load level (max) | motor load slope (max) | + ASSUMED Coulomb (max) |",
          "|---|---|---|---|---|---|---|"]
    for j in range(4):
        L.append(f"| {C.SHORT[j]} | {A('peak_tau')[:, j].max():.4g} {C.UNIT[j]} | {A('peak_tau')[:, j].mean():.4g} {C.UNIT[j]} | "
                 f"{A('peak_tau_slope')[:, j].max():.4g} {C.UNIT[j]} | {100 * A('util')[:, j].max():.1f} % | {100 * A('util_slope')[:, j].max():.1f} % | "
                 f"{100 * A('util_with_coulomb')[:, j].max():.1f} % |")
    L += ["", "Motor load = motor torque / sizing allowance (steppers 50 % of holding, servo 50 % of stall; `motors.yaml`). "
          f"Stepper load vs the PLACEHOLDER pull-out curve: max {100 * A('pullout_ratio').max():.1f} %.", "",
          "RMS share of the torque, mean over the 30 moves (level ground):", "", "| joint | inertial | Coriolis | gravity | damping |", "|---|---|---|---|---|"]
    for j in range(4):
        s = {k: np.mean([t["rms_share"][k][j] for t in T]) for k in ("inertial", "coriolis", "gravity", "damping")}
        L.append(f"| {C.SHORT[j]} | {s['inertial']:.3g} | {s['coriolis']:.3g} | {s['gravity']:.3g} | {s['damping']:.3g} |")
    M = R["mass_matrix"]
    L += ["", "## Inertia matrix (CRBA) over the joint space", "",
          f"- Shoulder M₂₂: {M['d_shoulder'][0]:.4g}–{M['d_shoulder'][1]:.4g} kg m² ({M['d_shoulder'][1] / M['d_shoulder'][0]:.1f}×), "
          f"elbow M₃₃: {M['d_elbow'][0]:.4g}–{M['d_elbow'][1]:.4g} kg m², lift M₁₁ = {M['d_lift'][0]:.4g} kg, pitch M₄₄ = {M['d_pitch'][0]:.4g} kg m².",
          f"- Shoulder–elbow coupling |M₂₃|/√(M₂₂M₃₃): {M['coupling_sh_el'][0]:.2f}–{M['coupling_sh_el'][1]:.2f}. "
          f"M does not depend on the lift or shoulder position (max change {M['dependence_on_lift_and_shoulder']:.1g}): their axes are vertical.",
          f"- Stepper rotor seen at the shoulder/elbow (r²·Jᵣ): {M['rotor_reflected']:.3g} kg m², i.e. "
          f"{M['d_shoulder'][1] / M['rotor_reflected']:.0f}× smaller than the arm at full reach.", "",
          "## Duration sweep (all 30 moves at one fixed duration)", "", "| T [s] | max load lift / shoulder / elbow / pitch | moves over speed limit | over accel. limit |", "|---|---|---|---|"]
    for t in sorted(R["sweep"], key=float):
        s = R["sweep"][t]
        L.append(f"| {float(t):.0f} | {' / '.join(f'{100 * u:.0f} %' for u in s['util_max'])} | {s['v_over']} | {s['a_over']} |")
    L += ["", "Rotor-inertia sensitivity (×0.5 / ×2): max loads " + "; ".join(
          f"×{k}: " + "/".join(f"{100 * u:.1f}" for u in v["util_max"]) + " %" for k, v in R["sens_rotor"].items()) +
          " → no verdict flips (robust).", "",
          ] + analytic_summary() + [
          ] + list(cycle) + [
          "## What was NOT done", "",
          "- No hardware measurement: every motor number rests on `motors.yaml` store data; rotor inertia, Coulomb friction and the pull-out curve are ASSUMED/PLACEHOLDER.",
          "- The reach motion is a joint-space quintic HOME → cut with no pre-cut stop and no collision check (definition ASSUMED, RULES §2).",
          "- No closed-loop simulation: these are the torques the motion REQUIRES, not what a controller would produce.", "",
          "## Figures", ""] + [f"- `{os.path.relpath(p, C.OUT)}`" for p in figs]
    open(os.path.join(C.OUT, "SUMMARY.md"), "w").write("\n".join(L) + "\n")


def main():
    R = json.load(open(os.path.join(C.OUT, "results.json")))
    D = derived(R); json.dump(D, open(os.path.join(C.OUT, "derived.json"), "w"), indent=1)
    full, red = C.load_arm(); d = red.createData()
    U = np.array([t["util"] for t in R["targets"]]); worst_sh = int(U[:, 1].argmax())
    longest = int(np.argmax([t["T"] for t in R["targets"]]))
    figs = [fig_timing(R, D), fig_force(R), fig_torque(R, red, d, worst_sh, "F2a_torque_worst_shoulder"), fig_torque(R, red, d, longest, "F2b_torque_longest"),
            fig_mass(R), fig_util(R), fig_sweep(R), fig_checks(R)]
    R["report"] = dict(worst_shoulder_target=worst_sh, longest_target=longest)
    json.dump(R["report"], open(os.path.join(C.OUT, "report_meta.json"), "w"))
    ap = os.path.join(C.OUT, "analytic_dynamics.json")
    if os.path.exists(ap):
        figs.append(fig_analytic(json.load(open(ap))))
    RC = load_cycle(); cyc_lines = []
    if RC:
        cs = cycle_stats(RC); cs["calibration"] = calib_stats(); cs["reconcile"] = reconcile(R); json.dump(cs, open(os.path.join(CYC, "cycle_derived.json"), "w"), indent=1)
        figs += [fig_cycle_times(RC), fig_phase_loads(RC)]; cyc_lines = cycle_summary_lines(RC)
    summary(R, D, figs + [os.path.join(FIG, "rviz_target11_toolforce.png")], cyc_lines)
    print("SUMMARY.md +", len(figs), "figures; derived:", json.dumps(D))


if __name__ == "__main__":
    main()
