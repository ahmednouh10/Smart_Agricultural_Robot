#!/usr/bin/env python3
"""Build VALIDATION.md from tools/VALIDATION.template.md, the model and the simulation results (no number typed by hand).

    python3 tools/build_validation_md.py
"""
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import single_motor_model as S          # noqa: E402
import traction_model as TM             # noqa: E402

WS = S.WS; OUT = os.path.join(WS, "sim_results", "single_motor")
R = json.load(open(os.path.join(OUT, "results.json"))); G = json.load(open(os.path.join(OUT, "gear_check.json")))
TABLE = open(os.path.join(OUT, "results_table.md")).read().strip()
m = S.motor(); req = S.requirements(); chk = S.motor_check(m)

req_rows = ["| Load case | T_axle [N·m] | T_m [N·m] | T_m [kg·cm] | motor power [W] | N_r [N] | μ needed: design / traction-only |",
            "|---|---|---|---|---|---|---|"]
for name, fill, th, a in S.CASES:
    mu = S.mu_needed(fill, th, a); Tm = S.motor_torque(fill, th, a)
    req_rows.append(f"| {name} | {S.axle_torque(fill, th, a):.2f} | {Tm:.2f} | {Tm / 0.0980665:.1f} | {Tm * S.motor_speed():.1f} | "
                    f"{S.axle_loads(fill, th, a)[1]:.0f} | {mu['design']:.2f} / {mu['traction_only']:.2f} |")

t7 = ["| case | motor torque [N·m] | % of rated | % of est. stall | motor speed [rpm] | ground speed [m/s] | current, estimate [A] |",
      "|---|---|---|---|---|---|---|"]
for fill in (0, 1):
    for kind, lab in (("flat", "flat cruise"), ("slope", "5° climb")):
        s = R[f"T7_fill{fill}_mu0.4_{kind}"]
        t7.append(f"| {'empty' if fill == 0 else 'full'}, {lab} | {s['Tm_steady']:.2f} | {100 * s['Tm_steady'] / m['T_rated']:.0f} | "
                  f"{100 * s['Tm_steady'] / m['T_stall']:.0f} | {s['wm_steady'] * 30 / math.pi:.1f} | {s['v_steady']:.3f} | {s['I_steady']:.1f} |")
    s = R[f"T7_fill{fill}_mu0.4_slope"]
    t7.append(f"| {'empty' if fill == 0 else 'full'}, 5° start (peak) | {s['Tm_peak']:.2f} | {100 * s['Tm_peak'] / m['T_rated']:.0f} | "
              f"{100 * s['Tm_peak'] / m['T_stall']:.0f} | — | — | {s['I_peak']:.1f} |")

def thr(fill):
    from validate_single_motor import MU_SWEEP
    ok = None
    for mu in sorted(MU_SWEEP, reverse=True):
        if not R[f"T4_fill{fill}_mu{mu:.2f}"]["climbs"]: break
        ok = mu
    return ok

indep = [l for l in TABLE.splitlines() if "| independent |" in l and re.search(r"\| [+-]\d+\.\d+ % \|", l)]
diffs = [abs(float(re.search(r"\| ([+-]\d+\.\d+) % \|", l).group(1))) for l in indep]
passing = [d for d, l in zip(diffs, indep) if l.rstrip().endswith("PASS |")]
fails = [float(re.search(r"\| ([+-]\d+\.\d+) % \|", l).group(1)) for l in indep if l.rstrip().endswith("FAIL |")]

t9 = ["| fill | μ | DP_max model, traction-only [N] | DP_max Gazebo [N] | DP_max design model [N] | net traction ratio | dN_r/dDP (model 0.264) | TE near the limit |",
      "|---|---|---|---|---|---|---|---|"]
for fill in (0, 1):
    for mu in (0.3, 0.4, 0.5):
        x = R[f"T9_fill{fill}_mu{mu}"]; p_ = TM.dp_max_coulomb(fill, mu)
        t9.append(f"| {'empty' if fill == 0 else 'full'} | {mu} | {p_['traction_only']:.1f} | {x['dp_max']:.1f} | {p_['design']:.1f} | "
                  f"{x['dp_max'] / x['W']:.3f} | {x['dNr_dDP']:.3f} | {x['TE_at_0.9']:.2f} |")
t11 = ["| estimate | empty | full tanks |", "|---|---|---|"]
t11.append(f"| Brixius, CI 300 kPa (soft) | {TM.robot_crr_brixius(0, 300e3):.3f} | {TM.robot_crr_brixius(1, 300e3):.3f} |")
t11.append(f"| Brixius, CI 600 kPa (reference) | {TM.robot_crr_brixius(0, 600e3):.3f} | {TM.robot_crr_brixius(1, 600e3):.3f} |")
t11.append(f"| Brixius, CI 1500 kPa (firm) | {TM.robot_crr_brixius(0, 1500e3):.3f} | {TM.robot_crr_brixius(1, 1500e3):.3f} |")
for soil in TM.BEKKER_SOILS:
    b0, b1 = TM.bekker(TM.wheel_loads(0)["rear"], soil), TM.bekker(TM.wheel_loads(1)["rear"], soil)
    t11.append(f"| Bekker, {soil} (rear sinkage {b0['z0']*1000:.0f} / {b1['z0']*1000:.0f} mm) | {TM.robot_crr_bekker(0, soil):.3f} | {TM.robot_crr_bekker(1, soil):.3f} |")
t11.append("| assumed in this study | 0.100 | 0.100 |")
fds_slip = {f: 100 * sum(R[k]["slip_steady"] for k in R if k.startswith(f"T10_sweep_fill{f}") and R[k]["climbs"]) /
            max(1, sum(1 for k in R if k.startswith(f"T10_sweep_fill{f}") and R[k]["climbs"])) for f in (0, 1)}
n_indep = len([l for l in TABLE.splitlines() if "| independent |" in l])
V = dict(REQ_TABLE="\n".join(req_rows), T7_TABLE="\n".join(t7), RESULTS_TABLE=TABLE,
         T_RATED_MIN=f"{req['T_rated_min']:.2f}", T_STALL_MIN=f"{req['T_stall_min']:.1f}", T_PEAK=f"{req['T_peak']:.2f}",
         RPM_MIN=f"{req['rpm_min']:.1f}", P_CONT=f"{req['P_cont']:.1f}",
         CONT_PCT=f"{chk['cont_pct_rated']:.0f}", CONT_PCT_E=f"{chk['cont_pct_rated_empty']:.0f}", PEAK_PCT=f"{chk['peak_pct_stall']:.0f}",
         RPM_FLAT=f"{chk['rpm_flat_full']:.0f}", RPM_RAMP=f"{chk['rpm_ramp_full']:.0f}",
         I_FLAT=f"{chk['I_flat_full']:.1f}", I_RAMP=f"{chk['I_ramp_full']:.1f}", I_PEAK=f"{chk['I_peak']:.1f}",
         SF_FINAL=f"{G['final']['S_F 42CrMo4 QT']:.2f}", SF_SPIDER=f"{G['spider']['S_F 42CrMo4 QT']:.2f}",
         THR_E=f"{thr(0):.2f}", THR_F=f"{thr(1):.2f}",
         TO_E=f"{S.mu_needed(0, 5, 0.4)['traction_only']:.2f}", TO_F=f"{S.mu_needed(1, 5, 0.4)['traction_only']:.2f}",
         TO_E0=f"{S.mu_needed(0, 5, 0)['traction_only']:.2f}", TO_F0=f"{S.mu_needed(1, 5, 0)['traction_only']:.2f}",
         N_INDEP=str(len(diffs)), MAX_INDEP=f"{max(diffs):.1f}", N_PASS=str(len(passing)), MAX_PASS=f"{max(passing):.1f}",
         FAIL_DIFF=", ".join(f"{d:+.1f}" for d in fails) or "none", T9_TABLE="\n".join(t9), T11_TABLE="\n".join(t11),
         K_E=f"{TM.fds_coefficient(0):.2e}", K_F=f"{TM.fds_coefficient(1):.2e}", FDS_SLIP_E=f"{fds_slip[0]:.1f}", FDS_SLIP_F=f"{fds_slip[1]:.1f}")
s = open(os.path.join(WS, "tools", "VALIDATION.template.md")).read()
for k, v in V.items(): s = s.replace("{{" + k + "}}", v)
left = re.findall(r"\{\{[A-Z_0-9]+\}\}", s)
assert not left, left
open(os.path.join(WS, "VALIDATION.md"), "w").write(s)
print("wrote VALIDATION.md;", n_indep, "independent rows,", len(passing), "pass /", len(fails), "fail of", len(diffs), "with a % difference, max |diff|", f"{max(diffs):.1f} %", "; T4", V["THR_E"], V["THR_F"])
