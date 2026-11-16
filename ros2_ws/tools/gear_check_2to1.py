#!/usr/bin/env python3
"""Tooth-root bending check of a 2:1 straight bevel final drive + open differential for the selected drive motor.

Same simplified ISO 10300 / DIN 3991 virtual-cylindrical-gear method as tools/drivetrain_sizing.py (the superseded
3:1 study), so the two checks are comparable. Design torque = the highest torque the motor can put into the gears
(stall torque) or the highest torque the tyres can react (slip at mu = 0.5), whichever is lower, times K_A.

    python3 tools/gear_check_2to1.py      # prints a markdown section; writes sim_results/single_motor/gear_check.json
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import single_motor_model as S          # noqa: E402

m = S.motor(); n, eta, r = S.P["n"], S.P["eta"], S.P["r"]
K_A, K_v, K_Fb = 1.5, 1.05, 1.5          # shock (soil, stall), low speed, neither member straddle-mounted (as in the 3:1 check)
SIG_FLIM = {"42CrMo4 QT": 300.0, "16MnCr5 case-hardened": 430.0}   # MPa
S_FMIN = 1.4                              # ISO 6336 recommended minimum bending safety


def bevel(name, z1, z2, m_e, b, T1, Y_FS):
    """Straight bevel pair, shaft angle 90°: tooth-root stress of member 1 under torque T1 [N m]."""
    d1 = math.atan(z1 / z2); Re = 0.5 * m_e * math.hypot(z1, z2); m_m = m_e * (1 - 0.5 * b / Re)
    d_m1 = m_m * z1; F_mt = 2 * T1 / (d_m1 / 1000); z_v1 = z1 / math.cos(d1)
    Y_eps = 0.25 + 0.75 / 1.4                                         # contact ratio ~1.4
    sigma = F_mt / (b * m_m) * Y_FS * Y_eps * K_A * K_v * K_Fb
    res = dict(name=name, z1=z1, z2=z2, m_e=m_e, b=b, Re=Re, b_max=Re / 3, m_m=m_m, d_m1=d_m1, d_e2=m_e * z2, z_v1=z_v1,
               T1=T1, F_mt=F_mt, sigma_F=sigma)
    for mat, s in SIG_FLIM.items(): res[f"S_F {mat}"] = 2.0 * s / sigma      # sigma_FE = 2 sigma_Flim
    return res


Nf, Nr = S.axle_loads(1, 5.0, 0.4)
T_axle_motor = m["T_stall"] * n * eta                  # stall torque through the final drive
T_axle_slip = 0.5 * Nr * r                             # both rear tyres at mu = 0.5, full tanks, 5° start (highest N_r)
T_axle = min(T_axle_motor, T_axle_slip)
T_pinion = T_axle / (n * eta) if T_axle < T_axle_motor else m["T_stall"]
T_side = T_axle / 2

final = bevel("final drive: pinion z15 / ring z30", 15, 30, 2.5, 12, T_pinion, 4.4)          # z_v1 = 16.8 -> x = +0.1
spider = bevel("differential: spider z10 / side gear z16 (2 spiders)", 10, 16, 2.5, 7, T_side / 2 * 10 / 16, 4.6)
d_shaft = 1000 * (16 * K_A * T_side / (math.pi * 60e6)) ** (1 / 3)                          # C45, tau_allow 60 MPa

out = dict(T_axle_motor=T_axle_motor, T_axle_slip=T_axle_slip, T_axle_design=T_axle, T_pinion=T_pinion, T_side=T_side,
           final=final, spider=spider, d_halfshaft_min_mm=d_shaft, K_A=K_A, K_v=K_v, K_Fb=K_Fb)
os.makedirs(os.path.join(S.WS, "sim_results", "single_motor"), exist_ok=True)
json.dump(out, open(os.path.join(S.WS, "sim_results", "single_motor", "gear_check.json"), "w"), indent=1)

print("| gear set | z1/z2 | m_e [mm] | b [mm] (≤ R_e/3) | ring d_e [mm] | z_v1 | T1 [N·m] | F_mt [N] | σ_F [MPa] | S_F 42CrMo4 QT | S_F 16MnCr5 CH |")
print("|---|---|---|---|---|---|---|---|---|---|---|")
for G in (final, spider):
    print(f"| {G['name']} | {G['z1']}/{G['z2']} | {G['m_e']} | {G['b']} (≤ {G['b_max']:.1f}) | {G['d_e2']:.1f} | {G['z_v1']:.1f} | {G['T1']:.2f} | "
          f"{G['F_mt']:.0f} | {G['sigma_F']:.0f} | {G['S_F 42CrMo4 QT']:.2f} | {G['S_F 16MnCr5 case-hardened']:.2f} |")
print(f"\nDesign axle torque = min(motor stall {m['T_stall']} N·m × {n:g} × {eta} = {T_axle_motor:.1f}, tyre slip 0.5 × {Nr:.0f} N × {r} m = "
      f"{T_axle_slip:.1f}) = {T_axle:.1f} N·m; pinion {T_pinion:.2f} N·m; each side gear {T_side:.2f} N·m. "
      f"Half-shaft (C45, 60 MPa): d ≥ {d_shaft:.1f} mm.")
