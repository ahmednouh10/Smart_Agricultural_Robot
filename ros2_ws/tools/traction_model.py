#!/usr/bin/env python3
"""Traction criteria of the drive (VALIDATION_PLAN.md, addendum T9-T11): drawbar pull, travel reduction (slip) and
rolling resistance.

Uses the same inputs as single_motor_model.py. Three model families:
  * Coulomb drawbar-pull limit with drawbar load transfer: what Gazebo's default (stick/slide) contact can show.
  * Brixius (1987) empirical traction equations (ASAE D497): gross traction, motion resistance and net traction vs
    slip from the mobility number Bn. Coefficients as quoted in the literature: CHECK them against ASABE D497 before
    publication. Brixius was fitted to agricultural pneumatic tyres; this 0.206 m wheel is outside its data range.
  * Bekker compaction resistance of a rigid wheel: rolling resistance from soil pressure-sinkage constants.
    Soil constants from NASA TM-20250006958 (Bekker-Wong table). Bekker's rigid-wheel formula loses accuracy for
    wheels under ~0.5 m diameter and for large sinkage (Wong, Theory of Ground Vehicles).

    python3 tools/traction_model.py      # prints the predictions
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import single_motor_model as S          # noqa: E402

g = S.g
H_HITCH = 0.103                          # drawbar hitch height = rear axle height [m] (the pull acts at the rear axle)
WHEEL = dict(d=2 * S.P["r"], b=0.050, defl_ratio=0.0)   # wheel diameter, width [m]; deflection/section height (0 = rigid)
CI_RANGE = (300e3, 1500e3)               # cone index range, soft to firm soil [Pa] (ASSUMED range; measure with a penetrometer)
CI_REF = 600e3                           # reference cone index for the calibration [Pa] (ASSUMED: soft greenhouse bed soil)
BEKKER_SOILS = {                         # n [-], k_c [kN/m^(n+1)], k_phi [kN/m^(n+2)] (NASA TM-20250006958, Bekker-Wong table)
    "sandy loam (15 % moisture)": (0.7, 5.27, 1515.04),
    "clayey soil (38 % moisture)": (0.5, 13.19, 692.15)}


# ---------------------------------------------------------------- Coulomb drawbar pull (Gazebo's default contact)
def axle_loads_dp(fill, DP, h=H_HITCH):
    """Axle normal forces on flat ground with a horizontal rearward pull DP at height h (moments about the rear contact)."""
    M, X, _ = S.case(fill); L = S.P["L"]
    Nf = (M * g * X - DP * h) / L
    return Nf, M * g - Nf


def dp_max_coulomb(fill, mu, h=H_HITCH):
    """Largest drawbar pull before the rear tyres slide (flat, steady speed).
    traction-only: mu N_r = DP + C_rr N_f   (driven wheels' rolling resistance is internal: the Gazebo model)
    design:        mu N_r = DP + C_rr M g   (all rolling resistance needs grip: the math model)"""
    M, X, _ = S.case(fill); L, c = S.P["L"], S.P["C_rr"]
    to = M * g * (mu * (L - X) - c * X) / (L - (mu + c) * h)
    de = M * g * (mu * (L - X) - c * L) / (L - mu * h)
    return dict(traction_only=to, design=de)


def dp_motor(fill, v, m):
    """Drawbar pull the motor can hold at ground speed v (flat): motor line torque at that speed minus rolling resistance."""
    M, _, _ = S.case(fill); n, eta, r = S.P["n"], S.P["eta"], S.P["r"]
    T = float(S.motor_torque_limit(n * v / r, m))
    return n * eta * T / r - S.P["C_rr"] * M * g


def speed_at_dp(fill, DP, m):
    """Steady ground speed the motor reaches against drawbar pull DP (on the motor line, full voltage)."""
    M, _, _ = S.case(fill); n, eta, r = S.P["n"], S.P["eta"], S.P["r"]
    T = (DP + S.P["C_rr"] * M * g) * r / (n * eta)
    return S.motor_speed_at(T, m) / n * r


# ---------------------------------------------------------------- Brixius (1987)
def mobility_number(W, CI, d=WHEEL["d"], b=WHEEL["b"], defl_ratio=WHEEL["defl_ratio"]):
    """Bn = (CI b d / W) (1 + 5 delta/h) / (1 + 3 b/d)."""
    return CI * b * d / W * (1 + 5 * defl_ratio) / (1 + 3 * b / d)


def brixius(W, CI, s):
    """Gross traction, motion resistance and net traction ratios (per wheel load W) at slip s."""
    Bn = mobility_number(W, CI); s = np.asarray(s, dtype=float)
    GTR = 0.88 * (1 - np.exp(-0.1 * Bn)) * (1 - np.exp(-7.5 * s)) + 0.04
    MRR = 1.0 / Bn + 0.04 + 0.5 * s / np.sqrt(Bn)
    return dict(Bn=Bn, GTR=GTR, MRR=MRR, NTR=GTR - MRR)


def brixius_crr(W, CI):
    """Rolling resistance coefficient = motion resistance ratio at zero slip: 1/Bn + 0.04."""
    return 1.0 / mobility_number(W, CI) + 0.04


def wheel_loads(fill):
    Nf, Nr = S.axle_loads(fill)
    return dict(rear=Nr / 2, front=Nf / 2)


def brixius_robot_dp(fill, CI, s):
    """Robot drawbar pull vs slip from Brixius: rear wheels' net traction minus the front wheels' motion resistance
    (front wheels roll free: s = 0). Static wheel loads (drawbar load transfer neglected here)."""
    w = wheel_loads(fill)
    rear = brixius(w["rear"], CI, s); front = brixius(w["front"], CI, 0.0)
    return 2 * w["rear"] * rear["NTR"] - 2 * w["front"] * front["MRR"]


def brixius_slope(W, CI):
    """d(gross traction)/d(slip) at s = 0 [N per unit slip] = 0.88 (1 - e^-0.1Bn) 7.5 W."""
    return 0.88 * (1 - math.exp(-0.1 * mobility_number(W, CI))) * 7.5 * W


def fds_coefficient(fill, CI=CI_REF, v=None):
    """ODE force-dependent slip coefficient [(m/s)/N] that gives the Brixius initial traction-slip slope of a rear
    wheel at speed v: slip velocity = k F  ->  s = k F / v  ->  k = v / slope."""
    v = v if v is not None else S.P["V"]
    return v / brixius_slope(wheel_loads(fill)["rear"], CI)


# ---------------------------------------------------------------- Bekker compaction resistance (rigid wheel)
def bekker(W, soil, d=WHEEL["d"], b=WHEEL["b"]):
    """Sinkage z0 [m] and compaction resistance R_c [N] of a rigid wheel (Bekker; Wong, Theory of Ground Vehicles):
    z0 = [3W / ((3 - n)(k_c + b k_phi) sqrt(D))]^(2/(2n+1)),   R_c = (k_c + b k_phi) z0^(n+1) / (n+1)."""
    n, kc, kphi = BEKKER_SOILS[soil]
    k = (kc + b * kphi) * 1e3                                   # N/m^(n+1)
    z0 = (3 * W / ((3 - n) * k * math.sqrt(d))) ** (2 / (2 * n + 1))
    Rc = k * z0 ** (n + 1) / (n + 1)
    return dict(z0=z0, Rc=Rc, crr=Rc / W)


def robot_crr_bekker(fill, soil):
    """Weighted rolling resistance of the robot: sum of the four wheels' R_c / total weight."""
    w = wheel_loads(fill); M, _, _ = S.case(fill)
    Rc = 2 * bekker(w["rear"], soil)["Rc"] + 2 * bekker(w["front"], soil)["Rc"]
    return Rc / (M * g)


def robot_crr_brixius(fill, CI):
    w = wheel_loads(fill); M, _, _ = S.case(fill)
    return (2 * w["rear"] * brixius_crr(w["rear"], CI) + 2 * w["front"] * brixius_crr(w["front"], CI)) / (M * g)


if __name__ == "__main__":
    m = S.motor()
    for fill in (0, 1):
        print(f"--- {'empty' if fill == 0 else 'full'}: wheel loads {wheel_loads(fill)}")
        for mu in (0.3, 0.4, 0.5):
            d = dp_max_coulomb(fill, mu); print(f"  DP_max mu {mu}: traction-only {d['traction_only']:.1f} N, design {d['design']:.1f} N")
        print(f"  SG775 drawbar pull at 0.2 m/s: {dp_motor(fill, 0.2, m):.1f} N")
        for CI in (300e3, 600e3, 900e3, 1500e3):
            print(f"  Brixius CI {CI/1e3:.0f} kPa: Bn rear {mobility_number(wheel_loads(fill)['rear'], CI):.1f}, robot C_rr {robot_crr_brixius(fill, CI):.3f}, "
                  f"FDS k {fds_coefficient(fill, CI):.2e} (m/s)/N")
        for soil in BEKKER_SOILS:
            b = bekker(wheel_loads(fill)["rear"], soil)
            print(f"  Bekker {soil}: rear sinkage {b['z0']*1000:.1f} mm, robot C_rr {robot_crr_bekker(fill, soil):.3f}")
