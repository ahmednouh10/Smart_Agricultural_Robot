#!/usr/bin/env python3
"""Math model of the single-motor rear drive (one DC motor -> open differential, final drive n = 2).

One module for every prediction in VALIDATION.md, so the simulation runner, the figures and the documents use the
same equations and parameters. Equation numbers follow docs/Mathematical_Model.pdf.

    python3 tools/single_motor_model.py      # prints the requirement table and the motor check
"""
import math
import os

import numpy as np
import yaml

g = 9.81
WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MOTORS = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "motors.yaml")))

# ---------------------------------------------------------------- fixed inputs (VALIDATION_PLAN.md, section 2)
P = dict(M_e=35.6, M_f=35.6 + 4 * 3.08,      # mass empty / full tanks [kg]
         X_e=0.167, X_f=0.111,                # CoM ahead of the rear axle [m]
         H_e=0.317, H_f=0.333,                # CoM height [m]
         L=0.390, T=0.440, r=0.103,           # wheelbase, rear track, wheel radius [m]
         n=2.0, eta=0.85,                     # final drive (motor turns per wheel turn), drivetrain efficiency
         C_rr=0.10,                           # rolling resistance (ASSUMED, soft soil)
         theta=5.0, V=0.2, a=0.4,             # design slope [deg], cruise speed [m/s], start acceleration [m/s^2]
         wheel_mass_rear=1.560, wheel_mass_front=1.439)


def case(fill):
    """Mass, CoM x, CoM height for a tank fill 0..1 (mass and first moments interpolate linearly)."""
    M = P["M_e"] + fill * (P["M_f"] - P["M_e"])
    X = (P["M_e"] * P["X_e"] + fill * (P["M_f"] * P["X_f"] - P["M_e"] * P["X_e"])) / M
    H = (P["M_e"] * P["H_e"] + fill * (P["M_f"] * P["H_f"] - P["M_e"] * P["H_e"])) / M
    return M, X, H


def axle_loads(fill, theta_deg=0.0, a=0.0):
    """Eq. 6: front and rear axle normal forces [N] on a slope theta while accelerating at a."""
    M, X, H = case(fill); th = math.radians(theta_deg)
    Nf = M * (g * math.cos(th) * X - (g * math.sin(th) + a) * H) / P["L"]
    return Nf, M * g * math.cos(th) - Nf


def axle_torque(fill, theta_deg=0.0, a=0.0):
    """Eq. 5: total rear-axle torque [N m] (gravity + rolling resistance of all wheels + acceleration)."""
    M, _, _ = case(fill); th = math.radians(theta_deg)
    return (M * g * math.sin(th) + P["C_rr"] * M * g * math.cos(th) + M * a) * P["r"]


def motor_torque(fill, theta_deg=0.0, a=0.0, n=None, eta=None):
    return axle_torque(fill, theta_deg, a) / ((n or P["n"]) * (eta or P["eta"]))


def motor_speed(v=None, n=None):
    """Motor shaft speed [rad/s] at ground speed v."""
    return (n or P["n"]) * (v if v is not None else P["V"]) / P["r"]


def mu_needed(fill, theta_deg=0.0, a=0.0):
    """Lowest tyre-soil friction for which the rear wheels can drive.
    design:        all tractive force (incl. the driven wheels' own rolling resistance) / rear normal force (math model)
    traction_only: the driven wheels' rolling resistance is a moment inside the wheel, not ground grip (Gazebo model)"""
    M, _, _ = case(fill); th = math.radians(theta_deg)
    Nf, Nr = axle_loads(fill, theta_deg, a)
    design = axle_torque(fill, theta_deg, a) / P["r"] / Nr
    traction_only = (M * g * math.sin(th) + M * a + P["C_rr"] * Nf) / Nr
    return dict(design=design, traction_only=traction_only)


# ---------------------------------------------------------------- motor
def motor(name=None):
    m = dict(MOTORS["drive_options"][name or MOTORS["default_drive"]])
    m["T_stall"], m["T_rated"], m["w0"] = m["torque"], m["rated"], m["max_speed"]
    if "rated_current" in m:                                   # torque constant from the no-load and rated points
        m["k_t"] = m["T_rated"] / (m["rated_current"] - m["no_load_current"])
    return m


def motor_torque_limit(w_m, m):
    """Linear DC torque-speed line: T <= T_stall (1 - w / w0) (the same line the simulation controller applies)."""
    return m["T_stall"] * np.clip(1.0 - np.asarray(w_m) / m["w0"], 0.0, 1.0)


def motor_speed_at(T, m):
    """Speed [rad/s] on the motor line at torque T (full voltage)."""
    return m["w0"] * max(0.0, 1.0 - T / m["T_stall"])


def motor_current(T, m):
    """Armature current [A] = I0 + T / k_t (straight line through the datasheet's no-load and rated points)."""
    return m["no_load_current"] + T / m["k_t"]


def ground_speed_limit(fill, theta_deg, m):
    """Highest steady ground speed the motor can hold on a slope (full voltage) [m/s]."""
    return motor_speed_at(motor_torque(fill, theta_deg), m) / P["n"] * P["r"]


# ---------------------------------------------------------------- requirements (VALIDATION_PLAN.md, section 3)
CASES = [("empty, flat cruise", 0, 0.0, 0.0), ("empty, flat, accelerating", 0, 0.0, 0.4),
         ("empty, 5° steady climb", 0, 5.0, 0.0), ("empty, 5° start", 0, 5.0, 0.4),
         ("full, flat cruise", 1, 0.0, 0.0), ("full, flat, accelerating", 1, 0.0, 0.4),
         ("full, 5° steady climb", 1, 5.0, 0.0), ("full, 5° start", 1, 5.0, 0.4)]


def requirements():
    """Duty (student, 2026-11-11): the 5° slope is a short ramp, so the continuous case is full-tank flat cruise."""
    T_cont = motor_torque(1, 0.0, 0.0)
    T_peak = motor_torque(1, P["theta"], P["a"])
    return dict(T_rated_min=T_cont, T_stall_min=T_peak / 0.8, T_peak=T_peak, T_ramp_steady=motor_torque(1, P["theta"]),
                rpm_min=motor_speed() * 30 / math.pi, P_cont=T_cont * motor_speed(),
                P_ramp=motor_torque(1, P["theta"]) * motor_speed())


def motor_check(m):
    """Margins of motor m against the requirements (sizing rules: continuous <= rated, peak <= 80 % of stall)."""
    R = requirements(); out = {}
    out["cont_pct_rated"] = 100 * R["T_rated_min"] / m["T_rated"]
    out["cont_pct_rated_empty"] = 100 * motor_torque(0) / m["T_rated"]
    out["peak_pct_stall"] = 100 * R["T_peak"] / m["T_stall"]
    out["rpm_flat_full"] = motor_speed_at(R["T_rated_min"], m) * 30 / math.pi
    out["rpm_ramp_full"] = motor_speed_at(R["T_ramp_steady"], m) * 30 / math.pi
    out["v_flat_full_max"] = ground_speed_limit(1, 0.0, m)
    out["v_ramp_full_max"] = ground_speed_limit(1, P["theta"], m)
    out["I_flat_full"] = motor_current(R["T_rated_min"], m)
    out["I_ramp_full"] = motor_current(R["T_ramp_steady"], m)
    out["I_peak"] = motor_current(R["T_peak"], m)
    out["P_rated_out"] = m["T_rated"] * motor_speed_at(m["T_rated"], m)
    out["pass_cont"] = R["T_rated_min"] <= m["T_rated"]
    out["pass_peak"] = R["T_peak"] <= 0.8 * m["T_stall"]
    out["pass_speed"] = out["rpm_flat_full"] >= R["rpm_min"]
    return out


# ---------------------------------------------------------------- dynamic predictions
def constant_torque_run(fill, T_cmd, m, t_end=120.8, dt=1e-3, x_stop=None):
    """Paper test E2 on flat ground: constant motor torque T_cmd, capped by the motor line.
    M dv/dt = n eta T_m / r - C_rr M g (rotating inertia of the wheels neglected). Returns t, x, v arrays."""
    M, _, _ = case(fill); n, eta, r = P["n"], P["eta"], P["r"]
    t = np.arange(0.0, t_end, dt); x = np.zeros_like(t); v = np.zeros_like(t)
    for k in range(1, len(t)):
        Tm = min(T_cmd, float(motor_torque_limit(n * v[k - 1] / r, m)))
        F = n * eta * Tm / r - P["C_rr"] * M * g
        if v[k - 1] <= 0.0 and F <= 0.0: F = 0.0                # static: rolling resistance cannot pull backwards
        v[k] = max(0.0, v[k - 1] + F / M * dt); x[k] = x[k - 1] + v[k] * dt
        if x_stop is not None and x[k] >= x_stop: return t[:k + 1], x[:k + 1], v[:k + 1]
    return t, x, v


def unequal_grip(fill, theta_deg, mu_low, a=0.0):
    """Open differential with one rear tyre on low grip: both rear wheels get the same torque, so the low-grip wheel
    limits the total ground force to 2 mu_low N_wheel (N_wheel = N_r / 2). Compared with the force needed:
    design (math model, incl. the driven wheels' rolling resistance) and traction-only (Gazebo)."""
    M, _, _ = case(fill); th = math.radians(theta_deg)
    Nf, Nr = axle_loads(fill, theta_deg, a)
    F_avail = 2 * mu_low * Nr / 2
    need_design = axle_torque(fill, theta_deg, a) / P["r"]
    need_traction = M * g * math.sin(th) + M * a + P["C_rr"] * Nf
    return dict(F_avail=F_avail, need_design=need_design, need_traction=need_traction,
                drives_design=F_avail >= need_design, drives_traction=F_avail >= need_traction)


if __name__ == "__main__":
    print(f"motor speed at {P['V']} m/s: {motor_speed():.3f} rad/s = {motor_speed() * 30 / math.pi:.1f} rpm")
    print(f"{'case':28s} {'T_axle':>7s} {'T_m':>6s} {'kg cm':>6s} {'P_m W':>6s} {'N_r':>5s} {'mu des':>6s} {'mu tr':>6s}")
    for name, fill, th, a in CASES:
        mu = mu_needed(fill, th, a)
        print(f"{name:28s} {axle_torque(fill, th, a):7.2f} {motor_torque(fill, th, a):6.2f} {motor_torque(fill, th, a) / 0.0980665:6.1f} "
              f"{motor_torque(fill, th, a) * motor_speed():6.1f} {axle_loads(fill, th, a)[1]:5.0f} {mu['design']:6.2f} {mu['traction_only']:6.2f}")
    R = requirements(); print({k: round(v, 3) for k, v in R.items()})
    m = motor(); print(m["motor"]); print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in motor_check(m).items()})
