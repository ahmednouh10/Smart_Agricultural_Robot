#!/usr/bin/env python3
"""Derive the CANDIDATE gains of the firmware drive speed loop (STEP3_DESIGN.md 4.4 and RULES.md amendment A1) from motors.yaml.

Plant (duty -> carrier angle, carrier = mean of the two rear wheels):  G(s) = w_c0 / (s (tau s + 1)),
  w_c0 = no-load carrier speed at the nominal voltage, tau = J_c / b,  b = T_c,stall / w_c0,
  T_c,stall = T_stall * gear * eta,  J_c = m r^2 + J_rot gear^2  (empty 35.6 kg ... full 47.9 kg).
Loop: duty = FF + kp e + ki int(e) + kd de/dt with the velocity and acceleration feed-forward
  FF = (v_ref + tau_ff a_ref) / w_c0 (x V_nom/V_bat), tau_ff = tau_d (mid-range tau).
Error characteristic (FF removes the reference):  tau s^3 + (1 + w_c0 kd) s^2 + w_c0 kp s + w_c0 ki = 0.
Triple pole at -p for tau_d = (tau_empty + tau_full)/2:
  kd = (3 p tau_d - 1)/w_c0,  kp = 3 p^2 tau_d / w_c0,  ki = p^3 tau_d / w_c0.
  python3 drive_candidate.py            print the derivation and the robustness table
  python3 drive_candidate.py --check    exit 1 if the gains in motors.yaml differ from the derivation (3 significant digits)
Not approved by the student: the gains stay CANDIDATE. No rolling-resistance or slope feed-forward (needs separate approval)."""
import argparse, math, os, sys
import numpy as np, yaml

SRC = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MASS_EMPTY, MASS_FULL, WHEEL_R = 35.6, 47.9, 0.103     # kg (MASS_AND_DRIVETRAIN / mass target), m (controllers.yaml)


def derive(M):
    d = M["drive_options"][M["default_drive"]]; sp = M["sim_plant"]["drive"]; sl = M["hardware"]["axes"]["drive"]["speed_loop"]
    gear = d["gearbox_ratio"] * d["ratio"]; eta = d["gearbox_efficiency"] * d["efficiency"]
    w0 = d["motor_no_load_rpm"] * 2 * math.pi / 60.0; wc0 = w0 / gear
    Tc = d["motor_stall_torque"] * gear * eta; b = Tc / wc0; Jrot = sp["rotor_inertia"] * gear ** 2
    taus = {k: (m * WHEEL_R ** 2 + Jrot) / b for k, m in (("empty", MASS_EMPTY), ("full", MASS_FULL))}
    td = 0.5 * (taus["empty"] + taus["full"]); p = float(sl["pole"])
    kd = (3 * p * td - 1) / wc0; kp = 3 * p * p * td / wc0; ki = p ** 3 * td / wc0
    return dict(w_c0=wc0, T_c_stall=Tc, b=b, J_rot_reflected=Jrot, tau=taus, tau_d=td, pole=p, kp=kp, ki=ki, kd=kd, tau_ff=td, wc0=wc0)


def poles(g, tau, wc0):
    return np.roots([tau, 1 + wc0 * g["kd"], wc0 * g["kp"], wc0 * g["ki"]])


def r3(x): return float(f"{x:.3g}")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--check", action="store_true"); a = ap.parse_args()
    M = yaml.safe_load(open(os.path.join(SRC, "greenhouse_robot_bringup", "config", "motors.yaml")))
    g = derive(M); sl = M["hardware"]["axes"]["drive"]["speed_loop"]
    if a.check:
        bad = [k for k in ("kp", "ki", "kd", "tau_ff") if abs(float(sl[k]) - r3(g[k])) > 1e-12]
        for k in bad: print(f"motors.yaml speed_loop.{k} = {sl[k]} but the derivation gives {r3(g[k])}", file=sys.stderr)
        stable = all(np.all(poles(g, t, g["w_c0"]).real < 0) for t in np.linspace(0.10, 0.18, 9))
        if not stable: print("closed loop not stable over tau 0.10..0.18 s", file=sys.stderr)
        sys.exit(1 if bad or not stable else 0)
    print(f"w_c0 {g['w_c0']:.4f} rad/s, T_c,stall {g['T_c_stall']:.2f} N m, b {g['b']:.3f} N m s/rad, J_rot reflected {g['J_rot_reflected']:.3f} kg m^2")
    print(f"tau empty {g['tau']['empty']:.4f} s, full {g['tau']['full']:.4f} s, design tau_d {g['tau_d']:.4f} s, pole {g['pole']} rad/s")
    print(f"kp {g['kp']:.4f}  ki {g['ki']:.4f}  kd {g['kd']:.4f}  tau_ff {g['tau_ff']:.4f}   (motors.yaml: {sl['kp']}, {sl['ki']}, {sl['kd']}, {sl['tau_ff']})")
    for t in (0.10, g["tau"]["empty"], g["tau_d"], g["tau"]["full"], 0.18):
        r = poles(g, t, g["w_c0"]); print(f"  plant tau {t:.3f} s: poles {np.round(r, 2)}  max Re {r.real.max():.2f}")


if __name__ == "__main__":
    main()
