#!/usr/bin/env python3
"""Kinematic and static analysis of the CAD steering linkage. Writes tools/steering_linkage/linkage_analysis.json
and linkage_analysis.png. Static transmission by virtual work: F_nut ds = tau_L d(delta_L) + tau_R d(delta_R).
Usage: python3 analyse_linkage.py"""
import os, sys, json, math, numpy as np, yaml
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.join(HERE, "..", "..")
sys.path.insert(0, os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts"))
from steering_linkage import Linkage, bicycle, kingpin_limit, nut_transmission, transmission_angles
from generate_mjcf import expand_urdf      # needs the workspace sourced (xacro, ament index)
import xml.etree.ElementTree as ET
lk = Linkage(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "steering_linkage.yaml"))
mot = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "motors.yaml")))["steering"]
ack = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "controllers_effort.yaml")))["ackermann_steering_controller"]["ros__parameters"]
WB, TRACK = ack["wheelbase"], ack["front_wheel_track"]          # same geometry as the ackermann controller
LIM = kingpin_limit(ET.fromstring(expand_urdf(0.0)).findall("joint"))   # kingpin joint limit, expanded URDF (= generator)
q0 = lk.straight(); s0 = q0["s"]
sw = lk.sweep(s0 - 0.07, s0 + 0.07, 6001)
s = np.array([q["s"] for q in sw]) - s0; dl = np.array([q["delta"]["left"] for q in sw]); dr = np.array([q["delta"]["right"] for q in sw])
mu = np.array([[m_["A"], m_["K_left"], m_["K_right"]] for m_ in (transmission_angles(q, lk.KP) for q in sw)])
mu = np.minimum(mu, 180 - mu)                  # transmission angle folded to 0..90 deg (90 = ideal, 0 = dead point)
inside = (np.abs(dl) <= LIM) & (np.abs(dr) <= LIM)
# Ackermann: ideal outer angle for the linkage's inner angle; error = linkage outer - ideal outer
inner = np.where(dl >= 0, dl, -dr); outer = np.where(dl >= 0, dr, -dl)
ideal_outer = np.arctan(1.0 / (1.0 / np.tan(np.maximum(inner, 1e-9)) + TRACK / WB))
ack_err = np.degrees(outer - ideal_outer)
# virtual work: nut force per (equal) kingpin torque tau on both wheels: F = tau (|d dl/ds| + |d dr/ds|)
gl, gr = np.gradient(dl, s), np.gradient(dr, s)
eta = mot["efficiency"]
T_scrub = {"soil_stationary": 3.52, "concrete_stationary": 5.62, "rolling_correction": 1.05}   # N m per wheel, MASS_AND_DRIVETRAIN 6.0
res = dict(straight_ahead=dict(s_nut=s0, delta_left=q0["delta"]["left"], delta_right=q0["delta"]["right"],
                               crank_deg=math.degrees(q0["phi"]), mu_deg=transmission_angles(q0, lk.KP)),
           nut_travel_within_kingpin_limits_mm=[1e3 * float(s[inside].min()), 1e3 * float(s[inside].max())],
           steer_at_travel_ends_deg=dict(left=[math.degrees(dl[inside][0]), math.degrees(dl[inside][-1])], right=[math.degrees(dr[inside][0]), math.degrees(dr[inside][-1])]),
           min_transmission_angle_deg_within_limits=dict(zip(["A_coupler_crank", "K_left", "K_right"], [float(v) for v in mu[inside].min(0)])),
           ackermann_outer_error_deg_at_inner={f"{a}deg": float(np.interp(math.radians(a), inner[inside & (dl >= 0)], ack_err[inside & (dl >= 0)])) for a in (5, 10, 20, 30, 39)},
           steering_gain_deg_per_mm_at_straight=dict(left=float(np.degrees(np.interp(0, s, gl)) * 1e-3), right=float(np.degrees(np.interp(0, s, gr)) * 1e-3)))
F_unit = (np.abs(gl) + np.abs(gr))                                   # N of nut force per N m on each kingpin
res["nut_force_per_kingpin_Nm"] = dict(straight=float(np.interp(0, s, F_unit)), max_within_limits=float(F_unit[inside].max()))
K_TR = nut_transmission(mot)
Tm = lambda F: F / (K_TR * eta)                                      # motor torque for nut force F
res["motor_torque_Nm"] = {k: dict(straight=Tm(v * np.interp(0, s, F_unit)), worst_within_limits=Tm(v * F_unit[inside].max())) for k, v in T_scrub.items()}
res["motor_holding_torque_Nm"] = mot["torque"]
# usable nut travel: soil-stationary scrub on both wheels needs <= 50 % of the holding torque (the stepper sizing rule
# of the arm, motors.yaml) and both kingpins inside +-LIM. Near the coupler-crank dead point (right turns) F_unit grows
# without bound, so this rule sets the right-turn limit.
ok = inside & (Tm(T_scrub["soil_stationary"] * F_unit) <= 0.5 * mot["torque"])
i0 = int(np.argmin(np.abs(s))); lo = i0; hi = i0
while lo > 0 and ok[lo - 1]: lo -= 1
while hi < len(s) - 1 and ok[hi + 1]: hi += 1
res["usable_travel_rule"] = f"both kingpins within +-{LIM} rad and soil-stationary scrub (3.52 N m per wheel) needs <= 50 % holding torque"
res["usable_nut_travel_mm"] = [1e3 * float(s[lo]), 1e3 * float(s[hi])]
b_lo, b_hi = bicycle(dl[lo], dr[lo]), bicycle(dl[hi], dr[hi])
res["usable_steer_deg"] = dict(right_turn=dict(left=math.degrees(dl[lo]), right=math.degrees(dr[lo]), bicycle=math.degrees(b_lo)),
                               left_turn=dict(left=math.degrees(dl[hi]), right=math.degrees(dr[hi]), bicycle=math.degrees(b_hi)))
res["coupler_crank_dead_point_mm"] = 1e3 * float(s.min())
res["min_turn_radius_rear_axle_m"] = dict(right_turn=WB / math.tan(abs(b_lo)), left_turn=WB / math.tan(b_hi))
res["nut_force_limit_N"] = mot["torque"] * K_TR * eta
json.dump(res, open(os.path.join(HERE, "linkage_analysis.json"), "w"), indent=1)
print(json.dumps(res, indent=1))
fig, ax = plt.subplots(2, 2, figsize=(13, 9)); ax = ax.ravel()
ax[0].plot(1e3 * s, np.degrees(dl), label="left"); ax[0].plot(1e3 * s, np.degrees(dr), label="right")
for a in (-LIM, LIM): ax[0].axhline(math.degrees(a), color="k", ls=":", lw=0.8)
ax[0].set_xlabel("nut travel from straight ahead [mm]"); ax[0].set_ylabel("steer angle [deg]"); ax[0].legend(); ax[0].grid(); ax[0].set_title("knuckle angles vs nut position")
m = inside & (dl >= 0)
ax[1].plot(np.degrees(inner[m]), np.degrees(outer[m]), label="CAD linkage"); ax[1].plot(np.degrees(inner[m]), np.degrees(ideal_outer[m]), "--", label="ideal Ackermann")
ax[1].set_xlabel("inner wheel [deg]"); ax[1].set_ylabel("outer wheel [deg]"); ax[1].legend(); ax[1].grid(); ax[1].set_title("outer vs inner (left turn)")
ax[2].plot(1e3 * s, mu); ax[2].legend(["coupler-crank (A)", "tie rod-arm left", "tie rod-arm right"]); ax[2].set_xlabel("nut travel [mm]"); ax[2].set_ylabel("transmission angle [deg]"); ax[2].grid()
ax[3].plot(1e3 * s, F_unit); ax[3].set_xlabel("nut travel [mm]"); ax[3].set_ylabel("nut force per N m on each kingpin [N]"); ax[3].grid(); ax[3].set_title("static transmission")
fig.tight_layout(); fig.savefig(os.path.join(HERE, "linkage_analysis.png"), dpi=110)
