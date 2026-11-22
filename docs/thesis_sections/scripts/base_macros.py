#!/usr/bin/env python3
"""LaTeX macros for the mobile-base part of Section 3.3, read from the configuration and analysis files (no hand-typed
numbers): motors.yaml, controllers_effort.yaml, mujoco_model.yaml, steering_controller.yaml, steering_linkage.yaml,
tools/steering_linkage/{linkage_analysis,check_linkage_mujoco}.json. Writes tables/base_macros.tex.
    python3 docs/thesis_sections/scripts/base_macros.py
"""
import json
import math
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
WS = os.path.join(REPO, "ros2_ws")
Y = lambda *p: yaml.safe_load(open(os.path.join(WS, *p)))
mot = Y("src/greenhouse_robot_bringup/config/motors.yaml")
ctl = Y("src/greenhouse_robot_bringup/config/controllers_effort.yaml")
mj = Y("src/greenhouse_robot_mujoco/config/mujoco_model.yaml")
sc = Y("src/greenhouse_robot_mujoco/config/steering_controller.yaml")
sl = Y("src/greenhouse_robot_mujoco/config/steering_linkage.yaml")
la = json.load(open(os.path.join(WS, "tools/steering_linkage/linkage_analysis.json")))
ck = json.load(open(os.path.join(WS, "tools/steering_linkage/check_linkage_mujoco.json")))

drv = mot["drive_options"][mot["default_drive"]]
st = mot["steering"]
dec = ctl["differential_effort_controller"]["ros__parameters"]
ack = ctl["ackermann_steering_controller"]["ros__parameters"]
r = ack["rear_wheels_radius"]
k_tr = 2 * math.pi * st["belt_ratio"] / st["screw_lead"]
F_max = st["torque"] * k_tr * st["efficiency"]
m_rot = st["rotor_inertia"] * k_tr ** 2
v_nut = sc["max_speed_fraction"] * st["max_speed"] / k_tr
L = sl["lengths"]
ack_err = max(abs(v) for v in la["ackermann_outer_error_deg_at_inner"].values())

m = {
    # drive
    "DrvStall": f"{drv['torque']:.1f}", "DrvNoLoad": f"{drv['max_speed']:.2f}", "DrvRatio": f"{drv['ratio']:.0f}",
    "DrvEff": f"{drv['efficiency']:.2f}", "DrvRated": f"{drv['rated']:.2f}",
    "DrvWheelTorque": f"{drv['torque'] * drv['ratio'] * drv['efficiency'] / drv['shared_by']:.2f}",
    "DrvWheelSpeed": f"{drv['max_speed'] / drv['ratio']:.3f}",
    "DrvVmax": f"{drv['max_speed'] / drv['ratio'] * r:.3f}",
    "DrvGearbox": f"{drv['gearbox_ratio']:.1f}", "DrvGearboxEff": f"{drv['gearbox_efficiency']:.2f}",
    "SpdKp": f"{dec['speed_pid']['p']:g}", "SpdKi": f"{dec['speed_pid']['i']:g}", "SpdIclamp": f"{dec['speed_pid']['i_clamp']:g}",
    "SpdIlimit": f"{dec['speed_pid']['i'] * dec['speed_pid']['i_clamp']:g}",
    "WheelAccel": f"{dec['max_wheel_accel']:.2f}", "BaseAccel": f"{dec['max_wheel_accel'] * r:.1f}",
    "Wheelbase": f"{ack['wheelbase']:.2f}", "KingpinTrack": f"{ack['front_wheel_track']:.2f}", "WheelR": f"{r:.3f}",
    "RefTimeout": f"{ack['reference_timeout']:g}",
    # contact / solver
    "TyreMu": f"{mj['contact']['mu']:g}", "Crr": f"{mj['contact']['crr']:.2f}", "Patch": f"{mj['contact']['patch_radius']:g}",
    "TimeConst": f"{mj['contact']['timeconst']:g}", "DampRatio": f"{mj['contact']['dampratio']:g}",
    "Timestep": f"{1000 * mj['solver']['timestep']:g}", "Iterations": f"{mj['solver']['iterations']}",
    "ConnTimeConst": f"{mj['steering']['connect_solref'][0]:g}",
    # steering linkage
    "LkCoupler": f"{1000 * L['coupler_NA']:.2f}", "LkCrankA": f"{1000 * L['crank_PA']:.2f}", "LkCrankC": f"{1000 * L['crank_PC']:.2f}",
    "LkTieRod": f"{1000 * L['tie_rod_left']:.1f}", "LkKnuckle": f"{1000 * L['knuckle_arm_left']:.2f}",
    "StHold": f"{st['torque']:.2f}", "StMaxSpeed": f"{st['max_speed']:.1f}", "StLead": f"{1000 * st['screw_lead']:.2f}",
    "StBelt": f"{st['belt_ratio']:g}", "StEff": f"{st['efficiency']:.2f}", "StRotor": f"{1e6 * st['rotor_inertia']:.1f}",
    "NutFmax": f"{F_max:.0f}", "NutArmature": f"{m_rot:.0f}", "NutVmax": f"{1000 * v_nut:.1f}",
    "NutKp": f"{sc['nut_pid']['p']:.3g}".replace("e+0", r"\times10^{") + "}" if "e" in f"{sc['nut_pid']['p']:.3g}" else f"{sc['nut_pid']['p']:g}",
    "NutKd": f"{sc['nut_pid']['d']:.3g}".replace("e+0", r"\times10^{") + "}" if "e" in f"{sc['nut_pid']['d']:.3g}" else f"{sc['nut_pid']['d']:g}",
    "NutSpeedFrac": f"{100 * sc['max_speed_fraction']:.0f}", "NutAccelFrac": f"{100 * sc['accel_torque_fraction']:.0f}",
    "LkGain": f"{la['steering_gain_deg_per_mm_at_straight']['left']:.2f}",
    "LkDead": f"{la['coupler_crank_dead_point_mm']:.1f}",
    "LkUseLo": f"{la['usable_nut_travel_mm'][0]:.1f}", "LkUseHi": f"{la['usable_nut_travel_mm'][1]:.1f}",
    "LkSteerRight": f"{abs(la['usable_steer_deg']['right_turn']['bicycle']):.1f}",
    "LkSteerLeft": f"{la['usable_steer_deg']['left_turn']['bicycle']:.1f}",
    "LkRminRight": f"{la['min_turn_radius_rear_axle_m']['right_turn']:.2f}",
    "LkRminLeft": f"{la['min_turn_radius_rear_axle_m']['left_turn']:.2f}",
    "LkAckErr": f"{ack_err:.1f}",
    "LkClosure": f"{ck['kinematics_vs_analytic']['max_connect_violation_mm']:.3f}",
    "LkAngleErr": f"{max(ck['kinematics_vs_analytic']['max_abs_error_deg'].values()):.3f}",
}
with open(os.path.join(os.path.dirname(HERE), "tables", "base_macros.tex"), "w") as f:
    f.write("% GENERATED by scripts/base_macros.py from the configuration and analysis files; do not edit.\n")
    for k, v in m.items():
        f.write(f"\\newcommand{{\\{k}}}{{{v}}}\n")
print(open(os.path.join(os.path.dirname(HERE), "tables", "base_macros.tex")).read())

# ---------------------------------------------------------------- arm control table (controllers_effort.yaml, cut_tolerances.yaml, URDF limits)
import subprocess, xml.etree.ElementTree as ET  # noqa: E401,E402
arm = ctl["arm_controller"]["ros__parameters"]
cut = Y("src/greenhouse_robot_bringup/config/cut_tolerances.yaml")["approach"]
jl = Y("src/greenhouse_robot_moveit_config/config/joint_limits.yaml")["joint_limits"]
eff = {}
try:
    x = subprocess.run(["xacro", os.path.join(WS, "src/greenhouse_robot_description/urdf/greenhouse_robot.urdf.xacro"),
                        "sim_mode:=mock"], capture_output=True, text=True, check=True).stdout
    eff = {j.get("name"): float(j.find("limit").get("effort")) for j in ET.fromstring(x).findall("joint") if j.find("limit") is not None}
except Exception as e:  # xacro needs the workspace sourced
    raise SystemExit(f"source the workspace first: {e}")
names = dict(lift_joint=("lift", "N", "m"), shoulder_joint=("shoulder", "N\\,m", "rad"),
             elbow_joint=("elbow", "N\\,m", "rad"), wrist_pitch_joint=("wrist pitch", "N\\,m", "rad"))
with open(os.path.join(os.path.dirname(HERE), "tables", "tab_arm_control.tex"), "w") as f:
    f.write("% GENERATED by scripts/base_macros.py from controllers_effort.yaml, cut_tolerances.yaml, joint_limits.yaml"
            " and the URDF; do not edit.\n")
    f.write("\\begin{tabular}{lrrrrrrrr}\n\\toprule\n"
            "Joint & $K_p$ & $K_i$ & $K_d$ & effort limit & $\\dot q_{\\max}$ & $\\ddot q_{\\max}$ & goal tol. & approach path tol.\\\\\n"
            "\\midrule\n")
    for j in arm["joints"]:
        g = arm["gains"][j]; lab, fu, qu = names[j]
        f.write(f"{lab} & {g['p']:g} & {g['i']:g} & {g['d']:g} & {eff[j]:.4g}~{fu} & {jl[j]['max_velocity']:g} & "
                f"{jl[j]['max_acceleration']:g} & {arm['constraints'][j]['goal']:g} & {cut['path'][j]:g}\\\\\n")
    f.write("\\bottomrule\n\\end{tabular}\n")
print(open(os.path.join(os.path.dirname(HERE), "tables", "tab_arm_control.tex")).read())
