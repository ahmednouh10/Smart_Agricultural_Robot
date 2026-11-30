"""Shared helpers for the Pinocchio arm-dynamics analysis (RULES: sim_results/pinocchio_dynamics/RULES.md).

The dynamic model is built ONLY from the MJCF that arm_sim.launch.py runs (generate_mjcf.py --track A --arm effort),
regenerated here with the unchanged generator. Pinocchio 4.1.0 (ros-humble-pinocchio), system Python 3.10.

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
"""
import hashlib
import json
import math
import os
import subprocess
import sys

import numpy as np
import pinocchio as pin
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
WS = os.path.dirname(TOOLS)                                            # .../ros2_ws (this checkout)
OUT = os.path.join(WS, "sim_results", "pinocchio_dynamics")
MODEL_DIR = os.path.join(OUT, "model")
MJCF = os.path.join(MODEL_DIR, "robot_arm.xml")
GEN = os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts", "generate_mjcf.py")
GEN_ARGS = ["--track", "A", "--arm", "effort", "--world", "flat", "--visual"]     # = arm_sim.launch.py (+ meshes for RViz)

ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
SHORT = ["lift", "shoulder", "elbow", "pitch"]
UNIT = ["N", "N m", "N m", "N m"]
HOME = np.array([0.2, 0.0, 0.0, 0.0])                                  # tools/stage_b/common.py HOME (SRDF home, lift 0.2 m)
REACH_T = 4.0                                                          # s, student requirement 2026-11-29 (average reach time)
DT = 0.001                                                             # s, trajectory sampling (RULES §2)
SLOPE_DEG = 5.0                                                        # RULES §2 G5, same slope as tools/arm_model.py
SEED = 20261129


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def generate_mjcf(out=MJCF):
    """Regenerate the arm-sim MJCF with the unchanged generator (needs ROS + the workspace install for xacro)."""
    os.makedirs(os.path.dirname(out), exist_ok=True)
    r = subprocess.run([sys.executable, GEN, *GEN_ARGS, "--out", out], capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"generate_mjcf.py failed:\n{r.stdout}\n{r.stderr}")
    return out


def load_full(path=MJCF):
    return pin.buildModelFromMJCF(path)


def reduce_to_arm(full):
    """Lock every joint except the 4 arm joints at the neutral configuration (base at identity, others at 0)."""
    keep = {full.getJointId(n) for n in ARM}
    lock = [j for j in range(1, full.njoints) if j not in keep]
    red = pin.buildReducedModel(full, lock, pin.neutral(full))
    assert [red.names[j] for j in range(1, red.njoints)] == ARM, list(red.names)
    return red


def load_arm(path=MJCF):
    full = load_full(path)
    return full, reduce_to_arm(full)


def add_point_masses(model, items):
    """Copy of `model` with each item {joint, mass, com (that joint's frame, m)} added to that joint's inertia as a point
    mass (zero rotational inertia about its own COM)."""
    out = pin.Model(model)
    for it in items:
        jid = out.getJointId(it["joint"])
        if jid >= out.njoints:
            raise KeyError(f"unknown joint {it['joint']!r}")
        out.inertias[jid] = out.inertias[jid] + pin.Inertia(float(it["mass"]), np.asarray(it["com"], dtype=float), np.zeros((3, 3)))
    return out


def visual_model(model, path=MJCF):
    """Visual geometry of the (reduced) model from the MJCF, for RViz."""
    return pin.buildGeomFromMJCF(model, path, pin.GeometryType.VISUAL)


def limits():
    y = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_moveit_config", "config", "joint_limits.yaml")))["joint_limits"]
    return np.array([y[n]["max_velocity"] for n in ARM]), np.array([y[n]["max_acceleration"] for n in ARM])


def motors():
    return yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "motors.yaml")))


def quintic(q0, q1, T, dt=DT):
    """Synchronised minimum-jerk move q0 -> q1 in T s: zero velocity and acceleration at both ends."""
    n = max(2, int(round(T / dt)) + 1)
    t = np.linspace(0.0, T, n); s = t / T
    p = 10 * s**3 - 15 * s**4 + 6 * s**5
    pd = (30 * s**2 - 60 * s**3 + 30 * s**4) / T
    pdd = (60 * s - 180 * s**2 + 120 * s**3) / T**2
    d = np.asarray(q1, float) - np.asarray(q0, float)
    return t, q0 + np.outer(p, d), np.outer(pd, d), np.outer(pdd, d)


QUINTIC_VPEAK = 15.0 / 8.0                  # peak |s'| x T
QUINTIC_APEAK = 10.0 / math.sqrt(3.0)       # peak |s''| x T^2


def t_min(dq, vmax, amax):
    """Shortest quintic duration that keeps every joint inside its velocity and acceleration limit."""
    dq = np.abs(np.asarray(dq, float))
    tv = QUINTIC_VPEAK * dq / vmax
    ta = np.sqrt(QUINTIC_APEAK * dq / amax)
    return float(max(tv.max(), ta.max())), tv, ta


def slope_gravity(phi, deg=SLOPE_DEG, g=9.81):
    """Gravity in the base frame when the parked base stands on a slope of `deg`, downhill direction phi (rad)."""
    a = math.radians(deg)
    return np.array([g * math.sin(a) * math.cos(phi), g * math.sin(a) * math.sin(phi), -g * math.cos(a)])


def frame_in_footprint(model, data, q, frame):
    """Position of `frame` in base_footprint (the frame of the target set's 'cut' points)."""
    pin.framesForwardKinematics(model, data, q)
    bf = data.oMf[model.getFrameId("base_footprint")]
    return (bf.inverse() * data.oMf[model.getFrameId(frame)]).translation.copy()


def load_targets():
    b2 = json.load(open(os.path.join(WS, "sim_results", "stage_b", "b2_plan.json")))
    return b2["targets"]
