"""Shared helpers of the A5 close-range refinement analysis scripts (pure Python + numpy, no ROS, no simulator, no rendering).

Every number comes from a file of the repository (read here) or is a named ASSUMED constant in the script that uses it.
Run order: run_all.py runs every analysis script and writes one results.json that render_note.py turns into the design note."""
import json
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.normpath(os.path.join(HERE, "..", ".."))                   # ros2_ws
REPO = os.path.normpath(os.path.join(WS, ".."))
SRC = os.path.join(WS, "src")
CFG_BRINGUP = os.path.join(SRC, "greenhouse_robot_bringup", "config")
CFG_MOVEIT = os.path.join(SRC, "greenhouse_robot_moveit_config", "config")
XACRO_BODY = os.path.join(SRC, "greenhouse_robot_description", "urdf", "greenhouse_robot_body.xacro")
MANIFEST = os.path.join(SRC, "greenhouse_robot_mujoco", "config", "tomato_aisle_manifest.json")
OUT_DIR = os.path.join(REPO, "docs", "rnd", "2026-12-05", "drafts", "servo", "analysis")
sys.path.insert(0, os.path.join(WS, "tools"))


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def load_json(path):
    with open(path) as f:
        return json.load(f)


def git_show(ref_path, repo=REPO):
    """Text of `ref:path` from git (read only), or None when the ref or path does not exist."""
    r = subprocess.run(["git", "-C", repo, "show", ref_path], capture_output=True, text=True)
    return r.stdout if r.returncode == 0 else None


def load_arm_ik():
    """arm_ik.ArmIK built from the committed xacro (all joints of the body macro; `${lift_upper}` = 0.42 like the default macro argument).
    No ROS environment needed (arm_ik.load_urdf_root would call `ros2 pkg prefix`, so it is replaced here by a pure-XML read)."""
    import arm_ik
    root = ET.parse(XACRO_BODY).getroot()
    new = ET.Element("robot")
    for j in root.iter("joint"):
        for el in j.iter():
            for k, v in list(el.attrib.items()):
                if "${lift_upper}" in v:
                    el.set(k, v.replace("${lift_upper}", "0.42"))
        new.append(j)
    arm_ik.load_urdf_root = lambda urdf=None: new
    return arm_ik.ArmIK()


def joint_limits_moveit():
    """MoveIt joint_limits.yaml -> {joint: (vmax, amax)} for the four arm joints (the approved motion envelope)."""
    jl = load_yaml(os.path.join(CFG_MOVEIT, "joint_limits.yaml"))["joint_limits"]
    return {j: (float(jl[j]["max_velocity"]), float(jl[j]["max_acceleration"])) for j in
            ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")}


ARM = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")


def trapezoid_time(dist, vmax, amax):
    """Minimum time of a rest-to-rest move of `dist` with speed limit vmax and acceleration limit amax (trapezoid, triangle when short)."""
    d = abs(float(dist))
    if d < 1e-12:
        return 0.0
    if d >= vmax * vmax / amax:
        return d / vmax + vmax / amax
    return 2.0 * math.sqrt(d / amax)


def sync_move_time(dq, limits=None):
    """Lower bound of a synchronised 4-joint rest-to-rest move: the slowest joint decides (each at its own trapezoid minimum)."""
    lim = limits or joint_limits_moveit()
    t = [trapezoid_time(dq[k], *lim[j]) for k, j in enumerate(ARM)]
    return max(t), dict(zip(ARM, t))


def write_json(obj, name):
    os.makedirs(OUT_DIR, exist_ok=True)
    p = os.path.join(OUT_DIR, name)
    with open(p, "w") as f:
        json.dump(obj, f, indent=1, default=float)
    return p


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
