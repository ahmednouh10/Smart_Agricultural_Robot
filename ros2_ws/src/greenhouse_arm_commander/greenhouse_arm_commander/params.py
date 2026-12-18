"""Readers for the configuration files the commander shares with the rest of the system (single source of numbers).

  joint_limits.yaml        (greenhouse_robot_moveit_config)  -> VMAX / AMAX of the four arm joints
  pilz_cartesian_limits    (greenhouse_robot_moveit_config)  -> Cartesian limits of the line profile
  cut_tolerances.yaml      (greenhouse_robot_bringup)        -> path / goal tolerances of the cut approach
  greenhouse_robot.srdf    (greenhouse_robot_moveit_config)  -> named group states (stow, home, ...)
  dls_calibration (selected prm)  -> installed as config/dls_selected.json, checked against the source file by a unit test
"""
import json
import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .kinematics import ARM


def load_joint_limits(path):
    jl = yaml.safe_load(open(path))["joint_limits"]
    return np.array([jl[j]["max_velocity"] for j in ARM]), np.array([jl[j]["max_acceleration"] for j in ARM])


def load_cartesian_limits(path):
    return yaml.safe_load(open(path))["cartesian_limits"]


def load_cut_tolerances(path):
    """(path_tol, goal_tol) dicts joint -> tolerance from cut_tolerances.yaml 'approach'."""
    d = yaml.safe_load(open(path))["approach"]
    return {j: float(d["path"][j]) for j in ARM}, {j: float(d["goal"][j]) for j in ARM}


def load_view_tolerance(path):
    """dict joint -> goal tolerance of moves that only look or back away (cut_tolerances.yaml 'view'), None when the file has none."""
    d = yaml.safe_load(open(path)).get("view")
    return {j: float(d["goal"][j]) for j in ARM} if d else None


def load_srdf_group_states(path, group="arm"):
    """name -> np.array([lift, shoulder, elbow, wrist_pitch]) from the SRDF <group_state> entries of the group."""
    out = {}
    for gs in ET.parse(path).getroot().findall("group_state"):
        if gs.get("group") != group:
            continue
        vals = {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
        if all(j in vals for j in ARM):
            out[gs.get("name")] = np.array([vals[j] for j in ARM])
    return out


def load_dls_selected(path):
    """Selected DLS damping parameters. Accepts the full dls_calibration.json or the exported dls_selected.json."""
    d = json.load(open(path))
    return dict(d["selected"]["prm"]) if "selected" in d and "prm" in d["selected"] else dict(d["prm"])


def export_dls_selected(calibration_json, out_path):
    """Write the small config file (selected parameters + provenance) from the calibration file."""
    d = json.load(open(calibration_json))
    json.dump(dict(source="ros2_ws/sim_results/comparison/dls_calibration.json", n_calibration_approaches=d["n"],
                   success_rate=d["selected"]["success"], prm=d["selected"]["prm"]), open(out_path, "w"), indent=1)
