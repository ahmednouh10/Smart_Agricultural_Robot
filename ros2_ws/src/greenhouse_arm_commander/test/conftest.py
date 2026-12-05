"""Shared fixtures. Needs a sourced ROS 2 Humble environment with greenhouse_robot_description and greenhouse_interfaces
(the URDF is produced by the same xacro command as ros2_ws/tools/arm_ik.py:load_urdf_root)."""
import os
import subprocess
import sys
import warnings

import pytest

warnings.filterwarnings("ignore")
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
WS = os.path.dirname(os.path.dirname(PKG))                      # ros2_ws
TOOLS = os.path.join(WS, "tools")
MOVEIT_CFG = os.path.join(WS, "src", "greenhouse_robot_moveit_config", "config")
BRINGUP_CFG = os.path.join(WS, "src", "greenhouse_robot_bringup", "config")
SIM = os.path.join(WS, "sim_results")
sys.path.insert(0, PKG)                                         # run from the source tree as well as from the install


@pytest.fixture(scope="session")
def urdf_xml():
    desc = subprocess.run(["ros2", "pkg", "prefix", "greenhouse_robot_description"], capture_output=True, text=True).stdout.strip()
    assert desc, "greenhouse_robot_description not found: source the workspace install first"
    return subprocess.run(["xacro", os.path.join(desc, "share", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"),
                           "sim_mode:=mock"], capture_output=True, text=True, check=True).stdout


@pytest.fixture(scope="session")
def urdf_file(urdf_xml, tmp_path_factory):
    p = tmp_path_factory.mktemp("urdf") / "robot.urdf"
    p.write_text(urdf_xml)
    return str(p)


@pytest.fixture(scope="session")
def kin(urdf_xml):
    from greenhouse_arm_commander.kinematics import ArmKinematics
    return ArmKinematics(urdf_xml)


@pytest.fixture(scope="session")
def cart():
    from greenhouse_arm_commander import params as P
    return P.load_cartesian_limits(os.path.join(MOVEIT_CFG, "pilz_cartesian_limits.yaml"))


@pytest.fixture(scope="session")
def limits():
    from greenhouse_arm_commander import params as P
    return P.load_joint_limits(os.path.join(MOVEIT_CFG, "joint_limits.yaml"))


@pytest.fixture(scope="session")
def calib():
    import json
    return json.load(open(os.path.join(SIM, "comparison", "dls_calibration.json")))


@pytest.fixture(scope="session")
def prm(calib):
    return dict(calib["selected"]["prm"])


@pytest.fixture(scope="session")
def tool_modules(urdf_file):
    """The OFFLINE M3d-cal tool (ros2_ws/tools/comparison/run_compare.py and what it imports), imported unchanged.
    Heavy imports: matplotlib (singularity/manip), the recorded json files; xacro is run once more by arm_ik.ArmIK()."""
    for sub in ("stage_b", "stage_a", ""):
        sys.path.insert(0, os.path.join(TOOLS, sub) if sub else TOOLS)
    sys.path.insert(0, os.path.join(TOOLS, "comparison"))
    sys.path.insert(0, os.path.join(TOOLS, "singularity"))
    saved = sys.argv
    sys.argv = sys.argv[:1]
    try:
        import run_compare as RC
        import calibrate_dls as CD
        import manip as MP
    finally:
        sys.argv = saved
    return dict(RC=RC, CD=CD, MP=MP)
