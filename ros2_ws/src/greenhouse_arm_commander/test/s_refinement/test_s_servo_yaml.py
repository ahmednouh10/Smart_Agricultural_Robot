"""Pass rules Y1 / Y2 of docs/rnd/2026-12-05/PHASE2_TESTS_S.md."""
import pathlib
import subprocess

import yaml
from rclpy.parameter import Parameter

from greenhouse_arm_commander.standoff_aligner import StandoffAligner

REPO = pathlib.Path(__file__).resolve().parents[5]
YAML = REPO / "ros2_ws/src/greenhouse_robot_moveit_config/config/servo_arm.yaml"
BASE = "612d519"          # Phase 2 setup commit (base of every a5p2 branch)


def test_Y1_servo_arm_yaml():
    d = yaml.safe_load(YAML.read_text())
    assert d["check_collisions"] is True
    assert d["publish_joint_positions"] is True and d["publish_joint_velocities"] is False
    assert d["command_out_topic"] == "/arm_controller/joint_trajectory"
    assert d["ee_frame_name"] == "tcp" and d["move_group_name"] == "arm"
    node = StandoffAligner(tcp_provider=object(), gate=object())
    try:
        a = d["standoff_aligner"]
        p = node.p
        assert a["mode"] == node.mode == "oneshot"
        assert (a["gain_per_s"], a["speed_cap_m_s"], a["slew_limit_m_s2"], a["deadband_m"]) == (p["gain"], p["cap"], p["slew"], p["deadband"])
        assert a["exit_tolerance_m"] == node.defaults["exit_tolerance_m"] == 0.0012
        assert a["n_frames"] == node.defaults["n_frames"] == 4
        assert a["max_total_correction_m"] == node.defaults["max_total_correction_m"] == 0.006
        assert a["timeout_s"] == node.defaults["timeout_s"]
        assert a["aim_offset_y_m"] == p["aim_y"] and a["spread_m"] == p["spread"] and a["target_lost_s"] == p["target_lost_s"]
    finally:
        node.destroy_node()


def test_Y2_no_existing_moveit_config_file_modified():
    out = subprocess.run(["git", "diff", "--name-status", BASE, "HEAD", "--", "ros2_ws/src/greenhouse_robot_moveit_config"], cwd=REPO,
                         capture_output=True, text=True, check=True).stdout.split("\n")
    changed = [l for l in out if l.strip()]
    # Integration note (reviewer, 2026-12-05): after merging a5p2/octomap, three EXISTING moveit_config files carry agent O's
    # approved default-OFF octomap switch; test_octomap_launch.py proves octomap:=false gives the old launch parameters. Only these
    # three are exempt; any other modified existing file (in particular every existing config/ file) still fails this test.
    octomap_switch = {"M\tros2_ws/src/greenhouse_robot_moveit_config/launch/move_group.launch.py",
                      "M\tros2_ws/src/greenhouse_robot_moveit_config/CMakeLists.txt",
                      "M\tros2_ws/src/greenhouse_robot_moveit_config/package.xml"}
    assert all(l.startswith("A\t") or l in octomap_switch for l in changed), changed
    assert not any(l.startswith(("M\t", "D\t", "R")) and "/config/" in l for l in changed), changed
