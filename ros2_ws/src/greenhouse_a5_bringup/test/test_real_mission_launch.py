"""real_mission.launch.py (review recommendation 6, 2026-12-22): the real robot starts the same mission as the simulation, without any stand-in. Nothing is started here."""
import importlib.util
import os
import pathlib

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

DIR = pathlib.Path(__file__).resolve().parents[1] / "launch"
STAND_INS = {"sim_hw_status", "gt_perception_gateway", "sim_operator", "servo_proxy", "topic_throttle"}


def build(name, tmp_path, **over):
    """(description of every node and process, included launch files with their arguments, the tree)"""
    spec = importlib.util.spec_from_file_location(name, DIR / (name + ".launch.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    ctx = LaunchContext()
    ctx.launch_configurations.update(run_dir=str(tmp_path), **over)
    nodes, procs, incs = [], [], []

    def spy(cls, keep):
        def make(*a, **k):
            keep.append((a, k))
            return cls(*a, **k)
        return make
    m.Node, m.ExecuteProcess, m.IncludeLaunchDescription = spy(m.Node, nodes), spy(m.ExecuteProcess, procs), spy(m.IncludeLaunchDescription, incs)
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            a.visit(ctx)
    m.launch_setup(ctx)
    inc = {os.path.basename(a[0]._PythonLaunchDescriptionSource__location if hasattr(a[0], "_PythonLaunchDescriptionSource__location") else a[0]._LaunchDescriptionSource__location[0].text): dict(k.get("launch_arguments", [])) for a, k in incs}
    return {k["executable"]: k for _, k in nodes}, [k["cmd"] for _, k in procs], inc, open(tmp_path / "main_tree.xml").read()


def params(node):
    out = {}
    for p in node.get("parameters", []):
        if isinstance(p, dict):
            out.update(p)
    return out


def test_no_stand_in_and_no_simulated_time(tmp_path):
    nodes, procs, inc, _ = build("real_mission", tmp_path)
    assert not STAND_INS & set(nodes) and "mission_sim.launch.py" not in inc
    assert {"real.launch.py", "move_group.launch.py", "base_executive.launch.py"} <= set(inc)
    for name, n in nodes.items():
        assert params(n).get("use_sim_time") is not True, name
    assert not any("use_sim_time:=true" in str(c) or "d405_sim_camera" in str(c) or "manifest" in str(c) for c in procs)
    assert all(str(a.get("use_sim_time", "false")) == "false" for a in inc.values())


def test_the_safety_guards_cannot_be_switched_off(tmp_path):
    nodes, _, _, _ = build("real_mission", tmp_path, safety_bypass="true", align_verify="false", shear_empty_close_s="0.5", align_unseen="true")   # the switches of the simulation
    assert params(nodes["bt_executor"]).get("sim_safety_bypass", False) is False
    assert params(nodes["bt_executor"])["shear_empty_close_s"] == 0.0            # the shear of the real robot has no sensor
    assert params(nodes["standoff_aligner"]).get("oneshot_verify", True) is True
    assert params(nodes["standoff_aligner"])["accept_unseen"] is False           # cutting without seeing the stalk is not decided for the real robot


def test_same_tree_and_same_numbers_as_the_simulated_camera_mission(tmp_path):
    (tmp_path / "r").mkdir(); (tmp_path / "s").mkdir()
    real, rp, _, tree = build("real_mission", tmp_path / "r")
    sim, sp, _, tree_sim = build("a5_sim", tmp_path / "s", perception="camera", headless="true")
    assert tree == tree_sim
    skip = {"use_sim_time", "tree_file", "event_log_dir"}
    for n in ("bt_executor", "standoff_aligner"):
        a, b = params(real[n]), params(sim[n])
        assert {k: v for k, v in a.items() if k not in skip} == {k: v for k, v in b.items() if k not in skip}, n
    gw = lambda P: [x for c in P for x in c if "cam_perception_gateway" in str(c) and str(x).startswith("cam_config")]
    assert gw(rp) == gw(sp) and len(gw(rp)) == 1


def test_the_filtered_position_reaches_everyone_who_needs_it(tmp_path):
    _, procs, inc, _ = build("real_mission", tmp_path, use_ekf="true")
    assert inc["real.launch.py"]["use_ekf"] == inc["base_executive.launch.py"]["use_ekf"] == "true"
    gw = [c for c in procs if "cam_perception_gateway" in str(c)][0]
    assert "/odom:=/odometry/filtered" in gw
    _, procs, inc, _ = build("real_mission", tmp_path)
    assert inc["real.launch.py"]["use_ekf"] == "false" and "/odom:=/odometry/filtered" not in [c for c in procs if "cam_perception_gateway" in str(c)][0]


def test_the_mission_can_start_before_the_arm_is_homed(tmp_path):
    """At power-up the real arm has no position. The BT homes it after the operator's ack, so the gate must not wait for it."""
    nodes, _, _, _ = build("real_mission", tmp_path)
    p = params(nodes["ready_gate"])
    assert p["accept_not_homed"] is True and p["reset_arm_controller"] is False  # no PID in arm_controller on the real robot


def test_gate_accepts_not_homed_and_nothing_else():
    from greenhouse_a5_bringup.ready_gate import status_ok
    from greenhouse_interfaces.msg import SafetyStatus
    good = dict(healthy=False, link_ok=True, enabled=True, controllers_ok=True, clock_ok=True)
    assert status_ok(SafetyStatus(**good), True) and not status_ok(SafetyStatus(**good), False)
    assert status_ok(SafetyStatus(**dict(good, healthy=True)), False)
    for k, v in dict(estop=True, watchdog=True, fault=True, homing=True, link_ok=False, enabled=False, controllers_ok=False, clock_ok=False).items():
        assert not status_ok(SafetyStatus(**dict(good, **{k: v})), True), k
