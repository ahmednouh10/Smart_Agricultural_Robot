"""M1: twist_mux.yaml equals the decided table; M2: launch file remap, bench_override, not wired into existing launches."""
import pathlib
import re

import yaml

PKG = pathlib.Path(__file__).resolve().parent.parent
SRC = PKG.parent

# The decided table (PHASE2_PLAN.md decision 14, board B2, DOCS_RECONCILIATION.md section 6). Written here, not read from the YAML.
DECIDED_TOPICS = {"teleop": ("/cmd_vel_teleop", 100), "row_drive": ("/cmd_vel_row", 50), "hold": ("/cmd_vel_hold", 255)}
DECIDED_LOCKS = {"hold_chassis": ("/hold_chassis", 255)}
TIMEOUT = 0.5


def load():
    return yaml.safe_load((PKG / "config" / "twist_mux.yaml").read_text())["twist_mux"]["ros__parameters"]


def test_M1_topics_locks_priorities_timeouts():
    p = load()
    assert set(p["topics"]) == set(DECIDED_TOPICS) and set(p["locks"]) == set(DECIDED_LOCKS)
    for grp, decided in ((p["topics"], DECIDED_TOPICS), (p["locks"], DECIDED_LOCKS)):
        for name, (topic, prio) in decided.items():
            assert set(grp[name]) == {"topic", "timeout", "priority"}, name
            assert grp[name]["topic"] == topic and grp[name]["priority"] == prio, name
            assert grp[name]["timeout"] == TIMEOUT, name       # 0 would never expire
    lock_prio = min(v["priority"] for v in p["locks"].values())
    assert lock_prio >= max(v["priority"] for v in p["topics"].values())
    # strict masking: teleop and row are masked by the lock, /cmd_vel_hold is not
    assert p["topics"]["teleop"]["priority"] < lock_prio and p["topics"]["row_drive"]["priority"] < lock_prio
    assert p["topics"]["hold"]["priority"] >= lock_prio
    assert p["topics"]["teleop"]["priority"] > p["topics"]["row_drive"]["priority"]


def test_M2_launch_file_remap_bench_override_and_not_wired():
    import importlib.util
    spec = importlib.util.spec_from_file_location("base_exec_launch", PKG / "launch" / "base_executive.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    args = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    assert "bench_override" in args and args["bench_override"].default_value[0].text == "false"
    nodes = [e for e in ld.entities if isinstance(e, Node)]
    mux = next(n for n in nodes if n.node_package == "twist_mux")
    remaps = [tuple("".join(x.text for x in side) for side in rule) for rule in mux._Node__remappings]
    assert ("cmd_vel_out", "/cmd_vel") in remaps
    assert {n.node_executable for n in nodes} == {"twist_mux", "row_drive", "safety_supervisor"}
    # the base controller input name is the same one that real.launch.py remaps the controller to
    real = SRC / "greenhouse_robot_bringup" / "launch" / "real.launch.py"
    assert real.exists()
    assert re.search(r'"/ackermann_steering_controller/reference_unstamped",\s*"/cmd_vel"', real.read_text())
    # Row driving is started by the two mission launch files only: the simulated one by itself, the real one through base_executive.launch.py (with the
    # real safety_supervisor). A bringup or a bench launch must not start it.
    others = [lf for lf in SRC.glob("*/launch/*.py") if "greenhouse_base_executive" not in str(lf)]
    assert {lf.name for lf in others if 'executable="row_drive"' in lf.read_text()} == {"a5_sim.launch.py"}
    assert {lf.name for lf in others if '"base_executive.launch.py"' in lf.read_text()} == {"real_mission.launch.py"}


def test_M2_row_drive_and_safety_yaml_keys_are_declared_parameters():
    from greenhouse_base_executive.drive_logic import DriveParams
    rd = yaml.safe_load((PKG / "config" / "row_drive.yaml").read_text())["row_drive"]["ros__parameters"]
    for k in vars(DriveParams()):
        assert k in rd, k
    assert rd["control_rate_hz"] >= 10.0                       # twist_mux timeout 0.5 s
    sp = yaml.safe_load((PKG / "config" / "safety_supervisor.yaml").read_text())["safety_supervisor"]["ros__parameters"]
    assert sp["rate_hz"] == 50.0 and sp["input_timeout_s"] == 0.5
