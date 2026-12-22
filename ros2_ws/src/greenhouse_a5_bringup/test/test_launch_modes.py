"""The launch file builds its whole description in both perception modes (2026-12-16: camera mode crashed on a variable used before it was set,
and no test loaded it). Nothing is started: launch_setup only returns the list of actions."""
import importlib.util
import os
import re

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

LAUNCH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "launch", "a5_sim.launch.py")


def load():
    spec = importlib.util.spec_from_file_location("a5_sim_launch", LAUNCH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


@pytest.mark.parametrize("perception, align_s", [("gt", "3.0"), ("camera", "15.0")])
def test_launch_builds_and_sets_the_alignment_time_of_its_mode(tmp_path, perception, align_s):
    m, ctx = load(), LaunchContext()
    ctx.launch_configurations.update(run_dir=str(tmp_path), perception=perception, headless="true")
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            a.visit(ctx)
    assert m.launch_setup(ctx)
    tree = open(tmp_path / "main_tree.xml").read()
    assert re.findall(r'<RefineTargetAtStandoff\b[^>]*?\btimeout_s="([0-9.]+)"', tree) == [align_s]
    assert ('ID="ScanBand"' in tree) == (perception == "camera")
    cut = re.search(r'<BehaviorTree ID="CutLeaf">.*?</BehaviorTree>', tree, re.S).group(0)
    order = re.findall(r"<(RetryUntilSuccessful|MoveToLookPose|CloseUpConfirm|MoveToPreCut|RefineTargetAtStandoff|RecoverRetract|AlwaysFailure|ScopedAllowOctomap|SubTree)", cut)
    if perception == "camera":                                # student 2026-12-19: an angle that does not work = the next angle; the cut itself is outside the loop
        assert order[:8] == ["RetryUntilSuccessful", "MoveToLookPose", "CloseUpConfirm", "MoveToPreCut", "RefineTargetAtStandoff", "RecoverRetract", "AlwaysFailure", "ScopedAllowOctomap"]
        assert 'num_attempts="6"' in cut and 'tol_mm="2.0"' in cut and 'n_frames="2"' in cut
        assert cut.index("</RetryUntilSuccessful>") < cut.index("<ActuateShear")
    else:                                                     # the proven program with the true leaf positions is not changed
        assert order[:2] == ["MoveToLookPose", "CloseUpConfirm"] and "RetryUntilSuccessful" not in cut and 'tol_mm="1.2"' in cut and 'n_frames="4"' in cut


def test_unknown_perception_mode_is_refused(tmp_path):
    m, ctx = load(), LaunchContext()
    ctx.launch_configurations.update(run_dir=str(tmp_path), perception="lidar", headless="true")
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            a.visit(ctx)
    with pytest.raises(RuntimeError):
        m.launch_setup(ctx)


def test_only_move_group_answers_the_planning_scene_service(tmp_path):
    """Mission real_c16: Servo offered /get_planning_scene too, so the BT read the wrong contact list and wrote it into move_group (safe stop before the first cut)."""
    m, ctx = load(), LaunchContext()
    ctx.launch_configurations.update(run_dir=str(tmp_path), perception="camera", headless="true")
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            a.visit(ctx)
    flat, todo = [], list(m.launch_setup(ctx))
    while todo:
        a = todo.pop()
        flat.append(a)
        todo += list(getattr(a, "actions", None) or [])
        h = getattr(a, "event_handler", None)
        todo += [e for e in (h.describe()[1] if h else []) if e is not a]
    servo = [a for a in flat if getattr(a, "node_executable", None) == "servo_node_main"]
    assert len(servo) == 1
    text = lambda subs: "".join(s.perform(ctx) for s in subs)
    remaps = {text(a): text(b) for a, b in servo[0]._Node__remappings}
    assert remaps.get("get_planning_scene") == "/servo_node/get_planning_scene"


def nodes_and_tree(tmp_path, perception):
    m, ctx = load(), LaunchContext()
    ctx.launch_configurations.update(run_dir=str(tmp_path), perception=perception, headless="true")
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            a.visit(ctx)
    flat, todo = [], list(m.launch_setup(ctx))
    while todo:
        a = todo.pop()
        flat.append(a)
        todo += list(getattr(a, "actions", None) or [])
        h = getattr(a, "event_handler", None)
        got = h.describe()[1] if h else []
        todo += [e for e in got if e is not a]
    return flat, open(tmp_path / "main_tree.xml").read()


@pytest.mark.parametrize("perception, first_sight", [("gt", 0.0), ("camera", 5.0)])
def test_waits_of_amendment_30(tmp_path, perception, first_sight):
    from launch_ros.utilities import evaluate_parameters
    flat, tree = nodes_and_tree(tmp_path, perception)
    al = [a for a in flat if getattr(a, "node_executable", None) == "standoff_aligner"][0]
    par = {}
    for p in evaluate_parameters(LaunchContext(), al._Node__parameters):
        if isinstance(p, dict):
            par.update(p)
    assert par["first_sight_s"] == first_sight
    cut = re.search(r'<BehaviorTree ID="CutLeaf">.*?</BehaviorTree>', tree, re.S).group(0)
    after = cut[cut.index("</ScopedAllowOctomap>"):]
    assert after.index("<ShearNotEmpty") < after.index("<VerifyDetached")
    if perception == "camera":                                # one look, from the view that showed the stalk
        assert after.count("<VerifyDetached") == 1 and re.search(r'<MoveToLookPose leaf="\{leaf\}" after_cut="true"/>\s*<VerifyDetached', after)
    else:
        assert after.count("<VerifyDetached") == 2 and "after_cut" not in cut


@pytest.mark.parametrize("value, want", [(None, 0.0), ("0.5", 0.5)])
def test_closing_time_decides_nothing_unless_asked(tmp_path, value, want):
    """Amendment 30, correction: healthy stalks have no resistance in the simulator, so a fast close there means "healthy stalk" as well as "nothing": the real robot could not know that."""
    import yaml
    from launch_ros.utilities import evaluate_parameters
    m, ctx = load(), LaunchContext()
    ctx.launch_configurations.update(run_dir=str(tmp_path), perception="camera", headless="true", **({} if value is None else {"shear_empty_close_s": value}))
    seen, node = [], m.Node

    def spy(**kw):
        seen.append(kw)
        return node(**kw)
    m.Node = spy
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            a.visit(ctx)
    m.launch_setup(ctx)
    bt = [k for k in seen if k.get("executable") == "bt_executor"][0]["parameters"]
    assert [p["shear_empty_close_s"] for p in bt if isinstance(p, dict) and "shear_empty_close_s" in p] == [want]
    from ament_index_python.packages import get_package_share_directory as share
    real = yaml.safe_load(open(os.path.join(share("greenhouse_bt"), "config", "bt_executor.yaml")))["bt_executor"]["ros__parameters"]
    assert real["shear_empty_close_s"] == 0.0
