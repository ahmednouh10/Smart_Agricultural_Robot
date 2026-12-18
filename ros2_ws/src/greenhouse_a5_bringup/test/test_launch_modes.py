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
