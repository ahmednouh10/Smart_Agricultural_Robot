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


def test_unknown_perception_mode_is_refused(tmp_path):
    m, ctx = load(), LaunchContext()
    ctx.launch_configurations.update(run_dir=str(tmp_path), perception="lidar", headless="true")
    for a in m.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            a.visit(ctx)
    with pytest.raises(RuntimeError):
        m.launch_setup(ctx)
