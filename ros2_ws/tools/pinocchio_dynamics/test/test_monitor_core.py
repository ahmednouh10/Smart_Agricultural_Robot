"""Task 3: monitor core (no ROS): live samples from the controller reference, per-plan verdicts, session log, markers."""
import csv

import numpy as np
import pytest

import common as C
from moveit_torque_monitor import MonitorCore, build_markers
from torque_model import ArmTorqueModel

Q = [0.25, 0.4, 1.1, -0.2]; V = [0.01, 0.3, -0.5, 0.1]; A = [0.02, 0.4, -0.6, 0.2]
FRAMES = dict(lift="lift_link", shoulder="arm_link1", elbow="arm_link2", pitch="wrist_link", panel="base_footprint")


@pytest.fixture(scope="module")
def model():
    return ArmTorqueModel()


def rest_plan(q0, q1, T=2.0, names=None):
    names = names or list(C.ARM)
    z = [0.0] * len(names)
    return (names, [dict(t=0.0, positions=list(q0), velocities=z, accelerations=z),
                    dict(t=T, positions=list(q1), velocities=z, accelerations=z)])


def test_live_sample_reorders_joints(model):
    core = MonitorCore(model, tool_force=2.0)
    a = core.on_reference(0.0, list(C.ARM), Q, V, A)
    b = core.on_reference(0.02, list(reversed(C.ARM)), Q[::-1], V[::-1], A[::-1])
    assert np.allclose(a.tau_motion, b.tau_motion) and np.allclose(a.load, b.load)


def test_live_sample_empty_derivatives_are_zero(model):
    core = MonitorCore(model, tool_force=2.0)
    s = core.on_reference(0.0, list(C.ARM), Q, [], [])
    expect = model.sample(np.array(Q), np.zeros(4), np.zeros(4), 2.0)
    assert np.allclose(s.tau_case, expect.tau_case)


def test_history_keeps_last_window(model):
    core = MonitorCore(model, tool_force=0.0, history_s=8.0)
    for k in range(1000):                                  # 20 s at 50 Hz
        core.on_reference(k * 0.02, list(C.ARM), Q, V, A)
    t = core.history["t"]
    assert t[-1] - t[0] <= 8.0 + 0.02 + 1e-9
    assert core.history["load"].shape == (len(t), 4)


def test_plan_verdict_and_log_row(model, tmp_path):
    log = tmp_path / "session.csv"
    core = MonitorCore(model, tool_force=2.0, log_path=str(log))
    v = core.on_plan([rest_plan(C.HOME, [0.2, 1.0, 1.4, 0.0])])
    assert v is not None and core.verdicts == [v] and "shoulder" in v.over
    rows = list(csv.DictReader(open(log)))
    assert len(rows) == 1
    assert list(rows[0]) == ["time", "n", "duration", "speed_pct", "tool_force", "peak_lift", "peak_shoulder",
                             "peak_elbow", "peak_pitch", "over", "ok"]
    assert rows[0]["ok"] == "False" and "shoulder" in rows[0]["over"]


def test_plan_missing_joint_is_skipped(model, tmp_path):
    log = tmp_path / "s.csv"
    core = MonitorCore(model, tool_force=2.0, log_path=str(log))
    names = [n for n in C.ARM if n != "elbow_joint"]
    assert core.on_plan([rest_plan([0.2, 0, 0], [0.25, 0.3, 0.1], names=names)]) is None
    assert core.verdicts == [] and not log.exists()


def test_plan_single_point_is_skipped(model):
    core = MonitorCore(model, tool_force=2.0)
    names, pts = rest_plan(C.HOME, C.HOME)
    assert core.on_plan([(names, pts[:1])]) is None


def test_plan_concatenates_segments(model):
    core = MonitorCore(model, tool_force=0.0)
    v = core.on_plan([rest_plan(C.HOME, [0.2, 0.3, 0.2, 0.0], T=1.0), rest_plan([0.2, 0.3, 0.2, 0.0], [0.22, 0.5, 0.4, 0.1], T=1.0)])
    assert v.duration == pytest.approx(2.0)


def test_markers_show_over_in_red_and_load_case(model):
    core = MonitorCore(model, tool_force=2.0)
    s = core.on_reference(0.0, list(C.ARM), Q, V, A)
    v = core.on_plan([rest_plan(C.HOME, [0.2, 1.0, 1.4, 0.0])])
    mk = build_markers(s, v, core.history, FRAMES, tool_force=2.0)
    texts = [m for m in mk if m["type"] == "TEXT"]
    over = [m for m in texts if "OVER" in m["text"]]
    assert over and over[0]["rgba"][0] > 0.8 and over[0]["rgba"][1] < 0.3
    assert all(" " not in m["text"] for m in texts)
    assert any("2.0N" in m["text"] for m in texts if m["ns"] == "title")
    mk0 = build_markers(s, None, core.history, FRAMES, tool_force=0.0)
    assert any("motion" in m["text"] for m in mk0 if m["ns"] == "title")
