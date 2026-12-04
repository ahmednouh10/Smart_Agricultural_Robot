"""Option B (Q6): the mission runner's camera mode takes cut targets only from /cut_targets and never touches manifest cut points; manifest mode unchanged."""
import json
import math
import os

import numpy as np
import pytest

TOOLS = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "tools", "mujoco_mission"))


@pytest.fixture(scope="module")
def mission_mod():
    import importlib.util
    try:
        spec = importlib.util.spec_from_file_location("mission_mod", os.path.join(TOOLS, "mission.py")); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
        m.ArmIK()                                                         # needs the URDF (sourced workspace)
    except Exception as e:
        pytest.skip(f"mission module / arm IK not available: {e}")
    return m


MAN = {"world": "tomato_aisle", "areas": [dict(index=1, stop_pose=dict(x=1.2, y=0.0, yaw=0.0), target_plants={}, sides=dict(left=[dict(id="a1_L1", cut_point_world=[1, 2, 3], leaflets=[1])], right=[]),
                                              suggested_order=["a1_L1"])], "perception": {"distractors": [1]}}


class FakeSource:
    def targets(self, window=3.0, wait=0.0): return []


class FakeR:
    def q(self): return np.array([0.2, 0.0, 0.0, 1.0]), 0.0


def test_camera_manifest_forbids_per_target_fields(mission_mod):
    cm = mission_mod.camera_manifest(MAN)
    assert cm["areas"][0]["index"] == 1 and cm["areas"][0]["stop_pose"]["x"] == 1.2 and cm["areas"][0]["sides"]["left"] == []
    for k in ("cut_point_world", "ik_at_stop", "leaflets", "suggested_order", "perception", "petiole_dir_world"):
        with pytest.raises(KeyError): cm["areas"][0][k]
        with pytest.raises(KeyError): cm["areas"][0].get(k)
        with pytest.raises(KeyError): cm[k]


def test_camera_mode_mission_never_sees_manifest_cut_points(mission_mod):
    M = mission_mod.Mission(FakeR(), MAN, "camera", FakeSource())
    assert M.mode == "camera" and M.man["areas"][0]["sides"]["left"] == []
    with pytest.raises(IndexError): M.man["areas"][0]["sides"]["left"][0]               # no target dicts at all
    with pytest.raises(AssertionError): mission_mod.Mission(FakeR(), MAN, "camera", None)    # camera mode needs the /cut_targets source
    # default mode: unchanged, full manifest
    M0 = mission_mod.Mission(FakeR(), MAN); assert M0.mode == "manifest" and M0.man["areas"][0]["sides"]["left"][0]["cut_point_world"] == [1, 2, 3]


def test_camera_target_converted_and_planned_without_manifest(mission_mod):
    M = mission_mod.Mission(FakeR(), MAN, "camera", FakeSource()); M.hold = dict(p=np.array([1.2, 0.0, 0.2231]), quat=np.array([1.0, 0, 0, 0]))
    q = np.array([0.25, 0.4, 1.0, math.radians(60)]); p_bl, _ = M.ik.fk(q); cut_fp = p_bl + np.array([0, 0, 0.2231])                 # a reachable cut point (base_footprint frame)
    world = M.fp_to_world(cut_fp); assert np.allclose(world, np.array([1.2, 0, 0.2231]) + p_bl)
    tg = M.target_from_camera(dict(cut=cut_fp, direction=np.array([0, -1.0, 0]), confidence=0.7, classes=["Late Blight"]), 0)
    assert np.allclose(tg["cut_point_world"], world) and tg["leaf_body"] is None and abs(tg["wrist_pitch_rad"] - math.radians(60)) < 1e-9
    plan, why = M.plan_target(tg, None); assert plan is not None and np.allclose(plan["cut"], p_bl, atol=1e-6)


def test_cut_targets_message_parsed(mission_mod):
    from std_msgs.msg import Header
    from greenhouse_perception import msgs
    t = np.array([-0.2, -0.9, 0.1]); t /= np.linalg.norm(t)
    m = msgs.cut_targets_msg([dict(cut=[1.0, 0.4, 0.5], tangent=t, confidence=0.6, leaflets=[("Late Blight", 0.5, [1, 0.4, 0.5])])], Header(stamp=msgs.stamp_msg(1.0), frame_id="base_footprint"))
    out = mission_mod.CameraTargets.parse(m); assert len(out) == 1 and np.allclose(out[0]["cut"], [1.0, 0.4, 0.5]) and np.allclose(out[0]["direction"], t, atol=1e-9)
    assert out[0]["classes"] == ["Late Blight"] and out[0]["confidence"] == pytest.approx(0.6)
