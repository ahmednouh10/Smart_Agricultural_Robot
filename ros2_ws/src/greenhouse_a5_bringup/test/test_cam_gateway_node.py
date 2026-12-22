"""Node-level test of the camera perception gateway (step 6, Phase 2): the real node with a dummy detector (no model, no GPU, no camera).
Drives the service callbacks that need no camera frame: GetLookPose SCAN (stem-finding views, then "no more views"), NextTarget,
Blacklist, Requeue and InspectWindow bookkeeping. Regression: live run cam_smoke1 crashed on the first scan view (_event kwarg clash)."""
import os
import subprocess

import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter

from greenhouse_interfaces.srv import Blacklist, GetLookPose, NextTarget, RequeueBlacklisted


class DummyDetector:
    def __init__(self, *a, **k):
        pass

    def detect(self, rgb):
        return []


@pytest.fixture(scope="module")
def node():
    desc = subprocess.run(["ros2", "pkg", "prefix", "greenhouse_robot_description"], capture_output=True, text=True).stdout.strip()
    if not desc:
        pytest.skip("greenhouse_robot_description not found: source the workspace install")
    urdf = subprocess.run(["xacro", os.path.join(desc, "share", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"),
                           "sim_mode:=mock"], capture_output=True, text=True, check=True).stdout
    import greenhouse_perception.detector_core as dc
    dc.LeafletDetector = DummyDetector                                # the node imports it at construction time
    from greenhouse_a5_bringup.cam_perception_gateway import CamPerceptionGateway
    rclpy.init()
    n = CamPerceptionGateway(parameter_overrides=[Parameter("robot_description", value=urdf)])
    # a parked base at the origin (what /odom would say)
    n.odom.add(0.0, (np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])))
    yield n
    n.destroy_node()
    rclpy.shutdown()


def look(node, leaf_id, mode=GetLookPose.Request.SCAN):
    req = GetLookPose.Request()
    req.leaf_id, req.mode = leaf_id, mode
    return node._srv_look(req, GetLookPose.Response())


def test_scan_views_are_handed_out_then_end(node):
    got = [look(node, f"left:3:{k}") for k in range(6)]
    ok = [r.success for r in got]
    assert ok[0] and len(got[0].joint_goal) == 4                     # first stem-finding view
    assert ok.count(True) == 3 and ok[3:] == [False, False, False]   # 3 wide views; no aimed views before the stems are known
    assert "no more scan views" in got[3].message


def test_bad_scan_id_is_refused_not_crashing(node):
    r = look(node, "left-3-0")
    assert not r.success and "must be" in r.message


def test_next_target_without_leaves_and_bookkeeping(node):
    req = NextTarget.Request()
    req.side, req.z_level = "left", 3
    r = node._srv_next(req, NextTarget.Response())
    assert not r.found
    b = Blacklist.Request(); b.leaf_id, b.reason = "cam1_left_0", "test"
    assert node._srv_blacklist(b, Blacklist.Response()).success
    q = RequeueBlacklisted.Request(); q.side = "left"
    assert node._srv_requeue(q, RequeueBlacklisted.Response()).n_requeued == 0   # unknown leaf (no track): nothing to requeue


def test_two_too_near_the_main_stem_skip_the_leaf_also_in_the_retry(node, monkeypatch):
    """Mission real_c11: three angles refused the cut, the loop went on, the fourth angle measured the stem wrongly and the blade closed on it (twice)."""
    from types import SimpleNamespace as NS

    import greenhouse_a5_bringup.cam_gateway_core as C
    from greenhouse_interfaces.srv import RefineCutPoint
    lid = "cam1_left_7"
    node.tracker.tracks[lid] = C.Track(lid, "left", np.zeros(3), np.zeros(3), np.array([0, -1.0, 0]), np.zeros(2))
    monkeypatch.setattr(node, "plans", lambda: ({lid: NS(q_pre=np.zeros(4), pitch=0.0)}, dict(p=np.zeros(3), quat=np.array([1.0, 0, 0, 0]))))
    monkeypatch.setattr(node, "_close_up", lambda *a: dict(q=[0.1, 0.2, 0.3, 0.4], visible=1.0, side=1.0, standoff=0.2, push=0, pitch=0.4, n=1))
    monkeypatch.setattr(node, "capture", lambda *a, **k: (np.zeros((480, 848, 3), np.uint8), np.full((480, 848), 0.3), np.eye(4), 1.0))
    monkeypatch.setattr(node, "intr", C.Intrinsics.from_fovy(848, 480) if hasattr(C, "Intrinsics") else __import__("greenhouse_perception.camera_model", fromlist=["x"]).Intrinsics.from_fovy(848, 480))
    monkeypatch.setattr(node, "fits", NS(call=lambda *a: (None, "WINDOW_OR_B8_VIOLATION", "the cut is only 6.9 mm from the main stem's axis")))
    for k in (1, 2):
        assert look(node, lid, GetLookPose.Request.PRIMARY).success          # one warning is not enough: a short stalk gets another angle
        req = RefineCutPoint.Request()
        req.leaf_id = lid
        assert not node._srv_refine(req, RefineCutPoint.Response()).success and node.near_stem[lid] == k
    r = look(node, lid, GetLookPose.Request.PRIMARY)
    assert not r.success and "main stem" in r.message
    node._srv_requeue(RequeueBlacklisted.Request(side=""), RequeueBlacklisted.Response())
    assert not look(node, lid, GetLookPose.Request.PRIMARY).success          # remembered for the second round
    del node.tracker.tracks[lid]


def test_no_view_at_the_wrist_end_stop(node):
    assert node.valid([0.1, 0.0, 0.0, 1.45])
    assert not node.valid([0.1, 0.0, 0.0, 1.567]) and not node.valid([0.1, 0.0, 0.0, -1.56])


def test_after_the_cut_the_first_look_is_the_view_that_showed_the_stalk(node, monkeypatch):
    """Amendment 30: the look from the cut pose never saw anything (0 of 35), so the BT asks for this view at once (mode CHECK_CUT)."""
    from types import SimpleNamespace as NS
    lid, near = "cam1_left_8", [0.1, 0.2, 0.3, 0.4]
    monkeypatch.setattr(node, "plans", lambda: ({lid: NS(q_pre=np.zeros(4), pitch=0.0)}, dict(p=np.zeros(3), quat=np.array([1.0, 0, 0, 0]))))
    monkeypatch.setattr(node, "_close_up", lambda *a: dict(q=[0.5, 0.5, 0.5, 0.5], visible=1.0, side=1.0, standoff=0.2, push=0, pitch=0.5, n=1))
    r = look(node, lid, GetLookPose.Request.CHECK_CUT)
    assert r.success and list(r.joint_goal) == [0.5] * 4                     # never measured from a close-up: a normal one
    node.good_view[lid] = near
    try:
        assert list(look(node, lid, GetLookPose.Request.PRIMARY).joint_goal) == [0.5] * 4        # still searching: the next angle, never the old one
        r = look(node, lid, GetLookPose.Request.CHECK_CUT)
        assert r.success and list(r.joint_goal) == near
        assert lid in node.look_done                                         # the check from there is the last one
    finally:
        node.good_view.pop(lid), node.look_done.discard(lid)
