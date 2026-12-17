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
