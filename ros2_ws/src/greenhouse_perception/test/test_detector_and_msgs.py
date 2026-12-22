"""Keypoint depth (median 5 x 5 / nearest leaf fallback), 3-D lifting, message conversion, thermal guard."""
import math

import numpy as np
import pytest

from greenhouse_perception import msgs
from greenhouse_perception.camera_model import Intrinsics, homogeneous, quat_to_R
from greenhouse_perception.detector_core import Detection, keypoint_depth, lift_detections
from greenhouse_perception.thermal import ThermalGuard


def flat_depth(z=0.30, shape=(360, 640)): return np.full(shape, z)


def test_keypoint_depth_median_of_5x5_window():
    d = flat_depth(); d[100:105, 200:205] = 0.31; d[102, 202] = 0.90            # one outlier inside the window: the median ignores it
    u, v, z, src = keypoint_depth(d, (202.0, 102.0), (190, 90, 230, 130))
    assert src == "keypoint" and z == pytest.approx(0.31) and (u, v) == (202.0, 102.0)


def test_keypoint_depth_falls_back_to_nearest_leaf_pixel():
    d = flat_depth(np.nan); box = (100, 100, 160, 160); d[100:161, 100:161] = 0.25    # leaf in the box ...
    d[120:131, 120:131] = np.nan                                                       # ... keypoint on a hole (no depth)
    u, v, z, src = keypoint_depth(d, (125.0, 125.0), box)
    assert src == "nearest_leaf" and z == pytest.approx(0.25) and abs(u - 125) <= 6 and abs(v - 125) <= 6 and not (120 <= u <= 130 and 120 <= v <= 130)
    d2 = flat_depth(0.45); d2[100:161, 100:161] = 0.25; d2[118:133, 118:133] = 0.45             # keypoint on the far background (behind the leaf)
    assert keypoint_depth(d2, (125.0, 125.0), box)[3] == "nearest_leaf"
    assert keypoint_depth(flat_depth(np.nan), (10.0, 10.0), (0, 0, 20, 20)) is None


def test_lift_detections_transforms_to_target_frame():
    intr = Intrinsics.from_fovy(); d = flat_depth(0.30)
    det = Detection(2, "Late Blight", 0.6, (400, 200, 450, 260), (319.5 + 40, 179.5 - 20))
    T = homogeneous(np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]]), [1.0, 2.0, 0.5])          # optical -> base_footprint
    out = lift_detections([det], d, intr, T); assert len(out) == 1
    p_cam = det.base_cam; assert p_cam[2] == pytest.approx(0.30) and p_cam[0] == pytest.approx(40 * 0.30 / intr.fx)
    assert np.allclose(det.extra["base"], T[:3, :3] @ p_cam + T[:3, 3])


def test_image_and_camera_info_messages():
    intr = Intrinsics.from_fovy(); stamp = msgs.stamp_msg(12.345)
    rgb = (np.arange(360 * 640 * 3) % 251).astype(np.uint8).reshape(360, 640, 3); dep = (np.arange(360 * 640) % 500).astype(np.uint16).reshape(360, 640)
    im = msgs.image_msg(rgb, "rgb8", stamp, "camera_color_optical_frame"); assert im.step == 640 * 3 and np.array_equal(msgs.image_to_array(im), rgb)
    dm = msgs.image_msg(dep, "16UC1", stamp, "camera_color_optical_frame"); assert dm.step == 640 * 2 and np.array_equal(msgs.image_to_array(dm), dep)
    assert msgs.stamp_to_sec(im.header.stamp) == pytest.approx(12.345, abs=1e-6)
    ci = msgs.camera_info_msg(intr, stamp, "camera_color_optical_frame"); back = Intrinsics.from_camera_info(ci)
    assert back == intr and ci.p[0] == intr.fx and ci.p[2] == intr.cx and ci.p[6] == intr.cy


def test_detection_messages_carry_class_score_box_keypoint():
    from std_msgs.msg import Header
    h = Header(stamp=msgs.stamp_msg(1.5), frame_id="camera_color_optical_frame")
    d = Detection(0, "Early Blight", 0.62, (100.0, 50.0, 180.0, 130.0), (140.0, 125.0)); d.base_cam = np.array([0.01, 0.02, 0.28])
    m = msgs.detections2d_msg([d], h); x = m.detections[0]
    assert x.results[0].hypothesis.class_id == "Early Blight" and x.results[0].hypothesis.score == pytest.approx(0.62)
    assert (x.bbox.center.position.x, x.bbox.center.position.y, x.bbox.size_x, x.bbox.size_y) == (140.0, 90.0, 80.0, 80.0)
    p = x.results[0].pose.pose.position; assert (p.x, p.y, p.z) == (140.0, 125.0, 0.28)                  # keypoint (u, v) + depth
    d.base_cam = None; assert math.isnan(msgs.detections2d_msg([d], h).detections[0].results[0].pose.pose.position.z)
    m3 = msgs.detections3d_msg([(0, "Early Blight", 0.62, [1.0, 2.0, 3.0])], Header(stamp=h.stamp, frame_id="base_footprint"))
    assert m3.header.frame_id == "base_footprint" and m3.detections[0].bbox.center.position.z == 3.0 and m3.detections[0].id == "0"


def test_cut_targets_message_orientation_and_labels():
    from std_msgs.msg import Header
    t = np.array([-0.9, -0.3, 0.2]); t /= np.linalg.norm(t)
    m = msgs.cut_targets_msg([dict(cut=[1.0, 0.4, 0.55], tangent=t, confidence=0.7,
                                   leaflets=[("Late Blight", 0.6, [0.9, 0.4, 0.5]), ("Healthy", 0.5, [0.8, 0.4, 0.5])])],
                             Header(stamp=msgs.stamp_msg(2.0), frame_id="base_footprint"))
    d = m.detections[0]; q = d.bbox.center.orientation
    assert d.id == "leaf_0" and d.results[0].hypothesis.class_id == "not_healthy" and d.results[0].hypothesis.score == pytest.approx(0.7)
    assert [r.hypothesis.class_id for r in d.results[1:]] == ["Late Blight", "Healthy"]
    assert np.allclose(quat_to_R(q.x, q.y, q.z, q.w) @ [1, 0, 0], t, atol=1e-9)                        # +x of the pose = petiole direction
    assert d.bbox.center.position.x == 1.0 and d.results[1].pose.pose.position.z == 0.5


def test_thermal_guard_pauses_resumes_and_fails_closed():
    temps = iter([60.0, 85.0, 80.0, 69.0, None, 50.0]); g = ThermalGuard(reader=lambda: next(temps), min_interval_s=0.0)
    assert [g.paused(now=i) for i in range(6)] == [False, True, True, False, True, False]


def test_stamp_never_has_a_full_second_of_nanoseconds():
    for t in (4.9999999999, 1797776512.9999999, 3.25, 7.0):
        m = msgs.stamp_msg(t)
        assert 0 <= m.nanosec < 10 ** 9 and abs(msgs.stamp_to_sec(m) - t) < 1e-6
