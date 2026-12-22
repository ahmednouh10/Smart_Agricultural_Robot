"""Message conversion (no cv_bridge: it is built against numpy 1.x, the perception venv has numpy 2).

Topics and types (names as realsense2_camera, so the nodes run unchanged on the robot):
  /camera/color/image_raw                       sensor_msgs/Image  rgb8
  /camera/aligned_depth_to_color/image_raw      sensor_msgs/Image  16UC1, millimetres, 0 = invalid (valid 0.07-0.50 m)
  /camera/color/camera_info                     sensor_msgs/CameraInfo (pinhole, no distortion)
  /detections            vision_msgs/Detection2DArray, frame camera_color_optical_frame. One Detection2D per leaflet:
                           bbox = box (centre px, size px); results[0].hypothesis = (class name, score);
                           results[0].pose.pose.position = leaflet-base KEYPOINT as (u [px], v [px], depth [m]; nan = no depth);
                           id = index in this message.
  /leaflet_bases         vision_msgs/Detection3DArray, frame base_footprint (stamp = image stamp). One Detection3D per leaflet with depth:
                           bbox.center.position = 3-D leaflet base, bbox.size = 0; results[0] = (class name, score); id = index of the
                           matching Detection2D in /detections.
  /cut_targets           vision_msgs/Detection3DArray, frame base_footprint. One Detection3D per leaf the robot should cut:
                           bbox.center.position = petiole cut point (6 cm from the stem axis), bbox.center.orientation = rotation taking
                           +x to the unit petiole direction (pointing away from the stem); bbox.size = (0, 0, 0);
                           results[0] = ('not_healthy', confidence 0..1);
                           results[1..] = one per detected leaflet of the leaf: hypothesis (class name, score), pose.position = its base;
                           id = 'leaf_<k>' (k: order in this message; not tracked across frames).
  /leaf_assessments      std_msgs/String, JSON: every grouped leaf of the frame (also healthy / rejected ones) with the rule Q1 decision,
                           reason, reachability, cut point, leaflet list (evaluation and debugging).
  /perception/truth      std_msgs/String, JSON (simulation only; never read by the perception nodes): camera pose and true leaflet bases.
"""
import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Pose
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from vision_msgs.msg import Detection2D, Detection2DArray, Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .camera_model import R_to_quat


def stamp_msg(sec_float):
    s = int(np.floor(sec_float)); ns = int(round((sec_float - s) * 1e9))
    return Time(sec=s + ns // 10 ** 9, nanosec=ns % 10 ** 9)      # rounding can give a full second


def stamp_to_sec(t):
    return t.sec + t.nanosec * 1e-9


def image_msg(arr, encoding, stamp, frame_id):
    a = np.ascontiguousarray(arr); m = Image()
    m.header = Header(stamp=stamp, frame_id=frame_id); m.height, m.width = int(a.shape[0]), int(a.shape[1]); m.encoding = encoding
    m.is_bigendian = 0; m.step = int(a.strides[0]); m.data = a.tobytes()
    return m


def image_to_array(msg):
    if msg.encoding == "rgb8": return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    if msg.encoding in ("16UC1", "mono16"): return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
    raise ValueError(f"unsupported encoding {msg.encoding}")


def camera_info_msg(intr, stamp, frame_id):
    m = CameraInfo(); m.header = Header(stamp=stamp, frame_id=frame_id); m.width, m.height = intr.width, intr.height
    m.distortion_model = "plumb_bob"; m.d = [0.0] * 5
    m.k = [intr.fx, 0.0, intr.cx, 0.0, intr.fy, intr.cy, 0.0, 0.0, 1.0]; m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    m.p = [intr.fx, 0.0, intr.cx, 0.0, 0.0, intr.fy, intr.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return m


def _hyp(name, score, position=None):
    h = ObjectHypothesisWithPose(); h.hypothesis.class_id = str(name); h.hypothesis.score = float(score)
    if position is not None:
        h.pose.pose.position.x, h.pose.pose.position.y, h.pose.pose.position.z = (float(v) for v in position)
    return h


def detections2d_msg(dets, header):
    """dets: detector_core.Detection list (keypoint in results[0].pose.pose.position = (u, v, depth))."""
    m = Detection2DArray(); m.header = header
    for i, d in enumerate(dets):
        x = Detection2D(); x.header = header; x.id = str(i)
        x1, y1, x2, y2 = d.box
        x.bbox.center.position.x, x.bbox.center.position.y = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        x.bbox.size_x, x.bbox.size_y = float(x2 - x1), float(y2 - y1)
        depth = float(d.base_cam[2]) if d.base_cam is not None else float("nan")
        x.results.append(_hyp(d.cls_name, d.score, (d.kpt[0], d.kpt[1], depth)))
        m.detections.append(x)
    return m


def detections3d_msg(items, header):
    """items: [(id, class name, score, xyz)] -> Detection3DArray of leaflet bases."""
    m = Detection3DArray(); m.header = header
    for i, name, score, xyz in items:
        d = Detection3D(); d.header = header; d.id = str(i)
        d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z = (float(v) for v in xyz)
        d.results.append(_hyp(name, score)); m.detections.append(d)
    return m


def cut_targets_msg(leaves, header):
    """leaves: [dict(cut, tangent, confidence, leaflets=[(class, score, xyz)])] -> Detection3DArray (see the module doc)."""
    m = Detection3DArray(); m.header = header
    for k, lf in enumerate(leaves):
        d = Detection3D(); d.header = header; d.id = f"leaf_{k}"
        t = np.asarray(lf["tangent"], float); x = t / np.linalg.norm(t); z = np.cross(x, [0, 0, 1.0])
        z = np.array([0, 0, 1.0]) if np.linalg.norm(z) < 1e-9 else z
        y = np.cross(z, x); y /= np.linalg.norm(y); z = np.cross(x, y)
        q = R_to_quat(np.stack([x, y, z], 1))
        d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z = (float(v) for v in lf["cut"])
        d.bbox.center.orientation.x, d.bbox.center.orientation.y, d.bbox.center.orientation.z, d.bbox.center.orientation.w = q
        d.results.append(_hyp("not_healthy", lf["confidence"]))
        for cls, score, xyz in lf["leaflets"]: d.results.append(_hyp(cls, score, xyz))
        m.detections.append(d)
    return m
