#!/usr/bin/env python3
"""petiole_estimator: leaflet bases + depth -> one petiole cut point per leaf the robot should cut (/cut_targets).

Per frame: group the 3-D leaflet bases into compound leaves (6 cm single linkage), find the main stem as a near-vertical thin cylinder
in the depth cloud (deterministic RANSAC), fit each leaf's rachis (line / quadratic in its vertical plane), extend it to the stem axis and
take the point 6 cm from the axis along the petiole. Rule Q1 decides healthy / not healthy; the cut point must be reachable with the
arm's analytic IK from the CURRENT base pose (perception rule P10), otherwise no target is issued. Outputs: msgs.py (/cut_targets,
/leaf_assessments). Needs TF (base_footprint, base_link) and ros2_ws/tools/arm_ik.py. Run with ~/venvs/yolo/bin/python.

Parameters: tools_path (''), urdf (''), pitch_deg (60), conf (0.25), link_dist (0.06), cut_dist (0.06), cloud_radius (0.35), stride (3).
"""
import json
import time

import numpy as np
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3DArray

from . import msgs
from .camera_model import Intrinsics, depth_from_mm16, transform_points
from .estimator_core import estimate_leaf, find_stems, group_leaflets
from .leaf_detector import tf_to_matrix
from .reach import ArmReach


class PetioleEstimator(Node):
    def __init__(self):
        super().__init__("petiole_estimator")
        p = self.declare_parameter
        self.conf = float(p("conf", 0.25).value); self.link = float(p("link_dist", 0.06).value); self.cut_dist = float(p("cut_dist", 0.06).value)
        self.radius = float(p("cloud_radius", 0.35).value); self.stride = int(p("stride", 3).value)
        self.reach = ArmReach(p("tools_path", "").value or None, p("urdf", "").value or None, np.radians(float(p("pitch_deg", 60.0).value)))
        self.tf = Buffer(); self.tf_listener = TransformListener(self.tf, self)
        subs = [Subscriber(self, Detection3DArray, "/leaflet_bases"), Subscriber(self, Detection2DArray, "/detections"),
                Subscriber(self, Image, "/camera/aligned_depth_to_color/image_raw", qos_profile=qos_profile_sensor_data),
                Subscriber(self, CameraInfo, "/camera/color/camera_info", qos_profile=qos_profile_sensor_data)]
        self.sync = ApproximateTimeSynchronizer(subs, queue_size=6, slop=0.05); self.sync.registerCallback(self.on_frame)
        self.pending = None; self.create_timer(0.02, self.work)
        self.pub = self.create_publisher(Detection3DArray, "/cut_targets", 5)
        self.pub_assess = self.create_publisher(String, "/leaf_assessments", 5)
        self.get_logger().info("petiole_estimator ready (arm IK from tools/arm_ik.py)")

    def on_frame(self, *args):
        self.pending = (args, time.perf_counter())

    def work(self):
        if self.pending is None: return
        (b3d, d2d, depth, info), t_rx = self.pending; self.pending = None
        stamp = b3d.header.stamp; target = b3d.header.frame_id
        try:
            T = tf_to_matrix(self.tf.lookup_transform(target, depth.header.frame_id, Time.from_msg(stamp), Duration(seconds=0.2)))
            Tbl = tf_to_matrix(self.tf.lookup_transform("base_link", target, Time.from_msg(stamp), Duration(seconds=0.2)))
        except Exception as e:                                        # TF not there (yet) at the image stamp: retry for 1 s
            if time.perf_counter() - t_rx < 1.0 and self.pending is None: self.pending = ((b3d, d2d, depth, info), t_rx)
            else: self.get_logger().warn(f"TF: {e}", throttle_duration_sec=5.0)
            return
        L = [(d.results[0].hypothesis.class_id, d.results[0].hypothesis.score,
              np.array([d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z])) for d in b3d.detections]
        header = Header(stamp=stamp, frame_id=target); leaves, assess = [], []
        if L:
            pts = np.array([x[2] for x in L]); names = [x[0] for x in L]; scores = [x[1] for x in L]
            cam_xy = T[:2, 3]; cloud = self.cloud(depth, info, T, pts)
            stems = find_stems(cloud) if len(cloud) else []
            for k, idx in enumerate(group_leaflets(pts, self.link)):
                est = estimate_leaf(pts[idx], [names[i] for i in idx], [scores[i] for i in idx], stems, cam_xy, self.conf, self.cut_dist,
                                    self.reach, lambda p: transform_points(Tbl, p))
                lf = [(names[i], scores[i], pts[i]) for i in idx]
                assess.append(dict(group=k, leaflets=[dict(cls=n, score=float(s), base=[float(v) for v in x]) for n, s, x in lf],
                                   not_healthy=bool(est.not_healthy), n_detected=est.n_detected, n_diseased=est.n_diseased, reason=est.reason,
                                   cut=None if est.cut is None else [float(v) for v in est.cut], reachable=est.reachable,
                                   confidence=est.confidence, stem_xy=None if est.stem_xy is None else [float(v) for v in est.stem_xy]))
                if est.not_healthy and est.cut is not None and est.reachable:
                    leaves.append(dict(cut=est.cut, tangent=est.tangent, confidence=est.confidence, leaflets=lf))
        self.pub.publish(msgs.cut_targets_msg(leaves, header))
        m = String(); m.data = json.dumps(dict(stamp=msgs.stamp_to_sec(stamp), frame=target, leaves=assess)); self.pub_assess.publish(m)
        self.get_logger().info(f"{len(L)} leaflets -> {len(assess)} leaves, {len(leaves)} cut targets", throttle_duration_sec=5.0)

    def cloud(self, depth, info, T, pts):
        """Depth points (target frame) within cloud_radius (horizontal) of the leaflet bases, every `stride`-th pixel."""
        intr = Intrinsics.from_camera_info(info); d = depth_from_mm16(msgs.image_to_array(depth))[::self.stride, ::self.stride]
        v, u = np.nonzero(np.isfinite(d)); z = d[v, u]
        P = transform_points(T, intr.unproject(u * self.stride, v * self.stride, z))
        c = pts[:, :2].mean(0); near = np.linalg.norm(P[:, :2] - c, axis=1) <= self.radius + float(np.ptp(pts[:, :2], axis=0).max())
        return P[near]


def main(args=None):
    rclpy.init(args=args); node = PetioleEstimator()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == "__main__":
    main()
