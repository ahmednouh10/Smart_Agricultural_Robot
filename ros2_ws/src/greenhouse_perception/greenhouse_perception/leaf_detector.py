#!/usr/bin/env python3
"""leaf_detector: best.pt (YOLO26-L pose) on the laptop CPU -> /detections and the 3-D leaflet bases /leaflet_bases (base_footprint).

Subscribes /camera/color/image_raw, /camera/aligned_depth_to_color/image_raw, /camera/color/camera_info (approximate sync) and TF.
Only the newest frame is processed (inference ~0.4 s on 4 threads): older frames are dropped, never queued. Run with ~/venvs/yolo/bin/python.
Output topics and message layout: msgs.py. Timing (wall clock): ~/timing = [inference_s, total_s_from_receipt, image_age_s]
(image_age_s = wall time since the image was received, i.e. the image-to-detection latency seen by this node).

Parameters: model_path, device ('0' = CUDA, default; 'cpu'; falls back to cpu without CUDA), conf (0.25), imgsz (640), threads (2), target_frame (base_footprint), thermal_guard (true).
"""
import os
import time

import numpy as np
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray, Header, Int32
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3DArray

from . import msgs
from .camera_model import Intrinsics, depth_from_mm16, homogeneous, quat_to_R
from .detector_core import LeafletDetector, lift_detections
from .thermal import ThermalGuard


def tf_to_matrix(ts):
    t, q = ts.transform.translation, ts.transform.rotation
    return homogeneous(quat_to_R(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])


class LeafDetectorNode(Node):
    @staticmethod
    def _device(v):
        return "cpu" if str(v) == "cpu" else int(v)

    def __init__(self):
        super().__init__("leaf_detector")
        p = self.declare_parameter
        model = os.path.expanduser(p("model_path", "~/Assem6_urdf/models/best.pt").value)
        self.target = p("target_frame", "base_footprint").value
        self.guard = ThermalGuard() if p("thermal_guard", True).value else None
        self.det = LeafletDetector(model, float(p("conf", 0.25).value), int(p("imgsz", 640).value), int(p("threads", 2).value),
                                  self._device(p("device", "0").value))
        self.tf = Buffer(); self.tf_listener = TransformListener(self.tf, self)
        subs = [Subscriber(self, Image, "/camera/color/image_raw", qos_profile=qos_profile_sensor_data),
                Subscriber(self, Image, "/camera/aligned_depth_to_color/image_raw", qos_profile=qos_profile_sensor_data),
                Subscriber(self, CameraInfo, "/camera/color/camera_info", qos_profile=qos_profile_sensor_data)]
        self.sync = ApproximateTimeSynchronizer(subs, queue_size=4, slop=0.05); self.sync.registerCallback(self.on_frame)
        self.latest = None; self.last_done = None
        self.pub2d = self.create_publisher(Detection2DArray, "/detections", 5)
        self.pub3d = self.create_publisher(Detection3DArray, "/leaflet_bases", 5)
        self.pub_t = self.create_publisher(Float32MultiArray, "~/timing", 5)
        self.pub_req = self.create_publisher(Int32, "/camera/depth_request", 10); self.t_req = 0.0     # depth is rendered only on request
        self.timer = self.create_timer(0.02, self.work)
        self.get_logger().info(f"leaf_detector: {model} ({self.det.names}), device {self.det.device}, conf {self.det.conf}")

    def on_frame(self, color, depth, info):
        self.latest = (color, depth, info, time.perf_counter())

    def request_depth(self):
        m = Int32(); m.data = 1; self.pub_req.publish(m); self.t_req = time.perf_counter()

    def work(self):
        if self.latest is None:
            if time.perf_counter() - self.t_req > 3.0 and (self.guard is None or not self.guard.paused()): self.request_depth()    # ask again if nothing arrives
            return
        color, depth, info, t_rx = self.latest; self.latest = None
        if self.guard is not None and self.guard.paused():
            self.get_logger().warn(f"thermal guard: paused (CPU {self.guard.last_temp} C)", throttle_duration_sec=10.0); return
        stamp = color.header.stamp
        try:
            T = tf_to_matrix(self.tf.lookup_transform(self.target, color.header.frame_id, Time.from_msg(stamp), Duration(seconds=0.2)))
        except Exception as e:                                                # TF not there (yet) at the image stamp: retry for 1 s
            if time.perf_counter() - t_rx < 1.0 and self.latest is None: self.latest = (color, depth, info, t_rx)
            else: self.get_logger().warn(f"TF {self.target} <- {color.header.frame_id} at the image stamp: {e}", throttle_duration_sec=5.0)
            return
        t0 = time.perf_counter(); rgb = msgs.image_to_array(color); dets = self.det.detect(rgb); t1 = time.perf_counter()
        dep = depth_from_mm16(msgs.image_to_array(depth)); intr = Intrinsics.from_camera_info(info)
        lifted = lift_detections(dets, dep, intr, T)
        h = color.header
        self.pub2d.publish(msgs.detections2d_msg(dets, h))
        self.pub3d.publish(msgs.detections3d_msg([(dets.index(d), d.cls_name, d.score, d.extra["base"]) for d in lifted], Header(stamp=stamp, frame_id=self.target)))
        self.request_depth()                                                   # ready for the next frame: ask for its depth
        t2 = time.perf_counter(); m = Float32MultiArray(); m.data = [t1 - t0, t2 - t_rx, t2 - t_rx]; self.pub_t.publish(m)
        self.get_logger().info(f"{len(dets)} leaflets ({len(lifted)} with depth), inference {1000 * (t1 - t0):.0f} ms, "
                               f"total {1000 * (t2 - t_rx):.0f} ms", throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args); node = LeafDetectorNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == "__main__":
    main()
