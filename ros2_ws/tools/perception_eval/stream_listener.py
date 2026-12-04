#!/usr/bin/env python3
"""Rule P2 measurement: subscribes to the camera / detector topics and /clock for T seconds (wall) and writes rates, the image-to-detection
latency (simulation clock now - detection stamp = image stamp; sim time ~ wall time when the RTF is ~1), the detector's own wall timings and the physics real-time factor
(delta sim time / delta wall time of /clock). System python3 (rclpy only):  stream_listener.py SECONDS OUT.json"""
import json, sys, time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray, String
from vision_msgs.msg import Detection2DArray


class L(Node):
    def __init__(self):
        super().__init__("p2_listener"); self.t = {}; self.clock = None; self.clock0 = None; self.lat = []; self.timing = []; self.ndet = []
        for name, typ in (("/camera/color/image_raw", Image), ("/camera/aligned_depth_to_color/image_raw", Image), ("/camera/color/camera_info", CameraInfo)):
            self.create_subscription(typ, name, (lambda m, n=name: self.cb(n)), qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, "/detections", self.on_det, 5); self.create_subscription(String, "/leaf_assessments", lambda m: self.cb("/leaf_assessments"), 5)
        self.create_subscription(Float32MultiArray, "/leaf_detector/timing", lambda m: self.timing.append(list(m.data)), 5)
        self.create_subscription(Clock, "/clock", self.on_clock, 50)

    def cb(self, n): self.t.setdefault(n, []).append(time.time())

    def on_clock(self, m):
        s = m.clock.sec + m.clock.nanosec * 1e-9; self.clock = s
        if self.clock0 is None: self.clock0 = (s, time.time())

    def on_det(self, m):
        self.cb("/detections"); self.ndet.append(len(m.detections))
        if self.clock is not None: self.lat.append(self.clock - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))


def main(T, out):
    rclpy.init(); n = L(); t0 = time.time()
    while time.time() - t0 < T: rclpy.spin_once(n, timeout_sec=0.1)
    w = time.time() - t0; res = dict(window_wall_s=w)
    for k, v in n.t.items(): res[k] = dict(count=len(v), rate_hz=len(v) / w)
    if n.clock0 and n.clock: res["rtf_physics"] = (n.clock - n.clock0[0]) / (time.time() - n.clock0[1])
    if n.lat: res["detection_latency_s"] = dict(median=float(np.median(n.lat)), p90=float(np.percentile(n.lat, 90)), max=float(max(n.lat)), n=len(n.lat))
    if n.timing: a = np.array(n.timing); res["detector_wall_s"] = dict(inference_median=float(np.median(a[:, 0])), receipt_to_publish_median=float(np.median(a[:, 1])), receipt_to_publish_max=float(a[:, 1].max()))
    res["detections_per_frame_median"] = float(np.median(n.ndet)) if n.ndet else None
    json.dump(res, open(out, "w"), indent=1); print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main(float(sys.argv[1]), sys.argv[2])
