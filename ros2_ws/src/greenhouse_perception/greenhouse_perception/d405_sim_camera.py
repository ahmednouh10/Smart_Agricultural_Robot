#!/usr/bin/env python3
"""d405_sim_camera: simulated Intel RealSense D405 for the MuJoCo simulation (mirror renderer, see mirror.py).

Loads the same generated MJCF as the physics process, sets its state from /joint_states + /ground_truth + /leaf_states (kinematics
only, no stepping), renders colour + depth with Mesa EGL and publishes like realsense2_camera (message_doc in msgs.py).
The image stamp is the simulation time of the mirrored /joint_states message. Run it with ~/venvs/yolo/bin/python (mujoco, numpy 2);
use_sim_time must be true. Heavy: start under `nice -n 10`; the thermal guard (k10temp) pauses rendering at >= 85 C until <= 70 C.

Depth is rendered ONLY ON REQUEST (amendment A1): colour + camera_info stream at rate_hz; the depth image (same stamp as a colour frame) is
rendered and published for the next N frames after an std_msgs/Int32 N on /camera/depth_request (the detector asks at each look pose).

Parameters: mjcf (path of the generated MJCF), manifest (optional aisle manifest json: enables /perception/truth), rate_hz (2.0),
camera ('d405_color'), frame_id, thermal_guard (true), zfar_m (3.0: how far the camera draws), noise_seed (-1 = perfect images; >= 0: d405_noise.py).
"""
import json
import time

import rclpy
from mujoco_ros2_control_msgs.msg import FreeJointStateArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Int32, String

from . import msgs
from .camera_model import DEPTH_RANGE_M, Intrinsics, depth_to_mm16
from .mirror import RENDERER, MirrorModel
from .thermal import ThermalGuard

BEST_EFFORT = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
# offered reliable: a best-effort subscriber still matches, one that needs both images of a pair can ask for delivery (measured 2026-12-16 with
# best effort on an idle stack: 12 of 120 colour images lost)
IMAGES = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)


class D405SimCamera(Node):
    def __init__(self):
        super().__init__("d405_sim_camera")
        p = self.declare_parameter
        mjcf = p("mjcf", "").value; manifest = p("manifest", "").value
        self.rate = float(p("rate_hz", 2.0).value); self.frame = p("frame_id", "camera_color_optical_frame").value
        self.guard = ThermalGuard() if p("thermal_guard", True).value else None
        self.mirror = MirrorModel(mjcf, p("camera", "d405_color").value, size=(int(p("width", 640).value), int(p("height", 360).value)), zfar_m=float(p("zfar_m", 3.0).value))
        self.intr = Intrinsics.from_fovy(*self.mirror.size, fovy_deg=float(self.mirror.model.cam_fovy[self.mirror.cam_id]))
        self.manifest = json.load(open(manifest)) if manifest else None
        seed = int(p("noise_seed", -1).value); self.noise = None            # -1 = perfect images (default); >= 0 = imperfections of a real D405
        if seed >= 0:
            from .d405_noise import D405Noise, FIELD_2026_12_17
            self.noise = D405Noise(seed, self.intr.fx, **FIELD_2026_12_17)          # measured on the real camera (RULES a5_camera_real amendment 3)
        self.joint_msg = self.odom_msg = None; self.leaf_n = 0; self.t_wall_last = None
        self.create_subscription(JointState, "/joint_states", lambda m: setattr(self, "joint_msg", m), BEST_EFFORT)
        self.create_subscription(Odometry, "/ground_truth", lambda m: setattr(self, "odom_msg", m), BEST_EFFORT)
        self.create_subscription(FreeJointStateArray, "/leaf_states", self.on_leaves, BEST_EFFORT)
        self.create_subscription(JointState, "/soft_joint_states", lambda m: self.mirror.set_joints(m.name, m.position), BEST_EFFORT)      # only with soft leaves
        self.pub_color = self.create_publisher(Image, "/camera/color/image_raw", IMAGES)
        self.pub_depth = self.create_publisher(Image, "/camera/aligned_depth_to_color/image_raw", IMAGES)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
        self.pub_truth = self.create_publisher(String, "/perception/truth", 5)
        self.depth_frames = 0                                        # frames that still get a depth image (set by /camera/depth_request)
        self.create_subscription(Int32, "/camera/depth_request", lambda m: setattr(self, "depth_frames", self.depth_frames + max(0, int(m.data))), 10)
        self.timer = self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f"d405_sim_camera: {mjcf}, {self.rate} Hz, {self.mirror.size[0]}x{self.mirror.size[1]}, fovy "
                               f"{float(self.mirror.model.cam_fovy[self.mirror.cam_id]):.1f}, renderer {RENDERER}")

    def on_leaves(self, msg):
        for fj in msg.free_joints:
            pp = fj.pose.pose
            self.mirror.set_free(fj.name, [pp.position.x, pp.position.y, pp.position.z],
                                 [pp.orientation.w, pp.orientation.x, pp.orientation.y, pp.orientation.z])
        self.leaf_n += 1

    def tick(self):
        if self.joint_msg is None: return
        if self.guard is not None and self.guard.paused():
            self.get_logger().warn(f"thermal guard: paused (CPU {self.guard.last_temp} C)", throttle_duration_sec=10.0); return
        t0 = time.perf_counter(); j = self.joint_msg
        self.mirror.set_joints(j.name, j.position)
        if self.odom_msg is not None:
            o = self.odom_msg.pose.pose; a = self.mirror._free["base_link"]
            self.mirror.data.qpos[a:a + 7] = [o.position.x, o.position.y, o.position.z, o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z]
        self.mirror.update(); rgb = self.mirror.render_color(); want_depth = self.depth_frames > 0
        depth = self.mirror.render_depth() if want_depth else None; self.depth_frames = max(0, self.depth_frames - 1)
        if self.noise is not None:
            if want_depth: depth = self.noise.depth(depth, rgb)
            rgb = self.noise.colour(rgb)
        t1 = time.perf_counter()
        stamp = j.header.stamp
        self.pub_color.publish(msgs.image_msg(rgb, "rgb8", stamp, self.frame))
        if want_depth: self.pub_depth.publish(msgs.image_msg(depth_to_mm16(depth, DEPTH_RANGE_M), "16UC1", stamp, self.frame))
        self.pub_info.publish(msgs.camera_info_msg(self.intr, stamp, self.frame))
        if self.manifest is not None: self.publish_truth(stamp)
        self.get_logger().info(f"frame: render {1000 * (t1 - t0):.0f} ms, publish {1000 * (time.perf_counter() - t1):.0f} ms, "
                               f"leaf updates {self.leaf_n}", throttle_duration_sec=5.0)

    def publish_truth(self, stamp):
        R, t = self.mirror.camera_pose(); tg = {}
        for a in self.manifest["areas"]:
            for side in ("left", "right"):
                for tgt in a["sides"][side]:
                    tg[tgt["id"]] = dict(photo_class=tgt.get("photo_class"), leaflets=[
                        dict(index=l["index"], photo=l["photo"], photo_class=l["photo_class"],
                             base_world=[float(v) for v in self.mirror.body_world(l["segment_body"], l["base_local"])]) for l in tgt.get("leaflets", [])])
        m = String(); m.data = json.dumps(dict(stamp=msgs.stamp_to_sec(stamp), camera_R_world=R.tolist(), camera_t_world=t.tolist(), targets=tg))
        self.pub_truth.publish(m)


def main(args=None):
    rclpy.init(args=args); node = D405SimCamera()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.mirror.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == "__main__":
    main()
