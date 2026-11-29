#!/usr/bin/env python3
"""RViz2 replay of the arm's required torques, computed LIVE with Pinocchio RNEA on the MJCF (no URDF anywhere).

For every frame it takes q, q', q'' of the reach move (trajectories.npz, written by analyze.py), runs pin.rnea on the
MJCF model and publishes:
  /pinocchio/markers      visualization_msgs/MarkerArray  robot meshes from the MJCF (Pinocchio forward kinematics),
                                                          a torque arrow on every joint axis and a motor-load bar chart
  /pinocchio/joint_states sensor_msgs/JointState          position, velocity, effort = RNEA + MJCF damping (N m / N)
  /pinocchio/motor_load   std_msgs/Float64MultiArray      motor torque / sizing allowance (1.0 = 50 % of holding/stall)
  TF world -> pin/<joint>, pin/tcp

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    ros2 launch tools/pinocchio_dynamics/rviz_torques.launch.py [target:=7] [speed:=1.0]
"""
import json
import math
import os
import sys

import numpy as np
import pinocchio as pin
import rclpy
import rclpy.executors
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, Float64MultiArray
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import common as C                                                    # noqa: E402

ARM_GEOMS = ("lift_link", "arm_link1", "arm_link2", "wrist_link", "right_blade_link", "left_blade_link")
BAR_X, BAR_Y, BAR_H = 0.45, -0.55, 0.60                               # bar chart beside the robot [m]; BAR_H = 100 % of allowance
# RViz2 (Humble) draws a space in a TEXT_VIEW_FACING marker as a very wide gap, so labels use no spaces.
UNIT_TXT = ["N", "Nm", "Nm", "Nm"]


def load_colour(u):
    """Green (0) -> amber (0.5) -> red (>= 1) by motor load."""
    u = float(np.clip(u, 0.0, 1.0))
    return ColorRGBA(r=min(1.0, 2 * u), g=min(1.0, 2 * (1 - u)) * 0.8, b=0.1, a=0.95)


def pose_msg(M, msg):
    msg.position.x, msg.position.y, msg.position.z = (float(v) for v in M.translation)
    qx, qy, qz, qw = pin.Quaternion(M.rotation).coeffs()
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = float(qx), float(qy), float(qz), float(qw)


class Replay(Node):
    def __init__(self):
        super().__init__("pinocchio_torque_replay")
        self.declare_parameter("trajectories", os.path.join(C.OUT, "trajectories.npz"))
        self.declare_parameter("target", -1)                          # -1 = cycle through all 30 targets
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("rate", 30.0)
        self.declare_parameter("pause", 1.0)                          # s held at the target before the next one
        self.declare_parameter("tool_force", -1.0)                    # N, stalk pushing back along -approach; -1 = design F_TCP from results.json
        if not os.path.exists(C.MJCF) or not os.path.isdir(os.path.join(C.MODEL_DIR, "meshes_obj")):
            C.generate_mjcf()                                         # meshes are not committed: regenerate them
        self.full, self.m = C.load_arm(); self.d = self.m.createData()
        self.vm = C.visual_model(self.m); self.vd = pin.GeometryData(self.vm)
        z = np.load(self.get_parameter("trajectories").value)
        self.z = {k: z[k] for k in z.files}
        self.ntar = len(self.z["T"])
        t0 = self.get_parameter("target").value
        self.target = t0 if t0 >= 0 else 0; self.cycle = t0 < 0
        self.t = 0.0; self.hold = 0.0; self.max_rnea_dev = 0.0
        R = json.load(open(os.path.join(C.OUT, "results.json")))     # motor mapping + design tool force (amendment A2)
        a = R["meta"]["actuator"]; self.r, self.eta, self.rated = (np.array(a[k]) for k in ("r", "eta", "rated")); self.Jr = a["rotor_J"]
        F = self.get_parameter("tool_force").value
        self.F = R.get("tool_force", {}).get("F_design", 0.0) if F < 0 else F
        self.tcp = self.m.getFrameId("tcp")
        self.pub_m = self.create_publisher(MarkerArray, "/pinocchio/markers", 10)
        self.pub_js = self.create_publisher(JointState, "/pinocchio/joint_states", 10)
        self.pub_u = self.create_publisher(Float64MultiArray, "/pinocchio/motor_load", 10)
        self.tf = TransformBroadcaster(self)
        self.dt = 1.0 / self.get_parameter("rate").value
        self.timer = self.create_timer(self.dt, self.step)
        self.get_logger().info(f"Pinocchio {pin.__version__}, MJCF {C.MJCF}: {self.ntar} reach moves, average "
                               f"{self.z['T'].mean():.2f} s (requirement {C.REACH_T:.1f} s)")

    def sample(self):
        a, b = self.z["idx"][self.target], self.z["idx"][self.target + 1]
        k = a + min(b - a - 1, int(round(self.t / C.DT)))
        return k, self.z["q"][k], self.z["qd"][k], self.z["qdd"][k]

    def step(self):
        k, q, qd, qdd = self.sample()
        tau_motion = pin.rnea(self.m, self.d, q, qd, qdd) + self.m.damping * qd   # LIVE Pinocchio RNEA on the MJCF
        self.max_rnea_dev = max(self.max_rnea_dev, float(np.abs(tau_motion - self.z["tau"][k]).max()))
        # the stalk pushes back on the tool with F along -approach (tcp z): RNEA with an external force (amendment A2)
        pin.framesForwardKinematics(self.m, self.d, q)
        Mt = self.d.oMf[self.tcp]; self.fw = -self.F * Mt.rotation[:, 2]; self.ptcp = Mt.translation.copy()
        jw = self.m.frames[self.tcp].parentJoint
        fext = [pin.Force.Zero() for _ in range(self.m.njoints)]
        fext[jw] = self.d.oMi[jw].actInv(pin.Force(self.fw, np.cross(self.ptcp, self.fw)))
        tau = pin.rnea(self.m, self.d, q, qd, qdd, fext) + self.m.damping * qd
        tm = tau / (self.r * self.eta); tm[:3] += self.Jr * self.r[:3] * qdd[:3]
        util = np.abs(tm) / self.rated
        now = self.get_clock().now().to_msg()
        self.publish_state(now, q, qd, tau, util)
        self.publish_markers(now, q, tau, util)
        self.advance()

    def advance(self):
        T = float(self.z["T"][self.target])
        if self.t < T:
            self.t = min(T, self.t + self.dt * self.get_parameter("speed").value)
            return
        if self.hold == 0.0:
            self.get_logger().info(f"target {self.target} reached in {T:.2f} s; max |live RNEA - stored RNEA| so far = {self.max_rnea_dev:.2e}")
        self.hold += self.dt
        if self.hold >= self.get_parameter("pause").value:
            self.hold = 0.0; self.t = 0.0
            if self.cycle:
                self.target = (self.target + 1) % self.ntar

    def publish_state(self, now, q, qd, tau, util):
        js = JointState(); js.header.stamp = now; js.name = list(C.ARM)
        js.position, js.velocity, js.effort = q.tolist(), qd.tolist(), tau.tolist()
        self.pub_js.publish(js)
        self.pub_u.publish(Float64MultiArray(data=util.tolist()))
        pin.forwardKinematics(self.m, self.d, q); pin.updateFramePlacements(self.m, self.d)
        tfs = []
        for j in range(1, self.m.njoints):
            tfs.append(self.tf_msg(now, f"pin/{self.m.names[j]}", self.d.oMi[j]))
        tfs.append(self.tf_msg(now, "pin/tcp", self.d.oMf[self.m.getFrameId("tcp")]))
        self.tf.sendTransform(tfs)

    @staticmethod
    def tf_msg(now, child, M):
        t = TransformStamped(); t.header.stamp = now; t.header.frame_id = "world"; t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in M.translation)
        qx, qy, qz, qw = pin.Quaternion(M.rotation).coeffs()
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = float(qx), float(qy), float(qz), float(qw)
        return t

    def marker(self, now, ns, mid, mtype):
        m = Marker(); m.header.stamp = now; m.header.frame_id = "world"; m.ns = ns; m.id = mid; m.type = mtype
        m.action = Marker.ADD; m.pose.orientation.w = 1.0
        return m

    def publish_markers(self, now, q, tau, util):
        arr = MarkerArray()
        pin.updateGeometryPlacements(self.m, self.d, self.vm, self.vd)
        for g, (obj, M) in enumerate(zip(self.vm.geometryObjects, self.vd.oMg)):
            if not obj.meshPath or obj.meshPath == "PLANE":
                continue
            mk = self.marker(now, "mjcf_meshes", g, Marker.MESH_RESOURCE)
            mk.mesh_resource = "file://" + obj.meshPath; pose_msg(M, mk.pose)
            mk.scale.x, mk.scale.y, mk.scale.z = (float(s) for s in obj.meshScale)
            on_arm = any(obj.name.startswith(a) for a in ARM_GEOMS)
            mk.color = ColorRGBA(r=0.95, g=0.6, b=0.2, a=0.85) if on_arm else ColorRGBA(r=0.6, g=0.62, b=0.66, a=0.55)
            arr.markers.append(mk)
        for j in range(4):                                            # torque arrow on each joint axis
            Mj = self.d.oMi[j + 1]
            S = self.m.joints[j + 1].shortname()                      # JointModelPZ / RZ / RY: axis in the joint frame
            ax_local = np.array([0, 0, 1.0]) if S.endswith("Z") else np.array([0, 1.0, 0]) if S.endswith("Y") else np.array([1.0, 0, 0])
            axis = Mj.rotation @ ax_local
            L = 0.05 + 0.25 * math.sqrt(min(1.0, float(util[j])))      # sqrt so small loads stay visible
            sign = 1.0 if tau[j] >= 0 else -1.0                       # right-hand rule about the joint axis (lift: along it)
            a = self.marker(now, "torque_arrows", j, Marker.ARROW)
            p0 = Mj.translation; p1 = p0 + sign * L * axis
            a.points = [Point(x=float(p0[0]), y=float(p0[1]), z=float(p0[2])), Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2]))]
            a.scale.x, a.scale.y, a.scale.z = 0.012, 0.024, 0.03; a.color = load_colour(util[j]); arr.markers.append(a)
            tx = self.marker(now, "torque_text", j, Marker.TEXT_VIEW_FACING)
            pose_msg(pin.SE3(np.eye(3), p1 + np.array([0, 0, 0.03])), tx.pose); tx.scale.z = 0.028
            tx.text = f"{C.SHORT[j]}:{tau[j]:+.3f}{UNIT_TXT[j]}"; tx.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0); arr.markers.append(tx)
            bar = self.marker(now, "load_bars", j, Marker.CUBE)        # motor-load bar: height = load / allowance
            h = max(1e-3, BAR_H * float(util[j]))
            bar.pose.position.x, bar.pose.position.y, bar.pose.position.z = BAR_X, BAR_Y + 0.12 * j, h / 2
            bar.scale.x, bar.scale.y, bar.scale.z = 0.07, 0.07, h; bar.color = load_colour(util[j]); arr.markers.append(bar)
            bl = self.marker(now, "load_text", j, Marker.TEXT_VIEW_FACING)
            bl.pose.position.x, bl.pose.position.y, bl.pose.position.z = BAR_X, BAR_Y + 0.12 * j, h + 0.04
            bl.scale.z = 0.03; bl.text = f"{C.SHORT[j]}:{100 * util[j]:.0f}%"; bl.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            arr.markers.append(bl)
        ref = self.marker(now, "load_bars", 10, Marker.CUBE)          # 100 % allowance plane
        ref.pose.position.x, ref.pose.position.y, ref.pose.position.z = BAR_X, BAR_Y + 0.18, BAR_H
        ref.scale.x, ref.scale.y, ref.scale.z = 0.10, 0.50, 0.003; ref.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.6); arr.markers.append(ref)
        rl = self.marker(now, "load_text", 10, Marker.TEXT_VIEW_FACING)
        rl.pose.position.x, rl.pose.position.y, rl.pose.position.z = BAR_X, BAR_Y + 0.18, BAR_H + 0.05
        rl.scale.z = 0.03; rl.text = "100%=allowance(50%holding/stall)"; rl.color = ColorRGBA(r=1.0, g=0.6, b=0.6, a=1.0)
        arr.markers.append(rl)
        if self.F > 0:                                                # tool force arrow at the tcp (scaled 5 cm per N)
            fa = self.marker(now, "tool_force", 0, Marker.ARROW); p0 = self.ptcp - 0.05 * self.fw; p1 = self.ptcp
            fa.points = [Point(x=float(p0[0]), y=float(p0[1]), z=float(p0[2])), Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2]))]
            fa.scale.x, fa.scale.y, fa.scale.z = 0.008, 0.018, 0.025; fa.color = ColorRGBA(r=0.3, g=0.7, b=1.0, a=1.0); arr.markers.append(fa)
            ft = self.marker(now, "tool_force", 1, Marker.TEXT_VIEW_FACING)
            pose_msg(pin.SE3(np.eye(3), p0 + np.array([0, 0, 0.03])), ft.pose); ft.scale.z = 0.025
            ft.text = f"stalk:{self.F:.1f}N"; ft.color = ColorRGBA(r=0.6, g=0.85, b=1.0, a=1.0); arr.markers.append(ft)
        T = float(self.z["T"][self.target])
        tt = self.marker(now, "title", 0, Marker.TEXT_VIEW_FACING)
        tt.pose.position.x, tt.pose.position.y, tt.pose.position.z = 0.0, 0.0, 1.25; tt.scale.z = 0.04
        tt.text = (f"PinocchioRNEA(MJCF)+{self.F:.0f}N_tool_force_target{self.target}_t={self.t:4.2f}/{T:.2f}s"
                   + ("_(lift-speed-limited:>4s)" if T > C.REACH_T + 1e-9 else ""))
        tt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0); arr.markers.append(tt)
        self.pub_m.publish(arr)


def main():
    rclpy.init()
    n = Replay()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(f"max |live RNEA - stored RNEA| = {n.max_rnea_dev:.2e}", flush=True)
        try:
            n.destroy_node()
        except KeyboardInterrupt:                                     # second SIGINT from ros2 launch during teardown
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
