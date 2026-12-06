"""sim_operator: the human operator's two actions, as a command line tool, for the simulated A5 run (a stand-in for the operator, labelled).

  ros2 run greenhouse_a5_bringup sim_operator ack            # "ack" on /bt/operator_command (START ROW and CLEAR TO DRIVE prompts)
  ros2 run greenhouse_a5_bringup sim_operator reset          # after a SafeStop;  also: aligned, abort
  ros2 run greenhouse_a5_bringup sim_operator align          # teleop (/cmd_vel_teleop) from where the robot is to the stop pose of area 1
  ros2 run greenhouse_a5_bringup sim_operator auto           # align + ack at START ROW, ack at every CLEAR TO DRIVE (never resets a SafeStop)
Why: the BT's first prompt (WaitForOperatorAck start_row) asks the operator to align the robot at station 1 by teleop; mission.py did that
with a scripted drive from the start pose x = 0 to the stop pose of area 1 (x = 1.36 m). `align` is the same drive law (mission.yaml drive:)
on /ground_truth, published on /cmd_vel_teleop (twist_mux priority 100), so the lock released by the BT lets it through.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

DRIVE = dict(v_max=0.20, v_min=0.02, a_acc=0.20, a_dec=0.15, stop_window=0.002, k_lat=4.0, k_yaw=4.0, kappa_max=1.0, timeout_s=120.0)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of(w, x, y, z):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def drive_step(state, d_along, e_lat, e_yaw, dt, D=DRIVE):
    """One step of mission.py drive_to: returns (v, w, done). state = dict(v=...)."""
    if d_along <= D["stop_window"]:
        return 0.0, 0.0, True
    v_ref = min(D["v_max"], math.sqrt(2 * D["a_dec"] * max(d_along - D["stop_window"], 0.0)), state["v"] + D["a_acc"] * dt)
    v = max(v_ref, D["v_min"])
    kappa = float(np.clip(-(D["k_lat"] * e_lat + D["k_yaw"] * e_yaw), -D["kappa_max"], D["kappa_max"]))
    state["v"] = v
    return v, v * kappa, False


class Operator(Node):
    def __init__(self):
        super().__init__("sim_operator", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.cmd = self.create_publisher(String, "/bt/operator_command", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.tw = self.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self.gt = None
        self._n = 0
        self._gt_dec = max(1, int(self.declare_parameter("gt_decimation", 10).value))   # 10 for 1 kHz /ground_truth, 1 for the relay
        self.create_subscription(Odometry, "/ground_truth", self._on_gt, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.prompts = []
        self.create_subscription(String, "/bt/status", lambda m: self.prompts.append(m.data), QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))

    def _on_gt(self, m):
        self._n += 1
        if self._n % self._gt_dec:
            return
        p, o = m.pose.pose.position, m.pose.pose.orientation
        self.gt = (p.x, p.y, yaw_of(o.w, o.x, o.y, o.z))

    def spin_for(self, s):
        t_end = time.monotonic() + s
        while time.monotonic() < t_end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def say(self, word):
        t_end = time.monotonic() + 10.0
        while self.cmd.get_subscription_count() == 0 and time.monotonic() < t_end:
            self.spin_for(0.1)
        self.cmd.publish(String(data=word))
        self.spin_for(0.3)
        self.get_logger().info(f"sim_operator: '{word}' sent (SIM STAND-IN for the operator)")

    def align(self, x_goal=None, y_goal=0.0, yaw_goal=0.0, manifest=None):
        if x_goal is None:
            x_goal = json.load(open(manifest))["areas"][0]["stop_pose"]["x"] if manifest else 1.36
        t_end = time.monotonic() + 10
        while self.gt is None and time.monotonic() < t_end:
            self.spin_for(0.1)
        if self.gt is None:
            raise RuntimeError("no /ground_truth")
        st = dict(v=0.0)
        t_prev = self.get_clock().now().nanoseconds * 1e-9
        wall0 = time.monotonic()
        c, s = math.cos(yaw_goal), math.sin(yaw_goal)
        while rclpy.ok():
            self.spin_for(0.02)
            t = self.get_clock().now().nanoseconds * 1e-9
            dt = max(t - t_prev, 1e-4)
            t_prev = t
            x, y, yaw = self.gt
            dx, dy = x_goal - x, y_goal - y
            v, w, done = drive_step(st, c * dx + s * dy, -(-s * dx + c * dy), wrap(yaw - yaw_goal), dt)
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            for _ in range(1 if not done else 3):
                self.tw.publish(m)
            if done:
                self.get_logger().info(f"sim_operator: aligned at x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f} deg")
                return
            if time.monotonic() - wall0 > 300:
                raise RuntimeError("align timeout")

    def auto(self, manifest=None, auto_reset=0):
        """auto_reset > 0 (DIAGNOSTIC, with a5_sim safety_bypass:=true only; student request 2026-12-06 "the simulation must not stop"):
        after a SAFE STOP wait 3 s, send 'reset' and ack the following START ROW (the robot is still parked at the station), at most
        auto_reset times per run. 0 (default) = the operator never resets a SafeStop."""
        seen = 0
        aligned = False
        resets = 0
        ack_after_reset = False
        self.get_logger().info("sim_operator auto: align + ack at START ROW, ack at CLEAR TO DRIVE"
                               + (f", DIAGNOSTIC auto-reset after SAFE STOP (max {auto_reset})" if auto_reset > 0 else ""))
        while rclpy.ok():
            self.spin_for(0.2)
            while seen < len(self.prompts):
                t = self.prompts[seen]
                seen += 1
                if t.startswith("START ROW") and not aligned:
                    self.align(manifest=manifest)
                    aligned = True
                    self.say("ack")
                elif t.startswith("START ROW") and ack_after_reset:
                    ack_after_reset = False
                    self.spin_for(1.0)
                    self.say("ack")
                elif t.startswith("CLEAR TO DRIVE"):
                    self.spin_for(1.0)
                    self.say("ack")
                elif t.startswith("SAFE STOP") and resets < auto_reset:
                    resets += 1
                    self.get_logger().warn(f"sim_operator auto: {t[:100]} -> DIAGNOSTIC auto-reset {resets}/{auto_reset} in 3 s")
                    self.spin_for(3.0)
                    self.say("reset")
                    ack_after_reset = True
                elif t.startswith("SAFE STOP") or t.startswith("FAULT"):
                    self.get_logger().warn("sim_operator auto: " + t[:120] + " (never reset automatically)")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["ack", "reset", "aligned", "abort", "align", "auto"])
    ap.add_argument("--manifest", default="")
    ap.add_argument("--auto-reset", type=int, default=0, help="DIAGNOSTIC (safety_bypass runs only): reset a SafeStop automatically, at most N times")
    a, _ = ap.parse_known_args(argv if argv is not None else sys.argv[1:])
    rclpy.init()
    node = Operator()
    try:
        if a.what == "align":
            node.align(manifest=a.manifest or None)
        elif a.what == "auto":
            node.auto(manifest=a.manifest or None, auto_reset=max(0, a.auto_reset))
        else:
            node.say(a.what)
    except (KeyboardInterrupt, ExternalShutdownException):     # launch shutdown (SIGINT) is a normal end
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
