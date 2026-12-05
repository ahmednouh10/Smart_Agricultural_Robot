"""ready_gate: exits 0 when the A5 stack is up, so the launch can start the BT executor only then (a BT that ticks before /safety/status is healthy
goes straight into SafeStop). Waits (wall clock, default 240 s) for: three consecutive healthy /safety/status messages, and the servers and
services the BT calls. Exits 1 on timeout and prints what was missing.
"""
from __future__ import annotations

import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


def main(args=None):
    rclpy.init(args=args)
    n = Node("ready_gate")
    n.declare_parameter("timeout_s", 240.0)
    n.declare_parameter("servo", True)
    n.declare_parameter("extra_wait_s", 5.0)   # healthy WITHOUT a break this long (live run p3a_try7: a 60 ms check passed just before a CPU stall)
    timeout, servo = float(n.get_parameter("timeout_s").value), bool(n.get_parameter("servo").value)
    from greenhouse_interfaces.action import AlignAtStandoff, DriveSegment, InspectWindow, MoveArm
    from greenhouse_interfaces.msg import SafetyStatus
    from greenhouse_interfaces.srv import GetLookPose, NextTarget, RefineCutPoint
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    from moveit_msgs.action import MoveGroup
    from std_srvs.srv import Trigger
    probes = {
        "/arm_commander/move_arm": ActionClient(n, MoveArm, "/arm_commander/move_arm").server_is_ready,
        "/standoff_aligner/align": ActionClient(n, AlignAtStandoff, "/standoff_aligner/align").server_is_ready,
        "/row_drive/drive_segment": ActionClient(n, DriveSegment, "/row_drive/drive_segment").server_is_ready,
        "/perception/inspect_window": ActionClient(n, InspectWindow, "/perception/inspect_window").server_is_ready,
        "/arm_controller/follow_joint_trajectory": ActionClient(n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory").server_is_ready,
        "/blade_controller/gripper_cmd": ActionClient(n, GripperCommand, "/blade_controller/gripper_cmd").server_is_ready,
        "/move_action": ActionClient(n, MoveGroup, "/move_action").server_is_ready,
        "/perception/next_target": n.create_client(NextTarget, "/perception/next_target").service_is_ready,
        "/perception/get_look_pose": n.create_client(GetLookPose, "/perception/get_look_pose").service_is_ready,
        "/perception/refine_cut_point": n.create_client(RefineCutPoint, "/perception/refine_cut_point").service_is_ready,
    }
    if servo:
        probes["/servo_node/pause_servo"] = n.create_client(Trigger, "/servo_node/pause_servo").service_is_ready
        probes["/servo_node/unpause_servo"] = n.create_client(Trigger, "/servo_node/unpause_servo").service_is_ready
    healthy = [0]
    last = [""]

    def on_status(m):
        healthy[0] = healthy[0] + 1 if m.healthy else 0
        last[0] = m.reason
    n.create_subscription(SafetyStatus, "/safety/status", on_status, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    t_end = time.monotonic() + timeout
    ok_since = None
    while rclpy.ok() and time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.2)
        missing = [k for k, f in probes.items() if not f()]
        if not missing and healthy[0] >= 3:
            ok_since = ok_since or time.monotonic()
            if time.monotonic() - ok_since >= float(n.get_parameter("extra_wait_s").value):
                print("ready_gate: stack is up and /safety/status is healthy", flush=True)
                n.destroy_node()
                rclpy.shutdown()
                sys.exit(0)
        else:
            ok_since = None
    print(f"ready_gate: TIMEOUT after {timeout:.0f} s. missing: {[k for k, f in probes.items() if not f()]}; healthy_count {healthy[0]}; "
          f"last safety reason: {last[0]!r}", flush=True)
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(1)


if __name__ == "__main__":
    main()
