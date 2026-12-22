"""ready_gate: exits 0 when the A5 stack is up, so the launch can start the BT executor only then (a BT that ticks before /safety/status is healthy
goes straight into SafeStop). Waits (wall clock, default 240 s) for: three consecutive healthy /safety/status messages, and the servers and
services the BT calls. Exits 1 on timeout and prints what was missing.

Then (reset_arm_controller, default true) it RESTARTS arm_controller once (controller_manager switch: deactivate + activate). The JTC's
on_activate resets every PID ("The integral term is not retained and reset to zero", ros2_controllers humble) and holds the CURRENT
position. Why (live run p3a_try19, headless): the controller latched the stow keyframe wrist angle (0.809 rad) before the arm settled with
the blades resting on base_link (0.779 rad); the 0.031 rad hold error over ~90 s of start-up wound up the wrist integral (control_toolbox
clamps only the integral OUTPUT, the accumulated error keeps growing), and the first move stopped 0.092 rad short until it unwound (~25 s,
3 SafeStops). No gain changes. Exits 1 if arm_controller is not active afterwards.
"""
from __future__ import annotations

import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


def status_ok(m, accept_not_homed):
    """healthy, or (real robot at power-up) everything healthy except that arm / steering have no position yet: the BT homes them after the operator's ack."""
    if m.healthy:
        return True
    return bool(accept_not_homed and m.link_ok and m.enabled and m.controllers_ok and m.clock_ok and not (m.estop or m.watchdog or m.fault or m.homing))


def restart_controller(name, switch, state_of, log=print):
    """Restart controller `name`: one switch request that deactivates and activates it (one control cycle without a command); if that is
    refused or the controller is not active afterwards, two requests (deactivate, then activate). switch(deactivate, activate) -> bool,
    state_of(name) -> 'active' / 'inactive' / ... / None. Returns True when the controller is active at the end."""
    if switch([name], [name]) and state_of(name) == "active":
        log(f"ready_gate: {name} restarted (PIDs reset, hold = current position)")
        return True
    log(f"ready_gate: single-request restart of {name} not confirmed, trying deactivate + activate")
    switch([name], [])
    ok = switch([], [name]) and state_of(name) == "active"
    log(f"ready_gate: {name} " + ("restarted in two steps (PIDs reset, hold = current position)" if ok else "NOT active after the restart"))
    return ok


def _cm_calls(n, cm="/controller_manager"):
    from controller_manager_msgs.srv import ListControllers, SwitchController
    sw = n.create_client(SwitchController, cm + "/switch_controller")
    ls = n.create_client(ListControllers, cm + "/list_controllers")

    def call(cli, rq, wait=10.0):
        if not cli.wait_for_service(timeout_sec=wait):
            return None
        f = cli.call_async(rq)
        rclpy.spin_until_future_complete(n, f, timeout_sec=wait)
        return f.result()

    def switch(deactivate, activate):
        rq = SwitchController.Request()
        rq.deactivate_controllers, rq.activate_controllers = list(deactivate), list(activate)
        rq.strictness = SwitchController.Request.STRICT
        rq.timeout.sec = 5
        r = call(sw, rq)
        return bool(r and r.ok)

    def state_of(name):
        r = call(ls, ListControllers.Request())
        return next((c.state for c in r.controller if c.name == name), None) if r else None
    return switch, state_of


def main(args=None):
    rclpy.init(args=args)
    n = Node("ready_gate")
    n.declare_parameter("timeout_s", 240.0)
    n.declare_parameter("servo", True)
    n.declare_parameter("extra_wait_s", 5.0)
    n.declare_parameter("reset_arm_controller", True)   # healthy WITHOUT a break this long (live run p3a_try7: a 60 ms check passed just before a CPU stall)
    n.declare_parameter("accept_not_homed", False)      # real_mission.launch.py: true
    not_homed = bool(n.get_parameter("accept_not_homed").value)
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
        "/perception/ready": n.create_client(Trigger, "/perception/ready").service_is_ready,
        "/perception/refine_cut_point": n.create_client(RefineCutPoint, "/perception/refine_cut_point").service_is_ready,
    }
    if servo:
        probes["/servo_node/pause_servo"] = n.create_client(Trigger, "/servo_node/pause_servo").service_is_ready
        probes["/servo_node/unpause_servo"] = n.create_client(Trigger, "/servo_node/unpause_servo").service_is_ready
    healthy = [0]
    last = [""]

    def on_status(m):
        healthy[0] = healthy[0] + 1 if status_ok(m, not_homed) else 0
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
                ok = True
                if bool(n.get_parameter("reset_arm_controller").value):
                    ok = restart_controller("arm_controller", *_cm_calls(n), log=lambda m: print(m, flush=True))
                n.destroy_node()
                rclpy.shutdown()
                sys.exit(0 if ok else 1)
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
