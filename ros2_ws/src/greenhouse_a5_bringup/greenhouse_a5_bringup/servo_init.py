"""servo_init: calls start_servo ONCE at bringup, then pause_servo, then exits (design rule S4, A5_REFINEMENT_DESIGN.md section 3.2:
Humble's start_servo does not unpause, stop/pause both only set paused = true, the aligner uses unpause/pause; Servo must be paused before any
action goal). Services used: <ns>/start_servo and <ns>/pause_servo (std_srvs/Trigger); ns defaults to /servo_node (the logging proxy when it
runs, so the calls are in the log).
Exit code 0 when both calls answered success, 1 otherwise (the launch only logs it).
"""
from __future__ import annotations

import sys
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def call(node, name, wait_s, call_s=5.0):
    cli = node.create_client(Trigger, name)
    t_end = time.monotonic() + wait_s
    while not cli.wait_for_service(timeout_sec=0.5):
        if time.monotonic() > t_end:
            return False, f"{name} not available after {wait_s:.0f} s"
    fut = cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=call_s)
    if not fut.done():
        return False, f"{name} did not answer"
    r = fut.result()
    return bool(r.success), str(r.message)


def main(args=None):
    rclpy.init(args=args)
    node = Node("servo_init")
    node.declare_parameter("ns", "/servo_node")
    node.declare_parameter("wait_s", 120.0)
    node.declare_parameter("answer_s", 5.0)          # start_servo answers only when Servo has joint states: longer when everything starts at once
    answer = float(node.get_parameter("answer_s").value)
    ns, wait = node.get_parameter("ns").value, float(node.get_parameter("wait_s").value)
    ok = True
    for s in ("start_servo", "pause_servo"):
        good, msg = call(node, f"{ns}/{s}", wait, answer)
        node.get_logger().info(f"servo_init: {s} -> success={good} {msg}")
        ok = ok and good
        if not good:
            break
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
