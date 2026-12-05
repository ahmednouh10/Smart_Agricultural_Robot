"""servo_proxy: a transparent, LOGGING forwarder in front of the MoveIt Servo trigger services (test instrument, not part of the robot).

Why: a service call leaves no trace on the graph, but the A5-P3 rules need "Servo paused before 100 % of MoveArm goals" from an
INDEPENDENT record. The servo_node's four Trigger services are remapped by a5_sim.launch.py to /servo_node_real/<name>; this node offers the
original names /servo_node/{start,stop,pause,unpause}_servo, forwards each call to the real service and publishes one JSON line per call on
/a5_sim/servo_calls (std_msgs/String): {t, src, service, t_req, t_resp, success, message, forwarded}. The callers (BT, move_arm_server,
standoff_aligner via ServoGate) are unchanged. Launch with servo_proxy:=false to remove it (the metric then has no independent source).
The reply is the real service's reply (success and message are copied); if the real service is missing the reply is success=false.
"""
from __future__ import annotations

import json
import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

SERVICES = ("start_servo", "stop_servo", "pause_servo", "unpause_servo")


class ServoProxy(Node):
    def __init__(self, **kwargs):
        super().__init__("servo_proxy", **kwargs)
        self.declare_parameter("front_ns", "/servo_node")
        self.declare_parameter("real_ns", "/servo_node_real")
        self.declare_parameter("call_timeout_s", 2.0)
        front, real = self.get_parameter("front_ns").value, self.get_parameter("real_ns").value
        self._cb = ReentrantCallbackGroup()
        self.pub = self.create_publisher(String, "/a5_sim/servo_calls", QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self._fwd_clients, self._srv = {}, {}
        for s in SERVICES:
            self._fwd_clients[s] = self.create_client(Trigger, f"{real}/{s}", callback_group=self._cb)
            self._srv[s] = self.create_service(Trigger, f"{front}/{s}", self._make(s), callback_group=self._cb)
        self.get_logger().info(f"servo_proxy: {front}/* forwards to {real}/* and logs every call on /a5_sim/servo_calls")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _make(self, name):
        def cb(req, res):
            t_req = self._now()
            cli = self._fwd_clients[name]
            ok, msg, fwd = False, "servo_node service not available", False
            if cli.wait_for_service(timeout_sec=0.2):
                done = threading.Event()
                fut = cli.call_async(Trigger.Request())
                fut.add_done_callback(lambda _f: done.set())
                if done.wait(float(self.get_parameter("call_timeout_s").value)):
                    r = fut.result()
                    ok, msg, fwd = bool(r.success), str(r.message), True
                else:
                    msg = "servo_node did not answer"
            res.success, res.message = ok, msg
            m = String()
            m.data = json.dumps(dict(t=round(self._now(), 4), src="servo_proxy", service=name, t_req=round(t_req, 4), success=ok,
                                     message=msg, forwarded=fwd))
            self.pub.publish(m)
            return res
        return cb


def main(args=None):
    rclpy.init(args=args)
    node = ServoProxy()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
