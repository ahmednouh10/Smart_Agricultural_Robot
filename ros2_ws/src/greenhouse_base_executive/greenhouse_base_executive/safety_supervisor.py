"""safety_supervisor: /dynamic_joint_states (esp32 GPIO flags) -> /safety/status at 50 Hz (Phase 2, not yet run in simulation).

healthy = AND of the flags + controllers_ok + clock_ok; stale or missing input = unhealthy (fail closed); `reason` = first failing
condition. The decision is in safety_logic.py (pure, tested exhaustively). controllers_ok comes from a 1 Hz poll of
/controller_manager/list_controllers; a missing or old answer counts as not ok.
"""
from __future__ import annotations

import rclpy
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers
from greenhouse_interfaces.msg import SafetyStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from greenhouse_base_executive import safety_logic as sl


class SafetySupervisor(Node):
    def __init__(self, **kwargs):
        super().__init__("safety_supervisor", **kwargs)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("input_timeout_s", 0.5)
        self.declare_parameter("controllers_timeout_s", 3.0)
        self.declare_parameter("controllers_poll_hz", 1.0)
        self.declare_parameter("max_link_delay_us", 50000.0)
        self.declare_parameter("check_controllers", True)
        self.declare_parameter("required_controllers", ["joint_state_broadcaster", "arm_controller", "blade_controller",
                                                        "ackermann_steering_controller"])
        self.declare_parameter("gpio_name", "esp32")
        self.declare_parameter("list_controllers_service", "/controller_manager/list_controllers")
        self._flags = None
        self._flags_rx = None
        self._ctrl_rx = None               # node-clock time of the last list_controllers answer
        self._ctrl_states = {}
        self._ctrl_fut = None              # the request that is waiting for an answer
        self._ctrl_sent = 0.0
        self.pub = self.create_publisher(SafetyStatus, "/safety/status", 10)
        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self._on_states, qos_profile_sensor_data)
        self.cli = self.create_client(ListControllers, self.get_parameter("list_controllers_service").value)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._publish)
        self.create_timer(1.0 / float(self.get_parameter("controllers_poll_hz").value), self._poll_controllers)
        self.get_logger().info("safety_supervisor ready (Phase 2, not yet run in simulation)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_states(self, msg: DynamicJointState) -> None:
        flags = sl.parse_dynamic_joint_state(msg.joint_names, msg.interface_values, self.get_parameter("gpio_name").value)
        if flags is None:
            self._flags = {}               # message arrived but the esp32 gpio is not in it: every flag is missing
        else:
            self._flags = flags
        self._flags_rx = self._now()

    def _poll_controllers(self) -> None:
        if not self.get_parameter("check_controllers").value or not self.cli.service_is_ready():
            return
        if self._ctrl_fut is not None:
            if self._now() - self._ctrl_sent < float(self.get_parameter("controllers_timeout_s").value):
                return
            self.get_logger().warn("list_controllers was not answered: asking again")      # e.g. the controller manager was restarted
            self.cli.remove_pending_request(self._ctrl_fut)
        self._ctrl_sent = self._now()
        self._ctrl_fut = self.cli.call_async(ListControllers.Request())
        self._ctrl_fut.add_done_callback(self._on_controllers)

    def _on_controllers(self, fut) -> None:
        self._ctrl_fut = None
        try:
            res = fut.result()
        except Exception as exc:           # noqa: BLE001
            self.get_logger().warn(f"list_controllers failed: {exc!r}")
            return
        if res is not None:
            self._ctrl_states = {c.name: c.state for c in res.controller}
            self._ctrl_rx = self._now()

    def _controllers_status(self):
        if not self.get_parameter("check_controllers").value:
            return True, ""
        age = None if self._ctrl_rx is None else self._now() - self._ctrl_rx
        if age is None or age > float(self.get_parameter("controllers_timeout_s").value):
            return False, "no recent list_controllers answer"
        bad = [n for n in self.get_parameter("required_controllers").value if self._ctrl_states.get(n) != "active"]
        return (not bad), ", ".join(bad)

    def _publish(self) -> None:
        now = self._now()
        age = None if self._flags_rx is None else now - self._flags_rx
        ok, detail = self._controllers_status()
        out = sl.evaluate(sl.SafetyInputs(self._flags, age, ok, detail), float(self.get_parameter("input_timeout_s").value),
                          float(self.get_parameter("max_link_delay_us").value))
        m = SafetyStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.healthy, m.reason = out.healthy, out.reason
        for k, v in out.fields.items():
            setattr(m, k, v)
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
