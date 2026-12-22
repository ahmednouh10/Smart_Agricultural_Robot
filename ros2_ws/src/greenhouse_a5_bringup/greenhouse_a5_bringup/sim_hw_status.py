"""SIM STAND-IN sim_hw_status (A5-P3 (i)): /safety/status at 50 Hz for Track A, where there is no ESP32.

Replaces greenhouse_base_executive/safety_supervisor in simulation (do not run both: both publish /safety/status).
 * healthy when the controller_manager lists the required controllers active and /clock advances; estop false; position_valid_* true.
 * accepts the BT's mode commands on /esp32_mode_controller/commands (std_msgs/Float64MultiArray, data[0] = 1 ENABLE, 2 HOLD, 3 HOME_ARM,
   4 HOME_STEER, 5 CLEAR_FAULT) and acknowledges homing by `homing = true` for ~0.2 s, then position valid (hw_core.py).
 * test only: parameter `estop` (set it with `ros2 param set /sim_hw_status estop true`) or the service ~/set_estop (std_srvs/SetBool)
   injects an E-stop; ~/inject_fault likewise (SetBool, code 1).
 * every message's `reason` starts with "SIM STAND-IN"; the start-up log line says so too.
The publish timer runs on WALL time: a paused viewer must not look like a dead supervisor to the BT (the BT treats a 200 ms old status as unhealthy).
A stalled /clock for more than clock_stall_s (wall, default 10 s, 0 = off) sets clock_ok false (as mission.py's alive()).
"""
from __future__ import annotations

import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from greenhouse_interfaces.msg import SafetyStatus
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as ClockMsg
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

from . import hw_core as hc


class SimHwStatus(Node):
    def __init__(self, **kwargs):
        super().__init__("sim_hw_status", **kwargs)
        d = self.declare_parameter
        d("rate_hz", 50.0)
        d("homing_s", 0.2)
        d("hold_disables", False)
        d("estop", False)                    # test only
        d("link_lost", False); d("watchdog", False); d("battery_v", float("nan")); d("fault_code", 0)   # test only: fault table B13
        d("clock_stall_s", 10.0)
        d("controllers_timeout_s", 3.0)
        d("controllers_poll_hz", 1.0)
        d("check_controllers", True)
        d("required_controllers", ["joint_state_broadcaster", "arm_controller", "blade_controller", "ackermann_steering_controller"])
        d("mode_topic", "/esp32_mode_controller/commands")
        d("list_controllers_service", "/controller_manager/list_controllers")
        gp = lambda n: self.get_parameter(n).value
        self.hw = hc.SimHw(homing_s=float(gp("homing_s")), hold_disables=bool(gp("hold_disables")))
        self._wall = Clock(clock_type=ClockType.SYSTEM_TIME)
        self._clk_seen = None            # last distinct /clock value
        self._clk_change_wall = None
        self._ctrl = {}
        self._ctrl_rx = None
        self._ctrl_fut = None
        self._ctrl_sent = 0.0
        self.pub = self.create_publisher(SafetyStatus, "/safety/status", 10)
        self.create_subscription(ClockMsg, "/clock", self._on_clock, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Float64MultiArray, gp("mode_topic"), self._on_mode, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.cli = self.create_client(ListControllers, gp("list_controllers_service"))
        self.create_service(SetBool, "~/set_estop", self._srv_estop)
        self.create_service(SetBool, "~/inject_fault", self._srv_fault)
        self.add_on_set_parameters_callback(self._on_params)
        self.create_timer(1.0 / float(gp("rate_hz")), self._publish, clock=self._wall)
        self.create_timer(1.0 / float(gp("controllers_poll_hz")), self._poll, clock=self._wall)
        self.get_logger().warn(f"{hc.LABEL}: sim_hw_status publishes /safety/status from simulated ESP32 flags (no ESP32 in Track A); "
                               "use it INSTEAD of safety_supervisor")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _wall_s(self):
        return self._wall.now().nanoseconds * 1e-9

    def _on_clock(self, m):
        v = (m.clock.sec, m.clock.nanosec)
        if v != self._clk_seen:
            self._clk_seen, self._clk_change_wall = v, self._wall_s()

    def _on_mode(self, m):
        if not m.data:
            return
        mode = int(round(m.data[0]))
        res = self.hw.command(mode, self._now())
        self.get_logger().info(f"{hc.LABEL}: mode {mode} -> {res}")

    def _on_params(self, params):
        for p in params:
            if p.name == "estop":
                self.hw.set_estop(bool(p.value), self._now())
                self.get_logger().warn(f"{hc.LABEL}: estop injection = {bool(p.value)}")
            elif p.name in ("link_lost", "watchdog"):                       # fault table test B13 (test only)
                setattr(self.hw, p.name, bool(p.value)); self.get_logger().warn(f"{hc.LABEL}: {p.name} injection = {bool(p.value)}")
            elif p.name == "fault_code" and int(p.value) > 0:              # test only: any firmware fault code (13 / 14: steering encoders)
                self.hw.inject_fault(int(p.value), self._now()); self.get_logger().warn(f"{hc.LABEL}: fault {int(p.value)} injected")
            elif p.name == "battery_v":
                self.hw.battery_v = float(p.value); self.get_logger().warn(f"{hc.LABEL}: battery_v injection = {float(p.value)}")
        return SetParametersResult(successful=True)

    def _srv_estop(self, req, res):
        self.hw.set_estop(bool(req.data), self._now())
        self.get_logger().warn(f"{hc.LABEL}: estop injection = {bool(req.data)}")
        res.success, res.message = True, f"{hc.LABEL}: estop {bool(req.data)}"
        return res

    def _srv_fault(self, req, res):
        if req.data:
            self.hw.inject_fault(1, self._now())
        res.success, res.message = True, f"{hc.LABEL}: fault {'injected' if req.data else 'use mode 5 CLEAR_FAULT'}"
        return res

    def _poll(self):
        if not self.cli.service_is_ready():
            return
        if self._ctrl_fut is not None:                       # as in safety_supervisor: a lost answer is asked again
            if self._wall_s() - self._ctrl_sent < float(self.get_parameter("controllers_timeout_s").value):
                return
            self.cli.remove_pending_request(self._ctrl_fut)
        self._ctrl_sent = self._wall_s()
        self._ctrl_fut = self.cli.call_async(ListControllers.Request())
        self._ctrl_fut.add_done_callback(self._on_ctrl)

    def _on_ctrl(self, fut):
        self._ctrl_fut = None
        try:
            r = fut.result()
        except Exception as exc:          # noqa: BLE001
            self.get_logger().warn(f"list_controllers failed: {exc!r}")
            return
        if r is not None:
            self._ctrl = {c.name: c.state for c in r.controller}
            self._ctrl_rx = self._wall_s()

    def _controllers(self):
        if not self.get_parameter("check_controllers").value:
            return True, ""
        if self._ctrl_rx is None or self._wall_s() - self._ctrl_rx > float(self.get_parameter("controllers_timeout_s").value):
            return False, "no recent list_controllers answer"
        bad = [n for n in self.get_parameter("required_controllers").value if self._ctrl.get(n) != "active"]
        return (not bad), ", ".join(bad)

    def _publish(self):
        self.hw.step(self._now())
        ok, detail = self._controllers()
        clk = hc.clock_advancing(self._clk_change_wall, self._wall_s(), float(self.get_parameter("clock_stall_s").value))
        healthy, reason, fields = hc.evaluate(self.hw, ok, detail, clk)
        m = SafetyStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.healthy, m.reason = healthy, reason
        for k, v in fields.items():
            setattr(m, k, v)
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = SimHwStatus()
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
