"""link_keeper: brings the ros2_control hardware and its controllers back after a lost ESP32 link. Always into HOLD (the plugin sends no ENABLE after an
error); the operator or the mission enables. Not a safety function: the ESP32's own watchdog stops the motors when the link is lost."""
from __future__ import annotations

import time

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from greenhouse_base_executive.link_keeper_logic import LinkKeeper


class LinkKeeperNode(Node):
    def __init__(self, **kwargs):
        super().__init__("link_keeper", **kwargs)
        self.declare_parameter("retry_s", 2.0)
        self.declare_parameter("poll_s", 0.5)
        self.declare_parameter("answer_timeout_s", 10.0)      # configuring waits up to 2 s for the board
        self.declare_parameter("controller_manager", "/controller_manager")
        cm = self.get_parameter("controller_manager").value
        self.k = LinkKeeper(float(self.get_parameter("retry_s").value))
        self.c_list = self.create_client(ListControllers, cm + "/list_controllers")
        self.c_hw = self.create_client(ListHardwareComponents, cm + "/list_hardware_components")
        self.c_set = self.create_client(SetHardwareComponentState, cm + "/set_hardware_component_state")
        self.c_switch = self.create_client(SwitchController, cm + "/switch_controller")
        self.component = None

    def ask(self, client, request):
        """The answer, or None (service missing, no answer in time)."""
        if not client.wait_for_service(1.0):
            return None
        f = client.call_async(request)
        rclpy.spin_until_future_complete(self, f, timeout_sec=float(self.get_parameter("answer_timeout_s").value))
        if not f.done():
            client.remove_pending_request(f)
            return None
        return f.result()

    def look(self):
        ctrl = self.ask(self.c_list, ListControllers.Request())         # before the hardware, see LinkKeeper.step
        hw = self.ask(self.c_hw, ListHardwareComponents.Request())
        if ctrl is None or hw is None or not hw.component:
            return
        self.component = hw.component[0].name                           # this robot has one: GreenhouseRobotSystem
        lost, act = self.k.lost, self.k.step(time.monotonic(), {c.name: c.state for c in ctrl.controller}, hw.component[0].state.label)
        if self.k.lost and not lost:
            self.get_logger().error(f"ESP32 link lost: trying to get {self.component} back every {self.k.retry_s:.0f} s")
        if lost and not self.k.lost:
            self.get_logger().warn("ESP32 link is back and the controllers run. The robot is in HOLD: it moves only after an ENABLE request (and a homing if the board restarted)")
        if act is None:
            return
        what, names = act
        if what == "dead":
            self.get_logger().fatal(f"{self.component} is finalized: restart the robot program")
        elif what == "hardware":
            r = SetHardwareComponentState.Request(name=self.component)
            r.target_state.id, r.target_state.label = State.PRIMARY_STATE_ACTIVE, "active"
            self.ask(self.c_set, r)
        else:
            r = SwitchController.Request(activate_controllers=names, strictness=SwitchController.Request.BEST_EFFORT)
            r.timeout.sec = 5
            self.ask(self.c_switch, r)


def main(args=None):
    rclpy.init(args=args)
    n = LinkKeeperNode()
    try:
        while rclpy.ok():
            n.look()
            time.sleep(float(n.get_parameter("poll_s").value))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
