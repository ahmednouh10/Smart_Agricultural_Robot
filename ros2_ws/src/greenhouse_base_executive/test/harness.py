"""In-process rclpy helpers: fake base plant (/odom from /cmd_vel_row), recorder, action client, fake esp32 states, fake list_controllers."""
import math
import threading
import time

import rclpy
from control_msgs.msg import DynamicJointState, InterfaceValue
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist
from greenhouse_interfaces.action import DriveSegment
from greenhouse_interfaces.msg import SafetyStatus
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


def overrides(**kw):
    return [Parameter(k, value=v) for k, v in kw.items()]


class Spinner:
    """Runs a MultiThreadedExecutor with the given nodes in a background thread."""
    def __init__(self, *nodes, threads=4):
        self.nodes = list(nodes)
        self.ex = MultiThreadedExecutor(num_threads=threads)
        for n in nodes:
            self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def close(self):
        self.ex.shutdown()
        self.th.join(timeout=3.0)
        for n in self.nodes:
            try:
                n.destroy_node()
            except Exception:          # noqa: BLE001  already destroyed by the test
                pass


class Plant(Node):
    """Fake base: integrates the last /cmd_vel_row (ideal: velocity = last command; gain scales it; tau > 0 = first-order lag)
    and publishes /odom at 50 Hz. Like the ackermann controller, a command older than 0.5 s counts as zero."""
    def __init__(self, gain=1.0, tau=0.0, rate=50.0, frozen=False):
        super().__init__("fake_plant")
        self.gain, self.tau, self.dt = gain, tau, 1.0 / rate
        self.x = self.v = 0.0
        self.cmd = 0.0
        self.cmd_t = 0.0
        self.frozen = frozen           # True: stop publishing /odom (odom lost)
        self.stuck = False             # True: publish /odom but the base does not move
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_subscription(Twist, "/cmd_vel_row", self._on_cmd, 10)
        self.create_timer(self.dt, self._tick)

    def _on_cmd(self, m):
        self.cmd, self.cmd_t = m.linear.x, time.monotonic()

    def _tick(self):
        c = self.cmd if time.monotonic() - self.cmd_t < 0.5 else 0.0
        c *= self.gain
        self.v = c if self.tau <= 0 else self.v + (c - self.v) * self.dt / self.tau
        if not self.stuck:
            self.x += self.v * self.dt
        if not self.frozen:
            o = Odometry()
            o.header.stamp = self.get_clock().now().to_msg()
            o.pose.pose.position.x = self.x
            self.pub.publish(o)


class Recorder(Node):
    """Records every /cmd_vel_row message with the arrival time."""
    def __init__(self):
        super().__init__("cmd_recorder")
        self.msgs = []                 # (t_monotonic, linear.x, angular.z)
        self.create_subscription(Twist, "/cmd_vel_row", lambda m: self.msgs.append((time.monotonic(), m.linear.x, m.angular.z)), 100)

    def mark(self):
        return len(self.msgs)


class DriveClient(Node):
    def __init__(self):
        super().__init__("drive_client")
        self.ac = ActionClient(self, DriveSegment, "/row_drive/drive_segment")
        self.feedback = []

    def send(self, distance, max_speed=0.2, timeout=30.0):
        g = DriveSegment.Goal()
        g.distance_m, g.max_speed_mps, g.timeout_s = float(distance), float(max_speed), float(timeout)
        self.feedback = []
        fut = self.ac.send_goal_async(g, feedback_callback=lambda fb: self.feedback.append(fb.feedback))
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5.0:
            time.sleep(0.01)
        return fut.result()            # goal handle (accepted False if rejected)

    def result(self, gh, timeout=40.0):
        fut = gh.get_result_async()
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.01)
        assert fut.done(), "no result"
        return fut.result()            # .status, .result


def good_flags(**kw):
    f = dict(link_ok=1.0, enabled=1.0, estop=0.0, watchdog=0.0, fault=0.0, fault_code=0.0, position_valid_arm=1.0,
             position_valid_steer=1.0, homing=0.0, queue_depth=0.0, clamp_count=0.0, clamp_axes=0.0, clock_offset_us=123456.0,
             link_delay_us=1000.0, battery_v=12.0)
    f.update(kw)
    return f


def make_dynamic_joint_state(flags: dict, gpio="esp32", extra_joint=True):
    m = DynamicJointState()
    if extra_joint:
        m.joint_names.append("lift_joint")
        iv = InterfaceValue()
        iv.interface_names, iv.values = ["position"], [0.1]
        m.interface_values.append(iv)
    if gpio is not None:
        m.joint_names.append(gpio)
        iv = InterfaceValue()
        iv.interface_names, iv.values = list(flags.keys()), [float(v) for v in flags.values()]
        m.interface_values.append(iv)
    return m


class FakeEsp32(Node):
    """Publishes /dynamic_joint_states at 50 Hz with settable flags; `paused` stops publishing; `custom` replaces the message."""
    def __init__(self, flags=None):
        super().__init__("fake_esp32")
        self.flags = flags if flags is not None else good_flags()
        self.paused = False
        self.custom = None
        self.pub = self.create_publisher(DynamicJointState, "/dynamic_joint_states", 10)
        self.create_timer(0.02, self._tick)

    def _tick(self):
        if self.paused:
            return
        m = self.custom if self.custom is not None else make_dynamic_joint_state(self.flags)
        m.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(m)


class FakeControllerManager(Node):
    def __init__(self, states=None):
        super().__init__("fake_controller_manager")
        self.states = states if states is not None else {n: "active" for n in (
            "joint_state_broadcaster", "arm_controller", "blade_controller", "ackermann_steering_controller")}
        self.srv = self.create_service(ListControllers, "/controller_manager/list_controllers", self._on_req)

    def _on_req(self, req, res):
        for n, s in self.states.items():
            c = ControllerState()
            c.name, c.state = n, s
            res.controller.append(c)
        return res


class StatusRecorder(Node):
    def __init__(self):
        super().__init__("status_recorder")
        self.msgs = []                 # (t_monotonic, SafetyStatus)
        self.create_subscription(SafetyStatus, "/safety/status", lambda m: self.msgs.append((time.monotonic(), m)), 200)

    def last(self):
        return self.msgs[-1][1] if self.msgs else None

    def wait_for(self, pred, timeout=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            m = self.last()
            if m is not None and pred(m):
                return time.monotonic() - t0
            time.sleep(0.005)
        return None


def wait_until(pred, timeout=5.0, step=0.005):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return time.monotonic() - t0
        time.sleep(step)
    return None
