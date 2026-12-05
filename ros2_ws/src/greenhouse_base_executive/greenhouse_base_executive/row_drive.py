"""row_drive: DriveSegment action server (Phase 2, not yet run in simulation).

Drives the base straight by a distance, closed on /odom, and publishes geometry_msgs/Twist on /cmd_vel_row (twist_mux priority 50).
Rules (docs/rnd/2026-12-05/PHASE2_TESTS_D.md section 2.1):
  - an explicit zero Twist is published at EVERY end (success, cancel, abort, timeout, odom lost, blocked, node shutdown),
    because twist_mux drops masked commands and never sends a zero by itself;
  - /odom older than odom_timeout_s (or never received) ends the goal with ODOM_LOST;
  - one goal at a time; the BT sends it only after WaitForOperatorAck.
"""
from __future__ import annotations

import math
import threading

import rclpy
from geometry_msgs.msg import Twist
from greenhouse_interfaces.action import DriveSegment
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from greenhouse_base_executive import drive_logic as dl


class RowDrive(Node):
    def __init__(self, **kwargs):
        super().__init__("row_drive", **kwargs)
        defaults = dl.DriveParams()
        for name, val in vars(defaults).items():
            self.declare_parameter(name, float(val))
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("zero_repeat", 3)
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_topic", "/cmd_vel_row")
        self.declare_parameter("action_name", "/row_drive/drive_segment")
        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._active = False               # a goal is accepted or running
        self._stop_event = threading.Event()
        self._odom_path = 0.0              # accumulated path length of /odom since the node started [m]
        self._odom_xy = None
        self._odom_rx = None               # node-clock arrival time of the last /odom [s]
        self.pub = self.create_publisher(Twist, self.get_parameter("cmd_topic").value, 10)
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self._on_odom, qos_profile_sensor_data,
                                 callback_group=self._cb)
        self.server = ActionServer(self, DriveSegment, self.get_parameter("action_name").value,
                                   execute_callback=self._execute, goal_callback=self._on_goal, cancel_callback=self._on_cancel,
                                   callback_group=self._cb)
        self.get_logger().info("row_drive ready (Phase 2, not yet run in simulation)")

    # ---- helpers -------------------------------------------------------------------------------------------------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _params(self) -> dl.DriveParams:
        return dl.DriveParams(**{k: float(self.get_parameter(k).value) for k in vars(dl.DriveParams())})

    def _publish(self, v: float) -> None:
        m = Twist()
        m.linear.x = float(v)
        self.pub.publish(m)

    def _publish_zero(self) -> None:
        for _ in range(max(1, int(self.get_parameter("zero_repeat").value))):
            self._publish(0.0)

    def _on_odom(self, msg: Odometry) -> None:
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        with self._lock:
            if self._odom_xy is not None:
                step = math.hypot(xy[0] - self._odom_xy[0], xy[1] - self._odom_xy[1])
                if step > 1e-4:                    # ignore sub-0.1 mm jitter so noise does not accumulate as distance
                    self._odom_path += step
                    self._odom_xy = xy
            else:
                self._odom_xy = xy
            self._odom_rx = self._now()

    def _odom_snapshot(self):
        with self._lock:
            age = None if self._odom_rx is None else self._now() - self._odom_rx
            return self._odom_path, age

    # ---- action callbacks ----------------------------------------------------------------------------------------------
    def _on_goal(self, goal) -> GoalResponse:
        if not dl.valid_goal(goal.distance_m, goal.max_speed_mps, goal.timeout_s):
            self.get_logger().warn("DriveSegment goal rejected: non-finite value")
            return GoalResponse.REJECT
        with self._lock:
            if self._active:
                self.get_logger().warn("DriveSegment goal rejected: another drive is active")
                return GoalResponse.REJECT
            self._active = True
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        g = goal_handle.request
        period = 1.0 / max(1.0, float(self.get_parameter("control_rate_hz").value))
        result = DriveSegment.Result()
        code, travelled = dl.ODOM_LOST, 0.0
        canceled = False
        try:
            path0, age = self._odom_snapshot()
            logic = dl.DriveLogic(self._params(), g.distance_m, g.max_speed_mps, g.timeout_s, self._now())
            self._stop_event.clear()
            last_v = 0.0
            while True:
                if goal_handle.is_cancel_requested:
                    canceled, code = True, dl.CANCELED
                    break
                if self._stop_event.is_set():
                    code = dl.CANCELED                       # node shutdown: abort, not cancel
                    break
                path, age = self._odom_snapshot()
                travelled = path - path0
                st = logic.step(self._now(), travelled, age)
                if st.done:
                    code = st.error_code
                    break
                last_v = st.cmd_mps
                self._publish(last_v)
                fb = DriveSegment.Feedback()
                fb.travelled_m, fb.remaining_m, fb.speed_mps = float(travelled), float(st.remaining_m), float(abs(last_v))
                goal_handle.publish_feedback(fb)
                self._stop_event.wait(period)
        except Exception as exc:                              # noqa: BLE001  any failure must still end with a zero
            self.get_logger().error(f"row_drive internal error: {exc!r}")
            code = dl.BLOCKED
        finally:
            self._publish_zero()                              # BEFORE the result: zero on every exit
            with self._lock:
                self._active = False
        result.success = code == dl.OK
        result.error_code = int(code)
        result.travelled_m = float(max(travelled, 0.0))
        self.get_logger().info(f"DriveSegment end: {dl.CODE_NAMES.get(code, code)}, travelled {result.travelled_m:.4f} m")
        if canceled:
            goal_handle.canceled()
        elif code == dl.OK:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def destroy_node(self):
        """A zero Twist is the last thing this node says, also when it is shut down during a drive."""
        self._stop_event.set()
        try:
            self._publish_zero()
        except Exception:                                     # noqa: BLE001  context may already be shut down
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RowDrive()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
