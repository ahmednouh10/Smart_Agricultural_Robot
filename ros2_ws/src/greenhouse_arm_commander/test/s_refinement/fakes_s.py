"""Fake world for the in-process tests of servo_gate / standoff_aligner (no simulator, no MuJoCo).

FakeWorld is ONE rclpy node that plays: MoveIt Servo (pause / unpause / drift services, joint_trajectory messages, status), the arm plant
(delay + first-order lag), /joint_states, the FollowJointTrajectory status topic, the MoveArm action server, and the camera stream
(/perception/petiole_target with measurement delay and noise). FakeTcp replaces tf2 (pose history so that "TCP at the image stamp" works).
"""
from __future__ import annotations

import bisect
import copy
import math
import threading
import time

import numpy as np
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PointStamped, TwistStamped
from moveit_msgs.srv import ChangeDriftDimensions
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

from greenhouse_arm_commander.servo_gate import ARM_JOINTS
from greenhouse_interfaces.action import MoveArm


def make_R(pitch_deg=60.0, heading=0.3):
    """tcp frame in base_link: z = approach axis (nose down by pitch), y = horizontal across the jaw plane, x = y cross z."""
    p = math.radians(pitch_deg)
    z = np.array([math.cos(p) * math.cos(heading), math.cos(p) * math.sin(heading), -math.sin(p)])
    y = np.array([-math.sin(heading), math.cos(heading), 0.0])
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


class FakeTcp:
    """Same interface as TfTcpProvider; pose history for ``at(t)``. Frame 'base_footprint' = base_link shifted by ``bf_offset``."""

    def __init__(self, clock_fn, pos, R, bf_offset=(0.10, 0.0, 0.25)):
        self._clock = clock_fn
        self.R = np.asarray(R, float)
        self._t = [clock_fn()]
        self._p = [np.asarray(pos, float)]
        self.bf_offset = np.asarray(bf_offset, float)
        self.available = True
        self.lag_s = 0.0          # > 0: TF arrives this late (a real tf2 buffer does not answer for times after its newest message)
        self._lock = threading.Lock()

    def set_pos(self, pos):
        with self._lock:
            self._t.append(self._clock())
            self._p.append(np.asarray(pos, float).copy())
            if len(self._t) > 4000:
                del self._t[:1000], self._p[:1000]

    def pos_now(self):
        with self._lock:
            return self._p[-1].copy()

    def at(self, t=None):
        if not self.available:
            return None
        with self._lock:
            if t is None:
                return self._p[-1].copy(), self.R
            if t < self._t[0] or t > self._clock() + 0.05:   # a real tf buffer holds the static pose up to now
                return None
            if self.lag_s > 0.0 and t > self._clock() - self.lag_s:
                return None
            i = bisect.bisect_right(self._t, t) - 1
            if i >= len(self._t) - 1:
                return self._p[-1].copy(), self.R
            f = (t - self._t[i]) / max(1e-9, self._t[i + 1] - self._t[i])
            return self._p[i] + f * (self._p[i + 1] - self._p[i]), self.R

    def transform_point(self, xyz, from_frame, to_frame):
        xyz = np.asarray(xyz, float)
        if from_frame in ("", to_frame):
            return xyz
        if from_frame == "base_footprint" and to_frame == "base_link":
            return xyz - self.bf_offset
        if from_frame == "base_link" and to_frame == "base_footprint":
            return xyz + self.bf_offset
        return None


class FakeWorld(Node):
    def __init__(self, tcp: FakeTcp, true_target_bl, *, delay_s=0.15, lag_s=0.03, noise_m=0.0003, frame_hz=10.0, meas_delay_s=0.15,
                 seed=0, with_servo=True, pause_ok=True, unpause_ok=True, drift_ok=True, halt_after_pause=0, move_time_s=0.3,
                 move_code=MoveArm.Result.OK, frozen=False, rogue=False, stream_frame="base_link", stream_stops_after=None):
        super().__init__("fake_world")
        self.tcp, self.target = tcp, np.asarray(true_target_bl, float)
        self.delay_s, self.lag_s, self.noise_m, self.meas_delay_s = delay_s, lag_s, noise_m, meas_delay_s
        self.rng = np.random.default_rng(seed)
        self.pause_ok, self.unpause_ok, self.drift_ok, self.halt_after_pause = pause_ok, unpause_ok, drift_ok, halt_after_pause
        self.move_time_s, self.move_code, self.frozen, self.rogue = move_time_s, move_code, frozen, rogue
        self.stream_frame, self.stream_stops_after = stream_frame, stream_stops_after
        self.stream_on = True
        self.stream_t0 = None
        self.cbg = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        # --- recorded facts ---
        self.paused = True
        self.pause_calls, self.unpause_calls, self.drift_reqs = [], [], []
        self.twists = []                         # (time, TwistStamped)
        self.last_traj_time = 0.0
        self.move_goals, self.move_cancel_seen = [], False
        self.events = []                         # (time, name)
        # --- plant state ---
        self.v = np.zeros(3)
        self._cmd_q = []                         # (t_apply, v_base)
        self._halt_left = 0
        self._applied = None
        self._stream_frame_idx = 0

        if with_servo:
            self.create_service(Trigger, "/servo_node/pause_servo", self._srv_pause, callback_group=self.cbg)
            self.create_service(Trigger, "/servo_node/unpause_servo", self._srv_unpause, callback_group=self.cbg)
            self.create_service(ChangeDriftDimensions, "/servo_node/change_drift_dimensions", self._srv_drift, callback_group=self.cbg)
        self.create_subscription(TwistStamped, "/servo_node/delta_twist_cmds", self._on_twist, 10, callback_group=self.cbg)
        self.traj_pub = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.js_pub = self.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(Int8, "/servo_node/status", 10)
        self.target_pub = self.create_publisher(PointStamped, "/perception/petiole_target",
                                                QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.fjt_pub = self.create_publisher(GoalStatusArray, "/arm_controller/follow_joint_trajectory/_action/status",
                                             QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.fjt_pub.publish(GoalStatusArray())
        self._move_srv = ActionServer(self, MoveArm, "/arm_commander/move_arm", self._exec_move,
                                      cancel_callback=lambda _g: CancelResponse.ACCEPT, callback_group=self.cbg)
        self.create_timer(0.005, self._plant_tick, callback_group=self.cbg)
        self.create_timer(0.034, self._servo_tick, callback_group=self.cbg)
        self.create_timer(0.02, self._js_tick, callback_group=self.cbg)
        self.create_timer(1.0 / frame_hz, self._frame_tick, callback_group=self.cbg)

    # --- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log_event(self, name):
        self.events.append((self.now(), name))

    def set_fjt_busy(self, busy: bool):
        m = GoalStatusArray()
        if busy:
            from action_msgs.msg import GoalStatus as GS
            s = GS()
            s.status = GS.STATUS_EXECUTING
            m.status_list.append(s)
        self.fjt_pub.publish(m)

    # --- Servo mock
    def _srv_pause(self, req, res):
        with self.lock:
            self.paused = True
            self.pause_calls.append(self.now())
            if self.halt_after_pause:
                self._halt_left = self.halt_after_pause
        res.success, res.message = self.pause_ok, "paused" if self.pause_ok else "refused"
        return res

    def _srv_unpause(self, req, res):
        with self.lock:
            if self.unpause_ok:
                self.paused = False
            self.unpause_calls.append(self.now())
        res.success = self.unpause_ok
        return res

    def _srv_drift(self, req, res):
        self.drift_reqs.append((self.now(), copy.copy(req)))
        res.success = self.drift_ok
        return res

    def _on_twist(self, msg):
        t = self.now()
        self.twists.append((t, msg))
        with self.lock:
            if self.paused or self.frozen:
                return
            v_tcp = np.array([msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z])
            self._cmd_q.append((t + self.delay_s, self.tcp.R @ v_tcp, t))

    def _servo_tick(self):
        t = self.now()
        with self.lock:
            publish = False
            if self.rogue or (not self.paused and self.twists and t - self.twists[-1][0] < 0.1):
                publish = True
            elif self._halt_left > 0:
                publish = True
                self._halt_left -= 1
        if publish:
            self.last_traj_time = t
            self.traj_pub.publish(JointTrajectory())

    def _plant_tick(self):
        t = self.now()
        with self.lock:
            while self._cmd_q and self._cmd_q[0][0] <= t:
                self._applied = self._cmd_q.pop(0)
            target_v = np.zeros(3)
            if not self.paused and not self.frozen and getattr(self, "_applied", None) is not None and t - self._applied[2] < 0.1 + self.delay_s:
                target_v = self._applied[1]
            dt = 0.005
            self.v = self.v + (dt / max(self.lag_s, dt)) * (target_v - self.v)
            v = self.v.copy()
        if np.linalg.norm(v) > 1e-9:
            self.tcp.set_pos(self.tcp.pos_now() + v * dt)

    def _js_tick(self):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(ARM_JOINTS)
        s = float(np.linalg.norm(self.v))
        m.position = [0.0] * len(ARM_JOINTS)
        m.velocity = [s, s * 2.0, s * 2.0, s * 2.0]
        self.js_pub.publish(m)

    def publish_status(self, value: int):
        self.status_pub.publish(Int8(data=value))

    # --- camera mock
    def _frame_tick(self):
        if not self.stream_on:
            return
        t = self.now()
        if self.stream_t0 is None:
            self.stream_t0 = t
        if self.stream_stops_after is not None and t - self.stream_t0 > self.stream_stops_after:
            return
        m = PointStamped()
        stamp = t - self.meas_delay_s
        m.header.stamp.sec, m.header.stamp.nanosec = int(stamp), int((stamp % 1) * 1e9)
        p = self.target + self.rng.normal(0.0, self.noise_m, 3)
        m.header.frame_id = self.stream_frame
        if self.stream_frame == "base_footprint":
            p = self.tcp.transform_point(p, "base_link", "base_footprint")
        m.point.x, m.point.y, m.point.z = (float(c) for c in p)
        self.target_pub.publish(m)

    # --- MoveArm mock
    def _exec_move(self, gh):
        self.move_goals.append(copy.deepcopy(gh.request))
        self.log_event("move_start")
        t_end = time.monotonic() + self.move_time_s
        res = MoveArm.Result()
        while time.monotonic() < t_end:
            if gh.is_cancel_requested:
                self.move_cancel_seen = True
                gh.canceled()
                res.error_code = MoveArm.Result.CANCELED
                return res
            time.sleep(0.01)
        res.error_code = self.move_code
        res.success = self.move_code == MoveArm.Result.OK
        if res.success:
            g = gh.request.tcp_position.point
            self.tcp.set_pos([g.x, g.y, g.z])
        res.message = "mock"
        self.log_event("move_end")
        gh.succeed()
        return res


class Spinner:
    """Runs the given nodes in a MultiThreadedExecutor on a background thread; ``stop()`` shuts everything down."""

    def __init__(self, *nodes, threads=6):
        from rclpy.executors import MultiThreadedExecutor
        self.nodes = nodes
        self.ex = MultiThreadedExecutor(num_threads=threads)
        for n in nodes:
            self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def stop(self):
        self.ex.shutdown()
        self.th.join(timeout=3.0)
        for n in self.nodes:
            n.destroy_node()


def wait_for(cond, timeout=5.0, step=0.02):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if cond():
            return True
        time.sleep(step)
    return False
