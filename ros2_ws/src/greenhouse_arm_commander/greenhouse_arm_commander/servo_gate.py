"""Servo gate: pause MoveIt Servo and CONFIRM it is silent (A5 Phase 2, agent S; shared with the arm commander M).

Why: Humble's joint_trajectory_controller does not preempt a FollowJointTrajectory goal when a topic trajectory arrives, so two commanders
could drive the arm at the same time. Rule S4 of the design: Servo is paused and confirmed silent before ANY action goal and before ANY result
of the aligner. "Confirmed silent" = all three of

  1. ``/servo_node/pause_servo`` (std_srvs/Trigger) answered ``success``,
  2. no message on ``/arm_controller/joint_trajectory`` for at least ``silence_s`` (68 ms = 2 Servo periods of 34 ms),
  3. every arm joint speed below its limit (``/joint_states``; velocity field, else a 0.2 s position difference).

Humble facts (A5_REFINEMENT_DESIGN.md section 3.2): ``stop_servo`` and ``pause_servo`` both only set paused = true, and ``start_servo`` does
NOT unpause. So ``start_servo`` is called once at bringup (not here), and ownership is handled with ``unpause_servo`` / ``pause_servo``.

Threading contract
------------------
``confirm_silent`` and ``unpause`` BLOCK the calling thread (they wait on a ``threading.Event``); they never spin the node. They must be called
from a thread that is NOT the only executor thread: use a ``MultiThreadedExecutor`` and put the callers (action execute callbacks) and the gate's
callbacks in a ``ReentrantCallbackGroup``. The gate's own subscription / client callbacks only store numbers under a lock and never block.
"""
from __future__ import annotations

import math
import threading
import time
from typing import Optional

import numpy as np
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

ARM_JOINTS = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")
SILENCE_S = 0.068            # 2 Servo periods (publish_period 0.034 s, 2 halt messages): design section 8.2
SPEED_EPS_ROT = 0.002        # rad/s  CANDIDATE: about 1 mm/s at the TCP for a 0.5 m reach
SPEED_EPS_LIFT = 0.001       # m/s    CANDIDATE
JOINT_STATE_MAX_AGE_S = 0.3  # a /joint_states sample older than this cannot confirm "joints at rest"
FD_WINDOW_S = 0.2            # finite-difference window when the velocity field is empty


class SilenceTracker:
    """Pure bookkeeping (no ROS): when did the last trajectory message arrive, how fast do the joints move. Thread-safe."""

    def __init__(self, t0: float, silence_s: float = SILENCE_S, speed_eps_rot: float = SPEED_EPS_ROT, speed_eps_lift: float = SPEED_EPS_LIFT,
                 joint_names=ARM_JOINTS, max_age_s: float = JOINT_STATE_MAX_AGE_S):
        self._lock = threading.Lock()
        self.silence_s = silence_s
        self.joint_names = tuple(joint_names)
        self.eps = {n: (speed_eps_lift if n.startswith("lift") else speed_eps_rot) for n in self.joint_names}
        self.max_age_s = max_age_s
        self._last_msg = t0                 # a tracker that never saw a message counts from its creation
        self._hist = {n: [] for n in self.joint_names}   # n -> [(t, pos)] over FD_WINDOW_S
        self._speed = {}                    # n -> (t, speed)
        self.n_msgs = 0

    def on_trajectory(self, t: float):
        with self._lock:
            self._last_msg = max(self._last_msg, t)
            self.n_msgs += 1

    def on_joint_state(self, t: float, names, positions, velocities=()):
        with self._lock:
            for i, n in enumerate(names):
                if n not in self.eps:
                    continue
                h = self._hist[n]
                h.append((t, positions[i]))
                while len(h) > 2 and t - h[1][0] >= FD_WINDOW_S:
                    h.pop(0)
                if len(velocities) == len(names) and not math.isnan(velocities[i]):
                    self._speed[n] = (t, abs(velocities[i]))
                elif h[-1][0] - h[0][0] >= 0.5 * FD_WINDOW_S:
                    self._speed[n] = (t, abs(h[-1][1] - h[0][1]) / (h[-1][0] - h[0][0]))
                # else: not enough history yet -> no speed value (the gate treats a missing value as 'unknown', not as 'at rest')

    def silent_for(self, now: float) -> float:
        with self._lock:
            return now - self._last_msg

    def silent(self, now: float) -> bool:
        return self.silent_for(now) >= self.silence_s - 1e-9   # float slack: 68 ms is an inclusive limit

    def joints_at_rest(self, now: float, rest_fn=None):
        """(True, '') or (False, 'joints_moving' | 'no_joint_states').
        rest_fn (optional): f({joint: |speed|}) -> bool replaces the per-joint limits (RULES A5-P3 amendment 3: the retract uses a TCP
        speed bound); the freshness check of the joint states always applies."""
        with self._lock:
            for n in self.joint_names:
                s = self._speed.get(n)
                if s is None or now - s[0] > self.max_age_s:
                    return False, "no_joint_states"
            speeds = {n: self._speed[n][1] for n in self.joint_names}
        if rest_fn is not None:
            return (True, "") if rest_fn(speeds) else (False, "joints_moving")
        for n in self.joint_names:
            if speeds[n] > self.eps[n]:
                return False, "joints_moving"
        return True, ""

    def max_speed_ratio(self) -> float:
        with self._lock:
            return max((self._speed[n][1] / self.eps[n] for n in self._speed), default=float("nan"))


class ServoGate:
    """ROS side of the gate. Create once per node; pass the node's (reentrant) callback group."""

    def __init__(self, node, callback_group=None, silence_s: float = SILENCE_S, speed_eps_rot: float = SPEED_EPS_ROT,
                 speed_eps_lift: float = SPEED_EPS_LIFT, joint_names=ARM_JOINTS, servo_ns: str = "/servo_node",
                 traj_topic: str = "/arm_controller/joint_trajectory", joint_topic: str = "/joint_states", poll_s: float = 0.005):
        self._node = node
        self._cbg = callback_group if callback_group is not None else ReentrantCallbackGroup()
        self._poll_s = poll_s
        self.tracker = SilenceTracker(self._now(), silence_s, speed_eps_rot, speed_eps_lift, joint_names)
        # BEST_EFFORT subscribers match both reliable and best-effort publishers (Servo's QoS is not pinned down in the design).
        self._sub_traj = node.create_subscription(JointTrajectory, traj_topic, self._on_traj,
                                                  QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
                                                  callback_group=self._cbg)
        self._sub_js = node.create_subscription(JointState, joint_topic, self._on_js, qos_profile_sensor_data, callback_group=self._cbg)
        self._cli_pause = node.create_client(Trigger, servo_ns + "/pause_servo", callback_group=self._cbg)
        self._cli_unpause = node.create_client(Trigger, servo_ns + "/unpause_servo", callback_group=self._cbg)
        self.last_pause_ok_time: Optional[float] = None   # node clock, for the tests / logs

    # --- helpers --------------------------------------------------------------------------------------------------------------------
    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _on_traj(self, msg):          # callback: store only, never block
        self.tracker.on_trajectory(self._now())

    def _on_js(self, msg):            # callback: store only, never block
        self.tracker.on_joint_state(self._now(), list(msg.name), list(msg.position), list(msg.velocity))

    def services_available(self, timeout_s: float = 0.0) -> bool:
        return self._cli_pause.wait_for_service(timeout_sec=timeout_s) and self._cli_unpause.wait_for_service(timeout_sec=timeout_s)

    @staticmethod
    def _call_trigger(client, timeout_s: float):
        """Blocking Trigger call; returns (success | None, message). None = no answer within the timeout."""
        done = threading.Event()
        fut = client.call_async(Trigger.Request())
        fut.add_done_callback(lambda _f: done.set())     # runs at once if the future is already done
        if not done.wait(timeout_s):
            try:
                client.remove_pending_request(fut)
            except Exception:       # pragma: no cover - API differs between distros
                pass
            return None, "no answer"
        res = fut.result()
        return bool(res.success), str(res.message)

    # --- public API -----------------------------------------------------------------------------------------------------------------
    def confirm_silent(self, timeout_s: float = 1.0, require_servo: bool = True, rest_fn=None) -> tuple[bool, str]:
        """Pause Servo and confirm silence. BLOCKING. Returns (True, "") or (False, reason).

        reason: "no_servo_service" | "pause_failed" | "no_answer" | "not_silent" | "joints_moving" | "no_joint_states" | "timeout".
        ``require_servo=False``: a missing Servo node is tolerated (the silence and rest checks still run); used by the one-shot mode where no
        Servo node needs to exist. A Servo node that exists but answers ``success = false`` is always a failure.
        """
        deadline = time.monotonic() + timeout_s
        if self._cli_pause.wait_for_service(timeout_sec=min(0.2, timeout_s)):
            ok, _msg = self._call_trigger(self._cli_pause, max(0.05, deadline - time.monotonic()))
            if ok is None:
                return False, "no_answer"
            if not ok:
                return False, "pause_failed"
            self.last_pause_ok_time = self._now()
        elif require_servo:
            return False, "no_servo_service"
        # else: nothing to pause; only the silence / rest checks decide
        reason = "timeout"
        while True:
            now = self._now()
            if self.tracker.silent(now):
                at_rest, why = self.tracker.joints_at_rest(now, rest_fn)
                if at_rest:
                    return True, ""
                reason = why
            else:
                reason = "not_silent"
            if time.monotonic() >= deadline:
                return False, reason if reason else "timeout"
            time.sleep(self._poll_s)

    def unpause(self, timeout_s: float = 1.0) -> tuple[bool, str]:
        """Unpause Servo. BLOCKING. Returns (True, "") or (False, "no_servo_service" | "unpause_failed" | "no_answer")."""
        if not self._cli_unpause.wait_for_service(timeout_sec=min(0.2, timeout_s)):
            return False, "no_servo_service"
        ok, _msg = self._call_trigger(self._cli_unpause, timeout_s)
        if ok is None:
            return False, "no_answer"
        return (True, "") if ok else (False, "unpause_failed")


def get_gate(node, **kw) -> ServoGate:
    """One cached ServoGate per node (module-level helpers below use it)."""
    g = getattr(node, "_servo_gate", None)
    if g is None:
        g = ServoGate(node, **kw)
        node._servo_gate = g
    return g


def pause_and_confirm_silent(node, timeout: float = 1.0) -> tuple[bool, str]:
    """Module-level convenience: ``get_gate(node).confirm_silent(timeout)`` (blocking, see the threading contract)."""
    return get_gate(node).confirm_silent(timeout)


def unpause(node, timeout: float = 1.0) -> tuple[bool, str]:
    return get_gate(node).unpause(timeout)
