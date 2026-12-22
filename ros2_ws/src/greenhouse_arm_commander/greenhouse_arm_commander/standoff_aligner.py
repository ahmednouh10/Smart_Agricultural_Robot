"""standoff_aligner: close-range refinement at the pre-cut standoff (A5 Phase 2, agent S).

Action server ``/standoff_aligner/align`` (greenhouse_interfaces/action/AlignAtStandoff). Two modes, parameter ``mode``:

* ``oneshot`` (mode A, DEFAULT, built first): from the refined cut point (goal.cut_point) compute the corrected pre-cut TCP position and request
  ONE small move through ``/arm_commander/move_arm`` (MoveArm, mode POSE). The aligner never sends a FollowJointTrajectory goal itself.
  The result is verified with fresh frames from ``/perception/petiole_target`` (same exit rule as the Servo mode).
* ``servo`` (mode B): MoveIt Servo aligner. Target stream ``/perception/petiole_target`` (PointStamped, base_link); error = target - TCP(now) in
  the tcp frame; latency-compensated P-law -> TwistStamped on ``/servo_node/delta_twist_cmds`` (frame ``tcp``).

Guarantee (both modes, every exit path): before ANY result is returned the node pauses Servo and confirms it silent through ``ServoGate``
(pause_servo success AND no joint_trajectory message for >= 68 ms AND joints at rest); ``result.servo_stopped`` says whether that succeeded.

Threading: run under a MultiThreadedExecutor (``main`` does). The execute callback blocks its own executor thread (sleeps / events); every other
callback only stores data under a lock. All subscriptions, clients and the action server share one ReentrantCallbackGroup.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from moveit_msgs.srv import ChangeDriftDimensions
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Int8

from greenhouse_interfaces.action import AlignAtStandoff, MoveArm

from .align_core import ExitCriterion, PLaw, lateral_error, one_shot_correction, pitch_from_axis
from .servo_gate import ServoGate

R = AlignAtStandoff.Result
# Reason 8 is requested on the board (S5) and is not yet in the .action file: use the constant when it exists, else the literal.
REASON_MOVE_FAILED = R.MOVE_FAILED       # =8, in greenhouse_interfaces since a5-integration aef4232
SERVO_HALT_STATUSES = (2, 4, 5)       # halt singularity, halt collision, joint bound (design section 3.2)
ACTIVE_FJT = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


def quat_to_R(q) -> np.ndarray:
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n
    return np.array([[1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
                     [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
                     [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


class TfTcpProvider:
    """TCP pose in the planning frame from tf2. ``at(None)`` = latest; ``at(t)`` = at time t (seconds, node clock). None when unavailable."""

    def __init__(self, node, planning_frame="base_link", tcp_frame="tcp"):
        import tf2_ros
        self._tf2 = tf2_ros
        self.buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self.buffer, node)
        self.planning_frame, self.tcp_frame = planning_frame, tcp_frame

    def _lookup(self, target, source, t):
        try:
            tt = Time() if t is None else Time(nanoseconds=int(t * 1e9))
            return self.buffer.lookup_transform(target, source, tt, Duration(seconds=0.0))
        except Exception:     # LookupException, ExtrapolationException, ConnectivityException
            return None

    def at(self, t=None):
        tf = self._lookup(self.planning_frame, self.tcp_frame, t)
        if tf is None:
            return None
        tr, q = tf.transform.translation, tf.transform.rotation
        return np.array([tr.x, tr.y, tr.z]), quat_to_R((q.x, q.y, q.z, q.w))

    def transform_point(self, xyz, from_frame, to_frame):
        if from_frame in ("", to_frame):
            return np.asarray(xyz, dtype=float)
        tf = self._lookup(to_frame, from_frame, None)
        if tf is None:
            return None
        tr, q = tf.transform.translation, tf.transform.rotation
        return quat_to_R((q.x, q.y, q.z, q.w)) @ np.asarray(xyz, dtype=float) + np.array([tr.x, tr.y, tr.z])


class _Ctx:
    """Per-goal bookkeeping."""

    def __init__(self, goal, t0, defaults):
        self.t0 = t0
        self.tol = goal.exit_tolerance_m if goal.exit_tolerance_m > 0 else defaults["exit_tolerance_m"]
        self.n = int(goal.n_frames) if goal.n_frames > 0 else defaults["n_frames"]
        self.timeout = goal.timeout_s if goal.timeout_s > 0 else defaults["timeout_s"]
        self.max_total = goal.max_total_correction_m if goal.max_total_correction_m > 0 else defaults["max_total_correction_m"]
        self.final_error = float("nan")
        self.unusable = 0                 # frames without a TCP pose at their stamp (no TF): never counted as in tolerance
        self.total_corr = 0.0
        self.last_target_bl = None
        self.message = ""
        self.servo_unpaused = False
        self.last_v = np.zeros(2)


class StandoffAligner(Node):
    def __init__(self, tcp_provider=None, gate=None, **node_kwargs):
        super().__init__("standoff_aligner", **node_kwargs)
        P = self.declare_parameter
        self.mode = P("mode", "oneshot").value                       # "oneshot" (mode A, default) | "servo" (mode B)
        self.defaults = dict(exit_tolerance_m=P("exit_tolerance_m", 0.0012).value, n_frames=P("n_frames", 4).value,
                             timeout_s=P("timeout_s", 2.0).value, max_total_correction_m=P("max_total_correction_m", 0.006).value)
        self.p = dict(
            gain=P("gain_per_s", 3.0).value, cap=P("speed_cap_m_s", 0.010).value, slew=P("slew_limit_m_s2", 0.100).value, deadband=P("deadband_m", 0.0005).value,
            speed_at_stamp=P("tcp_speed_at_stamp_m_s", 0.001).value, spread=P("spread_m", 0.0006).value,
            rate=P("command_rate_hz", 30.0).value, speed_window=P("speed_window_s", 0.2).value,
            move_since_stamp=P("max_move_since_stamp_m", 0.0005).value,
            target_lost_s=P("target_lost_s", 0.6).value, aim_y=P("aim_offset_y_m", 0.0006089).value,
            standoff=P("standoff_m", 0.030).value, lateral_only=P("lateral_only", True).value,
            oneshot_move_timeout=P("oneshot_move_timeout_s", 10.0).value, oneshot_verify=P("oneshot_verify", True).value,
            # CANDIDATE (RULES a5_camera_real amendment 16), off by default. A leaf in front of the lens can hide the stalk at the pre-cut pose, so that no
            # fresh measurement ever comes. true = then hold the arm against the refined cut point with the same tolerance, speed limit and count.
            # A fresh frame that disagrees still fails the alignment.
            accept_unseen=P("accept_unseen", False).value,
            # amendment 30: no picture of the stalk within this time after the move = it is hidden here, stop waiting. 0 = off. Seen once = the full timeout.
            first_sight=P("first_sight_s", 0.0).value,
            # live run p3a_try14 (2026-12-06): a target stamped "now" is newer than the newest TF this node has received, a zero-wait
            # lookup at the stamp failed for EVERY verification frame and the result reported the pre-correction error. Wait up to this long
            # for TF to reach the stamp (a real camera frame is older than its processing time, so this costs nothing there).
            tf_wait=P("tf_wait_s", 0.2).value,
            set_drift=P("set_drift_dimensions", True).value, silence_confirm_timeout=P("silence_confirm_timeout_s", 1.0).value,
            planning_frame=P("planning_frame", "base_link").value, tcp_frame=P("tcp_frame", "tcp").value)
        if self.mode not in ("oneshot", "servo"):
            raise ValueError("parameter mode must be 'oneshot' or 'servo', got %r" % self.mode)
        topics = dict(target=P("target_topic", "/perception/petiole_target").value, twist=P("twist_topic", "/servo_node/delta_twist_cmds").value,
                      status=P("servo_status_topic", "/servo_node/status").value, move_arm=P("move_arm_action", "/arm_commander/move_arm").value,
                      fjt_status=P("fjt_status_topic", "/arm_controller/follow_joint_trajectory/_action/status").value,
                      drift=P("drift_service", "/servo_node/change_drift_dimensions").value)

        self._cbg = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._frames: deque = deque(maxlen=64)        # unprocessed target frames: (stamp_s, recv_s, xyz, frame_id)
        self._latest = None                            # last frame, same tuple
        self._servo_status = (-1, 0.0)                 # (value, recv time)
        self._fjt_busy = False
        self._active = False
        self.stats = dict(twists_sent=0, move_goals_sent=0)

        self.tcp = tcp_provider if tcp_provider is not None else TfTcpProvider(self, self.p["planning_frame"], self.p["tcp_frame"])
        self.gate = gate if gate is not None else ServoGate(self, callback_group=self._cbg)

        be = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointStamped, topics["target"], self._on_target, be, callback_group=self._cbg)
        self.create_subscription(Int8, topics["status"], self._on_servo_status, be, callback_group=self._cbg)
        self.create_subscription(GoalStatusArray, topics["fjt_status"], self._on_fjt_status,
                                 QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=self._cbg)
        self._twist_pub = self.create_publisher(TwistStamped, topics["twist"], 1)
        self._drift_cli = self.create_client(ChangeDriftDimensions, topics["drift"], callback_group=self._cbg)
        self._move_cli = ActionClient(self, MoveArm, topics["move_arm"], callback_group=self._cbg)
        self._server = ActionServer(self, AlignAtStandoff, "/standoff_aligner/align", self._execute, goal_callback=self._on_goal,
                                    cancel_callback=lambda _gh: CancelResponse.ACCEPT, callback_group=self._cbg)
        self.get_logger().info("standoff_aligner ready, mode=%s" % self.mode)

    # --- non-blocking callbacks -----------------------------------------------------------------------------------------------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_target(self, msg: PointStamped):
        f = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, self._now(), np.array([msg.point.x, msg.point.y, msg.point.z]), msg.header.frame_id)
        with self._lock:
            self._frames.append(f)
            self._latest = f

    def _on_servo_status(self, msg: Int8):
        with self._lock:
            self._servo_status = (int(msg.data), self._now())

    def _on_fjt_status(self, msg: GoalStatusArray):
        busy = any(s.status in ACTIVE_FJT for s in msg.status_list)
        with self._lock:
            self._fjt_busy = busy

    def _on_goal(self, goal_request):
        with self._lock:
            if self._active:
                self.get_logger().warn("goal rejected: an alignment is already active")
                return GoalResponse.REJECT
            self._active = True
        return GoalResponse.ACCEPT

    # --- helpers --------------------------------------------------------------------------------------------------------------------
    def _drain_frames(self, min_recv: float):
        with self._lock:
            fr = list(self._frames)
            self._frames.clear()
        return [f for f in fr if f[1] >= min_recv]

    def _tcp_at_wait(self, t: float):
        """TCP pose at time t; waits up to tf_wait_s for TF to reach t (the listener runs on another executor thread)."""
        deadline = time.monotonic() + float(self.p["tf_wait"])
        while True:
            a = self.tcp.at(t)
            if a is not None or time.monotonic() >= deadline:
                return a
            time.sleep(0.005)

    def _tcp_speed_at(self, stamp: float):
        a = self._tcp_at_wait(stamp)
        b = self.tcp.at(stamp - self.p["speed_window"]) if a is not None else None
        if a is None or b is None:
            return float("nan"), None
        return float(np.linalg.norm(a[0] - b[0]) / self.p["speed_window"]), a

    def _score_frames(self, frames, crit: ExitCriterion, ctx: _Ctx):
        """Feed fresh frames to the exit criterion. Error at the stamp (what the camera saw) with the TCP pose at the stamp."""
        for st, rc, xyz, fid in frames:
            tgt = self.tcp.transform_point(xyz, fid, self.p["planning_frame"])
            speed, pose_at = self._tcp_speed_at(st)
            if tgt is None or pose_at is None:
                ctx.unusable += 1
                crit.add(st, float("inf"), float("nan"))      # unusable frame breaks the streak
                continue
            ctx.last_target_bl = tgt
            e = lateral_error(tgt, pose_at[0], pose_at[1], self.p["aim_y"])
            now_pose = self.tcp.at(None)
            moved = float(np.linalg.norm(now_pose[0] - pose_at[0])) if now_pose is not None else float("inf")
            ctx.final_error = float(np.linalg.norm(e))
            how = crit.add(st, ctx.final_error, speed if moved <= self.p["move_since_stamp"] else float("inf"))
            self.get_logger().info("frame %.3f %s: err %.3f mm, speed %.2f mm/s, moved since %.2f mm, streak %d" % (
                st, how, 1e3 * ctx.final_error, 1e3 * speed, 1e3 * moved, crit.frames_in_tolerance))

    def _publish_twist(self, v_xy):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.p["tcp_frame"]
        m.twist.linear.x, m.twist.linear.y = float(v_xy[0]), float(v_xy[1])
        self._twist_pub.publish(m)
        self.stats["twists_sent"] += 1

    def _feedback(self, gh, ctx, crit, e_lat, visible):
        fb = AlignAtStandoff.Feedback()
        if e_lat is not None:
            fb.error_x_m, fb.error_y_m, fb.error_norm_m = float(e_lat[0]), float(e_lat[1]), float(np.linalg.norm(e_lat))
        fb.frames_in_tolerance = int(crit.frames_in_tolerance)
        fb.elapsed_s = float(self._now() - ctx.t0)
        fb.total_correction_m = float(ctx.total_corr)
        with self._lock:
            fb.servo_status = int(self._servo_status[0])
        fb.target_visible = bool(visible)
        gh.publish_feedback(fb)

    def _fjt_active(self) -> bool:
        with self._lock:
            return self._fjt_busy

    # --- the action ------------------------------------------------------------------------------------------------------------------
    def _execute(self, gh):
        goal = gh.request
        ctx = _Ctx(goal, self._now(), self.defaults)
        reason = REASON_MOVE_FAILED
        try:
            if gh.is_cancel_requested:
                reason = R.CANCELED
            elif self._fjt_active():
                ctx.message = "a FollowJointTrajectory goal is active"
                reason = R.ARM_BUSY
            elif self.mode == "servo":
                reason = self._run_servo(gh, goal, ctx)
            else:
                reason = self._run_oneshot(gh, goal, ctx)
        except Exception as exc:                      # never leave Servo running because of a bug
            ctx.message = "internal error: %r" % (exc,)
            self.get_logger().error(ctx.message)
            reason = REASON_MOVE_FAILED
        # ---- guarantee: Servo paused and silent before ANY result ----
        if ctx.servo_unpaused and reason not in (R.SERVO_HALT,):
            self._ramp_down(ctx)
        stopped, why = self.gate.confirm_silent(self.p["silence_confirm_timeout"], require_servo=(self.mode == "servo"))
        if not stopped:
            self.get_logger().error("servo NOT confirmed silent: %s" % why)
            ctx.message = (ctx.message + " | servo_not_silent:" + why).strip(" |")
        with self._lock:
            self._active = False
        res = AlignAtStandoff.Result()
        res.aligned = reason == R.ALIGNED
        res.reason = int(reason)
        res.final_cut_point = self._final_cut_point(goal, ctx)
        res.final_error_m = float(ctx.final_error)
        res.duration_s = float(self._now() - ctx.t0)
        res.servo_stopped = bool(stopped)
        if hasattr(res, "message"):
            res.message = ctx.message
        self.get_logger().info("align done: reason=%d aligned=%s err=%.3f mm servo_stopped=%s %s" % (
            res.reason, res.aligned, ctx.final_error * 1e3, stopped, ctx.message))
        if reason == R.CANCELED and gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.succeed()      # status SUCCEEDED = "the aligner finished"; the outcome is result.aligned / result.reason
        return res

    def _final_cut_point(self, goal, ctx) -> PoseStamped:
        out = PoseStamped()
        out.header = goal.cut_point.header
        out.pose = goal.cut_point.pose
        return out

    def _ramp_down(self, ctx):
        """Slew the last twist to zero (stopping is slewed too, design 2.4), at most 0.5 s, then the caller pauses Servo."""
        law = PLaw(self.p["gain"], self.p["cap"], self.p["slew"], self.p["deadband"])
        law.v = ctx.last_v.copy()
        dt = 1.0 / self.p["rate"]
        for _ in range(int(0.5 * self.p["rate"])):
            if float(np.linalg.norm(law.v)) < 1e-6:
                break
            self._publish_twist(law.ramp_down(dt))
            time.sleep(dt)

    # --- mode B: Servo -----------------------------------------------------------------------------------------------------------------
    def _run_servo(self, gh, goal, ctx: _Ctx) -> int:
        if not self.gate.services_available(1.0):
            ctx.message = "servo services missing"
            return R.NO_SERVO
        if self.p["set_drift"]:
            if not self._drift_cli.wait_for_service(timeout_sec=1.0):
                ctx.message = "change_drift_dimensions missing"
                return R.NO_SERVO
            req = ChangeDriftDimensions.Request()
            req.drift_x_rotation = True       # roll and yaw of the tool are not controllable with 4 DOF: let them drift (design 3.2 item 6)
            req.drift_z_rotation = True
            done = threading.Event()
            fut = self._drift_cli.call_async(req)
            fut.add_done_callback(lambda _f: done.set())
            if not done.wait(1.0) or not fut.result().success:
                ctx.message = "change_drift_dimensions failed"
                return R.NO_SERVO
        with self._lock:
            self._frames.clear()
            self._servo_status = (-1, 0.0)
        pose0 = self.tcp.at(None)
        if pose0 is None:
            ctx.message = "tcp pose unavailable (tf)"
            return R.TARGET_LOST
        ok, why = self.gate.unpause(1.0)
        if not ok:
            ctx.message = "unpause failed: " + why
            return R.NO_SERVO
        ctx.servo_unpaused = True
        t_unpause = self._now()
        crit = ExitCriterion(tol_m=ctx.tol, n_frames=ctx.n, spread_m=self.p["spread"], max_speed_m_s=self.p["speed_at_stamp"])
        law = PLaw(self.p["gain"], self.p["cap"], self.p["slew"], self.p["deadband"])
        dt = 1.0 / self.p["rate"]
        last_fb = 0.0
        last_frame_recv = None
        while True:
            t_tick = time.monotonic()
            if gh.is_cancel_requested:
                return R.CANCELED
            now = self._now()
            if now - ctx.t0 > ctx.timeout:
                return R.TIMEOUT
            with self._lock:
                st_val, st_time = self._servo_status
            if st_time >= t_unpause and st_val in SERVO_HALT_STATUSES:
                ctx.message = "servo status %d" % st_val
                return R.SERVO_HALT
            pose = self.tcp.at(None)
            if pose is None:
                ctx.message = "tcp pose unavailable (tf)"
                return R.TARGET_LOST
            frames = self._drain_frames(ctx.t0)
            if frames:
                last_frame_recv = frames[-1][1]
                self._score_frames(frames, crit, ctx)
            ctx.total_corr = float(np.linalg.norm(pose[0] - pose0[0]))
            if ctx.total_corr > ctx.max_total:
                ctx.message = "TCP moved %.2f mm" % (ctx.total_corr * 1e3)
                return R.CORRECTION_LIMIT
            ref = last_frame_recv if last_frame_recv is not None else ctx.t0
            visible = (now - ref) <= self.p["target_lost_s"]
            if not visible:
                ctx.message = "no target frame for %.2f s" % (now - ref)
                return R.TARGET_LOST
            if crit.met:
                return R.ALIGNED
            e_lat = None
            if ctx.last_target_bl is not None:
                e_lat = lateral_error(ctx.last_target_bl, pose[0], pose[1], self.p["aim_y"])
                if float(np.linalg.norm(e_lat)) > ctx.max_total and ctx.total_corr < 1e-9:
                    ctx.final_error = float(np.linalg.norm(e_lat))
                    ctx.message = "initial lateral error %.2f mm above the correction limit" % (ctx.final_error * 1e3)
                    return R.CORRECTION_LIMIT
                ctx.last_v = law.step(e_lat, dt)
                self._publish_twist(ctx.last_v)
            if now - last_fb >= 0.1:
                self._feedback(gh, ctx, crit, e_lat, visible)
                last_fb = now
            time.sleep(max(0.0, dt - (time.monotonic() - t_tick)))

    # --- mode A: one-shot IK correction ----------------------------------------------------------------------------------------------------
    def _run_oneshot(self, gh, goal, ctx: _Ctx) -> int:
        pf = self.p["planning_frame"]
        cut = self.tcp.transform_point([goal.cut_point.pose.position.x, goal.cut_point.pose.position.y, goal.cut_point.pose.position.z],
                                       goal.cut_point.header.frame_id, pf)
        pose = self.tcp.at(None)
        if cut is None or pose is None:
            ctx.message = "tf unavailable for the cut point or the tcp"
            return REASON_MOVE_FAILED
        ctx.last_target_bl = cut
        corr = one_shot_correction(cut, pose[0], pose[1], standoff_m=self.p["standoff"], aim_y=self.p["aim_y"],
                                   lateral_only=self.p["lateral_only"], max_total_m=ctx.max_total, tol_m=ctx.tol)
        ctx.final_error = corr.lateral_norm_m
        if not corr.within_limit:
            ctx.message = "correction %.2f mm above the limit %.2f mm" % (corr.total_m * 1e3, ctx.max_total * 1e3)
            return R.CORRECTION_LIMIT
        if corr.needs_move:
            code = self._send_move(gh, corr, ctx)
            if code != R.ALIGNED:
                return code
            ctx.total_corr = corr.total_m
        t_move_end = self._now()
        if not self.p["oneshot_verify"]:
            return R.ALIGNED
        # verification: the same exit rule on fresh frames after the move; no further motion in this mode
        with self._lock:
            self._frames.clear()
        crit = ExitCriterion(tol_m=ctx.tol, n_frames=ctx.n, spread_m=self.p["spread"], max_speed_m_s=self.p["speed_at_stamp"])
        t_verify0 = time.monotonic()
        got_frame = False
        while time.monotonic() - t_verify0 <= ctx.timeout:
            if gh.is_cancel_requested:
                return R.CANCELED
            frames = self._drain_frames(t_move_end)
            if frames:
                got_frame = True
                self._score_frames(frames, crit, ctx)
                if crit.met:
                    return R.ALIGNED
            if not got_frame and 0.0 < self.p["first_sight"] < time.monotonic() - t_verify0:
                break
            time.sleep(0.01)
        if not got_frame and self.p["accept_unseen"]:
            held = self._holds_refined_point(cut, ctx)
            if not held and ctx.final_error > ctx.tol:
                # real_c8: against a leaf the shifted command (move_arm contact correction) and the controller's integral term add up, and the arm slid 3-4 mm
                # past its goal during the wait. One more correction to the SAME point, then the same check.
                code = self._correct_again(gh, cut, ctx)
                if code != R.ALIGNED:
                    return code
                held = self._holds_refined_point(cut, ctx)
            if held:
                ctx.message = "unseen: no fresh stalk measurement from here, arm holds the close-up's cut point"
                return R.ALIGNED
        ctx.message = "verification frames: %d in tolerance, %d unusable (no TCP pose at the frame stamp)" % (crit.frames_in_tolerance, ctx.unusable)
        if got_frame and ctx.unusable > 0 and crit.frames_in_tolerance == 0:
            ctx.final_error = float("nan")          # no frame was scored: do not report the pre-correction error as the result
        return R.TIMEOUT if got_frame else R.TARGET_LOST

    def _correct_again(self, gh, cut, ctx: _Ctx) -> int:
        pose = self.tcp.at(None)
        if pose is None:
            ctx.message = "tcp pose unavailable (tf)"
            return R.TARGET_LOST
        corr = one_shot_correction(cut, pose[0], pose[1], standoff_m=self.p["standoff"], aim_y=self.p["aim_y"],
                                   lateral_only=self.p["lateral_only"], max_total_m=ctx.max_total, tol_m=ctx.tol)
        self.get_logger().info("arm slid to %.2f mm beside the refined point while waiting: one more correction" % (corr.lateral_norm_m * 1e3))
        if not corr.within_limit:
            ctx.message = "second correction %.2f mm above the limit %.2f mm" % (corr.total_m * 1e3, ctx.max_total * 1e3)
            return R.CORRECTION_LIMIT
        code = self._send_move(gh, corr, ctx) if corr.needs_move else R.ALIGNED
        if code == R.ALIGNED:
            ctx.total_corr = max(ctx.total_corr, corr.total_m)
        return code

    def _holds_refined_point(self, cut, ctx: _Ctx) -> bool:
        """True when the TCP stays within the tolerance of the refined cut point, at rest, for n samples one speed window apart."""
        last = self.tcp.at(None)
        for _ in range(max(1, int(ctx.n))):
            time.sleep(self.p["speed_window"])
            now = self.tcp.at(None)
            if last is None or now is None:
                return False
            ctx.final_error = float(np.linalg.norm(lateral_error(cut, now[0], now[1], self.p["aim_y"])))
            if ctx.final_error > ctx.tol or np.linalg.norm(now[0] - last[0]) / self.p["speed_window"] > self.p["speed_at_stamp"]:
                return False
            last = now
        return True

    def _send_move(self, gh, corr, ctx: _Ctx) -> int:
        """One MoveArm POSE goal. Returns R.ALIGNED (= move OK) or the reason to return."""
        if not self._move_cli.wait_for_server(timeout_sec=1.0):
            ctx.message = "move_arm action server not available"
            return REASON_MOVE_FAILED
        g = MoveArm.Goal()
        g.mode = MoveArm.Goal.POSE
        g.tcp_position.header.frame_id = self.p["planning_frame"]
        g.tcp_position.header.stamp = self.get_clock().now().to_msg()
        g.tcp_position.point.x, g.tcp_position.point.y, g.tcp_position.point.z = (float(c) for c in corr.p_goal)
        g.pitch = float(corr.pitch)
        g.ik_branch = -1
        g.collision_check = True
        g.timeout_s = float(self.p["oneshot_move_timeout"])
        self.stats["move_goals_sent"] += 1
        acc = threading.Event()
        send_fut = self._move_cli.send_goal_async(g)
        send_fut.add_done_callback(lambda _f: acc.set())
        t_end = time.monotonic() + self.p["oneshot_move_timeout"]
        if not acc.wait(2.0):
            ctx.message = "move_arm did not accept the goal"
            return REASON_MOVE_FAILED
        mh = send_fut.result()
        if not mh.accepted:
            ctx.message = "move_arm rejected the goal"
            return REASON_MOVE_FAILED
        done = threading.Event()
        res_fut = mh.get_result_async()
        res_fut.add_done_callback(lambda _f: done.set())
        while not done.wait(0.02):
            if gh.is_cancel_requested or time.monotonic() > t_end:
                cancelled = threading.Event()
                mh.cancel_goal_async().add_done_callback(lambda _f: cancelled.set())
                cancelled.wait(2.0)
                done.wait(2.0)
                if gh.is_cancel_requested:
                    return R.CANCELED
                ctx.message = "move_arm timed out"
                return R.TIMEOUT
        mres = res_fut.result().result
        if mres.success and mres.error_code == MoveArm.Result.OK:
            return R.ALIGNED
        ctx.message = "move_arm error_code=%d %s" % (mres.error_code, mres.message)
        if mres.error_code == MoveArm.Result.ARM_BUSY:
            return R.ARM_BUSY
        if mres.error_code == MoveArm.Result.CANCELED:
            return R.CANCELED
        if mres.error_code == MoveArm.Result.TIMEOUT:
            return R.TIMEOUT
        return REASON_MOVE_FAILED


def main(args=None):
    rclpy.init(args=args)
    node = StandoffAligner()
    ex = MultiThreadedExecutor(num_threads=6)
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
