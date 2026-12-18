"""MoveArm action server: the ONLY process that sends goals to /arm_controller/follow_joint_trajectory.

  POSE / JOINTS / NAMED : analytic IK (POSE) -> MoveGroup plan ONLY (OMPL + CHOMP, octomap respected when present)
                          -> retime to the joint limits (no-op for a plan already inside them) -> FollowJointTrajectory
  LINE                  : Pilz LIN (MoveGroup plan only) when its acceleration ratio is <= 0.9 and the line is not lift-limited,
                          otherwise the M3d-cal joint-space line (calibrated DLS, tools/comparison/run_compare.py:dls_line)
  Before any goal: servo gate (pause_servo + silence confirmation). One goal at a time (ARM_BUSY), cancel, timeout_s.
Design note: docs/rnd/2026-12-05/ARM_COMMANDER.md
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance, JointTrajectoryControllerState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from greenhouse_interfaces.action import MoveArm

from . import m3d_cal
from . import moveit_requests as MR
from . import params as P
from . import smooth_timing
from .arm_gate import make_gate
from .kinematics import ARM, ArmKinematics
from .path_monitor import PathMonitor, backstop_tolerance
from .start_state import clamp_start_state, clamped_other_joints, urdf_position_limits
from .tool_transform import ToolTransform, make_T

EC = MoveItErrorCodes
R = MoveArm.Result


def nothing_to_do(msg, tr, tol=2e-3):
    """True when a planned trajectory has no point left to send and its start and end are the same pose (rad, m)."""
    return not msg.points and float(np.abs(np.asarray(tr["Q"][-1], float) - np.asarray(tr["Q"][0], float)).max()) <= tol


class Cancelled(Exception):
    pass


class ArmError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code, self.message = code, message


class GoalToleranceError(ArmError):
    """The controller stopped waiting: the arm stands beside its goal (a leaf pushes it)."""


def _share(pkg, *parts):
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory(pkg), *parts)
    except Exception:
        return ""


def goal_R(psi, theta):
    """Tool orientation from heading psi and pitch theta: Rz(psi) Ry(theta + pi/2) (run_compare.goal_R)."""
    c, s = math.cos(psi), math.sin(psi)
    a = theta + math.pi / 2
    ca, sa = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array([[ca, 0, sa], [0, 1, 0], [-sa, 0, ca]])


def tcp_levers(kin, q, h=1e-6):
    """|d TCP / d q_j| for the four arm joints (m per rad; lift: m per m), central differences of kin.fk."""
    q = np.asarray(q, float)
    out = []
    for j in range(4):
        e = np.zeros(4)
        e[j] = h
        out.append(float(np.linalg.norm(kin.fk(q + e)[0] - kin.fk(q - e)[0]) / (2 * h)))
    return np.array(out)


def tcp_speed_bound(levers, speeds):
    """Upper bound of the TCP speed from joint speed MAGNITUDES (triangle inequality): sum_j lever_j |qdot_j| >= |J qdot|."""
    return float(np.dot(np.asarray(levers, float), np.abs(np.asarray(speeds, float))))


VALIDITY_WINDOW = 8   # /check_state_validity requests in flight (< default service queue depth 10)


def ik_other_tool(kin, tool_tf, tool, xyz_bl, pitch, q0, branch, min_sin_phi, n_iter=12):
    """Target position given for another tool frame (flange tool0, a future sprayer): fixed-point iteration on the heading psi,
    converting with the FULL rotation of the tip (pitch + heading) to the group tip upstream (BT_DESIGN.md section 5). The pitch
    is that of the TCP approach axis (task convention); the IK then only sees `tcp`. Start heading candidates: the current tool yaw, then the direction from the shoulder. Returns the IK solution
    dict (heading converged to 1e-10 rad) or None."""
    starts = [kin.tool_yaw(np.asarray(q0)), math.atan2(xyz_bl[1] - kin.shoulder_xy[1], xyz_bl[0] - kin.shoulder_xy[0])]
    for psi in starts:
        for _ in range(n_iter):
            p_tcp = tool_tf.tcp_position_for_tool_position(xyz_bl, kin.tcp_rotation(psi, pitch), tool)
            sol = kin.best(p_tcp, pitch, seed=q0, branch=branch, min_sin_phi=min_sin_phi)
            if sol is None:
                break
            psi_new = kin.tool_yaw(sol["q"])
            if abs(math.remainder(psi_new - psi, 2 * math.pi)) < 1e-10:
                return sol
            psi = psi_new
    return None


class MoveArmServer(Node):
    def __init__(self, gate=None, node_name="move_arm_server", **kwargs):
        super().__init__(node_name, **kwargs)
        d = self.declare_parameter
        d("robot_description", "")
        d("urdf_file", "")
        d("joint_limits_file", _share("greenhouse_robot_moveit_config", "config", "joint_limits.yaml"))
        d("cartesian_limits_file", _share("greenhouse_robot_moveit_config", "config", "pilz_cartesian_limits.yaml"))
        d("srdf_file", _share("greenhouse_robot_moveit_config", "config", "greenhouse_robot.srdf"))
        d("cut_tolerances_file", _share("greenhouse_robot_bringup", "config", "cut_tolerances.yaml"))
        d("dls_params_file", _share("greenhouse_arm_commander", "config", "dls_selected.json"))
        d("move_group_action", "/move_action")
        d("jtc_action", "/arm_controller/follow_joint_trajectory")
        d("validity_service", "/check_state_validity")
        d("joint_states_topic", "/joint_states")
        d("transit_pipeline", "ompl_chomp")
        d("transit_planner", "RRTConnectkConfigDefault")
        d("pilz_pipeline", "pilz_industrial_motion_planner")
        d("pilz_planner", "LIN")
        d("planning_time_s", 5.0)
        d("pilz_max_accel_ratio", 0.9)
        d("validity_step", 0.005)
        d("state_max_age_s", 0.5)
        d("tool_frame", "tcp")
        d("ik_min_sin_phi", 0.0)
        d("servo_gate_enabled", True)
        d("retract_rest_tcp_speed_m_s", 0.002)   # CANDIDATE, RULES A5-P3 amendment 3: retract-only at-rest test (<= 0: per-joint limits)
        d("servo_required", True)       # False: a missing servo_node does not refuse goals (bench without Servo)
        d("gate_timeout_s", 2.5)                 # was 1.0 (RULES a5_camera_real amendment 15): a leaf against the wrist keeps it moving for longer; the speed limits stay
        d("contact_corrections", 4)              # CANDIDATE, amendment 15: position corrections after a move that a leaf holds off its goal (0 = off)
        d("contact_offset_max", [0.003, 0.03, 0.03, 0.03])   # largest offset of the command (m, rad): bounds the extra push to about 3 N at the TCP
        d("server_wait_s", 2.0)
        d("start_bounds_tolerance", 0.002)   # m / rad: start state this far outside a limit is clamped onto it (start_state.py), more = refused
        # CANDIDATE (RULES A5-P3 amendment 6, speed-up B): plan the announced next transit (/arm_commander/prefetch) while a retract runs.
        # A prefetched path is used only when its target and start match the real goal, and only after a fresh collision check of the
        # retimed path against the current scene (the plan may have been made while the ACM allowed shear contact). Else: normal planning.
        d("transit_prefetch", False)
        d("prefetch_start_tol", [0.002, 0.005, 0.005, 0.01])   # m / rad per arm joint: |q0 - prefetch start| allowed at goal time
        d("prefetch_max_age_s", 30.0)
        # Step 5 (docs/rnd/2026-12-16/STEP5_MOTION_DESIGN.md), both 0 = off = the behaviour of the accepted mission simulation.
        d("smooth_window_s", 0.0)       # real robot 0.10: every trajectory gets the smooth timing of smooth_timing.py
        d("reference_delay_s", 0.0)     # real robot 0.035: the arm executes its reference this late on purpose (path_monitor.py)
        d("controller_state_topic", "/arm_controller/controller_state")
        gp = lambda n: self.get_parameter(n).value

        urdf = gp("robot_description")
        if not urdf and gp("urdf_file"):
            urdf = open(gp("urdf_file")).read()
        if not urdf:
            raise RuntimeError("move_arm_server: set parameter robot_description (or urdf_file)")
        self.kin = ArmKinematics(urdf)
        self._all_limits = urdf_position_limits(urdf)   # every limited joint (start-state clamp of non-arm joints)
        self.tool = ToolTransform(self.kin)
        self.vmax, self.amax = P.load_joint_limits(gp("joint_limits_file"))
        self.cart = P.load_cartesian_limits(gp("cartesian_limits_file"))
        self.named = P.load_srdf_group_states(gp("srdf_file"))
        self.dls_prm = P.load_dls_selected(gp("dls_params_file"))
        self.cut_path_tol = self.cut_goal_tol = self.view_goal_tol = None
        if gp("cut_tolerances_file"):
            self.cut_path_tol, self.cut_goal_tol = P.load_cut_tolerances(gp("cut_tolerances_file"))
            self.view_goal_tol = P.load_view_tolerance(gp("cut_tolerances_file"))

        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._active = False
        self._monitor = None         # PathMonitor of the running cut approach
        self._ref = None             # last reference of the arm controller (real-robot mode)
        self._js = {}
        self._js_time = 0.0
        self._progress = 0.0
        self._jtc_handle = None
        self._mg_handle = None
        self._pf_target = None       # (MoveArm.Goal, monotonic time) announced on /arm_commander/prefetch
        self._pf = None              # in-flight / finished prefetch: dict(q_start, q_goal, goal_fut, t)
        self.prefetch_stats = dict(started=0, used=0, mismatch=0, failed=0)
        self.create_subscription(JointState, gp("joint_states_topic"), self._on_js, qos_profile_sensor_data, callback_group=self._cb)
        self.create_subscription(MoveArm.Goal, "/arm_commander/prefetch", self._on_prefetch, 10, callback_group=self._cb)
        if float(gp("reference_delay_s")) > 0.0:
            self.create_subscription(JointTrajectoryControllerState, gp("controller_state_topic"), self._on_cs, qos_profile_sensor_data, callback_group=self._cb)
        self._mg = ActionClient(self, MoveGroup, gp("move_group_action"), callback_group=self._cb)
        self._jtc = ActionClient(self, FollowJointTrajectory, gp("jtc_action"), callback_group=self._cb)
        self._val = self.create_client(GetStateValidity, gp("validity_service"), callback_group=self._cb)
        self.gate = gate if gate is not None else make_gate(self, bool(gp("servo_gate_enabled")), self._cb, bool(gp("servo_required")))
        self._server = ActionServer(self, MoveArm, "/arm_commander/move_arm", execute_callback=self._execute,
                                    goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=lambda g: CancelResponse.ACCEPT,
                                    callback_group=self._cb)
        self.get_logger().info(f"move_arm_server ready (gate: {type(self.gate).__name__}, DLS {self.dls_prm})")

    # ------------------------------------------------------------------ small helpers
    def _on_js(self, m):
        with self._lock:
            for n, p in zip(m.name, m.position):
                self._js[n] = p
            self._js_time = time.monotonic()
            if self._monitor is not None and all(j in m.name for j in ARM):
                self._monitor.add_measured(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, [self._js[j] for j in ARM])

    def _on_cs(self, m):
        if len(m.reference.positions) != len(m.joint_names) or not all(j in m.joint_names for j in ARM):
            return
        q = [m.reference.positions[list(m.joint_names).index(j)] for j in ARM]
        with self._lock:
            self._ref = np.array(q, float)
            if self._monitor is not None:
                self._monitor.add_reference(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, q)

    def _time(self, traj):
        """Timing of a planned path inside the joint limits. Returns (trajectory, stretch factor)."""
        w = float(self.get_parameter("smooth_window_s").value)
        if w <= 0.0:
            return m3d_cal.retime_to_limits(traj, self.vmax, self.amax)
        with self._lock:
            ref = self._ref
        if ref is not None:
            traj = smooth_timing.start_at(traj, ref)
        return smooth_timing.retime(traj, self.vmax, self.amax, w), 1.0

    def current_q(self):
        with self._lock:
            ok = all(j in self._js for j in ARM) and (time.monotonic() - self._js_time) <= self.get_parameter("state_max_age_s").value
            return np.array([self._js[j] for j in ARM]) if ok else None

    def _fb(self, gh, phase, progress):
        f = MoveArm.Feedback()
        f.phase, f.progress = phase, float(progress)
        gh.publish_feedback(f)

    def _wait(self, fut, gh, deadline, what, check=None):
        """Poll a future; raises Cancelled / ArmError(TIMEOUT), or what `check` raises."""
        while not fut.done():
            if check is not None:
                check()
            if gh.is_cancel_requested:
                raise Cancelled()
            if time.monotonic() > deadline:
                raise ArmError(R.TIMEOUT, f"timeout while waiting for {what}")
            time.sleep(0.005)
        return fut.result()

    def _wait_accept(self, fut, gh, deadline, what):
        """Wait for a goal acceptance. If we stop waiting first (cancel, timeout) the goal may still be accepted later: cancel it
        then, so no orphan goal keeps running."""
        try:
            return self._wait(fut, gh, deadline, what)
        except (Cancelled, ArmError):
            def late(f):
                try:
                    h = f.result()
                    if h is not None and h.accepted:
                        h.cancel_goal_async()
                except Exception:
                    pass
            fut.add_done_callback(late)
            raise

    # ------------------------------------------------------------------ the action
    def _execute(self, gh):
        t0 = time.monotonic()
        goal = gh.request
        res = MoveArm.Result()
        with self._lock:
            busy = self._active
            self._active = True
        if busy:
            res.success, res.error_code, res.message = False, R.ARM_BUSY, "another MoveArm goal is active"
            gh.abort()
            return res
        deadline = t0 + max(0.1, float(goal.timeout_s))
        method, tcp_err = "", 0.0
        tm = {"gate": float("nan"), "plan": float("nan"), "exec": float("nan")}    # per-phase wall time (live overhead diagnosis 2026-12-06)
        try:
            self._fb(gh, "servo_pause", 0.0)
            t_ph = time.monotonic()
            ok, why = self.gate.confirm_silent(min(float(self.get_parameter("gate_timeout_s").value), max(0.1, deadline - time.monotonic())),
                                               rest_fn=self._rest_fn(goal))
            tm["gate"] = time.monotonic() - t_ph
            if not ok:
                raise ArmError(R.SERVO_NOT_SILENT, f"Servo not confirmed silent: {why}")
            q0 = self.current_q()
            if q0 is None:
                raise ArmError(R.START_STATE_INVALID, "no fresh /joint_states for the four arm joints")
            q0, excess = clamp_start_state(q0, self.kin.limits, float(self.get_parameter("start_bounds_tolerance").value))
            if excess > float(self.get_parameter("start_bounds_tolerance").value):
                raise ArmError(R.START_STATE_INVALID, f"start state {excess:.4f} outside the joint limits (tolerance "
                               f"{self.get_parameter('start_bounds_tolerance').value})")
            t_ph = time.monotonic()
            plan = self._build(gh, goal, q0, deadline)
            tm["plan"] = time.monotonic() - t_ph
            self._start_prefetch(goal, plan)     # CANDIDATE (amendment 6): retract only; runs while the retract executes
            method = plan["method"]
            t_ph = time.monotonic()
            q_end, msg = self._run(gh, plan, deadline)
            tm["exec"] = time.monotonic() - t_ph
            res.success, res.error_code, res.message = True, R.OK, plan.get("note", "") + msg
            tcp_err = float(np.linalg.norm(self.kin.tcp_bf(q_end)[0] - self.kin.tcp_bf(plan["q_goal"])[0]))
            res.final_joints = [float(v) for v in q_end]
            gh.succeed()
        except Cancelled:
            self._cancel_subgoals()
            res.success, res.error_code, res.message = False, R.CANCELED, "canceled"
            gh.canceled()
        except ArmError as e:
            self._cancel_subgoals()
            res.success, res.error_code, res.message = False, e.code, e.message
            gh.abort()
        except Exception as e:                      # never leave the goal hanging
            self._cancel_subgoals()
            self.get_logger().error(f"move_arm unexpected error: {e!r}")
            res.success, res.error_code, res.message = False, R.EXECUTION_FAILED, f"internal error: {e!r}"
            gh.abort()
        finally:
            with self._lock:
                self._active = False
        res.method = method
        res.duration_s = float(time.monotonic() - t0)
        self.get_logger().info("move_arm timing: mode %d method %s ok %s total %.3f s gate %.3f plan %.3f exec %.3f" % (
            int(goal.mode), method or "-", res.success, res.duration_s, tm["gate"], tm["plan"], tm["exec"]))
        res.final_tcp_error_m = float(tcp_err)
        if not res.final_joints:
            q = self.current_q()
            res.final_joints = [float(v) for v in q] if q is not None else []
        return res

    # ------------------------------------------------------------------ planning (mode dispatch)
    def _build(self, gh, goal, q0, deadline):
        if goal.mode == MoveArm.Goal.LINE:
            return self._plan_line(gh, goal, q0, deadline)
        q_goal = self._target_q(goal, q0)
        pre = self._use_prefetch(gh, goal, q0, q_goal, deadline)
        return pre if pre is not None else self._plan_transit(gh, q0, q_goal, deadline)

    # ------------------------------------------------------------------ prefetch (CANDIDATE, RULES A5-P3 amendment 6, speed-up B)
    def _on_prefetch(self, msg):
        with self._lock:
            self._pf_target = (msg, time.monotonic())

    def _start_prefetch(self, goal, plan):
        """After a retract LINE goal is planned: plan the announced transit from the retract's end state, without waiting for it."""
        if not self.get_parameter("transit_prefetch").value or goal.mode != MoveArm.Goal.LINE or not goal.line_length_m < 0.0:
            return
        with self._lock:
            tgt, self._pf_target = self._pf_target, None
            old, self._pf = self._pf, None
        if old is not None:
            self._cancel_prefetch(old)
        if tgt is None or time.monotonic() - tgt[1] > float(self.get_parameter("prefetch_max_age_s").value):
            return
        try:
            q_start = np.array(plan["q_goal"], float)
            q_goal = self._target_q(tgt[0], q_start)
            g = self.get_parameter
            req = MR.joint_goal_request(q_start, q_goal, g("transit_pipeline").value, g("transit_planner").value, g("planning_time_s").value)
            with self._lock:
                js = dict(self._js)
            names, pos = clamped_other_joints(js, self._all_limits, set(ARM), float(g("start_bounds_tolerance").value))
            req.start_state.joint_state.name = list(req.start_state.joint_state.name) + names
            req.start_state.joint_state.position = list(req.start_state.joint_state.position) + [float(v) for v in pos]
            fut = self._mg.send_goal_async(MR.move_group_goal(req))
            with self._lock:
                self._pf = dict(q_start=q_start, q_goal=q_goal, goal_fut=fut, t=time.monotonic())
            self.prefetch_stats["started"] += 1
        except Exception as e:                       # a failed prefetch only means normal planning later
            self.get_logger().warn(f"prefetch not started: {e!r}")

    def _cancel_prefetch(self, pf):
        def cancel(f):
            try:
                h = f.result()
                if h is not None and h.accepted:
                    h.cancel_goal_async()
            except Exception:
                pass
        fut = pf.get("goal_fut")
        if fut is not None:
            fut.add_done_callback(cancel)

    def _use_prefetch(self, gh, goal, q0, q_goal, deadline):
        """Return a plan dict built from the prefetched path, or None (then the caller plans normally)."""
        with self._lock:
            pf, self._pf = self._pf, None
        if pf is None:
            return None
        tol = np.array(self.get_parameter("prefetch_start_tol").value, float)
        if (np.abs(pf["q_goal"] - q_goal).max() > 1e-6 or np.any(np.abs(pf["q_start"] - q0) > tol)
                or time.monotonic() - pf["t"] > float(self.get_parameter("prefetch_max_age_s").value)):
            self.prefetch_stats["mismatch"] += 1
            self._cancel_prefetch(pf)
            return None
        try:
            h = self._wait(pf["goal_fut"], gh, deadline, "the prefetched MoveGroup goal")
            if h is None or not h.accepted:
                raise ArmError(R.PLAN_FAILED, "prefetch goal rejected")
            r = self._wait(h.get_result_async(), gh, deadline, "the prefetched MoveGroup plan")
            if r.result.error_code.val != EC.SUCCESS:
                raise ArmError(R.PLAN_FAILED, f"prefetch MoveGroup error {r.result.error_code.val}")
            traj = MR.traj_from_msg(r.result.planned_trajectory.joint_trajectory)
            traj["Q"][0] = q0                         # start exactly at the measured state (it is within prefetch_start_tol)
            tr, scale = self._time(traj)
            if np.abs(tr["Q"][-1] - q_goal).max() > 5e-3:
                raise ArmError(R.PLAN_FAILED, "prefetched path does not end at the IK goal")
            self._check_path(gh, tr["Q"], deadline)  # ALWAYS: the plan may predate the ACM restore after the stroke
        except ArmError as e:
            if e.code == R.TIMEOUT:
                raise
            self.prefetch_stats["failed"] += 1
            self.get_logger().info(f"prefetched plan not used ({e.message}): planning normally")
            return None
        self.prefetch_stats["used"] += 1
        note = "prefetched plan, re-checked; " + (f"retimed x{scale:.3f}; " if scale > 1.0 else "")
        return dict(method="m3d_cal", q_goal=q_goal, tr=tr, note=note)

    def _target_q(self, goal, q0):
        """Joint goal of a POSE / JOINTS / NAMED goal (raises ArmError)."""
        mode = goal.mode
        if mode == MoveArm.Goal.POSE:
            q_goal = self._ik_pose(goal, q0)
        elif mode == MoveArm.Goal.JOINTS:
            q_goal = np.array(goal.joint_goal, float)
            if q_goal.shape != (4,):
                raise ArmError(R.PLAN_FAILED, f"joint_goal needs 4 values, got {len(goal.joint_goal)}")
            if np.any(q_goal < self.kin.limits[:, 0] - 1e-9) or np.any(q_goal > self.kin.limits[:, 1] + 1e-9):
                raise ArmError(R.PLAN_FAILED, "joint_goal outside the URDF joint limits")
        elif mode == MoveArm.Goal.NAMED:
            if goal.named_target not in self.named:
                raise ArmError(R.PLAN_FAILED, f"unknown named target '{goal.named_target}' (SRDF: {sorted(self.named)})")
            q_goal = self.named[goal.named_target]
        else:
            raise ArmError(R.PLAN_FAILED, f"unknown mode {mode}")
        return q_goal

    def _ik_pose(self, goal, q0):
        p = goal.tcp_position
        frame = p.header.frame_id or "base_footprint"
        xyz = np.array([p.point.x, p.point.y, p.point.z])
        if frame == "base_footprint":
            xyz_bl = xyz - self.kin.bf_bl
        elif frame == "base_link":
            xyz_bl = xyz
        else:
            raise ArmError(R.IK_FAILED, f"unsupported frame '{frame}' (use base_footprint or base_link)")
        br = {-1: None, 0: +1, 1: -1}.get(int(goal.ik_branch), "bad")
        if br == "bad":
            raise ArmError(R.IK_FAILED, f"ik_branch {goal.ik_branch} not in (-1 choose, 0 = phi>0, 1 = phi<0)")
        min_s = float(self.get_parameter("ik_min_sin_phi").value)
        tool = self.get_parameter("tool_frame").value
        if tool == "tcp":
            sol = self.kin.best(xyz_bl, goal.pitch, seed=q0, branch=br, min_sin_phi=min_s)
        else:
            sol = ik_other_tool(self.kin, self.tool, tool, xyz_bl, goal.pitch, q0, br, min_s)
        if sol is None:
            raise ArmError(R.IK_FAILED, "no analytic IK solution inside the joint limits for this target and pitch")
        return sol["q"]

    def _rest_fn(self, goal):
        """At-rest test for the Servo-silence gate. A RETRACT (LINE, line_length_m < 0) is at rest when the TCP speed bound
        sum_j lever_j |qdot_j| <= retract_rest_tcp_speed_m_s (RULES A5-P3 amendment 3, CANDIDATE; live p3a_try20: the per-joint limits
        held the shear-shaken wrist to 0.29 mm/s at the TCP and cost 0.65-0.99 s per cut). Every other goal: None = per-joint limits."""
        v = float(self.get_parameter("retract_rest_tcp_speed_m_s").value)
        if goal.mode != MoveArm.Goal.LINE or not goal.line_length_m < 0.0 or v <= 0.0:
            return None

        def rest(speeds):
            q = self.current_q()
            return q is not None and tcp_speed_bound(tcp_levers(self.kin, q), [speeds[j] for j in ARM]) <= v
        return rest

    def _plan_transit(self, gh, q0, q_goal, deadline):
        if np.all(np.abs(q_goal - q0) < 1e-4):
            return dict(method="m3d_cal", q_goal=q_goal, tr=None, note="already at the goal; ")
        self._fb(gh, "plan", 0.1)
        g = self.get_parameter
        req = MR.joint_goal_request(q0, q_goal, g("transit_pipeline").value, g("transit_planner").value, g("planning_time_s").value)
        traj = self._plan_with_move_group(gh, req, deadline)
        self._fb(gh, "retime", 0.4)
        tr, scale = self._time(traj)
        if np.abs(tr["Q"][-1] - q_goal).max() > 5e-3:
            raise ArmError(R.PLAN_FAILED, "planned path does not end at the IK goal")
        note = f"retimed x{scale:.3f}; " if scale > 1.0 else ""
        return dict(method="m3d_cal", q_goal=q_goal, tr=tr, note=note)

    def _plan_with_move_group(self, gh, request, deadline):
        with self._lock:
            js = dict(self._js)
        names, pos = clamped_other_joints(js, self._all_limits, set(ARM), float(self.get_parameter("start_bounds_tolerance").value))
        request.start_state.joint_state.name = list(request.start_state.joint_state.name) + names
        request.start_state.joint_state.position = list(request.start_state.joint_state.position) + [float(v) for v in pos]
        if not self._mg.wait_for_server(timeout_sec=float(self.get_parameter("server_wait_s").value)):
            raise ArmError(R.PLAN_FAILED, "MoveGroup action server not available")
        fut = self._mg.send_goal_async(MR.move_group_goal(request))
        h = self._wait_accept(fut, gh, deadline, "MoveGroup goal acceptance")
        if not h.accepted:
            raise ArmError(R.PLAN_FAILED, "MoveGroup rejected the planning goal")
        self._mg_handle = h           # stays set on cancel / timeout so _cancel_subgoals can reach it
        r = self._wait(h.get_result_async(), gh, deadline, "the MoveGroup plan")
        self._mg_handle = None
        code = r.result.error_code.val
        if code != EC.SUCCESS:
            # diagnosis record (live p3a_try17: one StepDown refused with -27 GOAL_STATE_INVALID from a state that worked 26 s later)
            rs = request.start_state.joint_state
            goal = {jc.joint_name: round(jc.position, 6) for c in request.goal_constraints for jc in c.joint_constraints}
            self.get_logger().warn(f"MoveGroup error {code}: start {dict(zip(rs.name, [round(v, 6) for v in rs.position]))}; "
                                   f"joint goal {goal or '(pose goal)'}; live non-arm "
                                   f"{ {n: round(v, 6) for n, v in sorted(js.items()) if n not in ARM and 'wheel' not in n} }")
            raise ArmError(R.START_STATE_INVALID if code in MR.START_STATE_CODES else R.PLAN_FAILED, f"MoveGroup error code {code}")
        return MR.traj_from_msg(r.result.planned_trajectory.joint_trajectory)

    def _plan_line(self, gh, goal, q0, deadline):
        L = float(goal.line_length_m)
        p_bl, Rm = self.kin.fk(q0)
        a = Rm[:, 2]
        if abs(L) < 1e-4:
            return dict(method="m3d_line", q_goal=q0, tr=None, note="zero-length line; ")
        c_bl = p_bl + L * a
        theta_ik = float(q0[3])
        sol = self.kin.best(c_bl, theta_ik, seed=q0)
        if sol is None:
            raise ArmError(R.IK_FAILED, f"end of the {L * 1000:.0f} mm line is outside the reachable set / joint limits")
        q_end = sol["q"]
        ratio, joint = m3d_cal.pilz_accel_ratio(self.kin, self.cart, self.amax, q0, q_end, a)
        method, why = m3d_cal.select_line_method(ratio, joint, float(self.get_parameter("pilz_max_accel_ratio").value))
        self._fb(gh, "plan", 0.1)
        tr, note = None, ""
        if method == "pilz_lin":
            try:
                g = self.get_parameter
                req = MR.pilz_lin_request(q0, c_bl, self.kin.fk(q_end)[1], g("pilz_pipeline").value, g("pilz_planner").value, g("planning_time_s").value)
                traj = self._plan_with_move_group(gh, req, deadline)
                err = float(np.linalg.norm(self.kin.fk(traj["Q"][-1])[0] - c_bl))
                if err > 5e-4:
                    raise ArmError(R.PLAN_FAILED, f"Pilz LIN ends {err * 1000:.2f} mm from the target")
                self._fb(gh, "retime", 0.4)
                tr = self._time(traj)[0] if float(g("smooth_window_s").value) > 0.0 else traj
                note = f"Pilz LIN ({why}); "
            except ArmError as e:
                if e.code in (R.TIMEOUT, R.START_STATE_INVALID):
                    raise
                method, note = "m3d_line", f"Pilz LIN failed ({e.message}), fell back to the M3d-cal line; "
        else:
            note = f"M3d-cal line ({why}); "
        if tr is None:
            self._fb(gh, "retime", 0.3)
            p_bf, c_bf = p_bl + self.kin.bf_bl, c_bl + self.kin.bf_bl
            theta = float(self.kin.task(q0)[3])
            # calibrated retime: the DLS line runs at the Pilz Cartesian profile; where a joint limit is exceeded (lift-limited
            # strokes, e.g. 60 deg nose-down: ratio 1.73) the time axis is stretched uniformly, the path stays the same
            # a line the acceptance rule rejects is tried again at a lower Cartesian speed (same damping, same rule)
            tr, scale, speed, ok, failed = m3d_cal.dls_line_checked(self.kin, self.cart, q0, p_bf, c_bf, theta, self.dls_prm, self._time, self.vmax, self.amax)
            if scale > 1.0:
                note += f"line retimed x{scale:.2f} to the joint limits; "
            if speed < 1.0:
                note += f"line speed x{speed:.2f} (line rule failed faster); "
            if not ok:
                raise ArmError(R.PLAN_FAILED, "M3d-cal line rejected: " + ", ".join(failed))
            if goal.collision_check:
                self._check_path(gh, tr["Q"], deadline)
            method = "m3d_line"
        return dict(method=method, q_goal=tr["Q"][-1], tr=tr, note=note, tol="cut")

    def _check_path(self, gh, Q, deadline):
        if not self._val.wait_for_service(timeout_sec=float(self.get_parameter("server_wait_s").value)):
            raise ArmError(R.PLAN_FAILED, "collision check requested but /check_state_validity is not available")
        step = float(self.get_parameter("validity_step").value)
        # same coverage (<= validity_step per joint between checked states), fewer states, and up to VALIDITY_WINDOW requests in flight
        # (live run p3a_try17: one blocking call per trajectory sample cost 0.9 s per 30 mm stroke). The window stays below the default
        # service queue depth (10, rmw_qos_profile_services_default): more requests in flight than that are dropped by the server.
        states = MR.thin_states(MR.dense_states(Q, step), step)
        futs, i = [], 0
        while i < len(states) or futs:
            while i < len(states) and len(futs) < VALIDITY_WINDOW:
                rq = GetStateValidity.Request()
                rq.robot_state = MR.robot_state(states[i])
                rq.group_name = "arm"
                futs.append(self._val.call_async(rq))
                i += 1
            r = self._wait(futs.pop(0), gh, deadline, "the state validity check")
            if not r.valid:
                raise ArmError(R.PLAN_FAILED, "the straight line collides (state validity check)")

    # ------------------------------------------------------------------ execution
    def _run(self, gh, plan, deadline):
        tr = plan["tr"]
        if tr is None:
            return plan["q_goal"], "no motion needed"
        self._fb(gh, "execute", 0.5)
        path_tol = goal_tol = None
        if plan.get("tol") == "cut":
            path_tol, goal_tol = self.cut_path_tol, self.cut_goal_tol
        elif gh.request.view_tolerance:
            goal_tol = self.view_goal_tol
        if not self._jtc.wait_for_server(timeout_sec=float(self.get_parameter("server_wait_s").value)):
            raise ArmError(R.EXECUTION_FAILED, "arm_controller action server not available")
        g = FollowJointTrajectory.Goal()
        g.trajectory = MR.trajectory_msg(tr, keep_start=float(self.get_parameter("smooth_window_s").value) > 0.0)
        if nothing_to_do(g.trajectory, tr):      # the goal is the present pose (live run cam_smoke10: the controller refuses an empty trajectory)
            return plan["q_goal"], "no motion needed"
        delay = float(self.get_parameter("reference_delay_s").value)
        mon = None
        if path_tol:
            tol = np.array([float(path_tol[j]) for j in ARM])
            if delay > 0.0:               # our check knows the delay; the controller's own check stays as a wider backstop
                mon, tol = PathMonitor(tol, delay), backstop_tolerance(tol, tr["V"], delay)
            g.path_tolerance = [JointTolerance(name=j, position=float(x)) for j, x in zip(ARM, tol)]
        if goal_tol:
            g.goal_tolerance = [JointTolerance(name=j, position=float(goal_tol[j])) for j in ARM]
        T_end = float(tr["T"][-1])

        def on_fb(m):
            t = m.feedback.desired.time_from_start
            gh_progress = 0.5 + 0.5 * min(1.0, (t.sec + 1e-9 * t.nanosec) / max(T_end, 1e-6))
            try:
                self._fb(gh, "execute", gh_progress)
            except Exception:
                pass

        def on_path():
            if mon is not None and mon.tripped:
                raise ArmError(R.EXECUTION_FAILED, f"off the path by more than the cut tolerance ({mon.detail})")

        with self._lock:
            self._monitor = mon
        try:
            return self._run_goal(gh, g, tr, on_fb, on_path, deadline)
        except GoalToleranceError as e:
            return self._correct_position(gh, tr["Q"][-1], goal_tol or self.cut_goal_tol, deadline, e)
        finally:
            with self._lock:
                self._monitor = None

    def _run_goal(self, gh, g, tr, on_fb, on_path, deadline):
        fut = self._jtc.send_goal_async(g, feedback_callback=on_fb)
        h = self._wait_accept(fut, gh, deadline, "the arm_controller goal acceptance")
        if not h.accepted:
            raise ArmError(R.EXECUTION_FAILED, "arm_controller rejected the trajectory")
        self._jtc_handle = h          # stays set on cancel / timeout so _cancel_subgoals can reach it
        r = self._wait(h.get_result_async(), gh, deadline, "the trajectory result", on_path)
        self._jtc_handle = None
        if r.result.error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED:
            raise GoalToleranceError(R.EXECUTION_FAILED, f"arm_controller error {r.result.error_code}: {r.result.error_string}")
        if r.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise ArmError(R.EXECUTION_FAILED, f"arm_controller error {r.result.error_code}: {r.result.error_string}")
        q = self.current_q()
        return (q if q is not None else tr["Q"][-1]), "executed"

    def _correct_position(self, gh, q_goal, tol, deadline, err):
        """The arm stands still a little beside its goal because a leaf pushes it: move the command by the measured error (joint encoders), at most contact_offset_max,
        until the measured joints are within the SAME tolerance. Otherwise the original error stands. Works with the approved gains (effort control) and with steppers."""
        n, lim = int(self.get_parameter("contact_corrections").value), np.array(self.get_parameter("contact_offset_max").value, float)
        if n <= 0 or not tol:
            raise err
        tol, cmd = np.array([float(tol[j]) for j in ARM]), np.array(q_goal, float)
        for k in range(n + 1):
            q = self.current_q()
            if q is None:
                raise err
            e = np.asarray(q_goal, float) - q
            if np.all(np.abs(e) <= tol):
                return q, f"executed, {k} position corrections against contact"
            if k == n or np.any(np.abs(e) > 2.0 * lim + tol):              # far off = something solid in the way: do not push
                break
            new = np.asarray(q_goal, float) + np.clip(cmd - q_goal + e, -lim, lim)
            g = FollowJointTrajectory.Goal()
            g.trajectory.joint_names = list(ARM)
            for t, p in ((0.02, cmd), (0.42, new)):
                g.trajectory.points.append(JointTrajectoryPoint(positions=[float(v) for v in p], velocities=[0.0] * 4, time_from_start=Duration(nanosec=int(t * 1e9))))
            g.goal_tolerance = [JointTolerance(name=j, position=0.2, velocity=1.0) for j in ARM]      # judged here against q_goal, not by the controller against the shifted command
            g.goal_time_tolerance = Duration(nanosec=300000000)
            h = self._wait_accept(self._jtc.send_goal_async(g), gh, deadline, "the correction goal acceptance")
            if not h.accepted:
                raise err
            self._jtc_handle = h
            self._wait(h.get_result_async(), gh, deadline, "the correction result")
            self._jtc_handle = None
            cmd = new
            t_end = time.monotonic() + 0.15
            while time.monotonic() < t_end:
                time.sleep(0.01)
        raise ArmError(err.code, f"{err.message}; {k} position corrections did not help")

    def _cancel_subgoals(self):
        for h in (self._jtc_handle, self._mg_handle):
            if h is not None:
                try:
                    f = h.cancel_goal_async()
                    t = time.monotonic() + 1.0
                    while not f.done() and time.monotonic() < t:
                        time.sleep(0.005)
                except Exception as e:
                    self.get_logger().warn(f"cancel of a sub-goal failed: {e!r}")
        self._jtc_handle = self._mg_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = MoveArmServer()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
