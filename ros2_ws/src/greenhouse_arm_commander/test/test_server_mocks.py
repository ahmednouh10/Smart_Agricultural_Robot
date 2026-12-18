"""Rules B1-B12 of docs/rnd/2026-12-05/PHASE2_TESTS_M.md: the MoveArm server against MOCKED MoveGroup / FollowJointTrajectory /
state-validity / joint-state / servo-gate. In-process rclpy, own DDS domain, localhost only. No simulator, no real controller."""
import math
import os
import random
import threading
import time

import numpy as np
import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory

from greenhouse_interfaces.action import MoveArm

from greenhouse_arm_commander import m3d_cal
from greenhouse_arm_commander import moveit_requests as MR
from greenhouse_arm_commander import params as P
from greenhouse_arm_commander.arm_gate import RealGate
from greenhouse_arm_commander.kinematics import ARM
from greenhouse_arm_commander.move_arm_server import MoveArmServer
from conftest import BRINGUP_CFG, MOVEIT_CFG, PKG

R = MoveArm.Result
EC = MoveItErrorCodes
Q_START = np.array([0.20, 0.50, 1.00, 0.0])


class FakeGate:
    is_stub = True

    def __init__(self):
        self.ok, self.why, self.calls = True, "", 0
        self.rest_fns = []

    def confirm_silent(self, timeout_s=1.0, rest_fn=None):
        self.calls += 1
        self.rest_fns.append(rest_fn)
        return self.ok, self.why


class Mocks(Node):
    """MoveGroup + FollowJointTrajectory action servers, /check_state_validity, /joint_states publisher."""

    def __init__(self, kin, vmax):
        super().__init__("mocks")
        self.kin, self.vmax = kin, vmax
        cb = ReentrantCallbackGroup()
        self.q = Q_START.copy()
        self.publish_js = True
        self.mg_requests, self.jtc_goals, self.jtc_cancels, self.mg_cancels, self.val_calls = [], [], 0, 0, 0
        self.mg_delay, self.mg_code, self.mg_q_end = 0.05, EC.SUCCESS, None      # mg_q_end: override path end (Pilz)
        self.jtc_duration, self.jtc_error, self.jtc_accept = 0.3, FollowJointTrajectory.Result.SUCCESSFUL, True
        self.valid, self.push = True, None       # push: joint offset by which a leaf holds the arm off its command
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(0.02, self._pub_js, callback_group=cb)
        ActionServer(self, MoveGroup, "/move_action", self._mg, cancel_callback=self._mg_cancel, callback_group=cb)
        ActionServer(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory", self._jtc, goal_callback=self._jtc_goal,
                     cancel_callback=self._jtc_cancel, callback_group=cb)
        self.pause_ok, self.publish_jt = True, False
        self.jt_pub = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.create_timer(0.02, lambda: self.jt_pub.publish(JointTrajectory()) if self.publish_jt else None, callback_group=cb)
        self.create_service(Trigger, "/servo_node/pause_servo", self._pause, callback_group=cb)
        self.create_service(GetStateValidity, "/check_state_validity", self._val, callback_group=cb)

    def reset(self):
        self.q = Q_START.copy()
        self.publish_js = True
        self.mg_requests, self.jtc_goals, self.jtc_cancels, self.mg_cancels, self.val_calls = [], [], 0, 0, 0
        self.mg_delay, self.mg_code, self.mg_q_end = 0.05, EC.SUCCESS, None
        self.jtc_duration, self.jtc_error, self.jtc_accept = 0.3, FollowJointTrajectory.Result.SUCCESSFUL, True
        self.valid, self.push = True, None
        self.pause_ok, self.publish_jt = True, False

    def _pub_js(self):
        if not self.publish_js:
            return
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(ARM) + ["right_blade_joint"]
        m.position = [float(v) for v in self.q] + [0.1]
        self.pub.publish(m)

    # ---- MoveGroup
    def _mg_cancel(self, _):
        self.mg_cancels += 1
        return CancelResponse.ACCEPT

    def _mg(self, gh):
        req = gh.request.request
        self.mg_requests.append(req)
        t_end = time.monotonic() + self.mg_delay
        while time.monotonic() < t_end:
            if gh.is_cancel_requested:
                gh.canceled()
                return MoveGroup.Result()
            time.sleep(0.01)
        res = MoveGroup.Result()
        res.error_code.val = self.mg_code
        if self.mg_code != EC.SUCCESS:
            gh.abort()
            return res
        q0 = np.array(req.start_state.joint_state.position)
        if self.mg_q_end is not None:
            q1 = self.mg_q_end
        else:
            q1 = np.array([next(c.position for c in req.goal_constraints[0].joint_constraints if c.joint_name == j) for j in ARM])
        T = max(0.2, 2.0 * float(np.max(np.abs(q1 - q0) / self.vmax)))
        ts = np.linspace(0, T, 6)
        Q = np.array([q0 + (q1 - q0) * t / T for t in ts])
        V = np.gradient(Q, ts, axis=0)
        A = np.zeros_like(V)
        res.planned_trajectory.joint_trajectory = MR.trajectory_msg(dict(T=ts, Q=Q, V=V, A=A))
        # keep the t=0 point for the check below: trajectory_msg drops it, so put it back
        first = MR.trajectory_msg(dict(T=np.array([1e-3]), Q=Q[:1], V=V[:1], A=A[:1])).points[0]
        first.time_from_start.sec = first.time_from_start.nanosec = 0
        res.planned_trajectory.joint_trajectory.points.insert(0, first)
        gh.succeed()
        return res

    # ---- JTC
    def _jtc_goal(self, goal):
        from rclpy.action import GoalResponse
        return GoalResponse.ACCEPT if self.jtc_accept else GoalResponse.REJECT

    def _jtc_cancel(self, _):
        self.jtc_cancels += 1
        return CancelResponse.ACCEPT

    def _jtc(self, gh):
        self.jtc_goals.append(gh.request)
        t_end = time.monotonic() + self.jtc_duration
        res = FollowJointTrajectory.Result()
        while time.monotonic() < t_end:
            if gh.is_cancel_requested:
                gh.canceled()
                return res
            time.sleep(0.01)
        if self.push is not None:                                # a leaf pushes: the arm stands beside the command, as measured in mission real_c3
            cmd = np.array(gh.request.trajectory.points[-1].positions)
            self.q = cmd + self.push
            tol = {t.name: t.position for t in gh.request.goal_tolerance} or dict(zip(ARM, (0.002, 0.00358, 0.00554, 0.01276)))
            time.sleep(0.1)
            if all(abs(p) <= tol[j] for j, p in zip(ARM, self.push)):
                gh.succeed()
            else:
                res.error_code, res.error_string = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED, "mock goal tolerance"
                gh.abort()
            return res
        res.error_code = self.jtc_error
        if self.jtc_error == FollowJointTrajectory.Result.SUCCESSFUL:
            self.q = np.array(gh.request.trajectory.points[-1].positions)
            time.sleep(0.1)                                  # let the joint-state publisher show the final pose
            gh.succeed()
        else:
            res.error_string = "mock failure"
            gh.abort()
        return res

    def _pause(self, req, res):
        res.success = bool(self.pause_ok)
        res.message = "paused" if self.pause_ok else "mock refuses"
        return res

    def _val(self, req, res):
        self.val_calls += 1
        res.valid = bool(self.valid)
        return res


class Harness:
    def __init__(self, urdf_file, kin, vmax):
        os.environ["ROS_DOMAIN_ID"] = str(random.Random(os.getpid()).randint(110, 190))
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        rclpy.init()
        self.gate = FakeGate()
        files = dict(urdf_file=urdf_file,
                     joint_limits_file=os.path.join(MOVEIT_CFG, "joint_limits.yaml"),
                     cartesian_limits_file=os.path.join(MOVEIT_CFG, "pilz_cartesian_limits.yaml"),
                     srdf_file=os.path.join(MOVEIT_CFG, "greenhouse_robot.srdf"),
                     cut_tolerances_file=os.path.join(BRINGUP_CFG, "cut_tolerances.yaml"),
                     dls_params_file=os.path.join(PKG, "config", "dls_selected.json"),
                     state_max_age_s=0.5, server_wait_s=3.0)
        self.server = MoveArmServer(gate=self.gate, parameter_overrides=[Parameter(k, value=v) for k, v in files.items()])
        self.mocks = Mocks(kin, vmax)
        self.client_node = Node("test_client")
        self.client = ActionClient(self.client_node, MoveArm, "/arm_commander/move_arm")
        self.ex = MultiThreadedExecutor(num_threads=10)
        for n in (self.server, self.mocks, self.client_node):
            self.ex.add_node(n)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()
        assert self.client.wait_for_server(timeout_sec=10)
        t = time.time()
        while self.server.current_q() is None and time.time() - t < 5:
            time.sleep(0.05)
        assert self.server.current_q() is not None, "joint states never reached the server"

    def send(self, goal, cancel_after=None, wait=20.0):
        fbs = []
        f = self.client.send_goal_async(goal, feedback_callback=lambda m: fbs.append(m.feedback.phase))
        t = time.time()
        while not f.done() and time.time() - t < 10:
            time.sleep(0.005)
        h = f.result()
        assert h.accepted
        if cancel_after is not None:
            time.sleep(cancel_after)
            h.cancel_goal_async()
        rf = h.get_result_async()
        t = time.time()
        while not rf.done() and time.time() - t < wait:
            time.sleep(0.005)
        assert rf.done(), "no result"
        return rf.result().result, rf.result().status, fbs

    def send_async(self, goal):
        f = self.client.send_goal_async(goal)
        t = time.time()
        while not f.done() and time.time() - t < 10:
            time.sleep(0.005)
        return f.result()

    def shutdown(self):
        self.ex.shutdown()
        for n in (self.server, self.mocks, self.client_node):
            n.destroy_node()
        rclpy.shutdown()


@pytest.fixture(scope="module")
def H(urdf_file, kin, limits):
    h = Harness(urdf_file, kin, limits[0])
    yield h
    h.shutdown()


@pytest.fixture(autouse=True)
def fresh(request):
    if "H" in request.fixturenames:
        h = request.getfixturevalue("H")
        h.mocks.reset()
        h.gate.ok, h.gate.why, h.gate.calls = True, "", 0
        time.sleep(0.15)
        with h.server._lock:
            assert not h.server._active


def joints_goal(q, timeout=15.0):
    g = MoveArm.Goal()
    g.mode = MoveArm.Goal.JOINTS
    g.joint_goal = [float(v) for v in q]
    g.timeout_s = float(timeout)
    return g


def pose_goal(kin, xyz_bf, pitch, frame="base_footprint", timeout=15.0):
    g = MoveArm.Goal()
    g.mode = MoveArm.Goal.POSE
    g.tcp_position.header.frame_id = frame
    g.tcp_position.point.x, g.tcp_position.point.y, g.tcp_position.point.z = [float(v) for v in xyz_bf]
    g.pitch = float(pitch)
    g.ik_branch = -1
    g.timeout_s = float(timeout)
    return g


def line_goal(L, collision=True, timeout=15.0):
    g = MoveArm.Goal()
    g.mode = MoveArm.Goal.LINE
    g.line_length_m = float(L)
    g.collision_check = collision
    g.timeout_s = float(timeout)
    return g


Q_GOAL = np.array([0.25, 0.90, 0.70, 0.05])


def test_B7_pose_end_to_end(H, kin):
    xyz_bf = kin.tcp_bf(Q_GOAL)[0]
    res, status, fbs = H.send(pose_goal(kin, xyz_bf, Q_GOAL[3]))
    q_ik = kin.best(xyz_bf - kin.bf_bl, Q_GOAL[3], seed=Q_START)["q"]
    req = H.mocks.mg_requests[0]
    jc = {c.joint_name: c.position for c in req.goal_constraints[0].joint_constraints}
    d = max(abs(jc[j] - q_ik[k]) for k, j in enumerate(ARM))
    pts = H.mocks.jtc_goals[0].trajectory.points
    print(f"\nB7 result {res.error_code} method {res.method} tcp err {res.final_tcp_error_m:.2e} m, IK-vs-request diff {d:.1e}, "
          f"first JTC point t={pts[0].time_from_start.sec + 1e-9 * pts[0].time_from_start.nanosec:.3f} s, pipeline {req.pipeline_id}")
    assert res.success and res.error_code == R.OK and res.method == "m3d_cal"
    assert d <= 1e-9 and req.pipeline_id == "ompl_chomp" and len(H.mocks.mg_requests) == 1 and len(H.mocks.jtc_goals) == 1
    assert pts[0].time_from_start.sec + 1e-9 * pts[0].time_from_start.nanosec > 1e-6          # the t = 0 point was dropped
    assert res.final_tcp_error_m <= 1e-3
    # B8 feedback phases
    order = [p for i, p in enumerate(fbs) if i == 0 or p != fbs[i - 1]]
    print("B8 phases:", order)
    assert order[0] == "servo_pause" and order[-1] == "execute" and set(order) <= {"servo_pause", "plan", "retime", "execute"}
    ranks = [["servo_pause", "plan", "retime", "execute"].index(p) for p in order]
    assert ranks == sorted(ranks)
    # frame base_link gives the same joint goal
    H.mocks.reset()
    res, _, _ = H.send(pose_goal(kin, xyz_bf - kin.bf_bl, Q_GOAL[3], frame="base_link"))
    assert res.success


def test_B1_second_goal_is_busy(H):
    H.mocks.jtc_duration = 1.0
    h1 = H.send_async(joints_goal(Q_GOAL))
    f1 = h1.get_result_async()
    time.sleep(0.5)
    res2, _, _ = H.send(joints_goal(Q_GOAL))
    t = time.time()
    while not f1.done() and time.time() - t < 10:
        time.sleep(0.01)
    res1 = f1.result().result
    print(f"\nB1 second={res2.error_code} first={res1.error_code} JTC goals={len(H.mocks.jtc_goals)}")
    assert res2.error_code == R.ARM_BUSY and not res2.success
    assert res1.error_code == R.OK and len(H.mocks.jtc_goals) == 1


def test_B2_cancel_during_execution_then_new_goal_ok(H):
    H.mocks.jtc_duration = 3.0
    res, status, _ = H.send(joints_goal(Q_GOAL), cancel_after=0.6)
    print(f"\nB2 result {res.error_code} JTC cancels {H.mocks.jtc_cancels}")
    assert res.error_code == R.CANCELED and H.mocks.jtc_cancels >= 1
    H.mocks.reset()
    res2, _, _ = H.send(joints_goal(Q_GOAL))
    assert res2.success


def test_B3_cancel_during_planning(H):
    H.mocks.mg_delay = 3.0
    res, _, _ = H.send(joints_goal(Q_GOAL), cancel_after=0.5)
    print(f"\nB3 result {res.error_code} MoveGroup cancels {H.mocks.mg_cancels} JTC goals {len(H.mocks.jtc_goals)}")
    assert res.error_code == R.CANCELED and H.mocks.mg_cancels >= 1 and len(H.mocks.jtc_goals) == 0


def test_B4_timeout(H):
    H.mocks.jtc_duration = 5.0
    t0 = time.time()
    res, _, _ = H.send(joints_goal(Q_GOAL, timeout=0.8))
    dt = time.time() - t0
    print(f"\nB4 result {res.error_code} duration_s {res.duration_s:.2f} wall {dt:.2f} JTC cancels {H.mocks.jtc_cancels}")
    assert res.error_code == R.TIMEOUT and H.mocks.jtc_cancels >= 1 and res.duration_s <= 0.8 + 1.5


def test_B5_gate_refuses(H):
    H.gate.ok, H.gate.why = False, "joint_trajectory message seen 20 ms ago"
    res, _, _ = H.send(joints_goal(Q_GOAL))
    print(f"\nB5 result {res.error_code} MoveGroup requests {len(H.mocks.mg_requests)} JTC goals {len(H.mocks.jtc_goals)}: {res.message}")
    assert res.error_code == R.SERVO_NOT_SILENT and not H.mocks.mg_requests and not H.mocks.jtc_goals and H.gate.calls == 1


def test_B6_error_mapping(H, kin):
    H.mocks.mg_code = EC.PLANNING_FAILED
    r1, _, _ = H.send(joints_goal(Q_GOAL))
    H.mocks.reset()
    H.mocks.mg_code = EC.START_STATE_IN_COLLISION
    r2, _, _ = H.send(joints_goal(Q_GOAL))
    H.mocks.reset()
    far = kin.tcp_bf(Q_GOAL)[0] + np.array([3.0, 0, 0])
    r3, _, _ = H.send(pose_goal(kin, far, 0.0))
    n_mg = len(H.mocks.mg_requests)
    H.mocks.reset()
    H.mocks.jtc_error = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
    r4, _, _ = H.send(joints_goal(Q_GOAL))
    H.mocks.reset()
    H.mocks.publish_js = False
    time.sleep(0.8)
    r5, _, _ = H.send(joints_goal(Q_GOAL))
    codes = (r1.error_code, r2.error_code, r3.error_code, r4.error_code, r5.error_code)
    print(f"\nB6 codes {codes}, MoveGroup requests for the unreachable pose: {n_mg}")
    assert codes == (R.PLAN_FAILED, R.START_STATE_INVALID, R.IK_FAILED, R.EXECUTION_FAILED, R.START_STATE_INVALID) and n_mg == 0


def test_B11_named_stow(H):
    res, _, _ = H.send(MoveArm.Goal(mode=MoveArm.Goal.NAMED, named_target="stow", timeout_s=15.0))
    stow = P.load_srdf_group_states(os.path.join(MOVEIT_CFG, "greenhouse_robot.srdf"))["stow"]
    jc = {c.joint_name: c.position for c in H.mocks.mg_requests[0].goal_constraints[0].joint_constraints}
    assert res.success and np.allclose([jc[j] for j in ARM], stow, atol=1e-12)
    H.mocks.reset()
    res, _, _ = H.send(MoveArm.Goal(mode=MoveArm.Goal.NAMED, named_target="nonsense", timeout_s=5.0))
    assert res.error_code == R.PLAN_FAILED and not H.mocks.mg_requests


def test_B12_zero_motion(H):
    res, _, _ = H.send(joints_goal(Q_START))
    print(f"\nB12 result {res.error_code} JTC goals {len(H.mocks.jtc_goals)} MoveGroup {len(H.mocks.mg_requests)}")
    assert res.success and not H.mocks.jtc_goals and not H.mocks.mg_requests


# ------------------------------------------------------------------ LINE (B9, B10)
def start_pose(H, kin, pitch_deg, r, z=0.35):
    xyz = np.array([kin.shoulder_xy[0] + r, kin.shoulder_xy[1], z])
    q = kin.best(xyz, math.radians(pitch_deg), seed=Q_START)["q"]
    H.mocks.q = q.copy()
    time.sleep(0.2)
    return q


def test_B9_line_pilz_when_not_lift_limited(H, kin, cart, limits):
    q0 = start_pose(H, kin, 0.0, 0.40)
    p, Rm = kin.fk(q0)
    q_end = kin.best(p + 0.03 * Rm[:, 2], q0[3], seed=q0)["q"]
    ratio, joint = m3d_cal.pilz_accel_ratio(kin, cart, limits[1], q0, q_end, Rm[:, 2])
    H.mocks.mg_q_end = q_end
    res, _, _ = H.send(line_goal(0.03))
    req = H.mocks.mg_requests[0]
    print(f"\nB9 pitch 0, r 0.40: ratio {ratio:.3f} on {joint}; method {res.method}; MoveGroup pipeline {req.pipeline_id} planner {req.planner_id} "
          f"link {req.goal_constraints[0].position_constraints[0].link_name}; result {res.error_code}")
    assert ratio <= 0.9 and joint != "lift_joint"
    assert res.success and res.method == "pilz_lin" and req.pipeline_id == "pilz_industrial_motion_planner" and req.planner_id == "LIN"
    assert req.goal_constraints[0].position_constraints[0].link_name == "tcp"
    assert len(H.mocks.jtc_goals) == 1 and len(H.mocks.jtc_goals[0].path_tolerance) == 4          # approach tolerances are sent


def test_B9_line_m3d_when_lift_limited(H, kin, cart, limits):
    q0 = start_pose(H, kin, 60.0, 0.40)
    res, _, _ = H.send(line_goal(0.03))
    g = H.mocks.jtc_goals[0]
    pt, gt = P.load_cut_tolerances(os.path.join(BRINGUP_CFG, "cut_tolerances.yaml"))
    ptol = {t.name: t.position for t in g.path_tolerance}
    print(f"\nB9 pitch 60: method {res.method}, MoveGroup requests {len(H.mocks.mg_requests)}, JTC points {len(g.trajectory.points)}, "
          f"duration {g.trajectory.points[-1].time_from_start.sec + 1e-9 * g.trajectory.points[-1].time_from_start.nanosec:.2f} s; {res.message}")
    assert res.success and res.method == "m3d_line" and not H.mocks.mg_requests
    assert ptol == pt and {t.name: t.position for t in g.goal_tolerance} == gt
    assert H.mocks.val_calls > 0                                                              # collision check ran
    # the DLS line ends 30 mm further along the approach axis
    p0, Rm = kin.fk(q0)
    q_last = np.array(g.trajectory.points[-1].positions)
    assert np.linalg.norm(kin.fk(q_last)[0] - (p0 + 0.03 * Rm[:, 2])) < 1e-4
    assert np.allclose(g.trajectory.points[-1].velocities, 0.0)


def test_B9_pilz_failure_falls_back(H, kin):
    start_pose(H, kin, 0.0, 0.40)
    H.mocks.mg_code = EC.PLANNING_FAILED
    res, _, _ = H.send(line_goal(0.03))
    print(f"\nB9 fallback: method {res.method}; {res.message}")
    assert res.success and res.method == "m3d_line" and "fell back" in res.message and len(H.mocks.mg_requests) == 1


def test_B9_retract_direction(H, kin):
    q0 = start_pose(H, kin, 60.0, 0.40)
    p0, Rm = kin.fk(q0)
    res, _, _ = H.send(line_goal(-0.03))
    q_last = np.array(H.mocks.jtc_goals[0].trajectory.points[-1].positions)
    assert res.success and np.linalg.norm(kin.fk(q_last)[0] - (p0 - 0.03 * Rm[:, 2])) < 1e-4


def test_B10_collision_check_on_line(H, kin):
    start_pose(H, kin, 60.0, 0.40)
    H.mocks.valid = False
    res, _, _ = H.send(line_goal(0.03))
    n1 = len(H.mocks.jtc_goals)
    H.mocks.reset()
    start_pose(H, kin, 60.0, 0.40)
    H.mocks.valid = False
    res2, _, _ = H.send(line_goal(0.03, collision=False))
    print(f"\nB10 collision_check on: result {res.error_code}, JTC goals {n1}; off: result {res2.error_code}, JTC goals {len(H.mocks.jtc_goals)}")
    assert res.error_code == R.PLAN_FAILED and n1 == 0 and res2.success and len(H.mocks.jtc_goals) == 1


def test_B5b_real_servo_gate_refusals_map_to_servo_not_silent(H):
    """S's real ServoGate (not the fake): pause refused / Servo still publishing / all quiet."""
    old = H.server.gate
    H.server.gate = RealGate(H.server, H.server._cb, require_servo=True)
    try:
        time.sleep(0.3)
        H.mocks.pause_ok = False
        r1, _, _ = H.send(joints_goal(Q_GOAL))
        H.mocks.reset()
        H.mocks.publish_jt = True
        time.sleep(0.3)                  # Servo has been publishing for a while (a gate only judges the silence it can see)
        r2, _, _ = H.send(joints_goal(Q_GOAL))
        n_goals = len(H.mocks.jtc_goals)
        H.mocks.reset()
        r3, _, _ = H.send(joints_goal(Q_GOAL))
        print(f"\nB5b real gate: pause refused -> {r1.error_code} ({r1.message}); servo still publishing -> {r2.error_code} ({r2.message}); "
              f"quiet -> {r3.error_code}; JTC goals while refused: {n_goals}")
        assert r1.error_code == R.SERVO_NOT_SILENT and "pause_failed" in r1.message
        assert r2.error_code == R.SERVO_NOT_SILENT and n_goals == 0
        assert r3.success
    finally:
        H.server.gate = old


def test_B11_retract_gets_the_tcp_speed_rest_test(H, kin):
    """RULES A5-P3 amendment 3: only a retract (LINE, length < 0) passes a rest test to the gate; it accepts 1.5 mm/s of wrist motion at
    the TCP and refuses 2.9 mm/s; approach lines and joint goals keep the per-joint limits (None)."""
    q = start_pose(H, kin, 60.0, 0.40)
    H.server.gate.rest_fns.clear()
    H.send(line_goal(0.03))
    H.mocks.q = q.copy()
    time.sleep(0.2)
    H.send(line_goal(-0.03))
    H.send(joints_goal(Q_GOAL))
    fns = H.server.gate.rest_fns
    assert len(fns) == 3 and fns[0] is None and fns[2] is None and callable(fns[1])
    H.mocks.q = q.copy()
    time.sleep(0.2)
    lev_w = float(np.linalg.norm(kin.fk(q + np.array([0, 0, 0, 1e-6]))[0] - kin.fk(q - np.array([0, 0, 0, 1e-6]))[0]) / 2e-6)
    slow = {"lift_joint": 0.0, "shoulder_joint": 0.0, "elbow_joint": 0.0, "wrist_pitch_joint": 0.0015 / lev_w}
    fast = dict(slow, wrist_pitch_joint=0.0029 / lev_w)
    print(f"\nB11 wrist lever {lev_w:.3f} m: 1.5 mm/s -> {fns[1](slow)}, 2.9 mm/s -> {fns[1](fast)}")
    assert fns[1](slow) and not fns[1](fast)
    H.server.set_parameters([Parameter("retract_rest_tcp_speed_m_s", value=0.0)])
    try:
        H.server.gate.rest_fns.clear()
        H.send(line_goal(-0.03))
        assert H.server.gate.rest_fns == [None]                  # <= 0 restores the per-joint check
    finally:
        H.server.set_parameters([Parameter("retract_rest_tcp_speed_m_s", value=0.002)])


# ----------------------------------------------------------------------------------------------------------------------- B12 prefetch
def _announce(H, goal):
    """Publish the next transit target on /arm_commander/prefetch (what the BT's LinearRetract does, amendment 6)."""
    if not hasattr(H, "pf_pub"):
        H.pf_pub = H.client_node.create_publisher(MoveArm.Goal, "/arm_commander/prefetch", 10)
        time.sleep(0.5)                                   # discovery
    H.pf_pub.publish(goal)
    time.sleep(0.2)


def _prefetch_on(H, on=True):
    H.server.set_parameters([Parameter("transit_prefetch", value=bool(on))])
    H.server.prefetch_stats.update(started=0, used=0, mismatch=0, failed=0)


def test_B12_prefetched_transit_is_used_and_rechecked(H, kin):
    """CANDIDATE speed-up B (RULES A5-P3 amendment 6): announced target + retract -> the transit uses the prefetched plan (no new MoveGroup
    request at goal time) and its path is collision-checked against the current scene before use."""
    _prefetch_on(H)
    try:
        start_pose(H, kin, 60.0, 0.40)
        _announce(H, joints_goal(Q_GOAL))
        r1, _, _ = H.send(line_goal(-0.03))
        time.sleep(0.3)                                   # the prefetch plan finishes while nothing else runs
        n_mg, n_val = len(H.mocks.mg_requests), H.mocks.val_calls
        r2, _, _ = H.send(joints_goal(Q_GOAL))
        print(f"\nB12 retract {r1.success}; transit {r2.success} '{r2.message}'; MoveGroup requests at goal time "
              f"{len(H.mocks.mg_requests) - n_mg}; validity calls {H.mocks.val_calls - n_val}; stats {H.server.prefetch_stats}")
        assert r1.success and r2.success
        assert "prefetched plan" in r2.message
        assert len(H.mocks.mg_requests) == n_mg                 # no planning at goal time
        assert H.mocks.val_calls > n_val                        # the re-check ran
        assert H.server.prefetch_stats["used"] == 1
    finally:
        _prefetch_on(H, False)


def test_B12b_positive_control_other_target_plans_normally(H, kin):
    _prefetch_on(H)
    try:
        start_pose(H, kin, 60.0, 0.40)
        _announce(H, joints_goal(Q_GOAL))
        H.send(line_goal(-0.03))
        time.sleep(0.3)
        n_mg = len(H.mocks.mg_requests)
        other = Q_GOAL + np.array([0.0, 0.05, 0.0, 0.0])
        r, _, _ = H.send(joints_goal(other))
        assert r.success and "prefetched" not in r.message and len(H.mocks.mg_requests) == n_mg + 1
        assert H.server.prefetch_stats["mismatch"] == 1 and H.server.prefetch_stats["used"] == 0
    finally:
        _prefetch_on(H, False)


def test_B12c_positive_control_failed_recheck_plans_normally(H, kin):
    """The prefetched path collides in the current scene (validity service says no): it is NOT executed; the server plans normally."""
    _prefetch_on(H)
    try:
        start_pose(H, kin, 60.0, 0.40)
        _announce(H, joints_goal(Q_GOAL))
        H.send(line_goal(-0.03))
        time.sleep(0.3)
        H.mocks.valid = False
        n_mg = len(H.mocks.mg_requests)
        r, _, _ = H.send(joints_goal(Q_GOAL))
        assert "prefetched" not in r.message and len(H.mocks.mg_requests) == n_mg + 1
        assert H.server.prefetch_stats["failed"] == 1 and H.server.prefetch_stats["used"] == 0
    finally:
        H.mocks.valid = True
        _prefetch_on(H, False)


def test_B12d_off_by_default_no_prefetch(H, kin):
    _prefetch_on(H, False)
    start_pose(H, kin, 60.0, 0.40)
    _announce(H, joints_goal(Q_GOAL))
    n_mg0 = len(H.mocks.mg_requests)
    H.send(line_goal(-0.03))
    n_mg1 = len(H.mocks.mg_requests)
    r, _, _ = H.send(joints_goal(Q_GOAL))
    assert H.server.prefetch_stats["started"] == 0 and "prefetched" not in r.message and len(H.mocks.mg_requests) == n_mg1 + 1
    assert n_mg1 - n_mg0 <= 1                                  # only the retract line's own Pilz request, if any


def test_B13_leaf_pushes_the_arm_off_its_goal(H):
    """RULES a5_camera_real amendment 15: the command is moved by the measured error until the JOINTS are within the same 2 mm tolerance; never by more than the limit."""
    H.mocks.push = np.array([0.0, -0.012, -0.015, 0.0])
    r, _, _ = H.send(joints_goal(Q_GOAL))
    assert r.success and "position corrections" in r.message and np.abs(H.mocks.q - Q_GOAL)[1] <= 0.00358 and np.abs(H.mocks.q - Q_GOAL)[2] <= 0.00554
    off = np.array(H.mocks.jtc_goals[-1].trajectory.points[-1].positions) - Q_GOAL
    assert np.all(np.abs(off) <= np.array([0.003, 0.03, 0.03, 0.03]) + 1e-9)
    H.mocks.reset(); time.sleep(0.2)          # let the reset pose arrive at the server
    H.mocks.push = np.array([0.0, -0.045, 0.0, 0.0])                      # more than the limit can hold: still a failure, command stays bounded
    r, _, _ = H.send(joints_goal(Q_GOAL))
    assert not r.success and r.error_code == R.EXECUTION_FAILED and max(abs(g.trajectory.points[-1].positions[1] - Q_GOAL[1]) for g in H.mocks.jtc_goals) <= 0.03 + 1e-9
    H.mocks.reset(); time.sleep(0.2)          # let the reset pose arrive at the server
    H.mocks.push = np.array([0.0, -0.2, 0.0, 0.0])                        # something solid in the way: no push at all
    r, _, _ = H.send(joints_goal(Q_GOAL))
    assert not r.success and len(H.mocks.jtc_goals) == 1
