"""Builders for MoveGroup (plan_only) requests and trajectory conversions.

Ports of ros2_ws/tools/comparison/run_compare.py:pose_goal_plan (Pilz LIN request) and tools/stage_b/common.py:Clients.motion_plan
(joint-space goal for ompl_chomp). The commander sends them through the MoveGroup ACTION (/move_action, planning_options.plan_only)
so a cancel can reach the planner; the request content is the same as the tool's /plan_kinematic_path service call.
"""
import math

import numpy as np
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (Constraints, JointConstraint, MotionPlanRequest, MoveItErrorCodes, OrientationConstraint,
                             PositionConstraint, RobotState)
from moveit_msgs.action import MoveGroup
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .kinematics import ARM

EC = MoveItErrorCodes
START_STATE_CODES = {EC.START_STATE_IN_COLLISION, EC.START_STATE_VIOLATES_PATH_CONSTRAINTS, EC.INVALID_ROBOT_STATE}


def rot_to_quat(R):
    """Port of tools/stage_b/common.py:rot_to_quat. Returns (qx, qy, qz, qw)."""
    t = np.trace(R)
    if t > 0:
        s = 0.5 / math.sqrt(t + 1.0)
        return np.array([(R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = np.zeros(4)
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return q


def robot_state(q, names=ARM):
    rs = RobotState()
    rs.joint_state.name = list(names)
    rs.joint_state.position = [float(v) for v in q]
    rs.is_diff = True
    return rs


def _base_request(start_q, pipeline, planner, planning_time, scale=1.0):
    m = MotionPlanRequest()
    m.group_name = "arm"
    m.pipeline_id = pipeline
    m.planner_id = planner
    m.start_state = robot_state(start_q)
    m.num_planning_attempts = 1
    m.allowed_planning_time = float(planning_time)
    m.max_velocity_scaling_factor = scale
    m.max_acceleration_scaling_factor = scale
    return m


def joint_goal_request(start_q, goal_q, pipeline, planner, planning_time, tol=1e-3):
    """Joint-space goal (tools/stage_b/common.py:Clients.motion_plan)."""
    m = _base_request(start_q, pipeline, planner, planning_time)
    c = Constraints()
    for j, v in zip(ARM, goal_q):
        jc = JointConstraint()
        jc.joint_name = j
        jc.position = float(v)
        jc.tolerance_above = jc.tolerance_below = tol
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    m.goal_constraints.append(c)
    return m


def pilz_lin_request(start_q, xyz_bl, R_bl, pipeline, planner, planning_time):
    """Cartesian goal of the TCP in base_link: sphere 0.5 mm + orientation tolerance 0.01 rad (run_compare.pose_goal_plan)."""
    m = _base_request(start_q, pipeline, planner, planning_time)
    c = Constraints()
    pc = PositionConstraint()
    pc.header.frame_id = "base_link"
    pc.link_name = "tcp"
    pc.weight = 1.0
    sp = SolidPrimitive()
    sp.type = SolidPrimitive.SPHERE
    sp.dimensions = [0.0005]
    po = Pose()
    po.position.x, po.position.y, po.position.z = [float(v) for v in xyz_bl]
    po.orientation.w = 1.0
    pc.constraint_region.primitives.append(sp)
    pc.constraint_region.primitive_poses.append(po)
    c.position_constraints.append(pc)
    oc = OrientationConstraint()
    oc.header.frame_id = "base_link"
    oc.link_name = "tcp"
    qx, qy, qz, qw = rot_to_quat(R_bl)
    oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = float(qx), float(qy), float(qz), float(qw)
    oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 0.01
    oc.weight = 1.0
    c.orientation_constraints.append(oc)
    m.goal_constraints.append(c)
    return m


def move_group_goal(request):
    g = MoveGroup.Goal()
    g.request = request
    g.planning_options.plan_only = True
    g.planning_options.planning_scene_diff.is_diff = True
    g.planning_options.planning_scene_diff.robot_state.is_diff = True
    return g


def traj_from_msg(jt, names=ARM):
    """trajectory_msgs/JointTrajectory -> dict(T,Q,V,A) in ARM order (missing velocities/accelerations = 0)."""
    idx = [list(jt.joint_names).index(j) for j in names]
    T = np.array([p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec for p in jt.points])
    Q = np.array([[p.positions[i] for i in idx] for p in jt.points])
    V = np.array([[p.velocities[i] for i in idx] if p.velocities else [0.0] * 4 for p in jt.points])
    A = np.array([[p.accelerations[i] for i in idx] if p.accelerations else [0.0] * 4 for p in jt.points])
    return dict(T=T, Q=Q, V=V, A=A)


def trajectory_msg(tr, names=ARM, keep_start=False):
    """dict(T,Q,V,A) -> JointTrajectory. Points at t <= 1e-6 are dropped, as tools/stage_b/b3_exec.py:traj_points does
    (the controller starts from the measured state), unless keep_start: then it starts from the first point (step 5, smooth_timing.start_at)."""
    jt = JointTrajectory()
    jt.joint_names = list(names)
    for t, q, v, a in zip(tr["T"], tr["Q"], tr["V"], tr["A"]):
        if t <= 1e-6 and not keep_start:
            continue
        p = JointTrajectoryPoint()
        p.positions = [float(x) for x in q]
        p.velocities = [float(x) for x in v]
        p.accelerations = [float(x) for x in a]
        ns = int(round(float(t) * 1e9))
        p.time_from_start.sec = ns // 10 ** 9
        p.time_from_start.nanosec = ns % 10 ** 9
        jt.points.append(p)
    return jt


def thin_states(states, step):
    """Fewest of `states` (consecutive states already <= `step` apart per joint, e.g. dense_states) such that consecutive KEPT states
    are still <= `step` apart per joint; the first and the last state are always kept. Same coverage as checking every state of a finely
    sampled trajectory (live run p3a_try17: a 30 mm DLS line gave ~190 states, one blocking service call each, 0.9 s per stroke)."""
    st = [np.asarray(q, float) for q in states]
    if len(st) <= 2:
        return st
    out = [st[0]]
    for i in range(1, len(st) - 1):
        if np.abs(st[i + 1] - out[-1]).max() > step + 1e-12:
            out.append(st[i])
    out.append(st[-1])
    return out


def dense_states(Q, step=0.02):
    """Joint states to validate between waypoints (port of tools/stage_b/common.py:dense_valid, without the service call):
    at most `step` (rad or m) per joint between two states; the first waypoint is included."""
    out = [np.asarray(Q[0], float)]
    for a, b in zip(Q[:-1], Q[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(1, int(math.ceil(np.abs(b - a).max() / step)))
        for s in np.linspace(0, 1, n + 1)[1:]:
            out.append(a + s * (b - a))
    return out
