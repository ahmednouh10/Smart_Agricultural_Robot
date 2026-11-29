#!/usr/bin/env python3
"""Smoke test of the MoveIt + Pinocchio torque view (Task 4): with moveit_torques.launch.py running, plan and execute N random
valid joint goals through MoveIt's MoveGroup action (what the RViz panel does with 'random valid' + Plan & Execute) and check
that the monitor's torques change during each execution and that the session log gains one verdict row per motion.

    ROS_DOMAIN_ID=81 python3 tools/pinocchio_dynamics/smoke_moveit_torques.py [--n 3] [--seed 7] [--scaling 0.5]
"""
import argparse
import glob
import os
import sys
import time

import numpy as np
import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
LO, HI = np.array([0.0, -1.57, -2.5, -1.57]), np.array([0.42, 1.57, 2.5, 1.57])   # MJCF / URDF joint ranges
LOG_DIR = os.path.expanduser("~/.ros/pinocchio_moveit_sessions")


def fail(msg):
    print(f"smoke FAILED: {msg}", flush=True); rclpy.try_shutdown(); sys.exit(1)


class Smoke(Node):
    def __init__(self):
        super().__init__("smoke_moveit_torques")
        self.move = ActionClient(self, MoveGroup, "/move_action")
        self.valid = self.create_client(GetStateValidity, "/check_state_validity")
        self.efforts = []
        self.create_subscription(JointState, "/pinocchio/joint_torques", lambda m: self.efforts.append(np.array(m.effort)), 50)

    def spin_for(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def is_valid(self, q):
        req = GetStateValidity.Request(); req.group_name = "arm"
        req.robot_state = RobotState(); req.robot_state.joint_state.name = ARM; req.robot_state.joint_state.position = [float(x) for x in q]
        fut = self.valid.call_async(req); rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result() is not None and fut.result().valid

    def plan_execute(self, q, scaling):
        goal = MoveGroup.Goal(); r = goal.request
        r.group_name = "arm"; r.num_planning_attempts = 3; r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = scaling; r.max_acceleration_scaling_factor = scaling
        c = Constraints(); c.joint_constraints = [JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
                                                   for n, v in zip(ARM, q)]
        r.goal_constraints = [c]; goal.planning_options.plan_only = False
        sent = self.move.send_goal_async(goal); rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
        h = sent.result()
        if h is None or not h.accepted:
            return None
        res = h.get_result_async(); t0 = time.time()
        while not res.done() and time.time() - t0 < 60.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        return res.result().result.error_code.val if res.done() else None


def log_rows():
    files = sorted(glob.glob(os.path.join(LOG_DIR, "*.csv")), key=os.path.getmtime)
    if not files:
        return None, 0
    return files[-1], max(0, sum(1 for _ in open(files[-1])) - 1)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--n", type=int, default=3); ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--scaling", type=float, default=0.5)
    ap.add_argument("--expect-rviz", action="store_true", help="also require the launch's RViz node (rviz2_torques) on the graph")
    a = ap.parse_args()
    rclpy.init(); node = Smoke(); rng = np.random.default_rng(a.seed)
    if not node.move.wait_for_server(timeout_sec=60.0):
        fail("MoveGroup action /move_action not available (is moveit_torques.launch.py running?)")
    if not node.valid.wait_for_service(timeout_sec=30.0):
        fail("/check_state_validity not available")
    node.spin_for(3.0)
    if a.expect_rviz and "rviz2_torques" not in node.get_node_names():
        fail(f"RViz node rviz2_torques not running (nodes: {sorted(node.get_node_names())})")
    if not node.efforts:
        fail("no /pinocchio/joint_torques messages (monitor not running?)")
    log0, rows0 = log_rows()
    done = 0
    replanned = 0
    for i in range(a.n):
        for attempt in range(5):                                       # like a user pressing Plan again with a new random goal:
            for _ in range(200):                                       # a valid goal can still give an invalid path (e.g. the arm
                q = rng.uniform(LO, HI)                                # grazing the chassis on the way); planning failures retry,
                if node.is_valid(q):                                   # anything else fails the smoke test
                    break
            else:
                fail("no valid random goal found")
            node.efforts.clear()
            code = node.plan_execute(q, a.scaling)
            if code in (MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.INVALID_MOTION_PLAN):
                replanned += 1; print(f"motion {i + 1}: MoveIt planning failure {code}, new random goal", flush=True); continue
            break
        if code != MoveItErrorCodes.SUCCESS:
            fail(f"motion {i + 1}: MoveIt error code {code}")
        node.spin_for(0.5)
        E = np.array(node.efforts)
        if len(E) < 2 or np.abs(E - E[0]).max() < 1e-6:
            fail(f"motion {i + 1}: monitor torques did not change during execution ({len(E)} messages)")
        done += 1
        print(f"motion {i + 1}: goal {np.round(q, 3).tolist()} executed, {len(E)} torque messages, "
              f"max |torque change| {np.abs(E - E[0]).max():.3g}", flush=True)
    node.spin_for(1.0)
    log1, rows1 = log_rows()
    verdicts = rows1 - (rows0 if log1 == log0 else 0)
    if verdicts < a.n:
        fail(f"session log gained {verdicts} verdict rows, expected {a.n} ({log1})")
    print(f"smoke OK: {done} motions, {verdicts} verdicts, {replanned} planner retries (log {log1})", flush=True)
    node.destroy_node(); rclpy.try_shutdown()


if __name__ == "__main__":
    main()
