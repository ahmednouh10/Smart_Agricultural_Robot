#!/usr/bin/env python3
"""Load the Stage B greenhouse planning scene (beds, stems, neighbouring leaves; frame base_footprint) into MoveIt and show the
same objects in Gazebo as visual-only static models at the robot's current pose. Used by gazebo_moveit.launch.py (scene:=true)."""
import math, os, sys, time, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(TOOLS, "stage_b"))
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SpawnEntity
from live_demo_b import sdf                                   # same visual SDF as the Stage B replay
import common as C


def main():
    objs = json.load(open(os.path.join(C.WS, "sim_results", "stage_b", "b2_plan.json")))["scene"]
    cl = C.Clients()                                           # waits for move_group services
    cl.apply_scene(objs); print(f"MoveIt planning scene: {len(objs)} objects added", flush=True)
    n = cl.n; gt = []
    n.create_subscription(Odometry, "/ground_truth", lambda m: gt.append(m), 10)
    end = time.time() + 20
    while not gt and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
    if not gt: print("no /ground_truth: Gazebo visuals skipped", flush=True); cl.close(); return
    p, o = gt[-1].pose.pose.position, gt[-1].pose.pose.orientation
    yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)); c, s = math.cos(yaw), math.sin(yaw)
    sp = n.create_client(SpawnEntity, "/spawn_entity"); sp.wait_for_service(timeout_sec=20)
    for ob in objs:
        rq = SpawnEntity.Request(); rq.name = "scene_" + ob["id"].replace("+", "p").replace("-", "m"); rq.xml = sdf(ob, rq.name)
        x, y, z = ob["pos"]
        rq.initial_pose.position.x, rq.initial_pose.position.y, rq.initial_pose.position.z = p.x + c * x - s * y, p.y + s * x + c * y, z
        a = 2 * math.atan2(ob["quat"][2], ob["quat"][3]) + yaw
        rq.initial_pose.orientation.z, rq.initial_pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        cl.call(sp, rq, timeout=10)
    print(f"Gazebo: {len(objs)} visual-only scene models spawned", flush=True)
    # ready pose: lift off its bottom end stop. In Gazebo the lift rests a hair below 0 at the stop, which CHOMP rejects as a
    # start state ("Start state violates joint limits"); a stepper lift would not sag. Arm joints otherwise at home.
    from rclpy.action import ActionClient
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    ac = ActionClient(n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
    if ac.wait_for_server(timeout_sec=20):
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(C.ARM); pt = JointTrajectoryPoint()
        pt.positions = [0.10, 0.0, 0.0, 0.0]; pt.velocities = [0.0] * 4; pt.time_from_start.sec = 4; g.trajectory.points = [pt]
        f = ac.send_goal_async(g)
        while not f.done(): rclpy.spin_once(n, timeout_sec=0.05)
        print("arm sent to the ready pose (lift 0.10 m)", flush=True)
    cl.close()


if __name__ == "__main__":
    main()
