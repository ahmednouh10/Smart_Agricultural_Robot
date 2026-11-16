#!/usr/bin/env python3
"""Live Stage B replay in Gazebo: the planning scene (beds, stems, neighbouring leaves) is shown as visual-only models, and
the arm replays the Stage B plans for each target: home -> CHOMP path to the pre-cut pose -> Pilz LIN 30 mm approach ->
shear close/open. The same live plot window as Stage A shows command vs actual and motor load.
Start Gazebo (gui) with the arm_bench world first, then:  python3 tools/stage_b/live_demo_b.py [planner, default CHOMP]"""
import json, math, os, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "stage_a"))
import live_demo as L
import common as C
import rclpy
from gazebo_msgs.srv import SpawnEntity
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

COLOURS = dict(bed="0.45 0.30 0.18 1", stem="0.20 0.45 0.15 1", leaf="0.30 0.70 0.25 1")


def cut_tolerances():
    """(path_tolerance, goal_tolerance) lists of control_msgs/JointTolerance for the cut approach, from
    greenhouse_robot_bringup/config/cut_tolerances.yaml (single source; see the derivation there)."""
    import yaml
    from control_msgs.msg import JointTolerance
    cfg = yaml.safe_load(open(os.path.join(C.WS, "src", "greenhouse_robot_bringup", "config", "cut_tolerances.yaml")))["approach"]
    def tl(d): return [JointTolerance(name=j, position=float(d[j])) for j in L.ARM]
    return tl(cfg["path"]), tl(cfg["goal"])


def sdf(o, name):
    kind = o["id"].split("_")[0]; col = COLOURS.get(kind, "0.5 0.5 0.5 1")
    geo = (f"<box><size>{' '.join(str(v) for v in o['size'])}</size></box>" if o["type"] == "box"
           else f"<cylinder><radius>{o['radius']}</radius><length>{o['height']}</length></cylinder>")
    return (f"<?xml version='1.0'?><sdf version='1.6'><model name='{name}'><static>true</static><link name='l'>"
            f"<visual name='v'><geometry>{geo}</geometry><material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>"
            f"</link></model></sdf>")


class DemoB(L.Demo):
    def __init__(self, planner):
        super().__init__(); self.planner = planner
        self.spawn = self.create_client(SpawnEntity, "/spawn_entity")
        self.grip = ActionClient(self, GripperCommand, "/blade_controller/gripper_cmd")
        self.B = json.load(open(os.path.join(C.OUT, "b2_plan.json")))

    def run_traj(self, tr, cut=False):
        """Execute a saved trajectory. cut=True: the straight cut approach, sent with its own path/goal tolerances
        (config/cut_tolerances.yaml); transit moves use the controller defaults. Returns the controller's error_code
        (0 = success, -4 = path tolerance violated, -5 = goal tolerance violated), or None if not accepted/finished."""
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = L.ARM
        for t, q, v, a in zip(tr["T"], tr["Q"], tr["V"], tr["A"]):
            if t <= 1e-6: continue
            p = JointTrajectoryPoint(); p.positions = [float(x) for x in q]; p.velocities = [float(x) for x in v]
            ns = int(round(t * 1e9)); p.time_from_start.sec = ns // 10**9; p.time_from_start.nanosec = ns % 10**9
            g.trajectory.points.append(p)
        if cut:
            g.path_tolerance, g.goal_tolerance = cut_tolerances()
        h = self.wait(self.ac.send_goal_async(g))
        if h is None or not h.accepted: return None
        r = self.wait(h.get_result_async(), timeout=tr["T"][-1] + 30)
        return r.result.error_code if r is not None else None

    def shear(self, pos):
        g = GripperCommand.Goal(); g.command.position = pos; g.command.max_effort = 1.566
        h = self.wait(self.grip.send_goal_async(g), 10)
        if h is not None and h.accepted: self.wait(h.get_result_async(), 5)

    def show_scene(self):
        self.spawn.wait_for_service(timeout_sec=20)
        pb, Rb = self.pose("greenhouse_robot::base_footprint"); yaw = math.atan2(Rb[1, 0], Rb[0, 0])
        for o in self.B["scene"]:
            rq = SpawnEntity.Request(); rq.name = "scene_" + o["id"].replace("+", "p").replace("-", "m"); rq.xml = sdf(o, rq.name)
            p = pb + Rb @ np.array(o["pos"]); rq.initial_pose.position.x, rq.initial_pose.position.y, rq.initial_pose.position.z = p
            qz = o["quat"]; a = 2 * math.atan2(qz[2], qz[3]) + yaw
            rq.initial_pose.orientation.z, rq.initial_pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
            self.wait(self.spawn.call_async(rq), 10)

    def mission(self):
        self.ac.wait_for_server(); self.gs.wait_for_service(timeout_sec=10); self.grip.wait_for_server(timeout_sec=10)
        self.status = "placing the planning scene (beds, stems, leaves) ..."; self.show_scene()
        tg = self.B["targets"]; lin = self.B["LIN"]["kinematics_kdl_pitchlock.yaml"]; plans = self.B["B2"][self.planner]
        idx = [i for i in range(len(tg)) if plans[i]["ok"] and lin[i]["ok"]]; k = 0
        while rclpy.ok():
            i = idx[k % len(idx)]; t = tg[i]; head = f"target {i} ({k % len(idx) + 1}/{len(idx)}), {self.planner}: "
            self.status = head + "going home"; self.go(C.HOME); self.shear(0.1745); time.sleep(0.5)
            self.status = head + f"path to pre-cut pose ({plans[i]['duration']:.1f} s)"; self.run_traj(plans[i]["traj"]); time.sleep(0.5)
            self.status = head + f"Pilz LIN approach, 30 mm ({lin[i]['duration']:.1f} s)"; self.run_traj(lin[i]["traj"], cut=True); time.sleep(1.5)
            e = self.tcp_error(np.array(t["cut"]) - C.BF_BL)
            self.status = head + f"at cut point: tool error {e:.2f} mm (ground truth) - shear closing"; self.shear(0.0); time.sleep(1.0)
            self.shear(0.1745); time.sleep(1.5); k += 1


def main():
    planner = sys.argv[1] if len(sys.argv) > 1 else "CHOMP"
    rclpy.init(); n = DemoB(planner)
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    threading.Thread(target=n.mission, daemon=True).start()
    L.run_window(n, f"Stage B live: {planner} + Pilz LIN in Gazebo")


if __name__ == "__main__":
    main()
