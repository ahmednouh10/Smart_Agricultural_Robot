#!/usr/bin/env python3
"""ROS headless check of teleop_sim.launch.py steering:=linkage (sim time). Phases: settle, straight 0.2 m/s,
left turn, straight, right turn (single-track angle +-DELTA_DEG at 0.2 m/s: w = v tan(delta) / L).
Per turn (steady window): commanded vs true turning radius (ground truth), kingpin angles vs the analytic linkage at the
measured nut position, nut force and the stepper torque it needs (F / (2 pi belt / lead * efficiency)).
Usage: python3 ros_steer_check.py [delta_deg] [out.json]"""
import sys, os, math, json, numpy as np, yaml, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory as share
sys.path.insert(0, os.path.join(share("greenhouse_robot_mujoco"), "scripts"))
from steering_linkage import Linkage, nut_transmission
V = 0.2
DELTA = math.radians(float(sys.argv[1]) if len(sys.argv) > 1 else 15.0)
lk = Linkage(os.path.join(share("greenhouse_robot_mujoco"), "config", "steering_linkage.yaml")); s0 = lk.straight()["s"]
st = yaml.safe_load(open(os.path.join(share("greenhouse_robot_bringup"), "config", "motors.yaml")))["steering"]
K_TR = nut_transmission(st)
WB = yaml.safe_load(open(os.path.join(share("greenhouse_robot_bringup"), "config", "controllers_effort.yaml")))[
    "ackermann_steering_controller"]["ros__parameters"]["wheelbase"]


class C(Node):
    def __init__(self):
        super().__init__("steer_check", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10); self.js = None; self.gt = None; self.rows = []
        self.create_subscription(JointState, "/joint_states", lambda m: setattr(self, "js", m), 50)
        self.create_subscription(Odometry, "/ground_truth", lambda m: setattr(self, "gt", m), 50)

    def t(self): return self.get_clock().now().nanoseconds * 1e-9


rclpy.init(); n = C()
while n.js is None or n.gt is None or n.t() < 3.0: rclpy.spin_once(n, timeout_sec=0.1)
plan = [("straight", 6.0, 0.0), ("left", 16.0, DELTA), ("straight2", 6.0, 0.0), ("right", 16.0, -DELTA), ("stop", 2.0, None)]
res = {}
for name, dur, dl in plan:
    ts = n.t(); rows = []
    while n.t() - ts < dur:
        tw = Twist()
        if dl is not None: tw.linear.x = V; tw.angular.z = V * math.tan(dl) / WB
        n.pub.publish(tw); rclpy.spin_once(n, timeout_sec=0.02)
        j = dict(zip(n.js.name, zip(n.js.position, n.js.velocity, n.js.effort or [0.0] * len(n.js.name))))
        tw_ = n.gt.twist.twist
        nut = j.get("steering_nut_joint", (math.nan,) * 3)              # absent in the kingpin model
        rows.append((n.t() - ts, math.hypot(tw_.linear.x, tw_.linear.y), tw_.angular.z, nut[0], nut[2],
                     j["front_left_steering_joint"][0], j["front_right_steering_joint"][0]))
    R = np.array(rows); w = R[R[:, 0] > dur - 7.0] if dur > 8 else R[R[:, 0] > dur / 2]
    out = dict(true_speed=float(w[:, 1].mean()), yaw_rate=float(w[:, 2].mean()), nut_mm=1e3 * float(w[:, 3].mean()),
               nut_force_N_mean=float(w[:, 4].mean()), nut_force_N_maxabs=float(np.abs(R[:, 4]).max()),
               stepper_torque_Nm_maxabs=float(np.abs(R[:, 4]).max() / (K_TR * st["efficiency"])),
               kingpin_deg=dict(left=math.degrees(w[:, 5].mean()), right=math.degrees(w[:, 6].mean())))
    if dl:
        q = lk.pose(s0 + w[:, 3].mean(), None if dl > 0 else lk.pose(s0)) if np.isfinite(w[:, 3]).all() else None
        Rc = WB / math.tan(abs(dl)); Rt = out["true_speed"] / abs(out["yaw_rate"])
        out.update(commanded_radius_m=Rc, true_radius_m=Rt, radius_error_pct=100 * (Rt - Rc) / Rc,
                   analytic_kingpin_deg_at_nut=dict(left=math.degrees(q["delta"]["left"]), right=math.degrees(q["delta"]["right"])) if q else None,
                   steer_settle_s=float("nan") if q is None else float(R[np.argmax(np.abs(R[:, 3] - w[:, 3].mean()) < 0.02 * max(abs(w[:, 3].mean()), 1e-4)), 0]))
    res[name] = out; print(name, json.dumps(out, default=float), flush=True)
res["delta_deg"] = math.degrees(DELTA)
if len(sys.argv) > 2: json.dump(res, open(sys.argv[2], "w"), indent=1, default=float)
rclpy.shutdown()
