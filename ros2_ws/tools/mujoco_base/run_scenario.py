#!/usr/bin/env python3
"""Scripted /cmd_vel scenario against a running teleop_sim.launch.py (sim time), logging every message of
/ground_truth, /odom, /joint_states, /ft/rear_*_wheel_joint and /ackermann_steering_controller/controller_state,
plus the published commands, to a raw .npz (sim_results/mujoco_base/raw/, ignored by git). Analysis: analyse.py.

Scenarios (RULES.md, run matrix):
  drive  speed steps 0.2 / 0.3 m/s forward and reverse, zero-command stops, command-loss stop, 5 deg climb,
         hold on the ramp, hill start
  steer  single-track steps +-5, 10, 15, 20, 30 deg at 0.2 m/s: forward 8 s, stop, reverse on the arc 8 s

Usage (system Python 3.10, workspace sourced, ROS_DOMAIN_ID of the launch):
  python3 run_scenario.py drive|steer <out.npz>"""
import sys, os, math, json, time, threading, subprocess
import numpy as np, yaml, rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist, WrenchStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from control_msgs.msg import SteeringControllerStatus
from ament_index_python.packages import get_package_share_directory as share

ACK = yaml.safe_load(open(os.path.join(share("greenhouse_robot_bringup"), "config", "controllers_effort.yaml")))[
    "ackermann_steering_controller"]["ros__parameters"]
WB = ACK["wheelbase"]
PUB_DT = 0.02          # s of sim time between /cmd_vel messages (50 Hz, like teleop)

# segment = (name, kind, args); kinds: hold (dur, v, delta_deg) | silent (dur) | until_x (v, x_target, timeout)
#           until_v0 (timeout): zero command until the base has stopped
SCENARIOS = {
    "drive": [
        ("settle", "hold", (3.0, 0.0, 0.0)),
        ("rev_room", "hold", (8.0, -0.2, 0.0)),            # reverse to make room on the flat (x 0 -> about -1.5 m)
        ("stop_rev_room", "hold", (3.0, 0.0, 0.0)),
        ("step_fwd_0p2", "hold", (8.0, 0.2, 0.0)),
        ("stop_fwd_0p2", "hold", (4.0, 0.0, 0.0)),
        ("step_rev_0p2", "hold", (8.0, -0.2, 0.0)),
        ("stop_rev_0p2", "hold", (4.0, 0.0, 0.0)),
        ("step_fwd_0p3", "hold", (8.0, 0.3, 0.0)),
        ("stop_fwd_0p3", "hold", (4.0, 0.0, 0.0)),
        ("step_rev_0p3", "hold", (8.0, -0.3, 0.0)),
        ("stop_rev_0p3", "hold", (4.0, 0.0, 0.0)),
        ("cmdloss_run", "hold", (5.0, 0.2, 0.0)),
        ("cmdloss_silent", "silent", (4.0,)),
        ("climb", "until_x", (0.2, 6.0, 60.0)),            # base_link x (rear axle 0.2 m behind); ramp from 3 m
        ("ramp_hold", "hold", (4.0, 0.0, 0.0)),
        ("hill_start", "until_x", (0.2, 9.0, 40.0)),
        ("ramp_stop", "hold", (3.0, 0.0, 0.0)),
    ],
    "steer": [("settle", "hold", (3.0, 0.0, 0.0)), ("rev_room", "hold", (6.0, -0.2, 0.0)), ("stop_rev_room", "hold", (2.0, 0.0, 0.0))]
    + [seg for d in (5, -5, 10, -10, 15, -15, 20, -20, 30, -30) for seg in (
        (f"pre_{d:+d}", "hold", (1.0, 0.2, 0.0)),
        (f"turn_fwd_{d:+d}", "hold", (8.0, 0.2, float(d))),
        (f"stop_a_{d:+d}", "hold", (1.5, 0.0, float(d))),
        (f"turn_rev_{d:+d}", "hold", (8.0, -0.2, float(d))),
        (f"post_{d:+d}", "hold", (1.0, -0.2, 0.0)),
        (f"stop_b_{d:+d}", "hold", (2.0, 0.0, 0.0)))],
}


class Logger(Node):
    def __init__(self):
        super().__init__("mujoco_base_logger", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        q = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.lock = threading.Lock()
        self.gt, self.od, self.js, self.cs, self.cmd = [], [], [], [], []
        self.ft = {"rear_left": [], "rear_right": []}
        self.js_names = None; self.last_gt = None
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/ground_truth", self.on_gt, q)
        self.create_subscription(Odometry, "/odom", self.on_od, q)
        self.create_subscription(JointState, "/joint_states", self.on_js, q)
        self.create_subscription(SteeringControllerStatus, "/ackermann_steering_controller/controller_state", self.on_cs, q)
        for w in self.ft:
            self.create_subscription(WrenchStamped, f"/ft/{w}_wheel_joint", lambda m, w=w: self.on_ft(w, m), q)

    @staticmethod
    def st(h): return h.stamp.sec + 1e-9 * h.stamp.nanosec

    def on_gt(self, m):
        p, o, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        r = (self.st(m.header), p.x, p.y, p.z, o.x, o.y, o.z, o.w, v.x, v.y, v.z, w.x, w.y, w.z)
        self.last_gt = r
        with self.lock: self.gt.append(r)

    def on_od(self, m):
        p, o, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        with self.lock: self.od.append((self.st(m.header), p.x, p.y, o.z, o.w, v.x, v.y, w.z))

    def on_js(self, m):
        if self.js_names is None: self.js_names = list(m.name)
        if list(m.name) != self.js_names: return
        with self.lock: self.js.append((self.st(m.header), *m.position, *m.velocity, *(m.effort or [math.nan] * len(m.name))))

    def on_ft(self, w, m):
        f, t = m.wrench.force, m.wrench.torque
        with self.lock: self.ft[w].append((self.st(m.header), f.x, f.y, f.z, t.x, t.y, t.z))

    def on_cs(self, m):
        pad = lambda a: (list(a) + [math.nan, math.nan])[:2]
        with self.lock: self.cs.append((self.st(m.header), *pad(m.steering_angle_command), *pad(m.steer_positions),
                                        *pad(m.linear_velocity_command)))

    def now(self): return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v, delta_deg):
        tw = Twist(); tw.linear.x = float(v); tw.angular.z = float(v * math.tan(math.radians(delta_deg)) / WB)
        self.pub.publish(tw)
        with self.lock: self.cmd.append((self.now(), tw.linear.x, tw.angular.z, delta_deg))


def run(name, out):
    rclpy.init(); n = Logger(); ex = MultiThreadedExecutor(num_threads=4); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    w0 = time.time()
    while n.last_gt is None or n.js_names is None or n.now() < 1.0:
        if time.time() - w0 > 120: sys.exit("no /ground_truth or /joint_states within 120 s")
        time.sleep(0.1)
    segs = []; wall0, sim0 = time.time(), n.now()
    for sname, kind, a in SCENARIOS[name]:
        ts = n.now(); last = -1e9; dur = a[0] if kind in ("hold", "silent") else a[2]
        while True:
            t = n.now()
            if t - ts >= dur: break
            if kind == "until_x" and n.last_gt[1] >= a[1]: break
            if kind != "silent" and t - last >= PUB_DT:
                v, d = (a[1], a[2]) if kind == "hold" else (a[0], 0.0)
                n.send(v, d); last = t
            time.sleep(0.002)
        segs.append(dict(name=sname, kind=kind, args=list(a), t0=ts, t1=n.now()))
        print(f"{sname}: {ts:.2f} -> {n.now():.2f} s, x {n.last_gt[1]:.3f} m", flush=True)
    n.send(0.0, 0.0)
    rtf = (n.now() - sim0) / (time.time() - wall0)
    with n.lock:
        arr = lambda L: np.array(L, float)
        git = subprocess.run(["git", "-C", os.path.dirname(os.path.abspath(__file__)), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
        meta = dict(scenario=name, js_names=n.js_names, segments=segs, rtf=rtf, git=git, wheelbase=WB,
                    tank=os.environ.get("MJB_TANK", "?"), mjcf=os.environ.get("MJB_MJCF", ""))
        np.savez_compressed(out, gt=arr(n.gt), od=arr(n.od), js=arr(n.js), cs=arr(n.cs), cmd=arr(n.cmd),
                            ft_left=arr(n.ft["rear_left"]), ft_right=arr(n.ft["rear_right"]), meta=json.dumps(meta))
    print(f"saved {out}: gt {len(n.gt)}, js {len(n.js)}, odom {len(n.od)}, ft {len(n.ft['rear_left'])}, cs {len(n.cs)}; "
          f"real-time factor {rtf:.2f}", flush=True)
    os._exit(0)


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2])
