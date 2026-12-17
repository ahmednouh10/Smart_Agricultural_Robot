#!/usr/bin/python3
"""GATE M demo: a few arm goals (all four joints, minimum-jerk, inside the 1.5 rad/s / 2.0 rad/s^2 envelope) and a short drive through the
deployable stack (deployable_sim.launch.py must be running on ROS_DOMAIN_ID=80), with RTF / physics lag / CPU measured per phase.

  ROS_DOMAIN_ID=80 python3 ros2_ws/tools/mujoco_deployable/monitor_demo.py [--monitor] [--png docs/architecture/flow_monitor.png]

--monitor opens the flow_monitor window (needs DISPLAY); --png writes one headless frame in the middle of goal 2 of the arm motion.
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import monitor_util as mu   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--monitor", action="store_true")
ap.add_argument("--png")
ap.add_argument("--no-drive", action="store_true")
ap.add_argument("--out", default="")
args = ap.parse_args()
mu.set_campaign_domain()

import rclpy   # noqa: E402
from control_msgs.action import FollowJointTrajectory   # noqa: E402
from geometry_msgs.msg import Twist   # noqa: E402
from rclpy.action import ActionClient   # noqa: E402
from rclpy.node import Node   # noqa: E402
from sensor_msgs.msg import JointState   # noqa: E402
from std_msgs.msg import Float64MultiArray   # noqa: E402
from trajectory_msgs.msg import JointTrajectoryPoint   # noqa: E402
from builtin_interfaces.msg import Duration   # noqa: E402

ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]


def pids(name):
    out = []
    for p in os.listdir("/proc"):
        if p.isdigit():
            try:
                c = open(f"/proc/{p}/cmdline").read()
                if name in c and "--png" not in c and "monitor_demo" not in c:
                    out.append(int(p))
            except OSError:
                pass
    return out


def cpu_ticks(pid):
    try:
        f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
        return int(f[11]) + int(f[12])
    except OSError:
        return 0


class Demo(Node):
    def __init__(self):
        super().__init__("monitor_demo")
        self.js, self.diag = {}, None
        self.create_subscription(JointState, "/joint_states", lambda m: self.js.update(zip(m.name, m.position)), 10)
        self.create_subscription(Float64MultiArray, "/sim_truth/diag", self._d, 10)
        self.cli = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.lagmax, self.rtfmin, self.n = 0.0, 9.0, 0

    def _d(self, m):
        self.diag = list(m.data)
        self.lagmax = max(self.lagmax, m.data[1]); self.rtfmin = min(self.rtfmin, m.data[0]) if m.data[0] > 0 else self.rtfmin; self.n += 1

    def spin_for(self, s):
        t = time.monotonic() + s
        while time.monotonic() < t:
            rclpy.spin_once(self, timeout_sec=0.02)

    def move(self, dq, T):
        """minimum-jerk move of the four arm joints by dq over T seconds"""
        q0 = [self.js[j] for j in ARM]
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ARM
        N = max(int(T / 0.1), 2)
        for k in range(N + 1):
            s = k / N; p = 10 * s**3 - 15 * s**4 + 6 * s**5; v = (30 * s**2 - 60 * s**3 + 30 * s**4) / T
            pt = JointTrajectoryPoint(); pt.positions = [q0[i] + dq[i] * p for i in range(4)]; pt.velocities = [dq[i] * v for i in range(4)]
            pt.time_from_start = Duration(sec=int(k * T / N), nanosec=int((k * T / N % 1) * 1e9)); g.trajectory.points.append(pt)
        fut = self.cli.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if not gh.accepted:
            return "rejected"
        rf = gh.get_result_async(); rclpy.spin_until_future_complete(self, rf, timeout_sec=T + 5)
        return "error_code %d" % rf.result().result.error_code if rf.done() else "timeout"


def phase(d, name, fn):
    mons = {n: pids(n) for n in ("greenhouse_esp32_sim/flow_monitor", "mujoco_esp32_sim", "ros2_control_node")}
    t0, c0 = time.monotonic(), {n: [cpu_ticks(p) for p in ps] for n, ps in mons.items()}
    d.lagmax, d.rtfmin, d.n = 0.0, 9.0, 0
    res = fn()
    dt = time.monotonic() - t0
    hz = os.sysconf("SC_CLK_TCK")
    cpu = {n: round(sum(cpu_ticks(p) - c for p, c in zip(ps, c0[n])) / hz / dt * 100, 1) for n, ps in mons.items() if ps}
    out = {"phase": name, "seconds": round(dt, 1), "result": res, "rtf_min": round(d.rtfmin, 3), "lag_max_ms": round(d.lagmax, 2), "cpu_pct": cpu, "temp_c": mu.thermal_temp()}
    print(json.dumps(out), flush=True)
    return out


def main():
    rclpy.init()
    d = Demo()
    mon = mu.open_monitor() if args.monitor else None
    png = None
    try:
        d.spin_for(4.0)
        assert d.js and d.diag, "no /joint_states or /sim_truth/diag: is deployable_sim.launch.py running on ROS_DOMAIN_ID=80?"
        assert d.cli.wait_for_server(timeout_sec=10), "arm_controller action server not found"
        results = []

        def arm():
            nonlocal png
            r = []
            for k, (dq, T) in enumerate((([0.03, 0.15, -0.20, 0.10], 2.0), ([-0.03, -0.15, 0.20, -0.10], 2.0), ([0.0, 0.10, 0.10, -0.15], 1.5), ([0.0, -0.10, -0.10, 0.15], 1.5))):
                if k == 0 and args.png and png is None:
                    png = mu.open_monitor(args.png, png_after=3.6)   # frame taken in the middle of goal 2 (needs >= 2 s of rate history)
                r.append(d.move(dq, T)); d.spin_for(0.5)
            return r
        results.append(phase(d, "arm: 4 goals", arm))

        def drive():
            tw = Twist(); tw.linear.x = 0.15; tw.angular.z = 0.1
            t_end = time.monotonic() + 4.0
            while time.monotonic() < t_end:
                d.pub.publish(tw); d.spin_for(0.05)
            tw.linear.x = 0.0; tw.angular.z = 0.0
            for _ in range(20):
                d.pub.publish(tw); d.spin_for(0.05)
            return "4 s at 0.15 m/s, yaw 0.1 rad/s, then stop"
        if not args.no_drive:
            results.append(phase(d, "base: short drive", drive))
        if args.out:
            json.dump(results, open(args.out, "w"), indent=1)
        if png is not None:
            png.wait(timeout=20)
    finally:
        for p in (mon, png):
            if p is not None and p.poll() is None:
                p.terminate()
        d.destroy_node(); rclpy.shutdown()


main()
