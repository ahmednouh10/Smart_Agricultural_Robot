#!/usr/bin/env python3
"""Demo drives for the mobile base in worlds/ramp_5deg.world (flat approach x = 0..3 m, 5 deg ramp x = 3..11 m).

  row  : (default, worlds/greenhouse.world) the working pattern: raise the lift to its top, drive down the aisle at 0.2 m/s,
         stop at stations, reach the plant line on the left and on the right at full height, then reverse back to the start
  flat : 0.2 m/s forward to x = 2.3 m, stop, reverse to x = 0.2 m (the row pattern), repeat
  ramp : 0.2 m/s up the real 5 deg ramp until x = 10 m (or 90 s), then stop and report how far it got
  hillstart: like ramp, but stops 4 s on the slope at x = 6.5 m (inspection station) and restarts uphill from rest
  steer: steering sweep 0 -> +20 -> -20 -> 0 deg standing, then the same while rolling at 0.2 m/s, repeat
  e1, e2: paper procedure in worlds/flat_30m.world: 0.2 m/s command for 120.8 s of SIM time (the 24.16 m row), then stop
          and report the distance. e1 = speed loop (wheel 111.25 deg/s); e2 = the launch set drive_input:=torque.

ros2 run greenhouse_robot_bringup base_scenario.py row|flat|ramp|hillstart|steer|e1|e2
"""
import json, math, os, sys, time
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

L = 0.39                                 # wheelbase
BICYCLE_20 = math.radians(17.84)         # bicycle angle that gives 20 deg on the inner wheel (Ackermann, w = 0.28 m)


class Scenario(Node):
    def __init__(self):
        super().__init__("base_scenario")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.x, self.t = 0.0, 0.0
        self.create_subscription(Odometry, "/ground_truth", self.on_gt, 10)

    def on_gt(self, m):
        self.x, self.t = m.pose.pose.position.x, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def send(self, v, w=0.0):
        m = Twist(); m.linear.x = v; m.angular.z = w; self.pub.publish(m)
        rclpy.spin_once(self, timeout_sec=0.05)

    def hold(self, v, secs, w=0.0):
        end = time.time() + secs
        while time.time() < end: self.send(v, w)

    def until(self, v, cond, timeout):
        end = time.time() + timeout
        while time.time() < end and not cond(): self.send(v)
        return cond()

    def arm(self, q, secs):
        """Move the arm to q = [lift, shoulder, elbow, wrist pitch] in secs seconds and wait."""
        if not hasattr(self, "arm_client"):
            self.arm_client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
            self.arm_client.wait_for_server(timeout_sec=20)
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
        pt = JointTrajectoryPoint(); pt.positions = [float(v) for v in q]
        pt.time_from_start.sec = int(secs); pt.time_from_start.nanosec = int((secs % 1) * 1e9); g.trajectory.points.append(pt)
        self.arm_client.send_goal_async(g)
        self.hold(0.0, secs + 0.8)

    def sweep(self, v, steps=80, dt=0.1):
        angles = [20 * i / 20 for i in range(21)] + [20 - 40 * i / 40 for i in range(1, 41)] + [-20 + 20 * i / 20 for i in range(1, 21)]
        for d in angles:
            delta = BICYCLE_20 * d / 20
            # standing: tiny creep speed so the Ackermann controller still commands the steering angle
            speed = v if v > 0 else 0.005
            self.hold(speed, dt, speed * math.tan(delta) / L)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "row"
    rclpy.init(); n = Scenario(); log = n.get_logger().info
    try:
        n.hold(0.0, 2.0)
        if mode == "row":
            P = json.load(open(os.path.join(get_package_share_directory("greenhouse_robot_bringup"), "models", "greenhouse", "params.json")))
            x_end = P["row_x_start"] + P["row_length"] - 1.0             # last station, base_footprint x
            stations = [P["row_x_start"] + 0.25 - 0.144 + 4 * P["plant_spacing"] * k for k in range(20)]   # shoulder beside a plant
            stations = [x for x in stations if x <= x_end]
            top = P["bed_height"] + P["plant_height_max"]
            log(f"row: aisle {P['aisle_width']} m, plant lines {P['aisle_width'] / 2 + P['line_from_edge']:.2f} m each side, plant top {top:.2f} m; "
                f"{len(stations)} stations")
            LIFT = 0.42
            log("row: raising the lift to its top (0.42 m, about 11 s)"); n.arm([LIFT, 0, 0, 0], 11.0)
            for k, xs in enumerate(stations):
                n.until(0.2, lambda: n.x >= xs - 0.05, 60); n.hold(0.0, 1.0)       # 0.05 m = braking distance, v^2 / (2 x 0.4 m/s2)
                log(f"row: station {k + 1}/{len(stations)} at x = {n.x:.2f} m: reach left, then right")
                n.arm([LIFT, 1.5708, 0.0, 0.0], 3.0); n.hold(0.0, 1.0)
                n.arm([LIFT, -1.5708, 0.0, 0.0], 4.5); n.hold(0.0, 1.0)
                n.arm([LIFT, 0.0, 0.0, 0.0], 3.0)
            log("row: end of the row, reversing to the start"); n.until(-0.2, lambda: n.x <= 0.05, 120); n.hold(0.0, 1.0)
            n.arm([0.0, 0, 0, 0], 11.0)
            log(f"row: back at the start, x = {n.x:.2f} m")
            n.hold(0.0, 1e9)
        elif mode == "flat":
            while rclpy.ok():
                log("flat: forward 0.2 m/s"); n.until(0.2, lambda: n.x >= 2.3, 30); n.hold(0.0, 2.0)
                log("flat: reverse to the start (row pattern)"); n.until(-0.2, lambda: n.x <= 0.2, 30); n.hold(0.0, 2.0)
        elif mode in ("ramp", "hillstart"):
            log("ramp: 0.2 m/s up the 5 deg ramp")
            t0 = time.time()
            if mode == "hillstart":                       # inspection stop on the slope, then start from rest uphill
                n.until(0.2, lambda: n.x >= 6.5, 60.0); n.hold(0.0, 4.0)
                x_stop = n.x
                log(f"hillstart: stopped on the slope at x = {x_stop:.2f} m, restarting uphill (start from rest)")
                moved = n.until(0.2, lambda: n.x >= x_stop + 0.5, 20.0)
                if not moved:
                    log(f"hillstart: WHEELS SLIP - only {n.x - x_stop:+.2f} m in 20 s after the restart")
                    n.hold(0.0, 1e9)
            top = n.until(0.2, lambda: n.x >= 10.0, 90.0); n.hold(0.0, 1.0)
            log(f"ramp: {'reached the top' if top else 'did NOT reach the top'} - x = {n.x:.2f} m after {time.time() - t0:.0f} s "
                f"(ramp starts at x = 3 m)")
            n.hold(0.0, 1e9)
        elif mode in ("e1", "e2"):
            x0, t0 = n.x, n.t
            log(f"{mode}: 0.2 m/s command for 120.8 s sim time ({'speed loop' if mode == 'e1' else 'constant rated motor torque'})")
            n.until(0.2, lambda: n.t - t0 >= 120.8, 1e9); n.hold(0.0, 1.0)
            log(f"{mode}: distance {n.x - x0:.2f} m in 120.8 s (row 24.16 m)")
            n.hold(0.0, 1e9)
        elif mode == "steer":
            while rclpy.ok():
                log("steer: sweep standing"); n.sweep(0.0); n.hold(0.0, 2.0)
                log("steer: sweep rolling at 0.2 m/s"); n.sweep(0.2); n.hold(0.0, 1.0)
                n.until(-0.2, lambda: n.x <= 0.2, 30); n.hold(0.0, 2.0)
    except KeyboardInterrupt:
        pass
    finally:
        try: n.hold(0.0, 0.3)
        except Exception: pass


if __name__ == "__main__":
    main()
