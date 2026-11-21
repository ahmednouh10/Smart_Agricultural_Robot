"""ROS headless drive check of teleop_sim.launch.py: settle, then 0.2 m/s straight over the flat and up the 5 deg ramp
(sim-time). Reports slip, axle torque and rear loads on the flat and on the ramp. Usage: python3 ros_drive_check.py <sim seconds>"""
import math, time, threading, sys, rclpy, numpy as np
from rclpy.node import Node
from geometry_msgs.msg import Twist, WrenchStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
WM, G, R = 1.560, 9.81, 0.103
class C(Node):
    def __init__(self):
        super().__init__("speed_diag", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.gt, self.q, self.v, self.e, self.ft = None, {}, {}, {}, {}
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/ground_truth", lambda m: setattr(self, "gt", m), 10)
        self.create_subscription(JointState, "/joint_states", self.js, 10)
        for w in ("rear_left", "rear_right"):
            self.create_subscription(WrenchStamped, f"/ft/{w}_wheel_joint", lambda m, w=w: self.ft.__setitem__(w, m), 10)
    def js(self, m): self.q = dict(zip(m.name, m.position)); self.v = dict(zip(m.name, m.velocity)); self.e = dict(zip(m.name, m.effort))
    def N(self, w):
        m = self.ft.get(w); a = self.q.get(f"{w}_wheel_joint", 0.0)
        return WM * G + (-math.sin(a) * m.wrench.force.x + math.cos(a) * m.wrench.force.z) if m else float("nan")
rclpy.init(); n = C(); threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
while n.gt is None or len(n.ft) < 2: time.sleep(0.2)
simt = lambda: n.get_clock().now().nanoseconds * 1e-9
w0, s0 = time.time(), simt()
while simt() - s0 < 3.0: time.sleep(0.05)                      # 3 s of SIM time to settle
print("real-time factor while settling: %.2f" % ((simt() - s0) / (time.time() - w0)))
rest = []
for _ in range(20): rest.append((n.N("rear_left"), n.N("rear_right"))); time.sleep(0.05)
print("at rest N_rear L/R mean: %.1f / %.1f N" % tuple(np.mean(rest, axis=0)))
tw = Twist(); tw.linear.x = 0.2; t1 = simt(); rows = []
while simt() - t1 < float(sys.argv[1]):
    n.pub.publish(tw); time.sleep(0.05)
    w = 0.5 * (n.v.get("rear_left_wheel_joint", 0) + n.v.get("rear_right_wheel_joint", 0)); vx = n.gt.twist.twist.linear.x
    rows.append((vx, w * R, n.e.get("rear_left_wheel_joint", 0) + n.e.get("rear_right_wheel_joint", 0), n.N("rear_left") + n.N("rear_right"), n.gt.pose.pose.position.x))
A = np.array(rows); flat = A[(A[:, 4] > 0.6) & (A[:, 4] < 2.6)]; ramp = A[(A[:, 4] > 4.5) & (A[:, 4] < 9.5)]
for lab, r in (("flat (x 0.6-2.6 m)", flat), ("5 deg ramp (x 4.5-9.5 m)", ramp)):
    if len(r) == 0: print(lab, ": not reached"); continue
    print("%s: true v %.3f | wheel v %.3f | slip %.2f %% | axle %.2f N m | N_rear sum %.1f N" % (lab, r[:, 0].mean(), r[:, 1].mean(),
          100 * (1 - r[:, 0].mean() / r[:, 1].mean()), r[:, 2].mean(), r[:, 3].mean()))
print("final x %.2f m" % A[-1, 4])
r = A[-1:]

n.pub.publish(Twist()); import os; os._exit(0)
