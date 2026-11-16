"""Static wheel normal forces from the wheel-joint FT sensors (wrench in the wheel frame, rotated by the wheel angle)."""
import time, math, numpy as np, rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
W = ["rear_left_wheel_joint", "rear_right_wheel_joint", "front_left_wheel_joint", "front_right_wheel_joint"]
M_WHEEL = {"rear": 1.560, "front": 1.439}
rclpy.init(); n = Node("wheel_ft"); ft = {w: [] for w in W}; q = {}
for w in W: n.create_subscription(WrenchStamped, f"/ft/{w}", lambda m, w=w: ft[w].append(m.wrench.force), 50)
n.create_subscription(JointState, "/joint_states", lambda m: q.update(dict(zip(m.name, m.position))), 50)
e = time.time() + 3
while time.time() < e: rclpy.spin_once(n, timeout_sec=0.01)
g = 9.81; N = {}
for w in W:
    a = q[w]; F = np.array([[f.x, f.y, f.z] for f in ft[w]]).mean(0)
    Fz_parent = -math.sin(a) * F[0] + math.cos(a) * F[2]           # rotate wheel frame -> parent frame (about y)
    N[w] = M_WHEEL[w.split("_")[0]] * g + Fz_parent                # FT = force of the wheel on its parent: N = wheel weight + that load
    print(f"{w:24s} raw F(wheel frame) {np.round(F,2)}  Fz(parent) {Fz_parent:+.2f}  N = {N[w]:.1f} N")
tot = sum(N.values()); front = N[W[2]] + N[W[3]]; rear = N[W[0]] + N[W[1]]
M, X, L = 35.604, 0.167, 0.390
print(f"sum N = {tot:.1f} N vs M*g = {M*g:.1f} N ({100*(tot-M*g)/(M*g):+.1f} %)")
print(f"front {front:.1f} N vs Mg*X/L = {M*g*X/L:.1f} N ({100*(front-M*g*X/L)/(M*g*X/L):+.1f} %); rear {rear:.1f} N vs {M*g*(L-X)/L:.1f} N ({100*(rear-M*g*(L-X)/L)/(M*g*(L-X)/L):+.1f} %)")
print(f"left/right: L {N[W[0]]+N[W[2]]:.1f} N, R {N[W[1]]+N[W[3]]:.1f} N")
rclpy.shutdown()
