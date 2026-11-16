import sys, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
rclpy.init(); n = Node("js_probe"); msgs = []
n.create_subscription(JointState, "/joint_states", msgs.append, 50)
t = time.time()
while time.time() - t < float(sys.argv[1] if len(sys.argv) > 1 else 1.0): rclpy.spin_once(n, timeout_sec=0.05)
m = msgs[-1]; N = len(msgs)
import statistics
for i, name in enumerate(m.name):
    effs = [x.effort[i] for x in msgs]
    print(f"  {name:28s} pos={m.position[i]:+.4f} vel={m.velocity[i]:+.4f} effort mean={statistics.mean(effs):+.4f} (n={N})")
rclpy.shutdown()
