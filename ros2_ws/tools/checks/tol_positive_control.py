"""Positive control for the per-goal cut tolerance: the same approach is sent (1) with the real cut tolerances and
(2) with a deliberately impossible path tolerance (1e-5 rad / m). (2) MUST abort with PATH_TOLERANCE_VIOLATED (-4);
if it succeeds, the controller ignores per-goal tolerances and the cut gate is not active."""
import sys, os, json, time, threading
sys.path.insert(0, "/home/ahmednouh/Assem6_urdf/ros2_ws/tools/stage_b"); sys.path.insert(0, "/home/ahmednouh/Assem6_urdf/ros2_ws/tools/stage_a")
import common as C, live_demo_b as LB, rclpy
from control_msgs.msg import JointTolerance
CMP = json.load(open(os.path.join(C.WS, "sim_results", "comparison", "compare.json")))
real = LB.cut_tolerances
rclpy.init(); n = LB.DemoB("CHOMP"); threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
while n.q is None: time.sleep(0.1)
n.ac.wait_for_server(); r = CMP["M3d-cal"]["S1"][3]; out = {}
for label, tol in (("real cut tolerances", real),
                   ("impossible 1e-5 path tolerance", lambda: ([JointTolerance(name=j, position=1e-5) for j in C.ARM], real()[1]))):
    LB.cut_tolerances = tol
    n.go(C.HOME); time.sleep(0.8)
    mv = n.run_traj(r["move"]["traj"]); time.sleep(0.5)
    ap = n.run_traj(r["approach"]["traj"], cut=True); out[label] = dict(move=mv, approach=ap)
    print("PC", label, json.dumps(out[label]), flush=True)
ok = out["real cut tolerances"]["approach"] == 0 and out["impossible 1e-5 path tolerance"]["approach"] == -4
print("PCRESULT", "PASS: per-goal tolerance is enforced" if ok else "FAIL: per-goal tolerance NOT shown to be enforced", flush=True); os._exit(0)
