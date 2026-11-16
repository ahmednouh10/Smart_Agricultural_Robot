"""Replay M3d-cal's saved trajectories (compare.json) in Gazebo and record the controller's verdict per segment, with the
new tolerances. Expectation: normal targets succeed; near-full-reach approaches may abort (path tolerance)."""
import sys, os, json, time, threading
sys.path.insert(0, "/home/ahmednouh/Assem6_urdf/ros2_ws/tools/stage_b"); sys.path.insert(0, "/home/ahmednouh/Assem6_urdf/ros2_ws/tools/stage_a")
import common as C, live_demo_b as LB, rclpy
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
CMP = json.load(open(os.path.join(C.WS, "sim_results", "comparison", "compare.json")))
CODES = {0: "SUCCESSFUL", -1: "INVALID_GOAL", -2: "INVALID_JOINTS", -3: "OLD_HEADER_TIMESTAMP", -4: "PATH_TOLERANCE_VIOLATED", -5: "GOAL_TOLERANCE_VIOLATED"}
class T(LB.DemoB):
    def send(self, tr):
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = list(C.ARM)
        for t, q, v in zip(tr["T"], tr["Q"], tr["V"]):
            if t <= 1e-6: continue
            p = JointTrajectoryPoint(); p.positions = [float(x) for x in q]; p.velocities = [float(x) for x in v]
            ns = int(round(t * 1e9)); p.time_from_start.sec = ns // 10**9; p.time_from_start.nanosec = ns % 10**9; g.trajectory.points.append(p)
        h = self.wait(self.ac.send_goal_async(g))
        if h is None or not h.accepted: return "REJECTED"
        r = self.wait(h.get_result_async(), timeout=tr["T"][-1] + 30)
        return CODES.get(r.result.error_code, str(r.result.error_code)) + (f" ({r.result.error_string})" if r.result.error_string else "") if r else "NO RESULT"
rclpy.init(); n = T("CHOMP"); threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
while n.q is None: time.sleep(0.1)
n.ac.wait_for_server(); out = {}
for k in [int(x) for x in sys.argv[1].split(",")]:
    r = CMP["M3d-cal"]["S1"][k]; n.go(C.HOME); time.sleep(0.8)
    if not r["move"].get("found"): out[k] = "no plan"; continue
    code = lambda c: CODES.get(c, str(c))
    mv = code(n.run_traj(r["move"]["traj"])); time.sleep(0.5)                       # transit: controller defaults
    ap = code(n.run_traj(r["approach"]["traj"], cut=True)) if r["approach"].get("found") else "no plan"   # per-goal tolerances
    out[k] = dict(move=mv, approach=ap); print("TOL", k, json.dumps(out[k]), flush=True); time.sleep(0.5)
print("TOLDONE", json.dumps(out), flush=True); os._exit(0)
