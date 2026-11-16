"""Arm checks in effort mode: (1) step response PNG, (2) static gravity cross-check vs hand calculation from the URDF."""
import sys, time, math, xml.etree.ElementTree as ET, numpy as np, rclpy
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
urdf, out = sys.argv[1], sys.argv[2]
rclpy.init(); n = Node("arm_checks"); log = []
n.create_subscription(JointState, "/joint_states", lambda m: log.append((time.time(), m)), 100)
ac = ActionClient(n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"); ac.wait_for_server(timeout_sec=20)
def spin(t):
    e = time.time() + t
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.01)
def goal(q, t):
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ARM; p = JointTrajectoryPoint()
    p.positions = [float(v) for v in q]; p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t % 1) * 1e9)
    g.trajectory.points = [p]; f = ac.send_goal_async(g)
    while not f.done(): rclpy.spin_once(n, timeout_sec=0.01)
def col(msgs, joint, field):
    i = msgs[0][1].name.index(joint); return np.array([getattr(m, field)[i] for _, m in msgs])

# ---- (1) step response: near-step commands (0.05 s) from home; amplitudes within the motor speed limits
STEP = [0.05, 0.3, -0.3, 0.3]
goal([0.0, 0.0, 0.0, 0.0], 1.0); spin(3.0)
log.clear(); t0 = time.time(); goal(STEP, 0.05); spin(6.0)
T = np.array([t for t, _ in log]) - t0
fig, axs = plt.subplots(2, 2, figsize=(11, 7))
for ax, j, tgt, unit in zip(axs.ravel(), ARM, STEP, ["m", "rad", "rad", "rad"]):
    ax.plot(T, col(log, j, "position"), label="position"); ax.axhline(tgt, color="k", ls="--", lw=0.8, label="target")
    ax2 = ax.twinx(); ax2.plot(T, col(log, j, "effort"), color="tab:red", lw=0.6, alpha=0.6); ax2.set_ylabel("effort", color="tab:red")
    ax.set_title(f"{j} step"); ax.set_xlabel("s"); ax.set_ylabel(unit); ax.grid(lw=0.3)
    p = col(log, j, "position"); ts = T[np.argmax(np.abs(p - tgt) < 0.05 * abs(tgt))] if (np.abs(p - tgt) < 0.05 * abs(tgt)).any() else float("nan")
    print(f"step {j:18s} target {tgt:+.2f}: final {p[-1]:+.4f}, overshoot {100*max(0, (np.max(p) - tgt) / tgt if tgt > 0 else (np.min(p) - tgt) / tgt):.0f} %, 5 % settle {ts:.2f} s")
axs[0, 0].legend(fontsize=8); plt.tight_layout(); plt.savefig(f"{out}/arm_step_response.png", dpi=80)

# ---- (2) static gravity cross-check
r = ET.parse(urdf).getroot()
def inert(link):
    i = r.find(f"link[@name='{link}']/inertial"); return float(i.find("mass").get("value")), np.array([float(v) for v in i.find("origin").get("xyz").split()])
def jxyz(name): return np.array([float(v) for v in r.find(f"joint[@name='{name}']/origin").get("xyz").split()])
m_mov = sum(inert(l)[0] for l in ["lift_link", "arm_link1", "arm_link2", "wrist_link", "right_blade_link", "left_blade_link"])
mw, cw = inert("wrist_link"); parts = [(mw, cw)]
for b in ("right", "left"):
    mb, cb = inert(f"{b}_blade_link"); parts.append((mb, jxyz(f"{b}_blade_joint") + cb))
m_t = sum(m for m, _ in parts); c_t = sum(m * c for m, c in parts) / m_t     # wrist + blades COM, wrist frame
g = 9.81
print(f"\nmoving mass on the lift {m_mov:.3f} kg -> m*g = {m_mov*g:.2f} N; wrist+blades {m_t:.3f} kg, COM in wrist frame {np.round(c_t*1000,1)} mm")
rows = []
for q in ([0.20, 0.0, 0.0, 0.0], [0.30, 0.5, -0.8, 0.5], [0.10, -0.5, 0.6, -0.5]):
    goal(q, 2.0); spin(6.0); log.clear(); spin(2.0)
    F = col(log, "lift_joint", "effort").mean(); tau = col(log, "wrist_pitch_joint", "effort").mean()
    qp = col(log, "wrist_pitch_joint", "position").mean()
    x_h = c_t[0] * math.cos(qp) + c_t[2] * math.sin(qp)            # horizontal lever arm of the wrist load
    tau_hand = -m_t * g * x_h                                         # joint torque that holds it (about +y)
    rows.append((q, F, m_mov * g, tau, tau_hand, qp))
print("| pose (lift, sh, el, pitch) | lift force Gazebo [N] | m·g [N] | error | wrist torque Gazebo [N·m] | m·g·d [N·m] | error |")
print("|---|---|---|---|---|---|---|")
for q, F, Fh, tau, th, qp in rows:
    print(f"| {q} | {F:.2f} | {Fh:.2f} | {100*(F-Fh)/Fh:+.1f} % | {tau:+.4f} | {th:+.4f} (d = {abs(th)/(m_t*g)*1000:.1f} mm) | {100*(tau-th)/th:+.1f} % |")
goal([0.0, 0.0, 0.0, 0.0], 2.0); spin(3.0)
rclpy.shutdown()
