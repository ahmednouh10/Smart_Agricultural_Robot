#!/usr/bin/env python3
"""Live Stage A demo: the arm visits IK targets in Gazebo while a window plots, per joint,
command vs actual position and the motor load in % of the motor limit (stepper: % of holding torque, rule 50 %;
servo: % of stall, rule 80 %). The tool error against Gazebo ground truth is shown after each target.
Start the sim first (gui) with the arm_bench world, then:  python3 tools/stage_a/live_demo.py"""
import math, os, sys, threading, time, collections
import numpy as np
import matplotlib; matplotlib.use("TkAgg"); import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.dirname(HERE))
import run_stage_a as S                         # trapezoid, IK, targets, motor data (no sim started on import)
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from trajectory_msgs.msg import JointTrajectoryPoint
from gazebo_msgs.srv import GetEntityState

ARM = list(S.ARM); WIN = 20.0
NAMES = dict(lift_joint="lift [mm]", shoulder_joint="shoulder [deg]", elbow_joint="elbow [deg]", wrist_pitch_joint="wrist pitch [deg]")
SCALE = dict(lift_joint=1e3, shoulder_joint=180 / math.pi, elbow_joint=180 / math.pi, wrist_pitch_joint=180 / math.pi)


def load_pct(j, tau):
    m = S.MOT[j]
    if j == "wrist_pitch_joint": return 100 * abs(tau) / m["torque"]
    if j == "lift_joint": return 100 * abs(tau) * m["lead"] / (2 * math.pi * m["efficiency"]) / m["torque"]
    return 100 * abs(tau) / (m["ratio"] * m["efficiency"]) / m["torque"]


class Demo(Node):
    def __init__(self):
        super().__init__("stage_a_live")
        self.buf = {k: collections.deque(maxlen=4000) for k in ("t", "q", "ref", "load")}
        self.lock = threading.Lock(); self.t0 = None; self.ref = None; self.q = None; self.status = "starting..."
        self.create_subscription(JointState, "/joint_states", self.on_js, 50)
        self.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state", self.on_ref, 50)
        self.create_subscription(JointTrajectoryControllerState, "/arm_controller/state", self.on_ref, 50)
        self.ac = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gs = self.create_client(GetEntityState, "/gazebo/get_entity_state")

    def on_ref(self, m):
        if m.joint_names: self.ref = [m.reference.positions[m.joint_names.index(j)] if m.reference.positions else
                                      m.desired.positions[m.joint_names.index(j)] for j in ARM]

    def on_js(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if self.t0 is None: self.t0 = t
        q = [m.position[m.name.index(j)] for j in ARM]; self.q = np.array(q)
        load = [load_pct(j, m.effort[m.name.index(j)]) if m.effort else 0.0 for j in ARM]
        with self.lock:
            self.buf["t"].append(t - self.t0); self.buf["q"].append(q)
            self.buf["ref"].append(self.ref if self.ref else q); self.buf["load"].append(load)

    def wait(self, fut, timeout=30):
        e = time.time() + timeout
        while not fut.done() and time.time() < e: time.sleep(0.01)
        return fut.result() if fut.done() else None

    def go(self, q1):
        while self.q is None: time.sleep(0.1)
        pts = S.trapezoid(self.q, q1); g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ARM
        for t, q, qd, qdd in pts:
            p = JointTrajectoryPoint(); p.positions = [float(x) for x in q]; p.velocities = [float(x) for x in qd]
            ns = int(round(t * 1e9)); p.time_from_start.sec = ns // 10**9; p.time_from_start.nanosec = ns % 10**9
            g.trajectory.points.append(p)
        h = self.wait(self.ac.send_goal_async(g))
        if h is None or not h.accepted: self.status = "goal rejected"; return
        self.wait(h.get_result_async(), timeout=pts[-1][0] + 30)

    def pose(self, name):
        rq = GetEntityState.Request(); rq.name = name; rq.reference_frame = "world"
        r = self.wait(self.gs.call_async(rq), 5); p, o = r.state.pose.position, r.state.pose.orientation
        x, y, z, w = o.x, o.y, o.z, o.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return np.array([p.x, p.y, p.z]), R

    def tcp_error(self, target):
        pb, Rb = self.pose("greenhouse_robot::base_footprint"); pw, Rw = self.pose("greenhouse_robot::wrist_link")
        bf_bl = np.array([float(v) for v in S._J["base_footprint_joint"].find("origin").get("xyz").split()])
        p = Rb.T @ (pw + Rw @ S.IK.p_t - pb) - bf_bl
        return 1e3 * float(np.linalg.norm(p - np.array(target)))

    def mission(self):
        self.ac.wait_for_server(); self.gs.wait_for_service(timeout_sec=10)
        targets = S.a3_targets(); k = 0
        while rclpy.ok():
            tg = targets[k % len(targets)]; sol = S.IK.best(tg["xyz"], tg["pitch"], branch=tg["branch"], min_sin_phi=0.2)
            self.status = (f"target {k % len(targets) + 1}/{len(targets)}: x {tg['xyz'][0]:.3f}  y {tg['xyz'][1]:.3f}  "
                           f"z {tg['xyz'][2]:.3f} m, pitch {math.degrees(tg['pitch']):.0f}°  (moving)")
            self.go(sol["q"]); time.sleep(2.5)
            e = self.tcp_error(tg["xyz"]) if self.gs.service_is_ready() else float("nan")
            self.status = self.status.replace("(moving)", f"→ tool error {e:.2f} mm (Gazebo ground truth; limit 2 mm)")
            time.sleep(2.0); k += 1


def main():
    rclpy.init(); n = Demo()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    threading.Thread(target=n.mission, daemon=True).start()
    run_window(n, "Stage A live: arm in Gazebo")


def run_window(n, title):
    fig, axs = plt.subplots(2, 4, figsize=(15, 6.5), sharex=True); fig.canvas.manager.set_window_title(title)
    L = []
    for c, j in enumerate(ARM):
        a, b = axs[0, c], axs[1, c]
        lr, = a.plot([], [], color="#0072B2", lw=1.5, label="command"); la, = a.plot([], [], "--", color="#D55E00", lw=1.5, label="Gazebo")
        a.set_title(NAMES[j]); a.grid(alpha=0.3)
        ll, = b.plot([], [], color="#009E73", lw=1.2)
        rule = 80 if j == "wrist_pitch_joint" else 50
        b.axhline(rule, color="#D55E00", ls="--", lw=1, label=f"sizing rule {rule} %"); b.set_ylim(0, 100); b.grid(alpha=0.3)
        b.set_title("servo load [% of stall]" if j == "wrist_pitch_joint" else "motor load [% of holding]"); b.set_xlabel("sim time [s]")
        b.legend(loc="upper right", fontsize=7); L.append((lr, la, ll, a))
    axs[0, 0].legend(loc="upper left", fontsize=7); txt = fig.suptitle("")

    def upd(_):
        with n.lock:
            if not n.buf["t"]: return []
            t = np.array(n.buf["t"]); q = np.array(n.buf["q"]); r = np.array(n.buf["ref"]); ld = np.array(n.buf["load"])
        m = t > t[-1] - WIN; t, q, r, ld = t[m], q[m], r[m], ld[m]
        for c, j in enumerate(ARM):
            lr, la, ll, a = L[c]; s = SCALE[j]
            lr.set_data(t, r[:, c] * s); la.set_data(t, q[:, c] * s); ll.set_data(t, ld[:, c])
            lo, hi = min(r[:, c].min(), q[:, c].min()) * s, max(r[:, c].max(), q[:, c].max()) * s; pad = max(1.0, 0.1 * (hi - lo))
            a.set_ylim(lo - pad, hi + pad)
        axs[0, 0].set_xlim(max(0, t[-1] - WIN), max(WIN, t[-1])); txt.set_text(n.status)
        return []
    _anim = FuncAnimation(fig, upd, interval=150, cache_frame_data=False)
    plt.tight_layout(); plt.show()
    print("plot window closed", flush=True); os._exit(0)


if __name__ == "__main__":
    main()
