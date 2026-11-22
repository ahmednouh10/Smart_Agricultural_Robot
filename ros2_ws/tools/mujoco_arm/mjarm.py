#!/usr/bin/env python3
"""Shared parts of the MuJoCo arm tests (sim_results/mujoco_arm/RULES.md): launch/stop of arm_sim.launch.py in its own
process group, a recorder node (joint states, controller state, base ground truth at 1 kHz into numpy buffers), and
trajectory goals for arm_controller. System Python 3.10 + ROS 2 Humble; ROS_DOMAIN_ID is forced to 64.

Process rule (shared machine, another agent runs base sims): the launch is started with start_new_session=True and is
stopped ONLY by signalling its own process group (os.killpg on the recorded pgid). No pkill / pgrep patterns."""
import json, math, os, signal, subprocess, sys, threading, time
import numpy as np, yaml

os.environ["ROS_DOMAIN_ID"] = "64"
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
for p in (os.path.join(TOOLS, "stage_b"), os.path.join(TOOLS, "stage_a"), TOOLS):
    if p not in sys.path: sys.path.insert(0, p)
# MUJOCO_ARM_OUT: results directory (default sim_results/mujoco_arm); MUJOCO_ARM_GAINS: candidate gains for arm_sim
OUT = os.path.join(WS, "sim_results", os.environ.get("MUJOCO_ARM_OUT", "mujoco_arm")); RAW = os.path.join(OUT, "raw")
GAINS = os.environ.get("MUJOCO_ARM_GAINS", "")
MODEL_DIR = os.path.join(os.path.expanduser("~"), ".ros", "greenhouse_mujoco_arm")
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
CFG = os.path.join(WS, "src", "greenhouse_robot_bringup", "config")
GOAL_TOL = {j: float(yaml.safe_load(open(os.path.join(CFG, "controllers_effort.yaml")))["arm_controller"]["ros__parameters"]
                     ["constraints"][j]["goal"]) for j in ARM}
CUT = yaml.safe_load(open(os.path.join(CFG, "cut_tolerances.yaml")))["approach"]


# ------------------------------------------------------------------ launch / stop (own process group only)
class Sim:
    def __init__(self, tag, tank_fill=0, extra=()):
        os.makedirs(os.path.join(OUT, "logs"), exist_ok=True)
        self.log = os.path.join(OUT, "logs", f"launch_{tag}.log")
        cmd = ["ros2", "launch", "greenhouse_robot_mujoco", "arm_sim.launch.py", "headless:=true",
               f"tank_fill:={tank_fill}", f"out_dir:={MODEL_DIR}", "state_rate:=100", *([f"arm_gains:={GAINS}"] if GAINS else []), *extra]   # RULES amendment A2
        self.p = subprocess.Popen(cmd, stdout=open(self.log, "w"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                  start_new_session=True, env=dict(os.environ, ROS_DOMAIN_ID="64"))
        self.pgid = os.getpgid(self.p.pid)
        print(f"[sim] launched pid {self.p.pid} pgid {self.pgid}, log {self.log}", flush=True)
        for _ in range(60):
            time.sleep(2)
            if self.p.poll() is not None: raise RuntimeError(f"launch exited, see {self.log}")
            out = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True,
                                 env=dict(os.environ, ROS_DOMAIN_ID="64")).stdout
            if out.count("active") >= 2: time.sleep(2); return
        self.stop(); raise RuntimeError("controllers did not come up")

    def stop(self):
        for sig, wait in ((signal.SIGINT, 20), (signal.SIGKILL, 5)):
            try: os.killpg(self.pgid, sig)
            except ProcessLookupError: return
            try: self.p.wait(timeout=wait); time.sleep(1)
            except subprocess.TimeoutExpired: pass
            # anything left in OUR group?
            left = subprocess.run(["ps", "-o", "pid=", "-g", str(self.pgid)], capture_output=True, text=True).stdout.split()
            if not left: return


# ------------------------------------------------------------------ growable numpy buffer
class Buf:
    def __init__(self, width):
        self.a = np.empty((200000, width)); self.n = 0; self.lock = threading.Lock()

    def add(self, row):
        with self.lock:
            if self.n == len(self.a): self.a = np.concatenate([self.a, np.empty_like(self.a)])
            self.a[self.n] = row; self.n += 1

    def get(self):
        with self.lock: return self.a[:self.n].copy()


def stamp(h): return h.stamp.sec + 1e-9 * h.stamp.nanosec


# ------------------------------------------------------------------ recorder + action client
class Rig:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.serialization import deserialize_message
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from control_msgs.msg import JointTrajectoryControllerState
        from control_msgs.action import FollowJointTrajectory
        from rosgraph_msgs.msg import Clock
        self.rclpy = rclpy; self.FJT = FollowJointTrajectory; self._deser = deserialize_message; self._Odom = Odometry
        self._gt_count = 0
        rclpy.init(); self.n = Node("mujoco_arm_rig", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        q = QoSProfile(depth=5000, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.js = Buf(1 + 12); self.cs = Buf(1 + 16); self.gt = Buf(1 + 7); self.clock = 0.0; self._idx = None
        self.n.create_subscription(JointState, "/joint_states", self._js, q)
        self.n.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state", self._cs, q)
        self.n.create_subscription(Odometry, "/ground_truth", self._gt_raw, q, raw=True)   # 1 kHz; every 10th kept
        self.n.create_subscription(Clock, "/clock", self._clk, 10)
        self.ac = ActionClient(self.n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.n); self.lag = []
        threading.Thread(target=self.ex.spin, daemon=True).start()
        assert self.ac.wait_for_server(timeout_sec=30), "arm_controller action server not available"
        while self.js.n < 10 or self.gt.n < 2: time.sleep(0.1)

    def _clk(self, m): self.clock = m.clock.sec + 1e-9 * m.clock.nanosec

    def _js(self, m):
        if self._idx is None: self._idx = [m.name.index(j) for j in ARM]
        i = self._idx
        self.js.add([stamp(m.header), *[m.position[k] for k in i], *[m.velocity[k] for k in i], *[m.effort[k] for k in i]])

    def _cs(self, m):
        r = m.reference; o = m.output
        acc = list(r.accelerations) if len(r.accelerations) == 4 else [math.nan] * 4
        vel = list(r.velocities) if len(r.velocities) == 4 else [math.nan] * 4
        eff = list(o.effort) if len(o.effort) == 4 else [math.nan] * 4
        self.cs.add([stamp(m.header), *r.positions, *vel, *acc, *eff])

    def _gt_raw(self, b):
        self._gt_count += 1
        if self._gt_count % 10: return
        m = self._deser(b, self._Odom); p, o = m.pose.pose.position, m.pose.pose.orientation
        self.gt.add([stamp(m.header), p.x, p.y, p.z, o.w, o.x, o.y, o.z])

    def now(self): return self.clock

    def sleep_until(self, t):
        while self.clock < t: time.sleep(0.002)

    def fresh(self, tol=0.005, timeout_wall=60.0):
        """Wait until the recorded joint states have caught up with the simulation clock (no stale state is used)."""
        w0 = time.time()
        while True:
            with self.js.lock: t_last = self.js.a[self.js.n - 1, 0]
            lag = self.clock - t_last
            if lag <= tol: self.lag.append(lag); return lag
            if time.time() - w0 > timeout_wall: raise RuntimeError(f"recorder lags the sim by {lag:.3f} s")
            time.sleep(0.001)

    def q(self):
        self.fresh()
        with self.js.lock: return self.js.a[self.js.n - 1, 1:5].copy()

    def send(self, pts, path_tol=None, goal_tol=None, extra=1.0, timeout_wall=120.0):
        """pts: list of (t, q, qd|None, qdd|None). Returns dict(code, t_send, t_traj_end, t_result, t_end)."""
        from trajectory_msgs.msg import JointTrajectoryPoint
        from control_msgs.msg import JointTolerance
        g = self.FJT.Goal(); g.trajectory.joint_names = list(ARM)
        for t, q, qd, qdd in pts:
            p = JointTrajectoryPoint(); p.positions = [float(x) for x in q]
            if qd is not None: p.velocities = [float(x) for x in qd]
            if qdd is not None: p.accelerations = [float(x) for x in qdd]
            ns = int(round(t * 1e9)); p.time_from_start.sec = ns // 10**9; p.time_from_start.nanosec = ns % 10**9
            g.trajectory.points.append(p)
        if path_tol: g.path_tolerance = [JointTolerance(name=j, position=float(path_tol[j])) for j in ARM]
        if goal_tol: g.goal_tolerance = [JointTolerance(name=j, position=float(goal_tol[j])) for j in ARM]
        self.fresh(); t_send = self.now(); f = self.ac.send_goal_async(g); w0 = time.time()
        while not f.done():
            time.sleep(0.001)
            if time.time() - w0 > 10: raise RuntimeError("goal not answered")
        h = f.result()
        if not h.accepted: return dict(code=None, accepted=False, t_send=t_send, t_traj_end=t_send, t_result=t_send, t_end=t_send)
        t_acc = self.now(); rf = h.get_result_async(); w0 = time.time()
        while not rf.done():
            time.sleep(0.002)
            if time.time() - w0 > timeout_wall: raise RuntimeError("result timeout")
        res = rf.result().result; t_res = self.now(); T = float(pts[-1][0])
        t_end = max(t_res, t_acc + T) + extra; self.sleep_until(t_end)
        return dict(code=int(res.error_code), error_string=res.error_string, accepted=True, t_send=t_send, t_accept=t_acc,
                    t_traj_end=t_acc + T, t_result=t_res, t_end=t_end)

    def save(self, name, segments, meta):
        os.makedirs(RAW, exist_ok=True); self.fresh()
        meta = dict(meta, recorder_lag_max_s=float(max(self.lag)) if self.lag else None, recorder_lag_checks=len(self.lag))
        np.savez_compressed(os.path.join(RAW, f"{name}.npz"), js=self.js.get(), cs=self.cs.get(), gt=self.gt.get())
        json.dump(dict(meta=meta, segments=segments), open(os.path.join(RAW, f"{name}.json"), "w"), indent=1, default=_js_default)

    def close(self):
        self.ex.shutdown(); self.n.destroy_node(); self.rclpy.shutdown()


def _js_default(o):
    if isinstance(o, np.ndarray): return o.tolist()
    if isinstance(o, (np.floating, np.integer)): return o.item()
    if isinstance(o, np.bool_): return bool(o)
    raise TypeError(type(o))


# ------------------------------------------------------------------ trajectories
def traj_points(tr):
    """Saved MoveIt/analytic trajectory dict (T, Q, V, A) -> points (first point at t = 0 dropped, as exec_compare)."""
    return [(float(t), np.array(q), np.array(v), np.array(a)) for t, q, v, a in zip(tr["T"], tr["Q"], tr["V"], tr["A"]) if t > 1e-6]


def quintic(q0, q1, vmax, amax, dt=0.02):
    """MR §9.2 quintic time scaling; T = shortest within every joint's v/a limits (RULES.md amendment A1)."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float); d = np.abs(q1 - q0)
    T = float(max(np.max(1.875 * d / vmax), np.max(np.sqrt(5.7735 * d / amax))))
    T = math.ceil(T / dt) * dt; pts = []
    for t in np.arange(dt, T + 1e-9, dt):
        u = t / T; s = 10 * u**3 - 15 * u**4 + 6 * u**5; sd = (30 * u**2 - 60 * u**3 + 30 * u**4) / T
        sdd = (60 * u - 180 * u**2 + 120 * u**3) / T**2
        pts.append((float(t), q0 + (q1 - q0) * s, (q1 - q0) * sd, (q1 - q0) * sdd))
    return pts
