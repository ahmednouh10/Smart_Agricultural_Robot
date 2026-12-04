#!/usr/bin/env python3
"""Integrated mission in MuJoCo (Track A): the mission flow chart (docs/thesis_sections/figures/mission_flow.png) and the
behavior tree (behavior_tree.png, XML: docs/system_architecture_review.md §4.2), simplified: detection = ground-truth
target list of the aisle manifest, spraying skipped. Pass rules: sim_results/mujoco_integrated/RULES.md.

  python3 tools/mujoco_mission/mission.py --run <name>            # launches the sim itself (own process group)
  python3 tools/mujoco_mission/mission.py --run <name> --no-launch # sim already running (ROS_DOMAIN_ID 67)

Every state transition is logged with sim time (state_log). The executive is a plain sequential implementation of the
chart; each function names the chart box / BT node it implements. System Python 3.10 + ROS 2 Humble.
Process rule (shared machine): the launch runs in its own process group and only that pgid is signalled."""
import argparse, json, math, os, signal, subprocess, sys, threading, time
import numpy as np, yaml

HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
for p in (TOOLS, os.path.join(TOOLS, "mujoco_arm"), os.path.join(TOOLS, "stage_a")):
    if p not in sys.path: sys.path.insert(0, p)
import mjarm                                                      # CUT tolerances, Buf, json helper
from run_stage_a import trapezoid                                 # synchronised trapezoid within the joint limits (MR Ch. 9)
os.environ["ROS_DOMAIN_ID"] = "67"                                # mjarm sets 64 at import: this campaign uses 67
from arm_ik import ArmIK, ARM

OUT = os.path.join(WS, "sim_results", "mujoco_integrated"); RAW = os.path.join(OUT, "raw")
MODEL_DIR = os.path.join(os.path.expanduser("~"), ".ros", "greenhouse_mujoco_mission")
MANIFEST = os.path.join(MODEL_DIR, "robot_mission.aisle.json")   # sidecar of the EXACT model that is loaded
CFG = yaml.safe_load(open(os.path.join(HERE, "mission.yaml")))
VMAX = np.array([0.04, 1.5, 1.5, 2.0]); AMAX = np.array([0.10, 2.0, 2.0, 3.0])   # operating limits (arm_model.MOTION)
STOW = np.array([0.0, 1.4, -2.4, 0.0]); HOME = np.zeros(4)                       # SRDF group states
BLADE_OPEN, BLADE_CLOSED, BLADE_EFF = 0.1745, 0.0, 1.566                         # SRDF open/closed; max_effort (yaml)
CUT_PATH = {j: float(mjarm.CUT["path"][j]) for j in ARM}; CUT_GOAL = {j: float(mjarm.CUT["goal"][j]) for j in ARM}

# ---------------------------------------------------------------- option B (design note section 15, Q6): camera mode
# In camera mode the cut targets come ONLY from /cut_targets (vision_msgs/Detection3DArray in base_footprint: refined cut point, petiole direction,
# confidence, classes; message layout in greenhouse_perception/msgs.py). The manifest keeps only what the robot's map has: area indices and stop poses.
# Every other per-target manifest field is FORBIDDEN in this mode: reading it raises (GuardedManifest), the unit test relies on that.
FORBIDDEN_MANIFEST_KEYS = {"cut_point_world", "precut_point_world", "petiole_base_world", "petiole_dir_world", "approach_dir_world", "jaw_plane_normal_world",
                           "ik_at_stop", "stem_xy_world", "leaflets", "photo_class", "leaf_body", "leaf_free_joint", "weld_eq", "petiole_geom", "petiole_body",
                           "petiole_rise_deg", "petiole_azimuth_deg", "leaf_length", "suggested_order", "stop_error_check", "healthy_leaves", "distractors", "perception"}


class GuardedDict(dict):
    def __getitem__(self, k):
        if k in FORBIDDEN_MANIFEST_KEYS: raise KeyError(f"camera mode: manifest field '{k}' must not be read (targets come from /cut_targets only)")
        return super().__getitem__(k)

    def get(self, k, default=None):
        if k in FORBIDDEN_MANIFEST_KEYS: raise KeyError(f"camera mode: manifest field '{k}' must not be read (targets come from /cut_targets only)")
        return super().get(k, default)


def camera_manifest(man):
    """The map the robot has in camera mode: areas with index and stop pose (sides empty: the targets are found by the camera)."""
    return GuardedDict(world=man.get("world"), areas=[GuardedDict(index=a["index"], stop_pose=a["stop_pose"], sides=GuardedDict(left=[], right=[])) for a in man["areas"]])


class CameraTargets:
    """Subscriber of /cut_targets (base_footprint). targets(window): the newest message received within `window` s of wall time."""
    def __init__(self, node):
        from vision_msgs.msg import Detection3DArray
        self.msg = None; self.t = 0.0; self.lock = threading.Lock()
        node.create_subscription(Detection3DArray, "/cut_targets", self._cb, 10)

    def _cb(self, m):
        with self.lock: self.msg = m; self.t = time.time()

    @staticmethod
    def parse(m):
        """Detection3DArray -> [dict(cut=xyz base_footprint, direction=unit xyz, confidence, classes)] (see greenhouse_perception/msgs.py cut_targets_msg)."""
        out = []
        for d in m.detections:
            q = d.bbox.center.orientation; x, y, z, w = q.x, q.y, q.z, q.w
            direction = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)])        # first column of the rotation: petiole direction
            out.append(dict(id=d.id, cut=np.array([d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z]), direction=direction,
                            confidence=float(d.results[0].hypothesis.score) if d.results else 0.0, classes=[r.hypothesis.class_id for r in d.results[1:]]))
        return out

    def targets(self, window=3.0, wait=0.0):
        t_end = time.time() + wait
        while True:
            with self.lock: m, t = self.msg, self.t
            if m is not None and time.time() - t <= window: return self.parse(m)
            if time.time() >= t_end: return []
            time.sleep(0.05)


# ---------------------------------------------------------------- chart vocabulary and edges (C1 conformance check)
ALLOWED = {
    None: {"OperatorAlign"},
    "OperatorAlign": {"StartRow"}, "StartRow": {"Preflight"}, "Preflight": {"HomeArm", "SafeStop"},
    "HomeArm": {"HoldChassis"},
    "HoldChassis": {"OrientArmToRow"},
    "OrientArmToRow": {"MoveToLevel"}, "MoveToLevel": {"SettlePose"},
    "SettlePose": {"InspectWindow"},
    "InspectWindow": {"MoveToPreCut", "TargetedSpray", "LogWindowResult", "Blacklist"},
    "MoveToPreCut": {"RefineTargetAtStandoff", "Blacklist"},
    "RefineTargetAtStandoff": {"CartesianApproach", "Blacklist"},
    "CartesianApproach": {"ActuateShear", "Blacklist"},
    "ActuateShear": {"RetractToSafe", "Blacklist"},
    "RetractToSafe": {"InspectWindow"}, "Blacklist": {"InspectWindow"},
    "TargetedSpray": {"LogWindowResult"},
    "LogWindowResult": {"StepUp", "SideDone"},
    "StepUp": {"SettlePose"},
    "SideDone": {"OrientArmToRow", "StowArm"},                    # "No, rotate 180 deg" -> other side; both done -> stow
    "StowArm": {"RowEndReached"},
    "RowEndReached": {"DriveSegment", "ReportRow"},
    "DriveSegment": {"HoldChassis"},
    "ReportRow": {"Idle"}, "SafeStop": {"Idle"}, "Idle": set(),
}


def yaw_of(qw, qx, qy, qz): return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def quat_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- launch / stop in its own process group
class Sim:
    def __init__(self, run, headless=True, world="tomato_aisle"):
        os.makedirs(os.path.join(OUT, "logs"), exist_ok=True); os.makedirs(RAW, exist_ok=True)
        self.log = os.path.join(OUT, "logs", f"launch_{run}.log")
        env = dict(os.environ, ROS_DOMAIN_ID="67", LEAF_CUT_RECORD=os.path.join(RAW, run))
        cmd = ["ros2", "launch", "greenhouse_robot_mujoco", "mission_sim.launch.py", f"world:={world}", "initial_keyframe:=stow",
               f"headless:={'true' if headless else 'false'}", f"out_dir:={MODEL_DIR}"]
        self.p = subprocess.Popen(cmd, stdout=open(self.log, "w"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                  start_new_session=True, env=env)
        self.pgid = os.getpgid(self.p.pid); self.wall0 = time.time()
        print(f"[sim] pid {self.p.pid} pgid {self.pgid} log {self.log}", flush=True)
        for _ in range(90):
            time.sleep(2)
            if self.p.poll() is not None: raise RuntimeError(f"launch exited, see {self.log}")
            out = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True, env=env).stdout
            if out.count("active") >= 5: time.sleep(1); return
        self.stop(); raise RuntimeError("controllers did not come up")

    def stop(self):
        for sig, wait in ((signal.SIGINT, 25), (signal.SIGKILL, 5)):
            try: os.killpg(self.pgid, sig)
            except ProcessLookupError: return
            try: self.p.wait(timeout=wait); time.sleep(1)
            except subprocess.TimeoutExpired: pass
            if not subprocess.run(["ps", "-o", "pid=", "-g", str(self.pgid)], capture_output=True, text=True).stdout.split(): return


# ---------------------------------------------------------------- ROS interface
class Robot:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Twist
        from rosgraph_msgs.msg import Clock
        from control_msgs.action import FollowJointTrajectory, GripperCommand
        from mujoco_ros2_control_msgs.msg import FreeJointStateArray
        self.rclpy, self.Twist, self.FJT, self.GC = rclpy, Twist, FollowJointTrajectory, GripperCommand
        from rclpy.serialization import deserialize_message
        self._deser, self._Odom = deserialize_message, Odometry
        rclpy.init()
        self.n = Node("mission_runner", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        q = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.clock = 0.0; self.js_names = None; self.lock = threading.Lock()
        self.js = mjarm.Buf(1 + 5 + 5); self.gt = mjarm.Buf(1 + 7 + 3); self.od = mjarm.Buf(1 + 3); self.cmd = mjarm.Buf(3)
        self.leaf = {}; self._gtn = 0
        self.n.create_subscription(Clock, "/clock", self._clk, 10)
        self.n.create_subscription(JointState, "/joint_states", self._js, q)
        self.n.create_subscription(Odometry, "/ground_truth", self._gt, q, raw=True)
        self.n.create_subscription(Odometry, "/odom", self._od, q)
        self.n.create_subscription(FreeJointStateArray, "/leaf_states", self._leaf, 10)
        self.pub = self.n.create_publisher(Twist, "/cmd_vel", 10)
        self.arm = ActionClient(self.n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.blade = ActionClient(self.n, GripperCommand, "/blade_controller/gripper_cmd")
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.n); self.lag = []
        threading.Thread(target=self.ex.spin, daemon=True).start()
        assert self.arm.wait_for_server(timeout_sec=30) and self.blade.wait_for_server(timeout_sec=30)
        self.v_cmd = (0.0, 0.0); self._run = True
        threading.Thread(target=self._cmd_loop, daemon=True).start()
        w0 = time.time()
        while self.js.n < 5 or self.gt.n < 5:
            time.sleep(0.05)
            if time.time() - w0 > 30: raise RuntimeError("no joint_states / ground_truth")

    # -- callbacks
    def _clk(self, m): self.clock = m.clock.sec + 1e-9 * m.clock.nanosec; self._clk_wall = time.time()

    def alive(self):
        """SystemHealthy stand-in: the simulation clock must advance (stale clock -> SafeStop)."""
        if time.time() - getattr(self, "_clk_wall", time.time()) > 10.0: raise RuntimeError("sim clock stalled > 10 s wall")

    def _js(self, m):
        if self.js_names is None: self.js_names = [m.name.index(j) for j in list(ARM) + ["right_blade_joint"]]
        i = self.js_names; t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.js.add([t, *[m.position[k] for k in i], *[m.velocity[k] for k in i]])

    def _gt(self, raw):
        self._gtn += 1
        if self._gtn % 10: return                                    # 1 kHz -> 100 Hz
        m = self._deser(raw, self._Odom); p, o, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.gt.add([t, p.x, p.y, p.z, o.w, o.x, o.y, o.z, v.x, v.y, v.z])

    def _od(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        self.od.add([m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, yaw_of(o.w, o.x, o.y, o.z)])

    def _leaf(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        with self.lock:
            for f in m.free_joints:
                self.leaf.setdefault(f.name, []).append((t, f.pose.pose.position.x, f.pose.pose.position.y, f.pose.pose.position.z))

    def _cmd_loop(self):                                             # /cmd_vel at 50 Hz (reference_timeout 0.5 s)
        while self._run:
            v, w = self.v_cmd; tw = self.Twist(); tw.linear.x = float(v); tw.angular.z = float(w)
            self.pub.publish(tw); self.cmd.add([self.clock, v, w]); time.sleep(0.02)

    # -- state access
    def now(self): return self.clock

    def wait(self, dt):
        t1 = self.clock + dt
        while self.clock < t1: time.sleep(0.002); self.alive()

    def fresh(self, buf, tol, timeout_wall=30.0):
        """Wait until the newest sample of buf is within tol of the sim clock (no stale state is used for decisions)."""
        w0 = time.time()
        while True:
            with buf.lock: a = buf.a[buf.n - 1].copy()
            lag = self.clock - a[0]
            self.alive()
            if lag <= tol: self.lag.append(lag); return a
            if time.time() - w0 > timeout_wall: raise RuntimeError(f"state lags the sim clock by {lag:.3f} s")
            time.sleep(0.0005)

    def q(self):
        a = self.fresh(self.js, 0.005); return a[1:5].copy(), float(a[5])

    def base(self):
        a = self.fresh(self.gt, 0.015)
        return dict(t=a[0], p=a[1:4].copy(), quat=a[4:8].copy(), yaw=yaw_of(*a[4:8]), v=float(np.hypot(a[8], a[9])))

    def odom(self):
        a = self.od.a[self.od.n - 1]; return dict(x=a[1], y=a[2], yaw=a[3])

    # -- actions
    def send_arm(self, pts, path_tol=None, goal_tol=None, timeout_wall=180.0):
        from trajectory_msgs.msg import JointTrajectoryPoint
        from control_msgs.msg import JointTolerance
        g = self.FJT.Goal(); g.trajectory.joint_names = list(ARM)
        for t, q, qd, qdd in pts:
            p = JointTrajectoryPoint(); p.positions = [float(x) for x in q]
            p.velocities = [float(x) for x in qd]; p.accelerations = [float(x) for x in qdd]
            ns = int(round(t * 1e9)); p.time_from_start.sec = ns // 10**9; p.time_from_start.nanosec = ns % 10**9
            g.trajectory.points.append(p)
        if path_tol: g.path_tolerance = [JointTolerance(name=j, position=float(path_tol[j])) for j in ARM]
        if goal_tol: g.goal_tolerance = [JointTolerance(name=j, position=float(goal_tol[j])) for j in ARM]
        t0 = self.now(); f = self.arm.send_goal_async(g); w0 = time.time()
        while not f.done():
            time.sleep(0.002)
            if time.time() - w0 > 20: return dict(code=None, error="goal not answered", t_send=t0, t_end=self.now())
        h = f.result()
        if not h.accepted: return dict(code=None, error="rejected", t_send=t0, t_end=self.now())
        rf = h.get_result_async(); w0 = time.time()
        while not rf.done():
            time.sleep(0.002)
            if time.time() - w0 > timeout_wall: return dict(code=None, error="result timeout", t_send=t0, t_end=self.now())
        r = rf.result().result; qf, _ = self.q()
        return dict(code=int(r.error_code), error=r.error_string, t_send=t0, t_end=self.now(), T=float(pts[-1][0]),
                    q_goal=[float(x) for x in pts[-1][1]], q_final=qf.tolist(),
                    err=[float(x) for x in (qf - np.asarray(pts[-1][1]))])

    def blade_async(self, pos):
        g = self.GC.Goal(); g.command.position = float(pos); g.command.max_effort = BLADE_EFF
        return dict(t_send=self.now(), f=self.blade.send_goal_async(g))

    def blade_wait(self, h, timeout_wall=30.0):
        w0 = time.time()
        while not h["f"].done():
            time.sleep(0.002)
            if time.time() - w0 > 10: return dict(ok=False, error="blade goal not answered")
        gh = h["f"].result(); rf = gh.get_result_async()
        while not rf.done():
            time.sleep(0.002)
            if time.time() - w0 > timeout_wall: return dict(ok=False, error="blade result timeout")
        r = rf.result().result
        return dict(ok=True, reached=bool(r.reached_goal), stalled=bool(r.stalled), position=float(r.position),
                    t_send=h["t_send"], t_end=self.now())

    def close(self):
        self.v_cmd = (0.0, 0.0); time.sleep(0.1); self._run = False
        self.ex.shutdown(); self.n.destroy_node(); self.rclpy.shutdown()


# ---------------------------------------------------------------- the mission executive
class Mission:
    def __init__(self, R, man, mode="manifest", source=None):
        """mode 'manifest' (default, unchanged): targets from the manifest. mode 'camera': targets ONLY from `source` (CameraTargets-like, /cut_targets);
        the manifest is replaced by camera_manifest(man) (guarded)."""
        assert mode in ("manifest", "camera"); self.mode, self.source = mode, source
        if mode == "camera": assert source is not None, "camera mode needs a /cut_targets source"; man = camera_manifest(man)
        self.R, self.man = R, man; self.ik = ArmIK(); self.log = []; self.state = None; self.done_cuts = []
        self.areas = []; self.targets = []; self.goals = []; self.windows = []; self.events = []
        self.cmd_hold_violations = 0; self.hold = None
        lv = CFG["levels"]; self.levels = [round(lv["z_start"] + k * lv["z_step"], 6)
                                           for k in range(100) if lv["z_start"] + k * lv["z_step"] <= lv["z_max"] + 1e-9]

    # -- logging
    def enter(self, state, **detail):
        ok = state in ALLOWED.get(self.state, set()) or state == "SafeStop"     # fault path: from any state
        e = dict(t=round(self.R.now(), 4), state=state, prev=self.state, edge_ok=ok, **detail)
        self.log.append(e); self.state = state
        print(f"[{e['t']:8.3f}] {state:24s} {json.dumps(detail, default=float) if detail else ''}{'' if ok else '  <-- NOT A CHART EDGE'}", flush=True)

    # -- base
    def drive_to(self, stop, label):
        """Straight line along the aisle (+x), stop by distance (ground truth), lateral/heading P law on curvature."""
        R, D = self.R, CFG["drive"]; xg, yg, yawg = stop["x"], stop.get("y", 0.0), stop.get("yaw", 0.0)
        v = 0.0; t_prev = R.now(); t0 = t_prev; c, s = math.cos(yawg), math.sin(yawg)
        while True:
            time.sleep(0.01); b = R.base(); t = R.now(); dt = max(t - t_prev, 1e-4); t_prev = t
            dx, dy = xg - b["p"][0], yg - b["p"][1]
            d_along = c * dx + s * dy; e_lat = -(-s * dx + c * dy); e_yaw = wrap(b["yaw"] - yawg)
            if d_along <= D["stop_window"]: break
            v_ref = min(D["v_max"], math.sqrt(2 * D["a_dec"] * max(d_along - D["stop_window"], 0.0)), v + D["a_acc"] * dt)
            v = max(v_ref, D["v_min"])
            kappa = float(np.clip(-(D["k_lat"] * e_lat + D["k_yaw"] * e_yaw), -D["kappa_max"], D["kappa_max"]))
            R.v_cmd = (v, v * kappa)
            if t - t0 > D["timeout_s"]: raise RuntimeError(f"{label}: drive timeout")
        R.v_cmd = (0.0, 0.0)

    def hold_chassis(self):
        """HoldChassis: zero command, wait |v| < hold_v for 300 ms (BT XML: 5 mm/s; 1 mm/s here, RULES amendment A1)."""
        R = self.R; R.v_cmd = (0.0, 0.0); t_ok = None; t0 = R.now()
        while True:
            time.sleep(0.005); b = R.base(); t = R.now()
            if b["v"] < CFG["hold_v"]:
                t_ok = t if t_ok is None else t_ok
                if t - t_ok >= 0.3: break
            else: t_ok = None
            if t - t0 > 15: raise RuntimeError("chassis did not settle")
        return R.base()

    # -- arm helpers
    def move(self, q1, path_tol=None, goal_tol=None):
        q0, _ = self.R.q()
        if np.all(np.abs(np.asarray(q1) - q0) < 1e-4): return dict(code=0, T=0.0, t_send=self.R.now(), t_end=self.R.now(), err=[0.0] * 4)
        pts = trapezoid(q0, q1)
        r = self.R.send_arm(pts, path_tol, goal_tol); self.goals.append(dict(r, kind="joint", state=self.state)); return r

    def line(self, p0, p1, pitch, branch, seed, path_tol=None, goal_tol=None, n=16):
        """Straight TCP line p0 -> p1 (base_link), analytic IK per sample, quintic time scaling on the path parameter,
        duration = the shortest within every joint's speed/acceleration limit."""
        Q = []
        for k in range(n + 1):
            sol = self.ik.best(p0 + (p1 - p0) * k / n, pitch, seed=seed if not Q else Q[-1], branch=branch, min_sin_phi=0.05)
            if sol is None: return None
            Q.append(sol["q"])
        Q = np.array(Q); dQ = np.abs(np.diff(Q, axis=0)).max(axis=0) * n          # max |dq/ds| per joint
        T = max(float(np.max(1.875 * dQ / VMAX)), float(np.max(np.sqrt(5.7735 * dQ / AMAX))), 0.3)
        T = math.ceil(T / 0.02) * 0.02; pts = []
        for t in np.arange(0.02, T + 1e-9, 0.02):
            u = t / T; s = 10 * u**3 - 15 * u**4 + 6 * u**5; sd = (30 * u**2 - 60 * u**3 + 30 * u**4) / T
            sdd = (60 * u - 180 * u**2 + 120 * u**3) / T**2
            x = s * n; k = min(int(x), n - 1); fr = x - k
            q = Q[k] + (Q[k + 1] - Q[k]) * fr; dqds = (Q[k + 1] - Q[k]) * n
            pts.append((float(t), q, dqds * sd, dqds * sdd))
        r = self.R.send_arm(pts, path_tol, goal_tol); self.goals.append(dict(r, kind="line", state=self.state)); return r

    def to_base(self, p_w):
        b = self.hold; Rb = quat_R(*b["quat"]); return Rb.T @ (np.asarray(p_w, float) - b["p"])

    def side_safe(self, side, lift):
        """OrientArmToRow / RetractToSafe pose: TCP between the base and the row, blades level, facing the side."""
        S = CFG["safe_pose"]; sg = 1 if side == "left" else -1; x = getattr(self, "safe_x", None) or S["x"]
        z = self.ik.fk(np.array([0.2, 0.0, 0.0, 0.0]))[0][2]                     # solve mid-lift, then set the lift
        sols = [s_ for s_ in self.ik.solve(np.array([x, sg * S["y"], z]), 0.0) if abs(s_["sin_phi"]) >= 0.2]
        sol = max(sols, key=lambda s_: sg * self.ik.fk(s_["q"])[1][1, 2])          # blades facing the side (outward)
        q = sol["q"].copy(); q[0] = lift; return q

    # -- one target (CutLeaf sub-tree)
    def plan_target(self, tg, seed):
        cut = self.to_base(tg["cut_point_world"]); pitch = float(tg["wrist_pitch_rad"])
        ref = np.array(tg["ik_at_stop"]["cut"], float)
        sols = [s for s in self.ik.solve(cut, pitch) if abs(s["sin_phi"]) >= 0.1]
        if not sols: return None, "no IK solution within limits for the cut point (|sin phi| >= 0.1) from the measured stop pose"
        sol = min(sols, key=lambda s: float(np.abs(s["q"] - ref).sum()))
        p, Rt = self.ik.fk(sol["q"]); a = Rt[:, 2]                       # approach = TCP z axis at the cut
        pre = cut - CFG["cut"]["standoff"] * a
        sp = self.ik.best(pre, pitch, branch=sol["branch"], seed=sol["q"], min_sin_phi=0.1)
        if sp is None: return None, "no IK solution for the pre-cut point (same branch)"
        return dict(cut=cut, pre=pre, pitch=pitch, branch=sol["branch"], q_cut=sol["q"], q_pre=sp["q"], approach=a), None

    def base_pt_fp(self, plan):
        """plan['cut'] (base_link frame) -> base_footprint frame (for the comparison with /cut_targets)."""
        return np.asarray(plan["cut"], float) + np.array([0.0, 0.0, 0.2231])

    def leaf_z(self, body):
        with self.R.lock: tr = self.R.leaf.get(body, [])
        return tr[-1][3] if tr else None

    def cut_leaf(self, tg, plan, side, lift_level):
        R = self.R; rec = dict(id=tg["id"], leaf_body=tg["leaf_body"], side=side, area=tg["area"], t_start=R.now())
        z_before = self.leaf_z(tg["leaf_body"]) if tg.get("leaf_body") else None
        # MoveToPreCut (+ OpenShear in parallel, BT XML CutLeaf)
        self.enter("MoveToPreCut", target=tg["id"])
        hb = R.blade_async(BLADE_OPEN); r = self.move(plan["q_pre"]); rb = R.blade_wait(hb)
        rec["precut"] = r
        if r["code"] != 0 or not rb["ok"]: return self.fail(rec, f"pre-cut move failed: {r.get('error')} / {rb}", side, lift_level)
        # RefineTargetAtStandoff (stand-in: ground truth; recompute the cut from the measured base pose)
        if self.mode == "camera":
            self.enter("RefineTargetAtStandoff", target=tg["id"], source="/cut_targets (pre-cut re-look)")
            R.wait(CFG["cut"]["refine_dwell"]); near = [t for t in self.source.targets(wait=1.0) if np.linalg.norm(self.fp_to_world(t["cut"]) - self.fp_to_world(self.base_pt_fp(plan))) < 0.015]
            if near:
                tg2 = self.target_from_camera(max(near, key=lambda t: t["confidence"]), 0); pl2, _ = self.plan_target(tg2, None)
                if pl2 is not None: rec["refined_from_camera_mm"] = 1e3 * float(np.linalg.norm(pl2["cut"] - plan["cut"])); plan = pl2
        else:
            self.enter("RefineTargetAtStandoff", target=tg["id"], source="ground truth (manifest), stand-in for D405 re-detection")
        b = R.base(); drift = float(np.linalg.norm(b["p"][:2] - self.hold["p"][:2]))
        R.wait(CFG["cut"]["refine_dwell"]); rec["base_drift_at_refine_m"] = drift
        # CartesianApproach: 30 mm straight line, cut path + goal tolerances (cut_tolerances.yaml)
        self.enter("CartesianApproach", target=tg["id"], length_m=CFG["cut"]["standoff"])
        r = self.line(plan["pre"], plan["cut"], plan["pitch"], plan["branch"], plan["q_pre"], CUT_PATH, CUT_GOAL)
        rec["approach"] = r
        if r is None or r["code"] != 0: return self.fail(rec, f"approach failed: {None if r is None else r.get('error')}", side, lift_level)
        rec["approach_err_ok"] = bool(all(abs(e) <= CUT_GOAL[j] for e, j in zip(r["err"], ARM)))
        # ActuateShear: close; the GripperActionController keeps pushing after a stall result until the petiole gives
        self.enter("ActuateShear", target=tg["id"])
        t_close = R.now(); hb = R.blade_async(BLADE_CLOSED); rb = R.blade_wait(hb); rec["close_result"] = rb
        t_lim = R.now() + CFG["cut"]["cut_timeout"]; t_through = None
        while R.now() < t_lim:
            _, qb = R.q()
            if qb < 0.02: t_through = R.now(); break                       # jaws closed through the petiole
            time.sleep(0.005)
        rec["t_close_cmd"] = t_close; rec["t_jaws_through"] = t_through
        if t_through is None: return self.fail(rec, "shear did not close through the petiole within cut_timeout", side, lift_level)
        R.wait(CFG["cut"]["after_cut_dwell"])
        # RetractToSafe: straight back to the pre-cut point, then the side safe pose; open the shear after the retract
        self.enter("RetractToSafe", target=tg["id"])
        r = self.line(plan["cut"], plan["pre"], plan["pitch"], plan["branch"], plan["q_cut"]); rec["retract_line"] = r
        hb = R.blade_async(BLADE_OPEN)
        r2 = self.move(self.side_safe(side, plan["q_cut"][0])); rec["retract_safe"] = r2; R.blade_wait(hb)
        z_after = self.leaf_z(tg["leaf_body"]) if tg.get("leaf_body") else None
        rec.update(t_end=R.now(), z_leaf_before=z_before, z_leaf_after=z_after, cycle_s=R.now() - rec["t_start"],
                   result="cut" if (z_before is not None and z_after is not None and z_before - z_after >= 0.10) else "cut_unconfirmed")
        rec["goals_ok"] = bool(all(g is not None and g.get("code") == 0 for g in (rec["precut"], rec["approach"], r, r2)))
        self.targets.append(rec); return rec

    def fail(self, rec, reason, side, lift_level):
        """Blacklist target, log reason, retract to safe pose (chart)."""
        self.enter("Blacklist", target=rec["id"], reason=reason)
        hb = self.R.blade_async(BLADE_OPEN); q, _ = self.R.q()
        self.move(self.side_safe(side, q[0])); self.R.blade_wait(hb)
        rec.update(result="blacklisted", reason=reason, t_end=self.R.now(), cycle_s=self.R.now() - rec["t_start"])
        self.targets.append(rec); return rec

    # -- one side (ProcessRow)
    def fp_to_world(self, p_fp):
        """base_footprint -> world with the measured hold pose (base_link is 0.2231 m above the footprint, URDF base_footprint_joint)."""
        b = self.hold; return b["p"] + quat_R(*b["quat"]) @ (np.asarray(p_fp, float) - np.array([0.0, 0.0, 0.2231]))

    def target_from_camera(self, t, k):
        """A cut target of camera mode (dict of /cut_targets) -> the dict plan_target() needs. No manifest field is used."""
        cw = self.fp_to_world(t["cut"]); q, _ = self.R.q()
        return dict(id=f"cam_{k}", cut_point_world=cw, wrist_pitch_rad=math.radians(CFG["cut"].get("pitch_deg", 60.0)), ik_at_stop=dict(cut=q.tolist()),
                    leaf_body=None, area=None, camera=dict(confidence=t["confidence"], classes=t["classes"]))

    def process_row_camera(self, area, side):
        """Camera mode of ProcessRow: at every window the stack scans (the perception side runs scan -> close-up -> pre-cut re-look and publishes the
        refined cut points on /cut_targets); targets are cut top-down; at the pre-cut standoff the newest message nearest to the plan (<= 15 mm) corrects it."""
        R = self.R; skipped = []; self.enter("OrientArmToRow", side=side.upper()); q, _ = R.q(); self.move(self.side_safe(side, q[0]))
        for k, L in enumerate(self.levels):
            self.enter("MoveToLevel" if k == 0 else "StepUp", level_index=k, lift=L)
            q, _ = R.q(); self.move(self.side_safe(side, L)); self.enter("SettlePose"); R.wait(0.3)
            win = dict(area=area["index"], side=side, level=k, lift=L, t=R.now(), cut=[], blacklisted=[])
            while True:
                self.enter("InspectWindow", level_index=k, source="/cut_targets (camera)"); R.wait(CFG["inspect_dwell"])
                new = [t for t in self.source.targets(wait=2.0) if not any(np.linalg.norm(self.fp_to_world(t["cut"]) - c) < 0.02 for c in self.done_cuts)]
                def lift_of(t):
                    sols = self.ik.solve(self.to_base(self.fp_to_world(t["cut"])), math.radians(CFG["cut"].get("pitch_deg", 60.0)))
                    return min((abs(s_["q"][0] - L) for s_ in sols), default=9.9)
                new = [t for t in new if lift_of(t) <= CFG["window_half"] + 1e-9]
                if not new: break
                t = max(new, key=lambda t: t["cut"][2]); tg = self.target_from_camera(t, len(self.done_cuts)); self.done_cuts.append(self.fp_to_world(t["cut"]))
                pl, why = self.plan_target(tg, None)
                if pl is None:
                    rec = dict(id=tg["id"], side=side, area=area["index"], t_start=R.now()); self.fail(rec, why, side, L); win["blacklisted"].append(tg["id"]); continue
                rec = self.cut_leaf(tg, pl, side, L); (win["cut"] if rec["result"] != "blacklisted" else win["blacklisted"]).append(tg["id"])
            self.enter("LogWindowResult", level_index=k, cut=win["cut"], blacklisted=win["blacklisted"]); self.windows.append(win)
        self.enter("SideDone", side=side.upper()); return skipped

    def process_row(self, area, side):
        if self.mode == "camera": return self.process_row_camera(area, side)
        R = self.R; targets = list(area["sides"][side]); done = set(); skipped = []
        plans = {}
        for tg in targets:
            pl, why = self.plan_target(tg, None)
            if pl is None: skipped.append(dict(id=tg["id"], side=side, area=area["index"], reason=why)); continue
            plans[tg["id"]] = pl
        # a target is actionable in the FIRST window (lowest level) whose band |lift_cut - level| <= window_half sees it
        half = CFG["window_half"]
        lev_of = {i: next((k for k, L in enumerate(self.levels) if abs(pl["q_cut"][0] - L) <= half + 1e-9), None)
                  for i, pl in plans.items()}
        for i in [i for i, k in lev_of.items() if k is None]:
            skipped.append(dict(id=i, side=side, area=area["index"], reason="IK lift outside every inspection window"))
            plans.pop(i)
        order = {tid: n for n, tid in enumerate(area.get("suggested_order", []))}   # top-down inside a window (manifest)
        self.safe_x = float(np.mean([pl["cut"][0] for pl in plans.values()])) if plans else CFG["safe_pose"]["x"]
        self.enter("OrientArmToRow", side=side.upper())
        q, _ = R.q(); self.move(self.side_safe(side, q[0]))
        for k, L in enumerate(self.levels):
            if k == 0:
                self.enter("MoveToLevel", level_index=0, lift=L)
            else:
                self.enter("StepUp", level_index=k, lift=L)
            q, _ = R.q(); q1 = self.side_safe(side, L); self.move(q1)
            self.enter("SettlePose"); R.wait(0.3)
            win = dict(area=area["index"], side=side, level=k, lift=L, t=R.now(), cut=[], blacklisted=[])
            while True:
                self.enter("InspectWindow", level_index=k, source="ground truth (manifest), stand-in for K-frame N-of-M")
                R.wait(CFG["inspect_dwell"])
                todo = sorted([tg for tg in targets if tg["id"] in plans and lev_of[tg["id"]] == k and tg["id"] not in done],
                              key=lambda tg: order.get(tg["id"], 99))
                if not todo: break
                tg = todo[0]; done.add(tg["id"])
                pl, why = self.plan_target(tg, None)                       # re-plan from the measured hold pose
                if pl is None:
                    rec = dict(id=tg["id"], side=side, area=area["index"], t_start=R.now())
                    self.fail(rec, why, side, L); win["blacklisted"].append(tg["id"]); continue
                rec = self.cut_leaf(tg, pl, side, L)
                (win["cut"] if rec["result"] != "blacklisted" else win["blacklisted"]).append(tg["id"])
            if win["cut"]:
                self.enter("TargetedSpray", detail="SKIPPED (no spraying in this test)")
            self.enter("LogWindowResult", level_index=k, cut=win["cut"], blacklisted=win["blacklisted"])
            self.windows.append(win)
        self.enter("SideDone", side=side.upper())
        return skipped

    # -- the row
    def run(self):
        R, man = self.R, self.man; t_start = R.now(); w_start = time.time()
        areas = sorted(man["areas"], key=lambda a: a["index"])
        # sim initialisation, BEFORE the mission (not a chart state): the effort-driven arm sags under gravity until
        # arm_controller is active, so it is returned to the stow keyframe pose (the pose a previous row ended in)
        q, _ = R.q()
        if np.abs(q - STOW).max() > 1e-3:
            r = self.move(STOW); self.events.append(dict(t=R.now(), check="sim_init_restow", err_before=(q - STOW).tolist(), code=r["code"]))
        t_start = R.now(); w_start = time.time()
        self.enter("OperatorAlign", detail="stand-in: scripted drive from the start pose to the area-1 stop pose")
        self.arm_stowed_check("OperatorAlign")
        self.drive_to(areas[0]["stop_pose"], "OperatorAlign")
        self.enter("StartRow"); self.enter("Preflight", result="PASS", checks="5 controllers active, clock running, manifest loaded")
        self.enter("HomeArm", detail="stand-in: sim encoders are absolute (no hard-stop homing); arm moved to stow")
        q, _ = R.q()
        if np.abs(q - STOW).max() > 0.01: self.move(STOW)
        hb = R.blade_async(BLADE_CLOSED); R.blade_wait(hb)
        for i, area in enumerate(areas):
            if i > 0:
                self.enter("DriveSegment", to_area=area["index"], target=area["stop_pose"])
                self.arm_stowed_check("DriveSegment"); t_d = R.now()
                self.drive_to(area["stop_pose"], f"DriveSegment {area['index']}")
                drive_s = R.now() - t_d
            else:
                drive_s = None
            self.enter("HoldChassis", area=area["index"])
            self.hold = self.hold_chassis(); hb_ = self.hold
            sp = area["stop_pose"]; c, s = math.cos(sp.get("yaw", 0.0)), math.sin(sp.get("yaw", 0.0))
            dx, dy = hb_["p"][0] - sp["x"], hb_["p"][1] - sp.get("y", 0.0); od = R.odom()
            A = dict(index=area["index"], t_hold=R.now(), drive_s=drive_s, stop_pose=sp,
                     stop_measured=dict(x=float(hb_["p"][0]), y=float(hb_["p"][1]), yaw=float(hb_["yaw"])),
                     stop_err=dict(along=float(c * dx + s * dy), lateral=float(-s * dx + c * dy),
                                   yaw_deg=math.degrees(wrap(hb_["yaw"] - sp.get("yaw", 0.0)))),
                     odom_at_stop=od, n_cmd_hold=0)
            n_t0 = len(self.targets); i_cmd0 = R.cmd.n
            skipped = self.process_row(area, "left") + self.process_row(area, "right")
            self.enter("StowArm", detail="stow arm, close shear, release chassis hold")
            hb = R.blade_async(BLADE_CLOSED); self.move(STOW); R.blade_wait(hb)
            b = R.base(); cm = R.cmd.get()[i_cmd0:]
            A.update(t_release=R.now(), skipped=skipped, targets=[t["id"] for t in self.targets[n_t0:]],
                     base_drift_mm=1000 * float(np.linalg.norm(b["p"][:2] - hb_["p"][:2])),
                     base_dyaw_deg=math.degrees(wrap(b["yaw"] - hb_["yaw"])),
                     nonzero_cmd_during_hold=int(np.sum(np.abs(cm[:, 1:]) > 1e-9)))
            self.areas.append(A)
            last = i == len(areas) - 1
            self.enter("RowEndReached", result="Yes" if last else "No", station_index=i)
        self.enter("ReportRow"); self.enter("Idle")
        return dict(t_start=t_start, t_end=R.now(), wall_s=time.time() - w_start)

    def arm_stowed_check(self, where):
        q, _ = self.R.q(); err = np.abs(q - STOW)
        tol = np.array([0.002, math.radians(1), math.radians(1), math.radians(1)])
        self.events.append(dict(t=self.R.now(), check="arm_stowed", where=where, ok=bool(np.all(err <= tol)),
                                err=err.tolist()))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--run", required=True); ap.add_argument("--no-launch", action="store_true")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--world", default="tomato_aisle", help="flat = dry run of the flow without plants (with --manifest)")
    ap.add_argument("--manifest", default=MANIFEST, help="default: the sidecar of the generated model")
    ap.add_argument("--targets", choices=["manifest", "camera"], default="manifest", help="manifest (default, unchanged) | camera = cut targets ONLY from /cut_targets (option B, Q6)"); a = ap.parse_args()
    sim = None if a.no_launch else Sim(a.run, headless=not a.gui, world=a.world)
    R = M = None; res = {}; out = {}
    try:
        man = json.load(open(a.manifest)); R = Robot(); M = Mission(R, man, a.targets, CameraTargets(R.n) if a.targets == "camera" else None)
        out = M.run(); out["status"] = "complete"
    except Exception as e:
        import traceback; traceback.print_exc(); out = dict(status="error", error=repr(e))
        if M is not None:
            try: M.enter("SafeStop", reason=repr(e)); R.v_cmd = (0.0, 0.0); M.enter("Idle")
            except Exception: pass
    finally:
        if M is not None:
            res = dict(run=a.run, mission=out, state_log=M.log, areas=M.areas, targets=M.targets, windows=M.windows,
                       goals=M.goals, events=M.events, levels=M.levels, cfg=CFG, manifest=a.manifest,
                       state_lag=dict(max=float(max(R.lag)) if R.lag else None, n=len(R.lag)))
            os.makedirs(RAW, exist_ok=True)
            np.savez_compressed(os.path.join(RAW, f"{a.run}_ros.npz"), js=R.js.get(), gt=R.gt.get(), odom=R.od.get(), cmd=R.cmd.get())
            with R.lock: leaf = {k: np.array(v) for k, v in R.leaf.items()}
            np.savez_compressed(os.path.join(RAW, f"{a.run}_leaves.npz"), **leaf)
            json.dump(res, open(os.path.join(RAW, f"{a.run}_mission.json"), "w"), indent=1, default=mjarm._js_default)
        if R is not None: R.close()
        if sim is not None: sim.stop()
    print("status:", out.get("status"))


if __name__ == "__main__":
    main()
