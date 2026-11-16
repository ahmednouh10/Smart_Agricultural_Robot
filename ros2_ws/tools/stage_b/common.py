"""Stage B shared code: launching move_group on mock hardware, the greenhouse planning scene, cut targets, ROS clients.
Pass rules: STAGE_B_PLAN.md. No geometry number is typed here: plant layout from params.json, robot geometry from the URDF."""
import json, math, os, signal, subprocess, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); sys.path.insert(0, TOOLS)
from arm_ik import ArmIK, ARM, load_urdf_root

WS = os.path.dirname(TOOLS); OUT = os.path.join(WS, "sim_results", "stage_b"); os.makedirs(OUT, exist_ok=True)
TMP = os.environ.get("STAGE_B_TMP", OUT)
IK = ArmIK(); _J = {j.get("name"): j for j in load_urdf_root().findall("joint")}
BF_BL = np.array([float(v) for v in _J["base_footprint_joint"].find("origin").get("xyz").split()])   # base_link in base_footprint
GH = json.load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "models", "greenhouse", "params.json")))
CROP = json.load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "models", "greenhouse", "meshes", "crop_info.json")))
HOME = np.array([0.2, 0.0, 0.0, 0.0])                                   # SRDF 'home' with the lift at 0.2 m (plan)
PRE = 0.03                                                              # pre-cut stand-off along the blade direction [m] (plan)


# ------------------------------------------------------------------ move_group on mock hardware
def start_moveit(kinematics="kinematics.yaml", pipelines="ompl", tag="mg"):
    log = open(os.path.join(TMP, f"{tag}.log"), "w")
    p = subprocess.Popen(["ros2", "launch", "greenhouse_robot_moveit_config", "mock_moveit.launch.py",
                          f"kinematics:={kinematics}", f"pipelines:={pipelines}"], stdout=log, stderr=subprocess.STDOUT,
                         start_new_session=True)
    for _ in range(90):
        time.sleep(1)
        txt = open(os.path.join(TMP, f"{tag}.log")).read()
        if "You can start planning now" in txt: time.sleep(2); return p, txt
        if p.poll() is not None: break
    stop(p); raise RuntimeError(f"move_group did not start ({tag}); see {tag}.log")


def stop(p):
    for sig in (signal.SIGINT, signal.SIGKILL):
        try: os.killpg(p.pid, sig); p.wait(timeout=15)
        except Exception: pass
    time.sleep(2)


# ------------------------------------------------------------------ geometry helpers
def tcp_bf(q):
    """TCP position (base_footprint) and approach unit vector (TCP z axis)."""
    p, R = IK.fk(q); return p + BF_BL, R[:, 2]


def rot_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = 0.5 / math.sqrt(t + 1.0); return np.array([(R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s])
    i = int(np.argmax(np.diag(R))); j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]); q = np.zeros(4)
    q[i] = 0.25 * s; q[j] = (R[j, i] + R[i, j]) / s; q[k] = (R[k, i] + R[i, k]) / s; q[3] = (R[k, j] - R[j, k]) / s
    return q


# ------------------------------------------------------------------ scene (frame base_footprint, robot at the aisle centre)
def scene_objects(seed=11, n_stems_side=4):
    half = GH["aisle_width"] / 2; line = half + GH["line_from_edge"]; top = CROP["tallest"]; sp = GH["plant_spacing"]
    objs = []
    for s in (+1, -1):
        cy = s * (half + GH["bed_width"] / 2)
        objs.append(dict(id=f"bed_{'L' if s > 0 else 'R'}", type="box", size=[2 * (n_stems_side + 1) * sp, GH["bed_width"], GH["bed_height"]],
                         pos=[0.0, cy, GH["bed_height"] / 2], quat=[0, 0, 0, 1]))
    rng = np.random.default_rng(seed); stems = []
    for s in (+1, -1):
        for k in range(-n_stems_side, n_stems_side + 1):
            x = k * sp + (sp / 2 if s < 0 else 0.0)                     # staggered lines on the two sides
            h = top - GH["bed_height"]; y = s * line; stems.append((x, y))
            objs.append(dict(id=f"stem_{s:+d}_{k:+d}", type="cylinder", radius=0.008, height=h, pos=[x, y, GH["bed_height"] + h / 2], quat=[0, 0, 0, 1]))
            for m in range(3):
                z = rng.uniform(0.35, 0.80); az = -s * math.pi / 2 + rng.uniform(-1, 1) * math.radians(40)
                L = 0.14; c = [x + 0.5 * L * math.cos(az), y + 0.5 * L * math.sin(az), z]
                objs.append(dict(id=f"leaf_{s:+d}_{k:+d}_{m}", type="box", size=[L, 0.06, 0.004], pos=c,
                                 quat=[0, 0, math.sin(az / 2), math.cos(az / 2)]))
    return objs, stems


def cut_targets(stems, n, seed, valid):
    """n cut targets; valid(q) -> bool collision check of a joint state. Returns targets + number of discarded draws."""
    rng = np.random.default_rng(seed); out = []; discarded = 0
    while len(out) < n:
        x, y = stems[rng.integers(len(stems))]; s = 1 if y > 0 else -1
        d = rng.uniform(0.06, 0.12); c = np.array([x + rng.uniform(-0.05, 0.05), y - s * d, rng.uniform(0.40, 0.80)])
        pitch = float(rng.choice([-0.3, 0.0, 0.3]))
        sol = IK.best(c - BF_BL, pitch, seed=HOME, min_sin_phi=0.2)
        if sol is None: discarded += 1; continue
        _, a = tcp_bf(sol["q"]); pre = c - PRE * a
        sp = IK.best(pre - BF_BL, pitch, seed=sol["q"], branch=sol["branch"], min_sin_phi=0.2)
        if sp is None or not valid(sol["q"]) or not valid(sp["q"]): discarded += 1; continue
        out.append(dict(cut=c.tolist(), pre=pre.tolist(), pitch=pitch, q_cut=sol["q"].tolist(), q_pre=sp["q"].tolist(), branch=sol["branch"]))
    return out, discarded


# ------------------------------------------------------------------ ROS clients
class Clients:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from moveit_msgs.srv import GetPositionIK, GetMotionPlan, GetStateValidity, ApplyPlanningScene
        self.rclpy = rclpy
        if not rclpy.ok(): rclpy.init()
        self.n = Node("stage_b")
        self.ik = self.n.create_client(GetPositionIK, "/compute_ik"); self.IKs = GetPositionIK
        self.plan = self.n.create_client(GetMotionPlan, "/plan_kinematic_path"); self.MP = GetMotionPlan
        self.val = self.n.create_client(GetStateValidity, "/check_state_validity"); self.SV = GetStateValidity
        self.aps = self.n.create_client(ApplyPlanningScene, "/apply_planning_scene"); self.APS = ApplyPlanningScene
        for c in (self.ik, self.plan, self.val, self.aps): assert c.wait_for_service(timeout_sec=30), c.srv_name

    def call(self, cli, req, timeout=60.0):
        f = cli.call_async(req); e = time.time() + timeout
        while not f.done() and time.time() < e: self.rclpy.spin_once(self.n, timeout_sec=0.005)
        return f.result()

    def close(self):
        self.n.destroy_node(); self.rclpy.shutdown()

    # ---- messages
    def robot_state(self, q):
        from moveit_msgs.msg import RobotState
        rs = RobotState(); rs.joint_state.name = list(ARM); rs.joint_state.position = [float(v) for v in q]; rs.is_diff = True
        return rs

    def apply_scene(self, objs):
        from moveit_msgs.msg import PlanningScene, CollisionObject
        from shape_msgs.msg import SolidPrimitive
        from geometry_msgs.msg import Pose
        ps = PlanningScene(); ps.is_diff = True
        for o in objs:
            co = CollisionObject(); co.id = o["id"]; co.header.frame_id = "base_footprint"; co.operation = CollisionObject.ADD
            sp = SolidPrimitive()
            if o["type"] == "box": sp.type = SolidPrimitive.BOX; sp.dimensions = [float(v) for v in o["size"]]
            else: sp.type = SolidPrimitive.CYLINDER; sp.dimensions = [float(o["height"]), float(o["radius"])]
            p = Pose(); p.position.x, p.position.y, p.position.z = [float(v) for v in o["pos"]]
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = [float(v) for v in o["quat"]]
            co.primitives.append(sp); co.primitive_poses.append(p); ps.world.collision_objects.append(co)
        rq = self.APS.Request(); rq.scene = ps; assert self.call(self.aps, rq).success

    def valid(self, q):
        rq = self.SV.Request(); rq.robot_state = self.robot_state(q); rq.group_name = "arm"
        return bool(self.call(self.val, rq).valid)

    def compute_ik(self, xyz_bl, R_bl, seed, timeout=0.05):
        rq = self.IKs.Request(); r = rq.ik_request; r.group_name = "arm"; r.robot_state = self.robot_state(seed)
        r.ik_link_name = "tcp"; r.avoid_collisions = False; r.pose_stamped.header.frame_id = "base_link"
        r.pose_stamped.pose.position.x, r.pose_stamped.pose.position.y, r.pose_stamped.pose.position.z = [float(v) for v in xyz_bl]
        qx, qy, qz, qw = rot_to_quat(R_bl); o = r.pose_stamped.pose.orientation; o.x, o.y, o.z, o.w = qx, qy, qz, qw
        r.timeout.nanosec = int(timeout * 1e9)
        t0 = time.perf_counter(); res = self.call(self.ik, rq); dt = time.perf_counter() - t0
        if res is None or res.error_code.val != 1: return None, dt
        js = res.solution.joint_state; return np.array([js.position[js.name.index(j)] for j in ARM]), dt

    def motion_plan(self, start, goal_q, pipeline, planner, t_budget=5.0):
        from moveit_msgs.msg import Constraints, JointConstraint
        rq = self.MP.Request(); m = rq.motion_plan_request
        m.group_name = "arm"; m.pipeline_id = pipeline; m.planner_id = planner; m.start_state = self.robot_state(start)
        m.num_planning_attempts = 1; m.allowed_planning_time = t_budget
        m.max_velocity_scaling_factor = 1.0; m.max_acceleration_scaling_factor = 1.0
        c = Constraints()
        for j, v in zip(ARM, goal_q):
            jc = JointConstraint(); jc.joint_name = j; jc.position = float(v); jc.tolerance_above = jc.tolerance_below = 1e-3; jc.weight = 1.0
            c.joint_constraints.append(jc)
        m.goal_constraints.append(c)
        t0 = time.perf_counter(); res = self.call(self.plan, rq, timeout=t_budget + 30); wall = time.perf_counter() - t0
        r = res.motion_plan_response if res is not None else None
        if r is None or r.error_code.val != 1: return dict(ok=False, code=(r.error_code.val if r else None), wall=wall)
        jt = r.trajectory.joint_trajectory; idx = [jt.joint_names.index(j) for j in ARM]
        T = np.array([p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec for p in jt.points])
        Q = np.array([[p.positions[i] for i in idx] for p in jt.points])
        V = np.array([[p.velocities[i] for i in idx] if p.velocities else [0.0] * 4 for p in jt.points])
        A = np.array([[p.accelerations[i] for i in idx] if p.accelerations else [0.0] * 4 for p in jt.points])
        return dict(ok=True, plan_time=r.planning_time, wall=wall, T=T, Q=Q, V=V, A=A)


# ------------------------------------------------------------------ trajectory metrics
def path_metrics(tr):
    Q, T, A = tr["Q"], tr["T"], tr["A"]
    jlen = float(np.sum(np.linalg.norm(np.diff(Q, axis=0), axis=1))) if len(Q) > 1 else 0.0
    P = np.array([tcp_bf(q)[0] for q in Q]); clen = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))) if len(P) > 1 else 0.0
    dt = np.diff(T); m = dt > 1e-6
    jerk = float(np.abs(np.diff(A, axis=0)[m] / dt[m, None]).max()) if m.any() else 0.0
    return dict(duration=float(T[-1]), joint_len=jlen, tcp_len=clen, peak_acc=float(np.abs(A).max()), peak_jerk=jerk, n_points=int(len(T)))


def dense_valid(C, Q, step=0.02):
    """Re-check a joint path for collisions at <= step (rad or m) per joint between waypoints."""
    for a, b in zip(Q[:-1], Q[1:]):
        n = max(1, int(math.ceil(np.abs(b - a).max() / step)))
        for s in np.linspace(0, 1, n + 1)[1:]:
            if not C.valid(a + s * (b - a)): return False
    return C.valid(Q[0])


def jsonable(x):
    if isinstance(x, dict): return {k: jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)): return [jsonable(v) for v in x]
    if isinstance(x, np.ndarray): return x.tolist()
    if isinstance(x, (np.floating, np.integer)): return x.item()
    if isinstance(x, np.bool_): return bool(x)
    return x
