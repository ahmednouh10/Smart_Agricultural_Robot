#!/usr/bin/env python3
"""Planning part of the method comparison (COMPARISON_PLAN.md): M1 analytical, M2 MoveIt-only, M3 hybrid; scenarios S1 and S2.
Usage: python3 tools/comparison/run_compare.py [M1 M2 M3]"""
import json, math, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(TOOLS, "stage_b")); sys.path.insert(0, os.path.join(TOOLS, "stage_a")); sys.path.insert(0, TOOLS)
import common as C
import run_stage_a as S
import yaml

OUT = os.path.join(C.WS, "sim_results", "comparison"); os.makedirs(OUT, exist_ok=True)
CART = yaml.safe_load(open(os.path.join(C.WS, "src", "greenhouse_robot_moveit_config", "config", "pilz_cartesian_limits.yaml")))["cartesian_limits"]
B2 = json.load(open(os.path.join(C.WS, "sim_results", "stage_b", "b2_plan.json")))
TG = B2["targets"]; SCENE = B2["scene"]


POSE_GOAL = {}


def as_traj(T, Q, V, A): return dict(T=np.asarray(T), Q=np.asarray(Q), V=np.asarray(V), A=np.asarray(A))


# ------------------------------------------------------------------ M1 building blocks
def m1_move(q0, q1):
    pts = S.trapezoid(q0, q1)
    return as_traj([0.0] + [p[0] for p in pts], [q0] + [p[1] for p in pts], [np.zeros(4)] + [p[2] for p in pts], [np.zeros(4)] + [p[3] for p in pts])


def m1_line(q_pre, p_bf, c_bf, pitch, branch, dt=0.01):
    """Cartesian straight line p -> c with closed-form IK; trapezoidal s(t) at the Pilz Cartesian limits."""
    L = float(np.linalg.norm(c_bf - p_bf)); v, a = CART["max_trans_vel"], CART["max_trans_acc"]
    ta = v / a
    if a * ta * ta > L: ta = math.sqrt(L / a); v = a * ta; tc = 0.0
    else: tc = (L - a * ta * ta) / v
    T = 2 * ta + tc; g = np.arange(0, T, dt); ts = np.append(g[g < T - 1e-6], T); Q = []; seed = np.asarray(q_pre)
    for t in ts:
        if t < ta: s = 0.5 * a * t * t
        elif t < ta + tc: s = 0.5 * a * ta * ta + v * (t - ta)
        else: u = T - t; s = L - 0.5 * a * u * u
        x = p_bf + (c_bf - p_bf) * (s / L)
        sol = C.IK.best(x - C.BF_BL, pitch, seed=seed, branch=branch)
        if sol is None: return None
        seed = sol["q"]; Q.append(seed)
    Q = np.array(Q); V = np.gradient(Q, ts, axis=0); V[0] = V[-1] = 0.0; A = np.gradient(V, ts, axis=0)   # s-dot = 0 at both ends
    return as_traj(ts, Q, V, A)


# ------------------------------------------------------------------ evaluation
def line_metrics(Q, p_bf, c_bf, pitch):
    u = (c_bf - p_bf) / np.linalg.norm(c_bf - p_bf); P = np.array([C.tcp_bf(q)[0] for q in Q])
    dev = max(float(np.linalg.norm((x - p_bf) - ((x - p_bf) @ u) * u)) for x in P)
    yaw = [C.IK.tool_yaw(q) for q in Q]
    return dict(line_dev_mm=1e3 * dev, yaw_change_deg=float(np.degrees(max(yaw) - min(yaw))),
                end_pos_err_mm=1e3 * float(np.linalg.norm(P[-1] - c_bf)), end_pitch_err_deg=float(np.degrees(abs(Q[-1][3] - pitch))))


def pack(tr, cl, step=0.02, extra=None):
    if tr is None: return dict(found=False)
    d = dict(found=True, collision_free=C.dense_valid(cl, tr["Q"], step), **C.path_metrics(tr), traj=tr)
    if extra: d.update(extra)
    return d


# ------------------------------------------------------------------ methods
def run_m1(cl):
    s1, s2 = [], []
    for t in TG:
        q_pre, q_cut = np.array(t["q_pre"]), np.array(t["q_cut"]); p, c = np.array(t["pre"]), np.array(t["cut"])
        t0 = time.perf_counter()
        a = C.IK.best(p - C.BF_BL, t["pitch"], seed=C.HOME, branch=t["branch"]); mv = m1_move(C.HOME, a["q"])
        ln = m1_line(a["q"], p, c, t["pitch"], t["branch"]); comp = time.perf_counter() - t0
        r = dict(comp_time=comp, move=pack(mv, cl), approach=pack(ln, cl, 0.005, line_metrics(ln["Q"], p, c, t["pitch"]) if ln else None),
                 q_pre=a["q"].tolist())
        r["repeat_diff"] = 0.0                                                     # deterministic by construction
        s1.append(r)
    for i in range(len(TG) - 1):
        q0, q1 = np.array(s1[i]["q_pre"]), np.array(s1[i + 1]["q_pre"]); s2.append(pack(m1_move(q0, q1), cl))
    return s1, s2


def pose_goal_plan(cl, start, xyz_bl, pipeline, planner, R_bl=None, t_budget=5.0):
    """MoveIt-only goal: TCP position constraint (and orientation if R_bl given); IK done inside MoveIt."""
    from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose
    rq = cl.MP.Request(); m = rq.motion_plan_request
    m.group_name = "arm"; m.pipeline_id = pipeline; m.planner_id = planner; m.start_state = cl.robot_state(start)
    m.num_planning_attempts = 1; m.allowed_planning_time = t_budget; m.max_velocity_scaling_factor = 1.0; m.max_acceleration_scaling_factor = 1.0
    c = Constraints(); pc = PositionConstraint(); pc.header.frame_id = "base_link"; pc.link_name = "tcp"; pc.weight = 1.0
    sp = SolidPrimitive(); sp.type = SolidPrimitive.SPHERE; sp.dimensions = [0.0005]; po = Pose()
    po.position.x, po.position.y, po.position.z = [float(v) for v in xyz_bl]; po.orientation.w = 1.0
    pc.constraint_region.primitives.append(sp); pc.constraint_region.primitive_poses.append(po); c.position_constraints.append(pc)
    if R_bl is not None:
        oc = OrientationConstraint(); oc.header.frame_id = "base_link"; oc.link_name = "tcp"
        qx, qy, qz, qw = C.rot_to_quat(R_bl); oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = qx, qy, qz, qw
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 0.01; oc.weight = 1.0
        c.orientation_constraints.append(oc)
    m.goal_constraints.append(c)
    res = cl.call(cl.plan, rq, timeout=t_budget + 30); r = res.motion_plan_response if res is not None else None
    if r is None or r.error_code.val != 1: return None, (r.error_code.val if r else None)
    jt = r.trajectory.joint_trajectory; idx = [jt.joint_names.index(j) for j in C.ARM]
    T = [p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec for p in jt.points]
    g = lambda f: [[getattr(p, f)[i] for i in idx] if getattr(p, f) else [0.0] * 4 for p in jt.points]
    return as_traj(T, g("positions"), g("velocities"), g("accelerations")), 1


def run_m2(cl):
    s1, s2 = [], []
    t = TG[0]; tr, code = pose_goal_plan(cl, C.HOME, np.array(t["pre"]) - C.BF_BL, "ompl_chomp", "RRTConnectkConfigDefault")
    POSE_GOAL["ompl_chomp position goal"] = dict(ok=tr is not None, code=code)
    for t in TG:
        p, c = np.array(t["pre"]), np.array(t["cut"]); t0 = time.perf_counter()
        # CHOMP (also as OMPL post-processor) rejects pose/position goals ("Only joint-space goals are supported"), so the
        # MoveIt-only workflow asks MoveIt's own numerical IK (KDL via /compute_ik, position-only) for the joint goal.
        q_goal, t_ik = cl.compute_ik(p - C.BF_BL, np.eye(3), C.HOME)
        mv = None; code = "IK failed"
        if q_goal is not None:
            pl = cl.motion_plan(C.HOME, q_goal, "ompl_chomp", "RRTConnectkConfigDefault"); code = pl.get("code", 1)
            mv = pl if pl["ok"] else None
        r = dict(move=pack(mv, cl, extra=dict(code=code, ik_time=t_ik)))
        if mv is not None:
            pl2 = cl.motion_plan(C.HOME, q_goal, "ompl_chomp", "RRTConnectkConfigDefault"); mv2 = pl2 if pl2["ok"] else None
            if mv2 is not None:
                l1, l2 = C.path_metrics(mv)["joint_len"], C.path_metrics(mv2)["joint_len"]; r["repeat_diff"] = abs(l1 - l2) / max(l1, 1e-9)
            q_pre = mv["Q"][-1]; _, R = C.IK.fk(q_pre)                                # keep the tool orientation it ended with
            ln, code2 = pose_goal_plan(cl, q_pre, c - C.BF_BL, "pilz_industrial_motion_planner", "LIN", R_bl=R)
            r["approach"] = pack(ln, cl, 0.005, dict(code=code2, **(line_metrics(ln["Q"], p, c, t["pitch"]) if ln is not None else {})))
            r["q_pre"] = q_pre.tolist()
        else:
            r["approach"] = dict(found=False, skipped=True)
        r["comp_time"] = time.perf_counter() - t0; s1.append(r)
        print("M2", len(s1), "move", r["move"]["found"], "approach", r["approach"].get("found"), flush=True)
    for i in range(len(TG) - 1):
        if "q_pre" not in s1[i] or "q_pre" not in s1[i + 1]: s2.append(dict(found=False, skipped=True)); continue
        tr = cl.motion_plan(np.array(s1[i]["q_pre"]), np.array(s1[i + 1]["q_pre"]), "ompl_chomp", "RRTConnectkConfigDefault")
        s2.append(pack(tr if tr["ok"] else None, cl, extra=dict(code=tr.get("code"))))
    return s1, s2


def run_m3(cl):
    s1, s2 = [], []
    for t in TG:
        p, c = np.array(t["pre"]), np.array(t["cut"]); t0 = time.perf_counter()
        a = C.IK.best(p - C.BF_BL, t["pitch"], seed=C.HOME, branch=t["branch"])
        b = C.IK.best(c - C.BF_BL, t["pitch"], seed=a["q"], branch=t["branch"])
        mv = cl.motion_plan(C.HOME, a["q"], "ompl_chomp", "RRTConnectkConfigDefault")
        r = dict(move=pack(mv if mv["ok"] else None, cl, extra=dict(code=mv.get("code"))))
        if mv["ok"]:
            mv2 = cl.motion_plan(C.HOME, a["q"], "ompl_chomp", "RRTConnectkConfigDefault")
            if mv2["ok"]:
                l1, l2 = C.path_metrics(mv)["joint_len"], C.path_metrics(mv2)["joint_len"]; r["repeat_diff"] = abs(l1 - l2) / max(l1, 1e-9)
        ln = cl.motion_plan(a["q"], b["q"], "pilz_industrial_motion_planner", "LIN")
        r["approach"] = pack(ln if ln["ok"] else None, cl, 0.005,
                             dict(code=ln.get("code"), **(line_metrics(ln["Q"], p, c, t["pitch"]) if ln["ok"] else {})))
        r["comp_time"] = time.perf_counter() - t0; r["q_pre"] = a["q"].tolist(); s1.append(r)
        print("M3", len(s1), "move", r["move"]["found"], "approach", r["approach"]["found"], flush=True)
    for i in range(len(TG) - 1):
        tr = cl.motion_plan(np.array(s1[i]["q_pre"]), np.array(s1[i + 1]["q_pre"]), "ompl_chomp", "RRTConnectkConfigDefault")
        s2.append(pack(tr if tr["ok"] else None, cl, extra=dict(code=tr.get("code"))))
    return s1, s2


# ------------------------------------------------------------------ M2c: MoveIt-only, best configuration (COMPARISON_PLAN.md §7)
SHEAR_LINKS = ["right_blade_link", "left_blade_link", "wrist_link"]
LEAF = dict(L=0.08, W=0.006)                                  # target leaf stalk box [m] (plan §7)


def mi_fk(cl, q):
    """MoveIt /compute_fk of the TCP in base_link (no analytic code)."""
    from moveit_msgs.srv import GetPositionFK
    if not hasattr(cl, "fk"):
        cl.fk = cl.n.create_client(GetPositionFK, "/compute_fk"); assert cl.fk.wait_for_service(timeout_sec=20)
    rq = GetPositionFK.Request(); rq.header.frame_id = "base_link"; rq.fk_link_names = ["tcp"]; rq.robot_state = cl.robot_state(q)
    ps = cl.call(cl.fk, rq).pose_stamped[0].pose; o = ps.orientation; x, y, z, w = o.x, o.y, o.z, o.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return np.array([ps.position.x, ps.position.y, ps.position.z]), R


def goal_R(psi, theta):
    """Tool orientation from heading psi and pitch theta: R = Rz(psi) Ry(theta + pi/2) (URDF tool frame: TCP z = blade direction)."""
    c, s = math.cos(psi), math.sin(psi); a = theta + math.pi / 2; ca, sa = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array([[ca, 0, sa], [0, 1, 0], [-sa, 0, ca]])


def compute_ik_c(cl, xyz_bl, R_bl, seed, avoid=True, timeout=0.05):
    rq = cl.IKs.Request(); r = rq.ik_request; r.group_name = "arm"; r.robot_state = cl.robot_state(seed)
    r.ik_link_name = "tcp"; r.avoid_collisions = avoid; r.pose_stamped.header.frame_id = "base_link"
    r.pose_stamped.pose.position.x, r.pose_stamped.pose.position.y, r.pose_stamped.pose.position.z = [float(v) for v in xyz_bl]
    qx, qy, qz, qw = C.rot_to_quat(R_bl); o = r.pose_stamped.pose.orientation; o.x, o.y, o.z, o.w = qx, qy, qz, qw
    r.timeout.nanosec = int(timeout * 1e9); res = cl.call(cl.ik, rq)
    if res is None or res.error_code.val != 1: return None, (res.error_code.val if res else None)
    js = res.solution.joint_state; return np.array([js.position[js.name.index(j)] for j in C.ARM]), 1


def m2c_goal(cl, xyz_bl, theta, seed, shoulder_xy, max_it=5):
    """Reachable goal for pick_ik: heading fixed-point iteration with MoveIt IK + FK only."""
    psi0 = math.atan2(xyz_bl[1] - shoulder_xy[1], xyz_bl[0] - shoulder_xy[0]); q = None; code = None; calls = 0
    # heading search (plan §7.1): pick_ik only answers when the requested orientation is within its threshold
    for k in range(0, 1201):                                    # plan §7.2: 0.15° steps within ±90°, 10 ms per trial
        psi = psi0 + (1 if k % 2 else -1) * math.radians(0.15) * ((k + 1) // 2)
        q, code = compute_ik_c(cl, xyz_bl, goal_R(psi, theta), seed, timeout=0.01); calls += 1
        if q is not None: break
    if q is None: return None, dict(iters=0, calls=calls, code=code, reason="no heading accepted by pick_ik (incl. collision check)")
    for it in range(1, max_it + 1):
        p_, R_ = mi_fk(cl, q); a_ = R_[:, 2]; psi = math.atan2(a_[1], a_[0])          # reachable heading of the found solution
        q2, code = compute_ik_c(cl, xyz_bl, goal_R(psi, theta), q); calls += 1
        if q2 is None: break
        d = float(np.abs(q2 - q).max()); q = q2
        if d < 1e-4: break
    p, R = mi_fk(cl, q); a = R[:, 2]
    pos_err = float(np.linalg.norm(p - np.asarray(xyz_bl))); pitch_err = abs(math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1])) - theta))
    info = dict(iters=it, calls=calls, pos_err_mm=1e3 * pos_err, pitch_err_deg=pitch_err)
    if pos_err > 0.001 or pitch_err > 1.0: info["reason"] = "goal tolerance not met"; return None, info
    return q, dict(info, R=R)


def acm_allow(cl, obj, links):
    """Allow contact between a scene object and the given robot links (MoveIt replaces the whole ACM, so read-modify-write)."""
    from moveit_msgs.srv import GetPlanningScene
    from moveit_msgs.msg import PlanningScene, PlanningSceneComponents, AllowedCollisionEntry
    gc = cl.n.create_client(GetPlanningScene, "/get_planning_scene"); assert gc.wait_for_service(timeout_sec=20)
    rq = GetPlanningScene.Request(); rq.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    acm = cl.call(gc, rq).scene.allowed_collision_matrix
    if obj not in acm.entry_names:
        for e in acm.entry_values: e.enabled.append(False)
        acm.entry_names.append(obj); acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
    k = acm.entry_names.index(obj)
    for l in links:
        if l in acm.entry_names:
            j = acm.entry_names.index(l); acm.entry_values[k].enabled[j] = True; acm.entry_values[j].enabled[k] = True
    ps = PlanningScene(); ps.is_diff = True; ps.allowed_collision_matrix = acm
    r2 = cl.APS.Request(); r2.scene = ps; assert cl.call(cl.aps, r2).success


def leaf_object(c_bf, heading):
    """Target stalk box across the jaws: centred at c, horizontal, long axis perpendicular to the blade heading."""
    yaw = heading + math.pi / 2
    return dict(id="target_leaf", type="box", size=[LEAF["L"], LEAF["W"], LEAF["W"]], pos=list(map(float, c_bf)),
                quat=[0, 0, math.sin(yaw / 2), math.cos(yaw / 2)])


def remove_object(cl, oid):
    from moveit_msgs.msg import PlanningScene, CollisionObject
    ps = PlanningScene(); ps.is_diff = True; co = CollisionObject(); co.id = oid; co.header.frame_id = "base_footprint"
    co.operation = CollisionObject.REMOVE; ps.world.collision_objects.append(co); rq = cl.APS.Request(); rq.scene = ps; cl.call(cl.aps, rq)


def run_m2c(cl):
    s1, s2 = [], []
    shoulder_xy = C.IK.shoulder_xy               # shoulder axis position (URDF joint origins) for the initial heading guess only
    for t in TG:
        p, c = np.array(t["pre"]), np.array(t["cut"]); t0 = time.perf_counter(); r = {}
        qp, ip = m2c_goal(cl, p - C.BF_BL, t["pitch"], C.HOME, shoulder_xy)
        qc, ic = (m2c_goal(cl, c - C.BF_BL, t["pitch"], qp, shoulder_xy) if qp is not None else (None, dict(reason="pre-cut goal failed")))
        r["goal_pre"] = {k: v for k, v in ip.items() if k != "R"}; r["goal_cut"] = {k: v for k, v in ic.items() if k != "R"}
        if qc is not None:                                                     # the leaf being cut, touchable by the shear only
            cl.apply_scene([leaf_object(c, math.atan2(ic["R"][1, 2], ic["R"][0, 2]))])
            acm_allow(cl, "target_leaf", SHEAR_LINKS)                         # MoveIt drops ACM entries when an object is removed
        mv = None
        if qp is not None:
            pl = cl.motion_plan(C.HOME, qp, "ompl_chomp", "RRTConnectkConfigDefault"); mv = pl if pl["ok"] else None
        r["move"] = pack(mv, cl, extra=dict(code=None if mv is None else 1))
        if mv is not None:
            pl2 = cl.motion_plan(C.HOME, qp, "ompl_chomp", "RRTConnectkConfigDefault")
            if pl2["ok"]:
                l1, l2 = C.path_metrics(mv)["joint_len"], C.path_metrics(pl2)["joint_len"]; r["repeat_diff"] = abs(l1 - l2) / max(l1, 1e-9)
            r["q_pre"] = qp.tolist()
        if mv is not None and qc is not None:
            ln, code2 = pose_goal_plan(cl, qp, c - C.BF_BL, "pilz_industrial_motion_planner", "LIN", R_bl=ic["R"])
            r["approach"] = pack(ln, cl, 0.005, dict(code=code2, **(line_metrics(ln["Q"], p, c, t["pitch"]) if ln is not None else {})))
        else:
            r["approach"] = dict(found=False, skipped=mv is None or qc is None)
        remove_object(cl, "target_leaf")
        r["comp_time"] = time.perf_counter() - t0; s1.append(r)
        print("M2c", len(s1), "goal", qp is not None and qc is not None, "move", r["move"]["found"], "approach", r["approach"].get("found"),
              "iters", ip.get("iters"), ic.get("iters"), flush=True)
    for i in range(len(TG) - 1):
        if "q_pre" not in s1[i] or "q_pre" not in s1[i + 1]: s2.append(dict(found=False, skipped=True)); continue
        tr = cl.motion_plan(np.array(s1[i]["q_pre"]), np.array(s1[i + 1]["q_pre"]), "ompl_chomp", "RRTConnectkConfigDefault")
        s2.append(pack(tr if tr["ok"] else None, cl, extra=dict(code=tr.get("code"))))
    return s1, s2


def run_m2b(cl):
    """M2b.1 / M2b.2 (M2B_PLAN.md §5): MoveIt-only with an exact 4-DOF IK plugin. Goal = position + pitch; the heading in the
    request is only a guess and is ignored by the plugin, so no heading search is needed."""
    s1, s2 = [], []
    sh = C.IK.shoulder_xy
    for t in TG:
        p, c = np.array(t["pre"]), np.array(t["cut"]); t0 = time.perf_counter(); r = {}
        psi0 = math.atan2(p[1] - C.BF_BL[1] - sh[1], p[0] - C.BF_BL[0] - sh[0])
        qp, cp = compute_ik_c(cl, p - C.BF_BL, goal_R(psi0, t["pitch"]), C.HOME, avoid=True)
        qc, cc = compute_ik_c(cl, c - C.BF_BL, goal_R(psi0, t["pitch"]), qp if qp is not None else C.HOME, avoid=True)
        for key, q, x, code in (("goal_pre", qp, p, cp), ("goal_cut", qc, c, cc)):
            if q is None: r[key] = dict(reason="IK failed (incl. collision check)", code=code, calls=1); continue
            pf, Rf = mi_fk(cl, q); a = Rf[:, 2]
            r[key] = dict(calls=1, pos_err_mm=1e3 * float(np.linalg.norm(pf - (x - C.BF_BL))),
                          pitch_err_deg=abs(math.degrees(math.atan2(-a[2], math.hypot(a[0], a[1])) - t["pitch"])))
        Rc = mi_fk(cl, qc)[1] if qc is not None else None
        if qc is not None:
            cl.apply_scene([leaf_object(c, math.atan2(Rc[1, 2], Rc[0, 2]))]); acm_allow(cl, "target_leaf", SHEAR_LINKS)
        mv = None
        if qp is not None:
            pl = cl.motion_plan(C.HOME, qp, "ompl_chomp", "RRTConnectkConfigDefault"); mv = pl if pl["ok"] else None
        r["move"] = pack(mv, cl, extra=dict(code=None if mv is None else 1))
        if mv is not None:
            pl2 = cl.motion_plan(C.HOME, qp, "ompl_chomp", "RRTConnectkConfigDefault")
            if pl2["ok"]:
                l1, l2 = C.path_metrics(mv)["joint_len"], C.path_metrics(pl2)["joint_len"]; r["repeat_diff"] = abs(l1 - l2) / max(l1, 1e-9)
            r["q_pre"] = qp.tolist()
        if mv is not None and qc is not None:
            ln, code2 = pose_goal_plan(cl, qp, c - C.BF_BL, "pilz_industrial_motion_planner", "LIN", R_bl=Rc)
            r["approach"] = pack(ln, cl, 0.005, dict(code=code2, **(line_metrics(ln["Q"], p, c, t["pitch"]) if ln is not None else {})))
        else:
            r["approach"] = dict(found=False, skipped=True)
        remove_object(cl, "target_leaf")
        r["comp_time"] = time.perf_counter() - t0; s1.append(r)
        print("M2b", len(s1), "goal", qp is not None and qc is not None, "move", r["move"]["found"], "approach", r["approach"].get("found"), flush=True)
    for i in range(len(TG) - 1):
        if "q_pre" not in s1[i] or "q_pre" not in s1[i + 1]: s2.append(dict(found=False, skipped=True)); continue
        tr = cl.motion_plan(np.array(s1[i]["q_pre"]), np.array(s1[i + 1]["q_pre"]), "ompl_chomp", "RRTConnectkConfigDefault")
        s2.append(pack(tr if tr["ok"] else None, cl, extra=dict(code=tr.get("code"))))
    return s1, s2


# ------------------------------------------------------------------ M3d: hybrid + DLS approach (COMPARISON_PLAN.md §9)
DLS = dict(dt=0.01, K=10.0, eps=0.09, lmax=0.05, settle=1.0, tol_pos=5e-5, tol_pitch_deg=0.01)


def dls_line(q0, p_bf, c_bf, theta, prm=None):
    """Closed-loop IK with variable-damping least squares along the straight line p -> c (Pilz profile), pitch held.
    prm: optional overrides of DLS (eps, lmax, K) for the calibration (plan §10)."""
    P = dict(DLS, **(prm or {}))
    sys.path.insert(0, os.path.join(TOOLS, "singularity")); import manip as MP
    Lt = float(np.linalg.norm(C.IK.p_t)); p, c = np.asarray(p_bf) - C.BF_BL, np.asarray(c_bf) - C.BF_BL
    L = float(np.linalg.norm(c - p)); u = (c - p) / L; v, a = CART["max_trans_vel"], CART["max_trans_acc"]
    ta = v / a
    if a * ta * ta > L: ta = math.sqrt(L / a); v = a * ta; tc = 0.0
    else: tc = (L - a * ta * ta) / v
    T = 2 * ta + tc

    def ref(t):
        t = min(t, T)
        if t < ta: s, sd = 0.5 * a * t * t, a * t
        elif t < ta + tc: s, sd = 0.5 * a * ta * ta + v * (t - ta), v
        else: w = T - t; s, sd = L - 0.5 * a * w * w, a * w
        return p + u * s, u * sd

    q = np.asarray(q0, float).copy(); ts, Q, V, lam_used = [0.0], [q.copy()], [np.zeros(4)], [0.0]; t = 0.0
    while True:
        t += P["dt"]; xd, vd = ref(t)
        if t > T: vd = np.zeros(3)
        x = MP.task(q); e = np.array([*(xd - x[:3]), Lt * (theta - x[3])])
        J = MP.J4(q); J[3, :] *= Lt
        s_min = np.linalg.svd(J[:2, 1:3], compute_uv=False)[1]
        lam2 = (1 - (s_min / P["eps"]) ** 2) * P["lmax"] ** 2 if s_min < P["eps"] else 0.0
        qd = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(4), np.array([*vd, 0.0]) + P["K"] * e)
        q = q + qd * P["dt"]; ts.append(t); Q.append(q.copy()); V.append(qd); lam_used.append(math.sqrt(lam2))
        if t >= T and np.linalg.norm(e[:3]) < P["tol_pos"] and abs(math.degrees(e[3] / Lt)) < P["tol_pitch_deg"]: break
        if t > T + P["settle"]: break
    V[-1] = np.zeros(4); ts = np.array(ts); V = np.array(V)
    return as_traj(ts, np.array(Q), V, np.gradient(V, ts, axis=0)), dict(lambda_max_used=float(max(lam_used)), duration_nominal=T)


M3D_PRM = None                                                  # set for the calibrated variant (plan §10)


def run_m3d(cl):
    s1, s2 = [], []
    base = json.load(open(os.path.join(OUT, "compare.json")))["M3"]
    for i, t in enumerate(TG):
        r3 = base["S1"][i]; r = dict(move=r3["move"], q_pre=r3.get("q_pre"), repeat_diff=r3.get("repeat_diff"))
        p, c = np.array(t["pre"]), np.array(t["cut"]); t0 = time.perf_counter()
        a = C.IK.best(p - C.BF_BL, t["pitch"], seed=C.HOME, branch=t["branch"])
        tr, info = dls_line(a["q"], p, c, t["pitch"], M3D_PRM); dt_app = time.perf_counter() - t0
        inlim = bool(np.all(tr["Q"] >= C.IK.limits[:, 0] - 1e-9) and np.all(tr["Q"] <= C.IK.limits[:, 1] + 1e-9))
        r["approach"] = pack(tr if inlim else None, cl, 0.005, dict(approach_time=dt_app, **info, **line_metrics(tr["Q"], p, c, t["pitch"])))
        r["comp_time"] = r3["comp_time"]                     # move planning dominates; the DLS approach itself is reported separately
        s1.append(r)
        print("M3d" + ("-cal" if M3D_PRM else ""), i + 1, "approach", r["approach"].get("found"), "dev %.3f mm" % r["approach"].get("line_dev_mm", float("nan")),
              "lambda %.3f" % info["lambda_max_used"], flush=True)
    s2 = base["S2"]
    return s1, s2


def run_m3d_cal(cl):
    """M3d with the damping selected by the calibration (plan §10)."""
    global M3D_PRM
    M3D_PRM = json.load(open(os.path.join(OUT, "dls_calibration.json")))["selected"]["prm"]
    try:
        return run_m3d(cl)
    finally:
        M3D_PRM = None


def main():
    which = sys.argv[1:] or ["M1", "M2", "M3"]; path = os.path.join(OUT, "compare.json")
    res = json.load(open(path)) if os.path.exists(path) else {}
    res.update(targets=TG, scene=SCENE, cart_limits=CART)
    for m, kin, fn in (("M1", "kinematics_kdl_pitchlock.yaml", run_m1), ("M2", "kinematics.yaml", run_m2), ("M3", "kinematics_kdl_pitchlock.yaml", run_m3),
                       ("M2c", "kinematics_pick_ik_orient.yaml", run_m2c),
                       ("M2b.1", "kinematics_ikfast.yaml", run_m2b), ("M2b.2", "kinematics_analytic_plugin.yaml", run_m2b),
                       ("M3d", "kinematics_kdl_pitchlock.yaml", run_m3d), ("M3d-cal", "kinematics_kdl_pitchlock.yaml", run_m3d_cal)):
        if m not in which: continue
        p, _ = C.start_moveit(kin, "ompl,chomp,pilz_industrial_motion_planner,ompl_chomp", tag=f"cmp_{m}")
        try:
            cl = C.Clients(); cl.apply_scene(SCENE); s1, s2 = fn(cl); res[m] = dict(S1=s1, S2=s2, kinematics=kin, pose_goal_test=dict(POSE_GOAL)); cl.close()
            print(m, "S1 move ok", sum(r["move"].get("found", False) and r["move"].get("collision_free", False) for r in s1),
                  "S2 ok", sum(r.get("found", False) and r.get("collision_free", False) for r in s2), flush=True)
        finally:
            C.stop(p)
        json.dump(C.jsonable(res), open(path, "w"))
    print("saved", path)


if __name__ == "__main__":
    main()
