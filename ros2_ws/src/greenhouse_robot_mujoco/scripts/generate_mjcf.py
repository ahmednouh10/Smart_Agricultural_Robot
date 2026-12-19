#!/usr/bin/env python3
"""Generate the MuJoCo (MJCF) model of the greenhouse robot from its URDF (MUJOCO_BASE_PLAN.md §4).

One URDF link -> one MJCF body (frame = the URDF link frame), so every mass, centre of mass and inertia stays traceable;
massless fixed frames (tcp, tool0, camera frames) become sites. Nothing is added to the robot: the tendon of Track B
models the existing open differential.

  --track A   ros2_control (mujoco_ros2_control): `motor` actuators on the 2 rear wheels and 2 kingpins (effort), the
              equal split and motor line stay in DifferentialEffortController, as in Gazebo
  --track B   motor in the loop: the SG775 as a `general` actuator (linear torque-speed line, PWM duty command) on a
              fixed tendon 1/2 q_rl + 1/2 q_rr = the open differential; kingpins as position actuators
Both: the arm and shear are held at a keyframe pose by position actuators (--arm effort: `motor` actuators on the 4
arm joints instead, for the arm controller; the shear stays held unless --shear effort); wheel-ground contact via explicit pairs
(condim 6: sliding mu, torsional mu*patch*3pi/16, rolling mu_roll = C_rr * r); self-collision exclusions from the
MoveIt SRDF; slope by tilted gravity. Pure XML: no MuJoCo import (runs with the system Python + xacro).

  python3 generate_mjcf.py --track B --tank-fill 1 --slope-deg 5 --out models/robot_B_full_5deg.xml"""
import argparse, json, math, os, subprocess, sys, xml.etree.ElementTree as ET
import numpy as np, yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from steering_linkage import Linkage, ang, bicycle, kingpin_limit, nut_transmission   # noqa: E402  (CAD steering linkage kinematics)


D405_RES, D405_FOVY_DEG = (640, 360), 58          # RealSense D405 colour stream (87 x 58 deg field of view), perception step


def share(pkg):
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(pkg)


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_quat(R):
    """Rotation matrix -> unit quaternion (w, x, y, z)."""
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1); w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = 2 * math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]); w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = 2 * math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]); w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = 2 * math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]); w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([w, x, y, z]); q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def fmt(v): return " ".join(f"{float(x):.12g}" for x in np.atleast_1d(v))


def origin(el):
    o = el.find("origin") if el is not None else None
    xyz = np.array([float(v) for v in (o.get("xyz") if o is not None and o.get("xyz") else "0 0 0").split()])
    rpy = [float(v) for v in (o.get("rpy") if o is not None and o.get("rpy") else "0 0 0").split()]
    return xyz, rpy_R(*rpy)


STL_FACE_LIMIT = 200000          # MuJoCo's STL decoder refuses more faces (3.x and 4.0.1); its OBJ decoder has no limit


def mesh_for_mujoco(path, cache):
    """Visual meshes only: a binary STL above MuJoCo's face limit is converted LOSSLESSLY to OBJ (identical vertices
    welded, every triangle kept) in `cache`; other meshes are used as they are. The CAD files are not modified."""
    import struct
    if not path.lower().endswith(".stl"): return path
    with open(path, "rb") as fh: raw = fh.read()
    n = struct.unpack("<I", raw[80:84])[0]
    if n <= STL_FACE_LIMIT or len(raw) != 84 + 50 * n: return path
    os.makedirs(cache, exist_ok=True)
    out = os.path.join(cache, os.path.splitext(os.path.basename(path))[0] + ".obj")
    if os.path.exists(out) and os.path.getmtime(out) >= os.path.getmtime(path): return out
    tri = np.frombuffer(raw[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].reshape(-1, 3)
    v, idx = np.unique(tri, axis=0, return_inverse=True)
    with open(out, "w") as f:
        f.write(f"# lossless OBJ copy of {path} ({n} faces) for MuJoCo's viewer; generated, do not edit\n")
        f.write("".join(f"v {a:.7g} {b:.7g} {c:.7g}\n" for a, b, c in v))
        f.write("".join(f"f {i + 1} {j + 1} {k + 1}\n" for i, j, k in idx.reshape(-1, 3)))
    return out


def expand_urdf(tank_fill, linkage_visuals=True):
    xa = os.path.join(share("greenhouse_robot_description"), "urdf", "greenhouse_robot.urdf.xacro")
    out = subprocess.run(["xacro", xa, "use_ros2_control:=false", f"steering_linkage_visuals:={str(linkage_visuals).lower()}",
                          *[f"tank_fill_{k}:={tank_fill}" for k in (1, 2, 3, 4)]],
                         capture_output=True, text=True, check=True).stdout
    return out.replace("package://", os.path.dirname(share("greenhouse_robot_description")) + "/")


def srdf_info():
    s = ET.parse(os.path.join(share("greenhouse_robot_moveit_config"), "config", "greenhouse_robot.srdf")).getroot()
    excl = sorted({tuple(sorted((d.get("link1"), d.get("link2")))) for d in s.findall("disable_collisions")})
    states = {g.get("name"): {j.get("name"): float(j.get("value")) for j in g.findall("joint")} for g in s.findall("group_state")}
    return excl, states


def _S(d): return float(d @ d) * np.eye(3) - np.outer(d, d)         # parallel-axis term


def subtract_parts(m, com, I, parts):
    """Chassis composite minus the linkage parts (all in the base_link frame, parts at the CAD export pose where the
    mass model placed them): returns mass, COM and inertia about the new COM."""
    com = np.asarray(com, float); ms = [p_["mass"] for p_ in parts]; cs = [np.array(p_["com"]) for p_ in parts]
    m2 = m - sum(ms); c2 = (m * com - sum(mi * ci for mi, ci in zip(ms, cs))) / m2
    I2 = I + m * _S(com - c2) - sum(np.array(p_["inertia_com"]) + mi * _S(ci - c2) for p_, mi, ci in zip(parts, ms, cs))
    assert m2 > 0 and np.all(np.linalg.eigvalsh(I2) > 0), "chassis inertia not positive after removing the linkage"
    return m2, c2, I2


def Rz(a): c, s_ = math.cos(a), math.sin(a); return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])


def add_linkage(lk, base, scfg, smot, kingpin_limit, root, asset, jorder, args):
    """The CAD steering linkage as MuJoCo bodies in the straight-ahead pose (= qpos0):
    base -> steering_nut_link (slide y) -> steering_coupler_link (hinge z at N);
    base -> steering_crank_link (hinge z at P) -> steering_tie_rod_{left,right}_link (hinge z at C);
    loop closures (connect): coupler-crank at A, tie rods - knuckle arms at K (knuckles = front_*_steering_link).
    Each part keeps the CAD mass properties of the mass model, moved rigidly from the export pose to qpos0."""
    y = lk.y; pz = y["pin_z"]
    # nut stroke (one sweep): dead point + margin on the right-turn side, kingpin joint limit (URDF) on the left-turn side
    q0, dead_rel, s_lo, s_hi, sw = lk.stroke(kingpin_limit, scfg["dead_point_margin"])
    v3 = lambda p, z: np.array([p[0], p[1], z])
    N0, A0, C0, P = np.array([lk.xN, q0["s"]]), q0["A"], q0["C"], lk.P
    Ne = np.array([lk.xN, lk.exp["s"]])
    d_cpl = ang(A0 - N0) - ang(lk.exp["A"] - Ne); d_crk = q0["phi"] - lk.exp["phi"]
    d_tr = {sd: ang(q0["K"][sd] - C0) - ang(lk.exp["K"][sd] - lk.exp["C"]) for sd in ("left", "right")}
    mesh_dir = os.path.join(HERE, "..")
    built = []                                             # (body, part) of every linkage body, for the composite record

    def body(parent, name, pos_base, parent_pos_base, part, c_exp, c0, dth, joint):
        """Part moved from the export pose by v' = c0 + Rz(dth)(v - c_exp) (z unchanged); body frame at pos_base (axes = base)."""
        b = ET.SubElement(parent, "body", name=name, pos=fmt(pos_base - parent_pos_base))
        ET.SubElement(b, "joint", **joint)
        pr = y["parts"][part]; R = Rz(dth); t = np.array([*c0, 0.0]) - R @ np.array([*c_exp, 0.0]) - pos_base
        com = R @ np.array(pr["com"]) + t; I = R @ np.array(pr["inertia_com"]) @ R.T
        ET.SubElement(b, "inertial", pos=fmt(com), mass=fmt(pr["mass"]), fullinertia=fmt([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]))
        if args.visual:
            ET.SubElement(asset, "mesh", name=f"m_{name}", file=os.path.abspath(os.path.join(mesh_dir, pr["mesh"])))
            ET.SubElement(b, "geom", type="mesh", mesh=f"m_{name}", pos=fmt(t), quat=fmt(R_quat(R)), contype="0", conaffinity="0",
                          group="2", rgba="0.55 0.57 0.6 1", mass="0")
        jorder.append(joint["name"]); built.append((name, part)); return b

    # stepper rotor reflected to the nut: J_r (2 pi belt / lead)^2 ; nut force limit at holding torque (forward efficiency)
    k_tr = nut_transmission(smot)
    arm = smot["rotor_inertia"] * k_tr ** 2; F = smot["torque"] * k_tr * smot["efficiency"]
    pN = v3(N0, pz["N_nut_pin"]); pA = v3(A0, pz["A_crank_coupler"]); pP = v3(P, pz["P_crank_pivot"])
    pCl = v3(C0, pz["C_tierod_left"]); pCr = v3(C0, pz["C_tierod_right"])
    nut = body(base, "steering_nut_link", pN, np.zeros(3), "nut", Ne, N0, 0.0,
               dict(name="steering_nut_joint", type="slide", axis="0 1 0", limited="true", range=fmt([s_lo, s_hi]), armature=fmt(0.0 if args.actuation == "firmware" else arm),
                    actuatorfrclimited="true", actuatorfrcrange=fmt([-F, F])))
    cpl = body(nut, "steering_coupler_link", pN, pN, "coupler", Ne, N0, d_cpl, dict(name="steering_coupler_joint", type="hinge", axis="0 0 1"))
    crk = body(base, "steering_crank_link", pP, np.zeros(3), "bell_crank", P, P, d_crk, dict(name="steering_crank_joint", type="hinge", axis="0 0 1"))
    trs = {sd: body(crk, f"steering_tie_rod_{sd}_link", pc, pP, f"tie_rod_{sd}", lk.exp["C"], C0, d_tr[sd],
                    dict(name=f"steering_tie_rod_{sd}_joint", type="hinge", axis="0 0 1")) for sd, pc in (("left", pCl), ("right", pCr))}
    # connect sites (same world z on both sides of each pin; the z row is redundant for vertical pins)
    connects = []
    ET.SubElement(cpl, "site", name="pin_A_coupler", pos=fmt(pA - pN), size="0.003")
    ET.SubElement(crk, "site", name="pin_A_crank", pos=fmt(pA - pP), size="0.003")
    connects.append(("pin_A", "pin_A_coupler", "pin_A_crank"))
    for sd, pc in (("left", pCl), ("right", pCr)):
        kb = next(b for b in base.iter("body") if b.get("name") == f"front_{sd}_steering_link")
        kpos = np.array([float(v) for v in kb.get("pos").split()])          # kingpin frame in base (axes = base at q = 0)
        KP = lk.KP[sd]; Kk = KP + Rz(-lk.delta_exp[sd])[:2, :2] @ (lk.exp["K"][sd] - KP)   # knuckle arm pin at steer 0
        zK = pz["KL_knuckle" if sd == "left" else "KR_knuckle"]
        ET.SubElement(trs[sd], "site", name=f"pin_K_{sd}_tie_rod", pos=fmt(v3(q0["K"][sd], zK) - pc), size="0.003")
        ET.SubElement(kb, "site", name=f"pin_K_{sd}_knuckle", pos=fmt(v3(Kk, zK) - kpos), size="0.003")
        connects.append((f"pin_K_{sd}", f"pin_K_{sd}_tie_rod", f"pin_K_{sd}_knuckle"))
    # export-pose joint values (relative joints): nut, coupler, crank, tie rods (relative to the crank), kingpins
    export_qpos = {"steering_nut_joint": lk.exp["s"] - q0["s"], "steering_coupler_joint": -d_cpl, "steering_crank_joint": -d_crk,
                   **{f"steering_tie_rod_{sd}_joint": -d_tr[sd] + d_crk for sd in ("left", "right")},
                   "front_left_steering_joint": lk.delta_exp["left"], "front_right_steering_joint": lk.delta_exp["right"]}
    # controller lookup table: single-track (Ackermann centre) angle -> nut joint position, over the nut stroke
    ss = np.array([q["s"] for q in sw])                    # 241 points evenly spaced in nut position
    idx = np.unique(np.searchsorted(ss, np.linspace(ss[0], ss[-1], 241)).clip(0, len(sw) - 1))
    tab = [(bicycle(sw[i]["delta"]["left"], sw[i]["delta"]["right"]), sw[i]["s"] - q0["s"]) for i in idx]
    # composite record for check_mjcf.py: these bodies were split off base_link; the URDF inertial matches their
    # composite at the cad_export keyframe
    assert sorted(p_ for _, p_ in built) == sorted(y["parts"]), "every linkage part taken out of base_link must be a body"
    ET.SubElement(ET.SubElement(root, "custom"), "text", name="composite:base_link", data=" ".join(["cad_export", "base_link"] + [b_ for b_, _ in built]))
    assert all(b_[0] > a_[0] for a_, b_ in zip(tab, tab[1:])), "linkage single-track angle not monotonic in the nut position"
    return dict(nut_joint="steering_nut_joint", nut_straight_y=q0["s"], nut_range=[s_lo, s_hi], dead_point_rel=dead_rel,
                table_angle=[a_ for a_, _ in tab], table_position=[b_ for _, b_ in tab],
                nut_force_max=F, nut_armature=arm, straight_residual_rad=[q0["delta"]["left"], q0["delta"]["right"]],
                connects=connects, export_qpos=export_qpos)


def build(args):
    shear_eff = args.shear == "effort" or args.actuation == "firmware"      # blade armature / stops / rigid gearing (config shear:)
    if args.actuation == "firmware" and args.track != "A": raise SystemExit("--actuation firmware is Track A only")
    cfg = yaml.safe_load(open(args.config))
    mot_all = yaml.safe_load(open(os.path.join(share("greenhouse_robot_bringup"), "config", "motors.yaml")))
    steering_model = args.steering or ("linkage" if args.track == "A" else "kingpin")
    if steering_model == "linkage" and args.track != "A": raise ValueError("the CAD steering linkage is implemented for Track A only")
    # linkage: the frozen linkage visuals of the URDF are replaced by moving bodies (below)
    urdf_s = expand_urdf(args.tank_fill, linkage_visuals=steering_model != "linkage")
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    open(os.path.splitext(args.out)[0] + ".urdf", "w").write(urdf_s)     # the exact source, for check_mjcf.py
    urdf = ET.fromstring(urdf_s)
    links = {l.get("name"): l for l in urdf.findall("link")}
    joints = urdf.findall("joint")
    children = {}
    for j in joints: children.setdefault(j.find("parent").get("link"), []).append(j)
    jby = {j.get("name"): j for j in joints}
    excl, states = srdf_info()

    def mass(l):
        i = links[l].find("inertial"); return float(i.find("mass").get("value")) if i is not None else 0.0

    def subtree_needs_body(l):           # a link needs a body if it (or a descendant) has mass, geoms, or a moving joint
        if mass(l) > 0 or links[l].findall("collision"): return True
        return any(j.get("type") != "fixed" or subtree_needs_body(j.find("child").get("link")) for j in children.get(l, []))

    # wheel radius and contact parameters (wheel collision spheres)
    wheels = [j.find("child").get("link") for j in joints if j.get("name").endswith("_wheel_joint")]
    radii = {w: float(links[w].find("collision/geometry/sphere").get("radius")) for w in wheels}
    r_w = radii[wheels[0]]; assert all(abs(r - r_w) < 1e-12 for r in radii.values()), radii
    c = cfg["contact"]; mu = args.mu if args.mu is not None else c["mu"]; crr = args.crr if args.crr is not None else c["crr"]
    mu_tire = {w: mu for w in wheels}
    if args.mu_rear_left is not None: mu_tire["rear_left_wheel_link"] = args.mu_rear_left
    if args.mu_rear_right is not None: mu_tire["rear_right_wheel_link"] = args.mu_rear_right
    mu_roll = crr * r_w
    rolling_model = args.rolling_model or c.get("rolling_model", "joint_coulomb")

    # static wheel loads from the URDF (home pose, flat ground): front/rear split by the centre of mass x (lever rule),
    # left/right within each axle by its y. The 4-wheel support is statically indeterminate: an approximation, checked
    # against MuJoCo's settled contact forces by check_mjcf.py.
    def frames(link, T, out):
        out[link] = T
        for j in children.get(link, []):
            x, R = origin(j); Tj = np.eye(4); Tj[:3, :3] = R; Tj[:3, 3] = x
            frames(j.find("child").get("link"), T @ Tj, out)
        return out
    F = frames("base_link", np.eye(4), {})
    Mtot, mc = 0.0, np.zeros(3)
    for ln, T in F.items():
        i = links[ln].find("inertial")
        if i is not None and mass(ln) > 0: Mtot += mass(ln); mc += mass(ln) * (T @ np.append(origin(i)[0], 1.0))[:3]
    cg = mc / Mtot; P = {w: F[w][:3, 3] for w in wheels}
    rearw = [w for w in wheels if w.startswith("rear")]; frontw = [w for w in wheels if w.startswith("front")]
    xr, xf = np.mean([P[w][0] for w in rearw]), np.mean([P[w][0] for w in frontw])
    Wg = Mtot * 9.81; Nr = Wg * (xf - cg[0]) / (xf - xr); Nf = Wg - Nr
    static_N = {}
    for grp, Nax in ((rearw, Nr), (frontw, Nf)):
        lft = next(w for w in grp if "left" in w); rgt = next(w for w in grp if "right" in w)
        yl, yr = P[lft][1], P[rgt][1]
        static_N[lft] = Nax * (cg[1] - yr) / (yl - yr); static_N[rgt] = Nax - static_N[lft]
    # rolling resistance: joint_coulomb = Coulomb torque C_rr N_i r on each wheel joint (load from above, Gazebo's method);
    # contact = MuJoCo rolling friction (condim 6). The latter shares the friction cone with traction and made driven
    # wheels slip ~20 % (tools/checks/mujoco_slip, 2026-11-21), so joint_coulomb is the default.
    wheel_frictionloss = {}
    if rolling_model == "joint_coulomb":
        for w in wheels:
            jn = next(j.get("name") for j in joints if j.find("child").get("link") == w)
            wheel_frictionloss[jn] = crr * static_N[w] * r_w
    elif rolling_model != "contact": raise ValueError("rolling_model must be joint_coulomb or contact")
    linkage = Linkage(os.path.join(HERE, "..", "config", "steering_linkage.yaml")) if steering_model == "linkage" else None
    if c["solref_mode"] == "timeconst": solref = fmt([c["timeconst"], c["dampratio"]])
    elif c["solref_mode"] == "direct_mass_normalised":              # m_w = robot mass / 4 (one wheel's share)
        m_w = sum(mass(l) for l in links) / 4.0; solref = fmt([-c["kp"] / m_w, -c["kd"] / m_w])
    else: raise ValueError("solref_mode must be timeconst or direct_mass_normalised (raw direct launches the robot)")

    root = ET.Element("mujoco", model=f"greenhouse_robot_track{args.track}")
    ET.SubElement(root, "compiler", angle="radian", inertiafromgeom="false", autolimits="false", fusestatic="false",
                  balanceinertia="false", boundmass="0", boundinertia="0")
    s = cfg["solver"]; th = math.radians(args.slope_deg); g = 9.81
    ET.SubElement(root, "option", timestep=fmt(s["timestep"]), integrator=s["integrator"], cone=s["cone"],
                  iterations=str(s["iterations"]), gravity=fmt([-g * math.sin(th), 0.0, -g * math.cos(th)]))
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="soil", type="2d", builtin="flat", width="512", height="512", rgb1="0.42 0.31 0.21",
                  rgb2="0.30 0.22 0.15", mark="random", random="0.35", markrgb="0.52 0.40 0.28")
    ET.SubElement(asset, "material", name="soil", texture="soil", texrepeat="40 40", reflectance="0")
    ET.SubElement(asset, "texture", name="sky", type="skybox", builtin="gradient", rgb1="0.75 0.85 0.95", rgb2="0.95 0.97 1", width="256", height="256")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 0 6", dir="0 0 -1", directional="true", castshadow="false")
    ET.SubElement(world, "geom", name="floor", type="plane", size="60 60 0.1", contype="0", conaffinity="0", material="soil")
    ground = ["floor"]                                   # geoms the tyres and the chassis contact (explicit pairs below)
    if args.world == "greenhouse":
        # the SAME 5 deg ramp as the Gazebo ramp world (greenhouse_robot_bringup/worlds/ramp_5deg.world, read from the file),
        # plus a level platform and a 5 deg down-ramp of the same length (added so the robot cannot drive off the 0.7 m edge)
        sdf = ET.parse(os.path.join(share("greenhouse_robot_bringup"), "worlds", "ramp_5deg.world")).getroot()
        rm = next(mdl for mdl in sdf.iter("model") if mdl.get("name") == "ramp")
        px, py, pz, _, pitch, _ = [float(v) for v in rm.find("pose").text.split()]
        L, W, H = [float(v) for v in rm.find(".//collision/geometry/box/size").text.split()]
        slope = -pitch; x_end = px + 0.5 * L * math.cos(slope) + 0.5 * H * math.sin(slope)      # top-surface far edge
        z_top = (pz + 0.5 * L * math.sin(slope) + 0.5 * H * math.cos(slope))
        P = args.platform_length
        boxes = [("ramp_up", [px, py, pz], pitch, L), ("platform", [x_end + 0.5 * P, py, z_top - 0.5 * H], 0.0, P),
                 ("ramp_down", [x_end + P + (x_end - px), py, pz], -pitch, L)]
        for name, pos, pt, length in boxes:
            ET.SubElement(world, "geom", name=name, type="box", size=fmt([0.5 * length, 0.5 * W, 0.5 * H]), pos=fmt(pos),
                          euler=fmt([0, pt, 0]), contype="0", conaffinity="0", material="soil")
            ground.append(name)
        meta_world = dict(ramp_deg=math.degrees(slope), ramp_length=L, ramp_width=W, ramp_start_x=px - 0.5 * L * math.cos(slope),
                          top_height=z_top, platform_length=P)
    else:
        meta_world = {}
    aisle = None
    if args.world == "tomato_aisle":                     # opt-in: tomato aisle with cuttable leaves (scripts/tomato_aisle.py)
        from tomato_aisle import TomatoAisle
        if args.scene == "real":                         # opt-in: realistic cluttered variant (scripts/tomato_aisle_real.py)
            from tomato_aisle_real import RealAisle
            aisle = RealAisle(os.path.join(HERE, "..", "config", "tomato_aisle.yaml"), os.path.join(HERE, "..", "config", "tomato_aisle_real.yaml"),
                              os.path.splitext(args.out)[0] + ".urdf", origin(jby["base_footprint_joint"])[0], args.out, args.record, seed=args.scene_seed, leaf_E=args.leaf_stiffness)
        else:
            aisle = TomatoAisle(os.path.join(HERE, "..", "config", "tomato_aisle.yaml"), os.path.splitext(args.out)[0] + ".urdf",
                                origin(jby["base_footprint_joint"])[0], args.out, args.record)
        aisle.add_assets(asset); aisle.add_static(root, world, world.find("light"))
        meta_world = dict(aisle_targets=len(aisle.targets), aisle_areas=len(aisle.areas))

    # base: free body at the base_footprint pose (footprint on the ground + clearance)
    fj = jby["base_footprint_joint"]; xyz0, R0 = origin(fj)
    base = ET.SubElement(world, "body", name="base_link", pos=fmt(xyz0 + [0, 0, args.clearance]), quat=fmt(R_quat(R0)))
    ET.SubElement(base, "freejoint", name="base_free")
    ET.SubElement(base, "site", name="base_footprint", pos=fmt(-R0.T @ xyz0), quat=fmt(R_quat(R0.T)), size="0.01")
    jorder, meshes, geoms = [], {}, {}

    TIGHT = ("wrist_link", "arm_link1", "arm_link2")       # links whose CAD wrap touches plants in the realistic scene

    def add_link(link, body):
        l = links[link]
        i = l.find("inertial")
        if i is not None and float(i.find("mass").get("value")) > 0:
            xyz, R = origin(i); t = i.find("inertia")
            I = np.array([[float(t.get("ixx")), float(t.get("ixy")), float(t.get("ixz"))],
                          [float(t.get("ixy")), float(t.get("iyy")), float(t.get("iyz"))],
                          [float(t.get("ixz")), float(t.get("iyz")), float(t.get("izz"))]])
            Ib = R @ I @ R.T                                         # inertia in the link (body) frame
            m_ = float(i.find("mass").get("value"))
            if link == "base_link" and linkage is not None:          # the moving linkage parts leave the chassis composite
                m_, xyz, Ib = subtract_parts(m_, xyz, Ib, linkage.y["parts"].values())
            ET.SubElement(body, "inertial", pos=fmt(xyz), mass=fmt(m_),
                          fullinertia=fmt([Ib[0, 0], Ib[1, 1], Ib[2, 2], Ib[0, 1], Ib[0, 2], Ib[1, 2]]))
        if link in TIGHT and getattr(args, "scene", "clean") == "real":      # realistic scene: the CAD part's convex wrap touches plants (RULES a5_camera_real amendment 7)
            for k, vis in enumerate(l.findall("visual")):
                gm = vis.find("geometry")[0]; f = mesh_for_mujoco(gm.get("filename"), os.path.join(os.path.dirname(os.path.abspath(args.out)), "meshes_obj")); n = f"{link}_col{k}"
                if f not in meshes: meshes[f] = f"m_{len(meshes)}"; ET.SubElement(asset, "mesh", name=meshes[f], file=f, scale=gm.get("scale", "1 1 1"))
                xyz, R = origin(vis); ET.SubElement(body, "geom", name=n, type="mesh", mesh=meshes[f], pos=fmt(xyz), quat=fmt(R_quat(R)), contype="1", conaffinity="1", rgba="0.6 0.6 0.6 0.4", group="3")
                geoms.setdefault(link, []).append(n)
        for k, col in enumerate([] if (link in TIGHT and getattr(args, "scene", "clean") == "real") else l.findall("collision")):
            xyz, R = origin(col); gm = col.find("geometry")[0]; n = f"{link}_col{k}"
            a = dict(name=n, pos=fmt(xyz), quat=fmt(R_quat(R)), contype="1", conaffinity="1", rgba="0.6 0.6 0.6 0.4", group="3")
            if gm.tag == "box": a.update(type="box", size=fmt(0.5 * np.array([float(v) for v in gm.get("size").split()])))
            elif gm.tag == "sphere": a.update(type="sphere", size=gm.get("radius"))
            elif gm.tag == "cylinder": a.update(type="cylinder", size=fmt([float(gm.get("radius")), 0.5 * float(gm.get("length"))]))
            else: raise ValueError(f"collision {gm.tag} on {link} not supported")
            ET.SubElement(body, "geom", **a); geoms.setdefault(link, []).append(n)
        if args.visual:
            for k, vis in enumerate(l.findall("visual")):
                gm = vis.find("geometry")[0]
                if gm.tag != "mesh": continue
                f = mesh_for_mujoco(gm.get("filename"), os.path.join(os.path.dirname(os.path.abspath(args.out)), "meshes_obj"))
                mn = f"m_{len(meshes)}"
                if f not in meshes:
                    meshes[f] = mn; ET.SubElement(asset, "mesh", name=mn, file=f, scale=gm.get("scale", "1 1 1"))
                xyz, R = origin(vis)
                ET.SubElement(body, "geom", type="mesh", mesh=meshes[f], pos=fmt(xyz), quat=fmt(R_quat(R)),
                              contype="0", conaffinity="0", group="2", rgba="0.75 0.75 0.75 1")
        for j in children.get(link, []):
            ch = j.find("child").get("link"); xyz, R = origin(j)
            if j.get("type") == "fixed" and not subtree_needs_body(ch):
                add_sites(ch, body, xyz, R); continue
            b = ET.SubElement(body, "body", name=ch, pos=fmt(xyz), quat=fmt(R_quat(R)))
            if j.get("type") != "fixed":
                ax = np.array([float(v) for v in j.find("axis").get("xyz").split()])
                lim, dyn = j.find("limit"), j.find("dynamics")
                a = dict(name=j.get("name"), type="slide" if j.get("type") == "prismatic" else "hinge", axis=fmt(ax),
                         damping=dyn.get("damping", "0") if dyn is not None else "0",
                         frictionloss=fmt(wheel_frictionloss[j.get("name")]) if j.get("name") in wheel_frictionloss
                         else (dyn.get("friction", "0") if dyn is not None else "0"))
                if j.get("type") in ("revolute", "prismatic"): a.update(limited="true", range=fmt([float(lim.get("lower")), float(lim.get("upper"))]))
                else: a.update(limited="false")
                if lim is not None and lim.get("effort"): a.update(actuatorfrclimited="true", actuatorfrcrange=fmt([-float(lim.get("effort")), float(lim.get("effort"))]))
                if shear_eff and j.get("name") in ("right_blade_joint", "left_blade_joint"):   # config shear:
                    a.update(armature=fmt(cfg["shear"]["blade_armature"]), solreflimit=fmt(cfg["shear"]["limit_solref"]),
                             solimplimit=fmt(cfg["shear"]["limit_solimp"]))
                ET.SubElement(b, "joint", **a); jorder.append(j.get("name"))
            add_link(ch, b)

    def add_sites(link, body, xyz, R):                              # massless fixed frames -> sites (composed pose)
        ET.SubElement(body, "site", name=link, pos=fmt(xyz), quat=fmt(R_quat(R)), size="0.005")
        if link == "camera_color_optical_frame" and d405:        # D405 colour camera: MuJoCo camera axes = optical frame turned 180 deg about x
            ET.SubElement(body, "camera", name="d405_color", pos=fmt(xyz), quat=fmt(R_quat(R @ np.diag([1.0, -1.0, -1.0]))),
                          fovy=str(D405_FOVY_DEG), resolution=f"{D405_RES[0]} {D405_RES[1]}")
        for j in children.get(link, []):
            x2, R2 = origin(j); add_sites(j.find("child").get("link"), body, xyz + R @ x2, R @ R2)

    d405 = args.d405 == "on" or (args.d405 == "auto" and args.world == "tomato_aisle")     # opt-in per world (see --d405)
    add_link("base_link", base)
    lk_info = add_linkage(linkage, base, cfg["steering"], mot_all["steering"], kingpin_limit(joints), root, asset, jorder, args) if linkage is not None else None

    # contact: self-collision exclusions from the SRDF (single source with MoveIt), wheel-floor pairs, chassis-floor pairs
    contact = ET.SubElement(root, "contact")
    bodies = {b.get("name") for b in root.iter("body")}
    n_ex = 0
    for a, b in excl:
        if a in bodies and b in bodies and geoms.get(a) and geoms.get(b):
            ET.SubElement(contact, "exclude", body1=a, body2=b); n_ex += 1
    tors = mu * c["patch_radius"] * 3 * math.pi / 16
    grip = dict(solreffriction="0.002 1", solimp="0.99 0.999") if args.tyre_grip else {}     # MuJoCo's soft friction lets a parked robot creep under a few N
    for gnd in ground:                                   # every ground surface: same tyre-soil parameters
        for w in wheels:
            mw = mu_tire[w]
            tw = mw * c["patch_radius"] * 3 * math.pi / 16
            if rolling_model == "contact":
                ET.SubElement(contact, "pair", name=f"tyre_{w}_{gnd}", geom1=geoms[w][0], geom2=gnd, condim="6",
                              friction=fmt([mw, mw, tw, mu_roll, mu_roll]), solref=solref, **grip)
            else:                                        # sliding + torsional (steering at standstill), no rolling term
                ET.SubElement(contact, "pair", name=f"tyre_{w}_{gnd}", geom1=geoms[w][0], geom2=gnd, condim="4",
                              friction=fmt([mw, mw, tw, 0, 0]), solref=solref, **grip)
        for n in geoms.get("base_link", []):
            ET.SubElement(contact, "pair", geom1=n, geom2=gnd, condim="3", friction=fmt([mu, mu, 0.005, 0.0001, 0.0001]), solref=solref)

    # equality: the left blade mimics the right one
    eq = ET.SubElement(root, "equality")
    for j in joints:
        m = j.find("mimic")
        if m is not None:
            mim = dict(joint1=j.get("name"), joint2=m.get("joint"),
                       polycoef=fmt([float(m.get("offset", 0)), float(m.get("multiplier", 1)), 0, 0, 0]))
            if shear_eff and j.get("name") == "left_blade_joint":   # rigid blade gearing (config shear:)
                mim.update(solref=fmt(cfg["shear"]["mimic_solref"]), solimp=fmt(cfg["shear"]["mimic_solimp"]))
            ET.SubElement(eq, "joint", **mim)

    if lk_info is not None:                              # loop closures of the steering linkage (pins = point coincidence)
        for nm, s1, s2 in lk_info["connects"]:
            ET.SubElement(eq, "connect", name=nm, site1=s1, site2=s2, solref=fmt(cfg["steering"]["connect_solref"]),
                          solimp=fmt(cfg["steering"]["connect_solimp"]))
    if aisle is not None:                                # target leaves (free bodies, qpos after the robot) + their welds
        aisle.add_targets(world, eq)

    # actuators
    act = ET.SubElement(root, "actuator")
    eff = {j.get("name"): float(j.find("limit").get("effort")) for j in joints if j.find("limit") is not None and j.find("limit").get("effort")}
    rear = ["rear_right_wheel_joint", "rear_left_wheel_joint"]; steer = ["front_right_steering_joint", "front_left_steering_joint"]
    if args.actuation == "firmware":
        # no actuators at all: greenhouse_esp32_sim applies the forces (qfrc_applied). The open differential = one fixed tendon
        # (carrier = mean of the rear wheels) that carries the SG775 rotor inertia reflected through the gear train as armature.
        if lk_info is None: raise SystemExit("--actuation firmware needs --steering linkage (one stepper on the nut)")
        held = []
        mot_fw = mot_all["drive_options"][mot_all["default_drive"]]
        gear_fw = mot_fw["gearbox_ratio"] * mot_fw["ratio"]
        J_fw = mot_all["sim_plant"]["drive"]["rotor_inertia"] * gear_fw ** 2
        ten = ET.SubElement(root, "tendon"); fx = ET.SubElement(ten, "fixed", name="differential", armature=fmt(J_fw))
        for n in rear: ET.SubElement(fx, "joint", joint=n, coef="0.5")
        if aisle is not None:                            # the model is stepped at sim_plant.timestep: keep the cut hold TIME
            aisle.cfg["cut"]["hold_steps"] = int(round(aisle.cfg["cut"]["hold_steps"] * s["timestep"] / mot_all["sim_plant"]["timestep"]))
    else:
        held = [n for n in ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "right_blade_joint") if n in jorder]
        if args.arm == "effort":                             # opt-in: the arm joints are torque/force driven (arm controller)
            arm_eff = [n for n in ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint") if n in jorder]
            held = [n for n in held if n not in arm_eff]     # the shear stays held
            for n in arm_eff:                                # force range = URDF effort limit (motors.yaml)
                ET.SubElement(act, "motor", name=n, joint=n, ctrllimited="true", ctrlrange=fmt([-eff[n], eff[n]]))
        if args.shear == "effort" and "right_blade_joint" in jorder:   # opt-in: shear torque driven (blade_controller)
            held = [n for n in held if n != "right_blade_joint"]          # the left blade follows by the mimic equality
            ET.SubElement(act, "motor", name="right_blade_joint", joint="right_blade_joint", ctrllimited="true",
                          ctrlrange=fmt([-eff["right_blade_joint"], eff["right_blade_joint"]]))
        if args.track == "A":
            for n in rear + (steer if lk_info is None else []):
                ET.SubElement(act, "motor", name=n, joint=n, ctrllimited="true", ctrlrange=fmt([-eff[n], eff[n]]))
            if lk_info is not None:                          # ONE steering motor: force on the nut (stepper -> belt -> screw)
                F = lk_info["nut_force_max"]
                ET.SubElement(act, "motor", name=lk_info["nut_joint"], joint=lk_info["nut_joint"], ctrllimited="true", ctrlrange=fmt([-F, F]))
        else:
            md = mot_all["drive_options"][mot_all["default_drive"]]
            Ts = md["motor_stall_torque"]; w0 = md["motor_no_load_rpm"] * 2 * math.pi / 60
            gear = md["gearbox_ratio"] * md["ratio"]; eta = md["gearbox_efficiency"] * md["efficiency"]
            ten = ET.SubElement(root, "tendon"); fx = ET.SubElement(ten, "fixed", name="differential")
            for n in rear: ET.SubElement(fx, "joint", joint=n, coef="0.5")
            # tau_motor = eta*Ts*u - eta*(Ts/w0)*w_motor (at the motor shaft); tendon force = gear * tau_motor
            ET.SubElement(act, "general", name="drive_motor", tendon="differential", gear=fmt(gear), ctrllimited="true",
                          ctrlrange="-1 1", gaintype="fixed", gainprm=fmt([eta * Ts]), biastype="affine",
                          biasprm=fmt([0, 0, -eta * Ts / w0]))
            st = cfg["steering_track_b"]
            for n in steer:
                ET.SubElement(act, "position", name=n, joint=n, kp=fmt(st["kp"]), kv=fmt(st["kv"]),
                              forcelimited="true", forcerange=fmt([-eff[n], eff[n]]))
    ah = cfg["arm_hold"]
    for n in held:
        kp = ah["kp_lift"] if n == "lift_joint" else ah["kp_revolute"]
        ET.SubElement(act, "position", name=f"hold_{n}", joint=n, kp=fmt(kp), kv=fmt(ah["kv_ratio"] * kp),
                      forcelimited="true", forcerange=fmt([-eff[n], eff[n]]))

    # sensors
    sen = ET.SubElement(root, "sensor")
    for t in ("framepos", "framequat", "framelinvel", "frameangvel"):
        ET.SubElement(sen, t, name=f"base_{t}", objtype="site", objname="base_footprint")
    for n in rear + steer + [w for w in jorder if w.startswith("front") and w.endswith("wheel_joint")] + ([lk_info["nut_joint"]] if lk_info else []):
        ET.SubElement(sen, "jointvel", name=f"vel_{n}", joint=n); ET.SubElement(sen, "jointpos", name=f"pos_{n}", joint=n)
    # rear-wheel force/torque at the wheel joint, in the spinning wheel frame (as Gazebo's joint FT sensors, which
    # live_plot.py reads). ft_site_flip rotates the site 180 deg about the wheel axis if MuJoCo's sign convention is the
    # opposite of Gazebo's (verified against the contact force, see the launch README).
    for jn in rear:
        wl = jby[jn].find("child").get("link"); wb = next(b for b in root.iter("body") if b.get("name") == wl)
        q = R_quat(rpy_R(0, math.pi, 0)) if args.ft_site_flip else np.array([1.0, 0, 0, 0])
        ET.SubElement(wb, "site", name=f"{jn}_ft", pos="0 0 0", quat=fmt(q), size="0.01")
        ET.SubElement(sen, "force", name=f"{jn}_ft_force", site=f"{jn}_ft")
        ET.SubElement(sen, "torque", name=f"{jn}_ft_torque", site=f"{jn}_ft")
    if args.actuation == "firmware":                     # IMU, measurement only and massless (student 2026-11-26); position ASSUMED = base_link origin
        bl = next(b for b in root.iter("body") if b.get("name") == "base_link"); ET.SubElement(bl, "site", name="imu_site", pos="0 0 0", size="0.005")
        ET.SubElement(sen, "gyro", name="imu_gyro", site="imu_site"); ET.SubElement(sen, "accelerometer", name="imu_accel", site="imu_site")
    for a_ in act: ET.SubElement(sen, "actuatorfrc", name=f"frc_{a_.get('name')}", actuator=a_.get("name"))
    if aisle is not None: aisle.add_plugin(root, sen)   # greenhouse.leaf_cut (greenhouse_mujoco_plugins)
    q_extra = aisle.qpos_extra if aisle is not None else []

    # keyframes from the SRDF arm states (base on the ground, wheels at 0); ctrl holds the arm there
    kf = ET.SubElement(root, "keyframe")
    a_names = [a_.get("name") for a_ in act]
    for sname in ("home", "stow", "ready"):
        st_ = states.get(sname)
        if st_ is None: continue
        qpos = list(xyz0 + [0, 0, args.clearance]) + list(R_quat(R0)) + [st_.get(n, 0.0) for n in jorder] + q_extra
        ctrl = [st_.get(a.replace("hold_", ""), 0.0) if a.startswith("hold_") else 0.0 for a in a_names]
        ET.SubElement(kf, "key", name=sname, qpos=fmt(qpos), **({"ctrl": fmt(ctrl)} if ctrl else {}))
    if lk_info is not None:                              # CAD export pose of the linkage (left turn), for check_mjcf.py
        st_ = dict(states.get("home", {})); st_.update(lk_info["export_qpos"])
        qpos = list(xyz0 + [0, 0, args.clearance]) + list(R_quat(R0)) + [st_.get(n, 0.0) for n in jorder] + q_extra
        ET.SubElement(kf, "key", name="cad_export", qpos=fmt(qpos), **({"ctrl": fmt([0.0] * len(a_names))} if a_names else {}))

    meta = dict(track=args.track, tank_fill=args.tank_fill, slope_deg=args.slope_deg, mu=mu, mu_tire=mu_tire, crr=crr,
                r_wheel=r_w, rolling_model=rolling_model, mu_roll=mu_roll if rolling_model == "contact" else None,
                static_wheel_loads_N={k: round(v, 2) for k, v in static_N.items()},
                wheel_frictionloss_Nm={k: round(v, 4) for k, v in wheel_frictionloss.items()},
                solref=solref, excludes=n_ex, world=args.world, **meta_world, steering_model=steering_model,
                **({"linkage": {k: v for k, v in lk_info.items() if k not in ("connects", "export_qpos", "table_angle", "table_position")}} if lk_info else {}),
                joints=jorder, actuators=a_names, **({"arm": args.arm} if args.arm != "hold" else {}),
                **({"shear": args.shear} if args.shear != "hold" else {}))
    root.insert(0, ET.Comment(" generated by greenhouse_robot_mujoco/scripts/generate_mjcf.py; do not edit. " +
                              " ".join(f"{k}={v}" for k, v in meta.items() if k not in ("joints", "actuators")) + " "))
    if d405 and root.find("visual") is None:                       # offscreen buffer for the D405 stream (the tomato aisle sets a larger one)
        ET.SubElement(ET.SubElement(root, "visual"), "global", offwidth=str(D405_RES[0]), offheight=str(D405_RES[1]))
    ET.indent(root)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    ET.ElementTree(root).write(args.out, encoding="unicode")
    if lk_info is not None:                              # sidecar for the launch file (controller table, nut data)
        json.dump({k: v for k, v in lk_info.items() if k not in ("connects",)}, open(os.path.splitext(args.out)[0] + ".linkage.json", "w"), indent=1)
    if aisle is not None:                                # manifest of this exact model (targets, stop poses, IK, cameras)
        json.dump(aisle.manifest(), open(os.path.splitext(args.out)[0] + ".aisle.json", "w"), indent=1)
    return meta


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--track", choices=["A", "B"], required=True)
    p.add_argument("--tank-fill", type=float, default=0.0)
    p.add_argument("--slope-deg", type=float, default=0.0)
    p.add_argument("--tyre-grip", action="store_true", help="tyres hold still under small loads (5 N at the wrist turned the parked robot 2.7 deg/min without it); the friction limit mu is unchanged")
    p.add_argument("--mu", type=float); p.add_argument("--crr", type=float)
    p.add_argument("--mu-rear-left", type=float); p.add_argument("--mu-rear-right", type=float)
    p.add_argument("--clearance", type=float, default=0.002, help="initial height of the footprint above the floor [m]")
    p.add_argument("--visual", action="store_true", help="add the CAD visual meshes (rendering only)")
    p.add_argument("--world", choices=["flat", "greenhouse", "tomato_aisle"], default="flat",
                   help="greenhouse = soil + the Gazebo 5 deg ramp (ramp_5deg.world) + platform + down-ramp; tomato_aisle = "
                        "one aisle of young tomato plants with cuttable target leaves (config/tomato_aisle.yaml, needs the "
                        "greenhouse.leaf_cut plugin of greenhouse_mujoco_plugins), manifest <out>.aisle.json")
    p.add_argument("--scene", choices=["clean", "real"], default="clean", help="tomato_aisle: clean = the original scene; real = bent stalks, dense "
                   "foliage, changing light (config/tomato_aisle_real.yaml)")
    p.add_argument("--leaf-stiffness", type=float, default=None, help="--scene real: stiffness of the leaf stalk material in MPa instead of real: soft: E_MPa (sensitivity runs)")
    p.add_argument("--scene-seed", type=int, default=1, help="--scene real: another number = another greenhouse")
    p.add_argument("--d405", choices=["auto", "on", "off"], default="auto",
                   help="camera d405_color on the wrist's camera_color_optical_frame site (640x360, fovy 58; perception step). auto = "
                        "only in the tomato_aisle world (the launch files do not auto-register the MJCF cameras there)")
    p.add_argument("--record", default="", help="tomato_aisle: path prefix for the leaf_cut state recording (env LEAF_CUT_RECORD overrides)")
    p.add_argument("--platform-length", type=float, default=3.0, help="level platform at the top of the ramp [m]")
    p.add_argument("--rolling-model", choices=["joint_coulomb", "contact"], help="override config contact.rolling_model")
    p.add_argument("--steering", choices=["linkage", "kingpin"], help="steering model (default: linkage on Track A, kingpin on Track B)")
    p.add_argument("--ft-site-flip", action="store_true", help="rotate the wheel FT sites 180 deg about the wheel axis")
    p.add_argument("--arm", choices=["hold", "effort"], default="hold",
                   help="hold = arm held by position actuators (default); effort = motor actuators on the 4 arm joints "
                        "(URDF effort limits) for the arm controller, shear still held")
    p.add_argument("--shear", choices=["hold", "effort"], default="hold",
                   help="hold = shear held by a position actuator (default); effort = `motor` actuator on right_blade_joint "
                        "(URDF effort limit) for blade_controller (GripperActionController, effort)")
    p.add_argument("--actuation", choices=["effort", "firmware"], default="effort",
                   help="effort = the existing actuators (default, outputs unchanged). firmware = NO actuators: the simulated ESP32 "
                        "(greenhouse_esp32_sim) applies every arm / wheel / nut / blade force; blade properties as --shear effort; steering "
                        "nut armature removed (the stepper rotor is a model state); differential tendon with the SG775 rotor inertia as "
                        "armature; leaf_cut hold_steps scaled to the model timestep. Track A only.")
    p.add_argument("--config", default=os.path.join(HERE, "..", "config", "mujoco_model.yaml"))
    p.add_argument("--out", required=True)
    meta = build(p.parse_args())
    print("wrote", p.parse_args().out, {k: v for k, v in meta.items() if k not in ("joints",)})


if __name__ == "__main__":
    main()
