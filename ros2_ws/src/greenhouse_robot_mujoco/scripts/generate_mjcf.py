#!/usr/bin/env python3
"""Generate the MuJoCo (MJCF) model of the greenhouse robot from its URDF (MUJOCO_BASE_PLAN.md §4).

One URDF link -> one MJCF body (frame = the URDF link frame), so every mass, centre of mass and inertia stays traceable;
massless fixed frames (tcp, tool0, camera frames) become sites. Nothing is added to the robot: the tendon of Track B
models the existing open differential.

  --track A   ros2_control (mujoco_ros2_control): `motor` actuators on the 2 rear wheels and 2 kingpins (effort), the
              equal split and motor line stay in DifferentialEffortController, as in Gazebo
  --track B   motor in the loop: the SG775 as a `general` actuator (linear torque-speed line, PWM duty command) on a
              fixed tendon 1/2 q_rl + 1/2 q_rr = the open differential; kingpins as position actuators
Both: the arm and shear are held at a keyframe pose by position actuators; wheel-ground contact via explicit pairs
(condim 6: sliding mu, torsional mu*patch*3pi/16, rolling mu_roll = C_rr * r); self-collision exclusions from the
MoveIt SRDF; slope by tilted gravity. Pure XML: no MuJoCo import (runs with the system Python + xacro).

  python3 generate_mjcf.py --track B --tank-fill 1 --slope-deg 5 --out models/robot_B_full_5deg.xml"""
import argparse, math, os, subprocess, sys, xml.etree.ElementTree as ET
import numpy as np, yaml

HERE = os.path.dirname(os.path.abspath(__file__))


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


def expand_urdf(tank_fill):
    xa = os.path.join(share("greenhouse_robot_description"), "urdf", "greenhouse_robot.urdf.xacro")
    out = subprocess.run(["xacro", xa, "use_ros2_control:=false", *[f"tank_fill_{k}:={tank_fill}" for k in (1, 2, 3, 4)]],
                         capture_output=True, text=True, check=True).stdout
    return out.replace("package://", os.path.dirname(share("greenhouse_robot_description")) + "/")


def srdf_info():
    s = ET.parse(os.path.join(share("greenhouse_robot_moveit_config"), "config", "greenhouse_robot.srdf")).getroot()
    excl = sorted({tuple(sorted((d.get("link1"), d.get("link2")))) for d in s.findall("disable_collisions")})
    states = {g.get("name"): {j.get("name"): float(j.get("value")) for j in g.findall("joint")} for g in s.findall("group_state")}
    return excl, states


def build(args):
    cfg = yaml.safe_load(open(args.config))
    mot_all = yaml.safe_load(open(os.path.join(share("greenhouse_robot_bringup"), "config", "motors.yaml")))
    urdf_s = expand_urdf(args.tank_fill)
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

    # base: free body at the base_footprint pose (footprint on the ground + clearance)
    fj = jby["base_footprint_joint"]; xyz0, R0 = origin(fj)
    base = ET.SubElement(world, "body", name="base_link", pos=fmt(xyz0 + [0, 0, args.clearance]), quat=fmt(R_quat(R0)))
    ET.SubElement(base, "freejoint", name="base_free")
    ET.SubElement(base, "site", name="base_footprint", pos=fmt(-R0.T @ xyz0), quat=fmt(R_quat(R0.T)), size="0.01")
    jorder, meshes, geoms = [], {}, {}

    def add_link(link, body):
        l = links[link]
        i = l.find("inertial")
        if i is not None and float(i.find("mass").get("value")) > 0:
            xyz, R = origin(i); t = i.find("inertia")
            I = np.array([[float(t.get("ixx")), float(t.get("ixy")), float(t.get("ixz"))],
                          [float(t.get("ixy")), float(t.get("iyy")), float(t.get("iyz"))],
                          [float(t.get("ixz")), float(t.get("iyz")), float(t.get("izz"))]])
            Ib = R @ I @ R.T                                         # inertia in the link (body) frame
            ET.SubElement(body, "inertial", pos=fmt(xyz), mass=fmt(float(i.find("mass").get("value"))),
                          fullinertia=fmt([Ib[0, 0], Ib[1, 1], Ib[2, 2], Ib[0, 1], Ib[0, 2], Ib[1, 2]]))
        for k, col in enumerate(l.findall("collision")):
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
                ET.SubElement(b, "joint", **a); jorder.append(j.get("name"))
            add_link(ch, b)

    def add_sites(link, body, xyz, R):                              # massless fixed frames -> sites (composed pose)
        ET.SubElement(body, "site", name=link, pos=fmt(xyz), quat=fmt(R_quat(R)), size="0.005")
        for j in children.get(link, []):
            x2, R2 = origin(j); add_sites(j.find("child").get("link"), body, xyz + R @ x2, R @ R2)

    add_link("base_link", base)

    # contact: self-collision exclusions from the SRDF (single source with MoveIt), wheel-floor pairs, chassis-floor pairs
    contact = ET.SubElement(root, "contact")
    bodies = {b.get("name") for b in root.iter("body")}
    n_ex = 0
    for a, b in excl:
        if a in bodies and b in bodies and geoms.get(a) and geoms.get(b):
            ET.SubElement(contact, "exclude", body1=a, body2=b); n_ex += 1
    tors = mu * c["patch_radius"] * 3 * math.pi / 16
    for gnd in ground:                                   # every ground surface: same tyre-soil parameters
        for w in wheels:
            mw = mu_tire[w]
            tw = mw * c["patch_radius"] * 3 * math.pi / 16
            if rolling_model == "contact":
                ET.SubElement(contact, "pair", name=f"tyre_{w}_{gnd}", geom1=geoms[w][0], geom2=gnd, condim="6",
                              friction=fmt([mw, mw, tw, mu_roll, mu_roll]), solref=solref)
            else:                                        # sliding + torsional (steering at standstill), no rolling term
                ET.SubElement(contact, "pair", name=f"tyre_{w}_{gnd}", geom1=geoms[w][0], geom2=gnd, condim="4",
                              friction=fmt([mw, mw, tw, 0, 0]), solref=solref)
        for n in geoms.get("base_link", []):
            ET.SubElement(contact, "pair", geom1=n, geom2=gnd, condim="3", friction=fmt([mu, mu, 0.005, 0.0001, 0.0001]), solref=solref)

    # equality: the left blade mimics the right one
    eq = ET.SubElement(root, "equality")
    for j in joints:
        m = j.find("mimic")
        if m is not None:
            ET.SubElement(eq, "joint", joint1=j.get("name"), joint2=m.get("joint"),
                          polycoef=fmt([float(m.get("offset", 0)), float(m.get("multiplier", 1)), 0, 0, 0]))

    # actuators
    act = ET.SubElement(root, "actuator")
    eff = {j.get("name"): float(j.find("limit").get("effort")) for j in joints if j.find("limit") is not None and j.find("limit").get("effort")}
    rear = ["rear_right_wheel_joint", "rear_left_wheel_joint"]; steer = ["front_right_steering_joint", "front_left_steering_joint"]
    held = [n for n in ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "right_blade_joint") if n in jorder]
    if args.track == "A":
        for n in rear + steer:
            ET.SubElement(act, "motor", name=n, joint=n, ctrllimited="true", ctrlrange=fmt([-eff[n], eff[n]]))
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
    for n in rear + steer + [w for w in jorder if w.startswith("front") and w.endswith("wheel_joint")]:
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
    for a_ in act: ET.SubElement(sen, "actuatorfrc", name=f"frc_{a_.get('name')}", actuator=a_.get("name"))

    # keyframes from the SRDF arm states (base on the ground, wheels at 0); ctrl holds the arm there
    kf = ET.SubElement(root, "keyframe")
    a_names = [a_.get("name") for a_ in act]
    for sname in ("home", "stow", "ready"):
        st_ = states.get(sname)
        if st_ is None: continue
        qpos = list(xyz0 + [0, 0, args.clearance]) + list(R_quat(R0)) + [st_.get(n, 0.0) for n in jorder]
        ctrl = [st_.get(a.replace("hold_", ""), 0.0) if a.startswith("hold_") else 0.0 for a in a_names]
        ET.SubElement(kf, "key", name=sname, qpos=fmt(qpos), ctrl=fmt(ctrl))

    meta = dict(track=args.track, tank_fill=args.tank_fill, slope_deg=args.slope_deg, mu=mu, mu_tire=mu_tire, crr=crr,
                r_wheel=r_w, rolling_model=rolling_model, mu_roll=mu_roll if rolling_model == "contact" else None,
                static_wheel_loads_N={k: round(v, 2) for k, v in static_N.items()},
                wheel_frictionloss_Nm={k: round(v, 4) for k, v in wheel_frictionloss.items()},
                solref=solref, excludes=n_ex, world=args.world, **meta_world,
                joints=jorder, actuators=a_names)
    root.insert(0, ET.Comment(" generated by greenhouse_robot_mujoco/scripts/generate_mjcf.py; do not edit. " +
                              " ".join(f"{k}={v}" for k, v in meta.items() if k not in ("joints", "actuators")) + " "))
    ET.indent(root)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    ET.ElementTree(root).write(args.out, encoding="unicode")
    return meta


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--track", choices=["A", "B"], required=True)
    p.add_argument("--tank-fill", type=float, default=0.0)
    p.add_argument("--slope-deg", type=float, default=0.0)
    p.add_argument("--mu", type=float); p.add_argument("--crr", type=float)
    p.add_argument("--mu-rear-left", type=float); p.add_argument("--mu-rear-right", type=float)
    p.add_argument("--clearance", type=float, default=0.002, help="initial height of the footprint above the floor [m]")
    p.add_argument("--visual", action="store_true", help="add the CAD visual meshes (rendering only)")
    p.add_argument("--world", choices=["flat", "greenhouse"], default="flat",
                   help="greenhouse = soil + the Gazebo 5 deg ramp (ramp_5deg.world) + platform + down-ramp")
    p.add_argument("--platform-length", type=float, default=3.0, help="level platform at the top of the ramp [m]")
    p.add_argument("--rolling-model", choices=["joint_coulomb", "contact"], help="override config contact.rolling_model")
    p.add_argument("--ft-site-flip", action="store_true", help="rotate the wheel FT sites 180 deg about the wheel axis")
    p.add_argument("--config", default=os.path.join(HERE, "..", "config", "mujoco_model.yaml"))
    p.add_argument("--out", required=True)
    meta = build(p.parse_args())
    print("wrote", p.parse_args().out, {k: v for k, v in meta.items() if k not in ("joints",)})


if __name__ == "__main__":
    main()
