#!/usr/bin/env python3
"""Generate the cleaned robot-body xacro + sanitized meshes from the SW2URDF export.

Strategy: every new link gets a clean frame defined *at the CAD (export) configuration*.
Mesh/inertial origins = inv(T_new) * T_old, so the CAD geometry is preserved exactly.
Joint origins = inv(T_parent) * T_child * inv(motion(q_export)), so q_export reproduces
the CAD pose and q = 0 is the clean "home" (wheels straight, arm stretched along +x).

Usage: generate_body.py <export_pkg_dir> <description_pkg_dir>
"""
import sys, os, json, math, shutil
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from urdf_tools import load_urdf, fk, read_stl, T_from, Rz, inv, R_to_rpy, rpy_to_R

src, dst = sys.argv[1], sys.argv[2]
links, joints = load_urdf(os.path.join(src, "urdf/Assem6_urdf.urdf"))
# Masses/COMs/inertias from the calibrated bottom-up mass model (tools/mass_model.py -> mass_model.json), in the
# EXPORT link frames. Replaces the SW2URDF values (exported without materials, ~1000 kg/m3 for the arm).
MASS_MODEL = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mass_model.json")))
for _old, _mp in MASS_MODEL.items():
    if _old.startswith("_") or _old not in links:
        continue
    links[_old].update(mass=_mp["mass"], com=np.array(_mp["com"]), com_rpy=np.zeros(3), I=np.array(_mp["I"]))
W = fk(links, joints)  # export (CAD) pose, all in base_link

# ----------------------------------------------------------------- mesh mapping
MESH = {  # old link name -> sanitized mesh file
    "base_link": "base_link.stl",
    "RR WHEEL": "rear_right_wheel.stl", "RL WHEEL": "rear_left_wheel.stl",
    "FL WHEEL": "front_left_wheel.stl", "FR wheel": "front_right_wheel.stl",
    "SJ L": "front_left_knuckle.stl", "SJ R": "front_right_knuckle.stl",
    "Steering ": "steering_rack_nut.stl", "SJ1 ": "steering_rod.stl",
    "SJ M1": "steering_link_left.stl", "SJ M2": "steering_link_right.stl",
    "PRISMATIC": "lift_carriage.stl", "R1": "arm_link1.stl", "R2 ": "arm_link2.stl",
    "R3 ": "wrist_cutter.stl", "RIGHT BLADE ": "right_blade.stl", "LEFT BLADE": "left_blade.stl",
}
os.makedirs(os.path.join(dst, "meshes"), exist_ok=True)
for old, new in MESH.items():
    shutil.copyfile(os.path.join(src, "meshes", links[old]["mesh"].split("/")[-1]), os.path.join(dst, "meshes", new))

# ----------------------------------------------------------------- geometry
def axis_world(jname):
    j = joints[jname]
    return W[j["child"]][:3, :3] @ j["axis"]

T_new, q_export, info = {}, {}, {}
T_new["base_link"] = np.eye(4)
GROUND_Z = -0.2231  # lowest wheel point (rear: -0.12017-0.10292, front: -0.12-0.103)

# rear wheels: frame at tire mid-plane, base-aligned, spin axis +y
TIRE_OFF = 0.0013  # tire mid-plane offset along the exported mesh z (measured from STL)
for new, old, s in [("rear_right_wheel_link", "RR WHEEL", +1), ("rear_left_wheel_link", "RL WHEEL", -1)]:
    c = W[old][:3, 3] + W[old][:3, 2] * s * TIRE_OFF
    T_new[new] = T_from(c)
    q_export[new.replace("_link", "_joint")] = 0.0

# front: kingpins (vertical) at the knuckle frames; steering angle recovered from wheel axis
KINGPIN = {"left": np.array([0.19, 0.14]), "right": np.array([0.19, -0.14])}
for side, wold, kold, jw, off in [("left", "FL WHEEL", "SJ L", "FL WHEEL JOINT ", +0.0013),
                                  ("right", "FR wheel", "SJ R", "FR wheel joint ", -0.0007)]:
    a = axis_world(jw)                              # exported spin axis in base
    theta = math.atan2(a[0], -a[1])                 # steer angle s.t. Rz(theta)*(0,1,0) || a
    wc = W[wold][:3, 3] + off * a / np.linalg.norm(a)
    kp = np.array([*KINGPIN[side], wc[2]])
    T_new[f"front_{side}_steering_link"] = T_from(kp, (0, 0, theta))
    T_new[f"front_{side}_wheel_link"] = T_from(wc, (0, 0, theta))
    q_export[f"front_{side}_steering_joint"] = theta
    q_export[f"front_{side}_wheel_joint"] = 0.0
    # straight-ahead wheel centre for the report
    info[f"front_{side}_wheel_center_straight"] = (inv(T_new[f"front_{side}_steering_link"]) @ np.append(wc, 1))[:3] + kp
    info[f"front_{side}_steer_export_deg"] = math.degrees(theta)

# arm
T_new["lift_link"] = T_from(W["PRISMATIC"][:3, 3]); q_export["lift_joint"] = 0.0
v1 = W["R2 "][:3, 3] - W["R1"][:3, 3]
phi1 = math.atan2(v1[1], v1[0])
T_new["arm_link1"] = T_from(W["R1"][:3, 3], (0, 0, phi1)); q_export["shoulder_joint"] = phi1
v2 = W["R3 "][:3, 3] - W["R2 "][:3, 3]
phi2 = math.atan2(v2[1], v2[0])
T_new["arm_link2"] = T_from(W["R2 "][:3, 3], (0, 0, phi2)); q_export["elbow_joint"] = phi2 - phi1
R3 = W["R3 "][:3, :3]
# Wrist PITCH axis fitted from the CAD (tools/fit_wrist_axis.py): the NEMA11 face ring on R2's tip is a perfect
# plane (planarity 0.000) at y=-0.030 in the R3 frame, centred on the R3 origin, with normal (0, 0.9992, -0.0389).
# In base_link that is (0.214, 0.977, 0.000): horizontal and 85.7 deg from the forearm.
NEMA11_NORMAL_IN_R3 = np.array([0.0, 0.9992, -0.0389])
a_w = R3 @ NEMA11_NORMAL_IN_R3; a_w /= np.linalg.norm(a_w)
up = np.array([0.0, 0.0, 1.0])
z0 = up - (up @ a_w) * a_w; z0 /= np.linalg.norm(z0)      # wrist z at q=0: as vertical as the axis allows
x0 = np.cross(a_w, z0)                                    # wrist x at q=0: horizontal, forward
R0 = np.column_stack([x0, a_w, z0])
# zero pitch = blade plane level: rotate about the axis until the blade-plane normal (R3 z), projected
# perpendicular to the axis, is vertical. The CAD pose is then q = q_cad_pitch.
n = R3[:, 2]; n_p = n - (n @ a_w) * a_w; n_p /= np.linalg.norm(n_p)
q_cad_pitch = math.atan2(np.cross(z0, n_p) @ a_w, z0 @ n_p)
Ry = np.array([[math.cos(q_cad_pitch), 0, math.sin(q_cad_pitch)], [0, 1, 0], [-math.sin(q_cad_pitch), 0, math.cos(q_cad_pitch)]])
T_new["wrist_link"] = np.eye(4); T_new["wrist_link"][:3, :3] = R0 @ Ry; T_new["wrist_link"][:3, 3] = W["R3 "][:3, 3]
q_export["wrist_pitch_joint"] = q_cad_pitch
psi = math.atan2(x0[1], x0[0])
info["wrist_axis_in_base"] = a_w
info["blade_normal_residual_roll_deg"] = math.degrees(math.asin(abs(n @ a_w)))

# blades: pivot = measured pin-hole centres (in R3 export frame), orientation = R3 export (plate normal)
PIVOT = {"right": (0.1164, -0.0699), "left": (0.1164, -0.0481)}
for side, old in [("right", "RIGHT BLADE "), ("left", "LEFT BLADE")]:
    z = (inv(W["R3 "]) @ W[old])[2, 3]
    p_r3 = np.array([*PIVOT[side], z, 1.0])
    # frame orientation = wrist frame (level); the 2.23 deg roll of the exported R3 CS is NOT physical (reviewer: cutter level in CAD)
    T = T_new["wrist_link"].copy(); T[:3, 3] = (W["R3 "] @ p_r3)[:3]
    T_new[f"{side}_blade_link"] = T
    q_export[f"{side}_blade_joint"] = 0.0

# ----------------------------------------------------------------- tree definition
# (joint, type, parent, child, axis, lower, upper, effort, velocity, damping, friction, comment)
WRIST_LO, WRIST_HI = -1.57, 1.57  # PLACEHOLDER; CAD mesh sweep: cutter+blades clear the forearm over +-1.6 rad
J = [
    ("rear_right_wheel_joint", "continuous", "base_link", "rear_right_wheel_link", (0, 1, 0), None, None, 20.0, 10.0, 0.0, "${wheel_friction_rear}", "drive wheel"),
    ("rear_left_wheel_joint", "continuous", "base_link", "rear_left_wheel_link", (0, 1, 0), None, None, 20.0, 10.0, 0.0, "${wheel_friction_rear}", "drive wheel"),
    ("front_right_steering_joint", "revolute", "base_link", "front_right_steering_link", (0, 0, 1), -0.70, 0.70, 10.0, 1.5, 0.1, 0.0, "kingpin"),
    ("front_left_steering_joint", "revolute", "base_link", "front_left_steering_link", (0, 0, 1), -0.70, 0.70, 10.0, 1.5, 0.1, 0.0, "kingpin"),
    ("front_right_wheel_joint", "continuous", "front_right_steering_link", "front_right_wheel_link", (0, 1, 0), None, None, 20.0, 10.0, 0.0, "${wheel_friction_front}", "passive"),
    ("front_left_wheel_joint", "continuous", "front_left_steering_link", "front_left_wheel_link", (0, 1, 0), None, None, 20.0, 10.0, 0.0, "${wheel_friction_front}", "passive"),
    ("lift_joint", "prismatic", "base_link", "lift_link", (0, 0, 1), 0.0, "${lift_upper}", 200.0, 0.05, 20.0, 0.0, "lead-screw lift; upper limit = xacro arg lift_upper, derived from the CAD (see URDF_ANALYSIS.md)"),
    ("shoulder_joint", "revolute", "lift_link", "arm_link1", (0, 0, 1), -1.57, 1.57, 5.0, 1.5, 0.05, 0.0, "SCARA J1"),
    ("elbow_joint", "revolute", "arm_link1", "arm_link2", (0, 0, 1), -2.50, 2.50, 5.0, 1.5, 0.05, 0.0, "SCARA J2"),
    ("wrist_pitch_joint", "revolute", "arm_link2", "wrist_link", (0, 1, 0), WRIST_LO, WRIST_HI, 1.0, 2.0, 0.02, 0.0, "wrist PITCH (NEMA11 direct drive, horizontal axis fitted from CAD); q=0 blades level, +q = nose down"),
    ("right_blade_joint", "revolute", "wrist_link", "right_blade_link", (0, 0, -1), 0.0, 0.1745, 2.0, 3.0, 0.005, 0.0, "shear, +q opens"),
    ("left_blade_joint", "revolute", "wrist_link", "left_blade_link", (0, 0, 1), 0.0, 0.1745, 2.0, 3.0, 0.005, 0.0, "shear, mimics right"),
]
# ----------------------------------------------------------------- joint limits from motors.yaml
import yaml
MOTORS = yaml.safe_load(open(os.path.join(dst, "..", "greenhouse_robot_bringup", "config", "motors.yaml")))
MOTORS["rear_wheels"] = MOTORS["drive_options"][MOTORS["default_drive"]]   # the drive selected in motors.yaml
MOTOR_OF = {"rear_right_wheel_joint": "rear_wheels", "rear_left_wheel_joint": "rear_wheels",
            "front_right_steering_joint": "steering", "front_left_steering_joint": "steering",
            "lift_joint": "lift_joint", "shoulder_joint": "shoulder_joint", "elbow_joint": "elbow_joint",
            "wrist_pitch_joint": "wrist_pitch_joint", "right_blade_joint": "right_blade_joint", "left_blade_joint": "right_blade_joint"}
def motor_limits(joint):
    m = MOTORS[MOTOR_OF[joint]]
    if "lead" in m:   # lead screw: force and linear speed
        return 2 * math.pi * m["efficiency"] * m["torque"] / m["lead"], m["max_speed"] / (2 * math.pi) * m["lead"]
    # velocity: motor speed cap, reduced to the sized operating limit (motors.yaml joint_velocity) where one is given
    return m["torque"] * m["ratio"] * m["efficiency"] / m.get("shared_by", 1), min(m["max_speed"] / m["ratio"], m.get("joint_velocity", float("inf")))
J = [(jn, jt, par, ch, ax, lo, hi, *(motor_limits(jn) if jn in MOTOR_OF else (eff, vel)), damp, fric, note)
     for (jn, jt, par, ch, ax, lo, hi, eff, vel, damp, fric, note) in J]

OLD_OF = {"base_link": "base_link", "rear_right_wheel_link": "RR WHEEL", "rear_left_wheel_link": "RL WHEEL",
          "front_right_steering_link": "SJ R", "front_left_steering_link": "SJ L",
          "front_right_wheel_link": "FR wheel", "front_left_wheel_link": "FL WHEEL",
          "lift_link": "PRISMATIC", "arm_link1": "R1", "arm_link2": "R2 ", "wrist_link": "R3 ",
          "right_blade_link": "RIGHT BLADE ", "left_blade_link": "LEFT BLADE"}
MAT = {"base_link": "gh_frame", "lift_link": "gh_aluminium", "arm_link1": "gh_frame", "arm_link2": "gh_aluminium",
       "wrist_link": "gh_aluminium", "right_blade_link": "gh_blade", "left_blade_link": "gh_blade",
       "front_right_steering_link": "gh_aluminium", "front_left_steering_link": "gh_aluminium"}


def motion(jtype, axis, q):
    a = np.array(axis, float)
    if jtype == "prismatic":
        return T_from(a * q)
    if abs(q) < 1e-12:
        return np.eye(4)
    a = a / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4); T[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K
    return T


def f(x):
    s = f"{x:.6f}"
    return "0" if s in ("0.000000", "-0.000000") else s.rstrip("0").rstrip(".")


def xyz_rpy(T):
    return " ".join(f(v) for v in T[:3, 3]), " ".join(f(v) for v in R_to_rpy(T[:3, :3]))


def mesh_vertices_in(new_link, old_link):
    v, _ = read_stl(os.path.join(src, "meshes", links[old_link]["mesh"].split("/")[-1]))
    T = inv(T_new[new_link]) @ W[old_link]
    return (T[:3, :3] @ v.T).T + T[:3, 3], T


def inertial_xml(new_link, old_link, extra_note=""):
    l = links[old_link]
    T = inv(T_new[new_link]) @ W[old_link]
    com = (T @ np.append(l["com"], 1))[:3]
    R = T[:3, :3] @ rpy_to_R(*l["com_rpy"])
    I = R @ l["I"] @ R.T
    ev = np.linalg.eigvalsh(I)
    return (f'    <inertial>\n      <!-- mass model (tools/mass_model.py, calibrated; see MASS_AND_DRIVETRAIN.md) for export link {old_link.strip()!r}, re-expressed in the new frame.'
            f' principal moments {ev[0]:.3e} {ev[1]:.3e} {ev[2]:.3e}{extra_note} -->\n'
            f'      <origin xyz="{" ".join(f(v) for v in com)}" rpy="0 0 0"/>\n'
            f'      <mass value="{f(l["mass"])}"/>\n'
            f'      <inertia ixx="{I[0,0]:.6e}" ixy="{I[0,1]:.6e}" ixz="{I[0,2]:.6e}" iyy="{I[1,1]:.6e}" iyz="{I[1,2]:.6e}" izz="{I[2,2]:.6e}"/>\n'
            f'    </inertial>\n')


def visual_xml(new_link, old_link, mat, name=None):
    _, T = mesh_vertices_in(new_link, old_link)
    xyz, rpy = xyz_rpy(T)
    nm = f' name="{name}"' if name else ""
    return (f'    <visual{nm}>\n      <origin xyz="{xyz}" rpy="{rpy}"/>\n'
            f'      <geometry><mesh filename="package://greenhouse_robot_description/meshes/{MESH[old_link]}"/></geometry>\n'
            f'      <material name="{mat}"/>\n    </visual>\n')


def box_collision(lo, hi, note):
    c = (np.array(lo) + np.array(hi)) / 2; s = np.array(hi) - np.array(lo)
    return (f'    <collision>  <!-- {note} -->\n      <origin xyz="{" ".join(f(v) for v in c)}" rpy="0 0 0"/>\n'
            f'      <geometry><box size="{" ".join(f(v) for v in s)}"/></geometry>\n    </collision>\n')


def bbox_collision(new_link, old_link, pad=0.003):
    v, _ = mesh_vertices_in(new_link, old_link)
    return box_collision(v.min(0) - pad, v.max(0) + pad, "simplified: axis-aligned bounding box of the CAD mesh (+3 mm)")


def jaw_collision(new_link, old_link):
    """Shear jaw: an 8 mm strip along the closing face, from the pivot to the tip. (The bounding boxes of the two blades
    overlap each other, which closes most of the jaw gap; a leaf stalk could not get between them.)"""
    v, _ = mesh_vertices_in(new_link, old_link)
    jaw = v[v[:, 0] > 0.012]                                   # the jaw, ahead of the pivot
    right = "right" in new_link
    inner = jaw[:, 1].max() if right else jaw[:, 1].min()      # closing face (towards the other blade)
    lo_y, hi_y = (inner - 0.008, inner) if right else (inner, inner + 0.008)
    return box_collision((0.004, lo_y, jaw[:, 2].min()), (jaw[:, 0].max(), hi_y, jaw[:, 2].max()),
                         "shear jaw: 8 mm strip along the closing face, pivot to tip, no padding")


out = []
P = out.append
P('<?xml version="1.0"?>\n<!--\n  Greenhouse harvesting robot: robot body (links/joints/inertias).\n'
  '  GENERATED by generate_body.py from the SolidWorks SW2URDF export (Assem6_urdf) - see URDF_ANALYSIS.md.\n'
  '  Do not hand-edit numbers here without updating the analysis; re-run the generator instead.\n\n'
  '  Conventions: REP-103 (x forward, y left, z up). q = 0 is the "home" pose: wheels straight,\n'
  '  arm stretched along +x, shear closed. The CAD pose corresponds to:\n')
for k, v in q_export.items():
    if abs(v) > 1e-9:
        P(f'    {k} = {v:.4f}\n')
P('  Values marked PLACEHOLDER are engineering guesses: replace with datasheet / measured values.\n-->\n'
  '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">\n\n'
  '  <xacro:macro name="greenhouse_robot_body" params="steering_linkage_visuals:=true lift_upper:=0.42 tank_fill_1:=0 tank_fill_2:=0 tank_fill_3:=0 tank_fill_4:=0 wheel_friction_rear:=0 wheel_friction_front:=0">\n\n'
  '  <!-- wheel_friction_rear/front [N m]: rolling resistance as a Coulomb friction torque on the wheel joints\n'
  '       = C_rr x N_wheel x r (an INPUT: sim.launch.py arg crr). -->\n')

# base_footprint + base_link
P('  <link name="base_footprint"/>\n\n'
  f'  <joint name="base_footprint_joint" type="fixed">\n    <!-- ground contact plane: wheel centre z (-0.120) - tyre radius (0.103) -->\n'
  f'    <origin xyz="0 0 {f(-GROUND_Z)}" rpy="0 0 0"/>\n    <parent link="base_footprint"/>\n    <child link="base_link"/>\n  </joint>\n\n')
P('  <link name="base_link">\n')
P(inertial_xml("base_link", "base_link", "; composite of frame, sheets, tower, differential, drive+steering motors, pump, valves, 4 empty tanks, electronics, steering linkage. VERIFY by weighing"))
P(visual_xml("base_link", "base_link", "gh_frame"))
P('    <xacro:if value="${steering_linkage_visuals}">\n'
  '      <!-- Steering rack nut + tie rods, frozen at the CAD pose (closed loop cannot be represented in URDF).\n'
  '           Visual only, they do NOT follow the steering joints. Mass (~0.075 kg) neglected. -->\n')
for old in ["Steering ", "SJ1 ", "SJ M1", "SJ M2"]:
    P("  " + visual_xml("base_link", old, "gh_aluminium", name="steering_" + MESH[old][:-4]).replace("\n    ", "\n      "))
P('    </xacro:if>\n')
# base collisions from slab analysis of the base mesh (see analysis)
P(box_collision((-0.25, -0.165, -0.175), (0.28, 0.165, -0.10), "simplified: under-body (axles, differential)"))
P(box_collision((-0.35, -0.25, -0.10), (0.35, 0.25, 0.10), "simplified: chassis frame"))
P(box_collision((-0.165, -0.18, 0.10), (0.155, 0.215, 0.15), "simplified: tank / pump deck"))
P(box_collision((-0.35, -0.25, 0.15), (0.04, 0.25, 0.45), "simplified: rear structure + lower tower"))
P(box_collision((-0.03, -0.105, 0.45), (0.05, 0.095, 0.793), "simplified: lift tower (guide shafts, lead screw)"))
P('  </link>\n\n')

WHEEL_R, WHEEL_W = 0.103, 0.050
for new in ["rear_right_wheel_link", "rear_left_wheel_link", "front_right_steering_link", "front_left_steering_link",
            "front_right_wheel_link", "front_left_wheel_link", "lift_link", "arm_link1", "arm_link2", "wrist_link",
            "right_blade_link", "left_blade_link"]:
    old = OLD_OF[new]
    P(f'  <link name="{new}">\n')
    P(inertial_xml(new, old))
    P(visual_xml(new, old, "gh_tyre" if "wheel" in new else MAT.get(new, "gh_aluminium")))
    if "wheel" in new:
        P(f'    <collision>  <!-- sphere r={WHEEL_R} (tyre radius): one smooth contact point; an ODE cylinder gave contact dips every half turn -->\n'
          f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
          f'      <geometry><sphere radius="{WHEEL_R}"/></geometry>\n    </collision>\n')
    elif "steering" in new:
        P('    <!-- no collision: knuckle is inside the wheel envelope -->\n')
    elif "blade" in new:
        P(jaw_collision(new, old))
    else:
        P(bbox_collision(new, old))
    P('  </link>\n\n')

for (jn, jt, par, ch, ax, lo, hi, eff, vel, damp, fric, note) in J:
    q = q_export[jn]
    T = inv(T_new[par]) @ T_new[ch] @ inv(motion(jt, ax, q))
    xyz, rpy = xyz_rpy(T)
    P(f'  <joint name="{jn}" type="{jt}">  <!-- {note} -->\n    <origin xyz="{xyz}" rpy="{rpy}"/>\n'
      f'    <parent link="{par}"/>\n    <child link="{ch}"/>\n    <axis xyz="{" ".join(str(a) for a in ax)}"/>\n')
    if jt == "continuous":
        P(f'    <limit effort="{eff:.4g}" velocity="{vel:.4g}"/>  <!-- {"from motors.yaml" if jn in MOTOR_OF else "passive wheel: PLACEHOLDER"} -->\n')
    else:
        if jn not in MOTOR_OF: src_ = "PLACEHOLDER limits"
        elif MOTOR_OF[jn] == "steering": src_ = "effort/velocity from motors.yaml; position limits PLACEHOLDER"
        else: src_ = ("effort from motors.yaml; velocity = " + ("operating limit (motors.yaml joint_velocity, arm sizing)" if "joint_velocity" in MOTORS[MOTOR_OF[jn]]
                      else "motors.yaml speed cap") + "; position limits: design values, to be checked against the CAD stops")
        P(f'    <limit lower="{lo}" upper="{hi}" effort="{eff:.4g}" velocity="{vel:.4g}"/>  <!-- {src_} -->\n')
    if jn == "left_blade_joint":
        P('    <mimic joint="right_blade_joint" multiplier="1.0" offset="0.0"/>\n')
    P(f'    <dynamics damping="{damp}" friction="{fric}"/>\n  </joint>\n\n')

# ----------------------------------------------------------------- tool / sensor frames (in wrist frame)
Tw_inv_R3 = inv(T_new["wrist_link"]) @ W["R3 "]   # R3 export frame expressed in wrist_link
def from_r3(p, R=None):
    T = np.eye(4); T[:3, 3] = (Tw_inv_R3 @ np.append(p, 1))[:3]
    T[:3, :3] = Tw_inv_R3[:3, :3] if R is None else R
    return T

tips_mid_x = 0.1164 + 0.7 * ((0.1580 + 0.1573) / 2 - 0.1164)
tcp = from_r3(np.array([tips_mid_x, -0.0588, 0.003]), R=rpy_to_R(0, math.pi / 2, 0))
cam = from_r3(np.array([0.0255, -0.0568, 0.0638]), R=np.eye(3))  # level, x along wrist x (no exported-CS roll)
frames = [
    ("tool0_joint", "wrist_link", "tool0", np.eye(4), "flange frame on the wrist pitch axis, x forward (blades level at q=0)"),
    ("tcp_joint", "wrist_link", "tcp", tcp, "cutting point: blade mid-plane, 70% from pivot to tip (ESTIMATE). z = approach direction"),
    ("camera_joint", "wrist_link", "camera_link", cam, "RealSense D405 front-face centre, measured from the CAD mesh (lens circles). x = viewing direction"),
]
for jn, par, ch, T, note in frames:
    xyz, rpy = xyz_rpy(T)
    P(f'  <link name="{ch}"/>\n  <joint name="{jn}" type="fixed">  <!-- {note} -->\n    <origin xyz="{xyz}" rpy="{rpy}"/>\n'
      f'    <parent link="{par}"/>\n    <child link="{ch}"/>\n  </joint>\n\n')
for nm in ["color", "depth"]:
    P(f'  <link name="camera_{nm}_frame"/>\n  <joint name="camera_{nm}_joint" type="fixed">  <!-- coincident with camera_link: D405 colour and depth both come from the depth imagers; refine by calibration -->\n'
      f'    <origin xyz="0 0 0" rpy="0 0 0"/>\n    <parent link="camera_link"/>\n    <child link="camera_{nm}_frame"/>\n  </joint>\n'
      f'  <link name="camera_{nm}_optical_frame"/>\n  <joint name="camera_{nm}_optical_joint" type="fixed">  <!-- REP-103 optical: z forward, x right, y down -->\n'
      f'    <origin xyz="0 0 0" rpy="{f(-math.pi/2)} 0 {f(-math.pi/2)}"/>\n    <parent link="camera_{nm}_frame"/>\n    <child link="camera_{nm}_optical_frame"/>\n  </joint>\n\n')
# ----------------------------------------------------------------- pesticide liquid (4 tanks; PLACEHOLDER positions)
TK = MASS_MODEL["_tanks"]; TX, TY, TZ = TK["inner"]
P(f'  <!-- 4 pesticide tanks (student: one per pesticide; the CAD has one, not exported). Empty tank shells are part of\n'
  f'       base_link (mass model). Liquid = water-density block, {TK["cap_l"]} L per tank, interior {TX}x{TY}x{TZ} m,\n'
  f'       fill 0..1 via xacro args tank_fill_N. PLACEHOLDER positions until the CAD has 4 tanks. Static load only (no slosh). -->\n')
P('  <xacro:macro name="gh_tank_liquid" params="n x y fill">\n'
  f'    <xacro:property name="h" value="${{max(fill, 0.005) * {TZ}}}"/>\n'
  f'    <xacro:property name="m" value="${{max(fill * {TX * TY * TZ * 1000.0:.4f}, 0.001)}}"/>\n'
  '    <link name="tank_${n}_liquid_link">\n      <inertial>\n'
  '        <origin xyz="0 0 ${h / 2}" rpy="0 0 0"/>\n        <mass value="${m}"/>\n'
  f'        <inertia ixx="${{m * ({TY}**2 + h**2) / 12}}" ixy="0" ixz="0" iyy="${{m * ({TX}**2 + h**2) / 12}}" iyz="0" izz="${{m * ({TX}**2 + {TY}**2) / 12}}"/>\n'
  '      </inertial>\n    </link>\n'
  '    <joint name="tank_${n}_liquid_joint" type="fixed">\n'
  f'      <origin xyz="${{x}} ${{y}} {TK["z0"] + 0.003}" rpy="0 0 0"/>\n'
  '      <parent link="base_link"/>\n      <child link="tank_${n}_liquid_link"/>\n    </joint>\n  </xacro:macro>\n')
for k, (x, y) in enumerate(TK["xy"], 1):
    P(f'  <xacro:gh_tank_liquid n="{k}" x="{x}" y="{y}" fill="${{tank_fill_{k}}}"/>\n')
P('\n  </xacro:macro>\n</robot>\n')

with open(os.path.join(dst, "urdf", "greenhouse_robot_body.xacro"), "w") as fh:
    fh.write("".join(out))

wb = T_new["front_left_steering_link"][0, 3] - T_new["rear_left_wheel_link"][0, 3]
info.update({
    "q_export": q_export, "phi1": phi1, "phi2": phi2, "psi_wrist": psi,
    "wheelbase": wb, "rear_track": T_new["rear_left_wheel_link"][1, 3] - T_new["rear_right_wheel_link"][1, 3],
    "kingpin_track": KINGPIN["left"][1] - KINGPIN["right"][1],
    "rear_wheel_centres": [T_new["rear_left_wheel_link"][:3, 3], T_new["rear_right_wheel_link"][:3, 3]],
    "link1_length": float(np.linalg.norm(v1[:2])), "link2_length": float(np.linalg.norm(v2[:2])),
    "tcp_in_wrist": tcp[:3, 3], "camera_in_wrist": cam[:3, 3],
})
print(json.dumps(info, indent=1, default=lambda o: np.round(o, 5).tolist() if isinstance(o, np.ndarray) else float(o)))
