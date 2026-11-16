#!/usr/bin/env python3
"""Bottom-up mass model of the greenhouse robot from CAD shells x materials + catalog parts, calibrated to the
student's data (Model_Data_Checklist). Writes tools/mass_model.json (per EXPORT link: mass, COM, inertia in the export
link frame) consumed by generate_body.py, and tools/work/mass_model_report.md (tables for MASS_AND_DRIVETRAIN.md).

Usage: mass_model.py <export_pkg_dir>
Every number tagged EST/CAT is an estimate or a typical catalog value (NOT fetched/verified) -> see MASS_AND_DRIVETRAIN.md.
"""
import sys, os, json, csv
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from shells import read_tris, shells, mass_props
from urdf_tools import load_urdf, fk

ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
SRC = ARGS[0] if ARGS else "/home/ahmednouh/Assem6_urdf"
HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ materials [kg/m^3]
RHO = {
    "Al6061": 2700.0,          # arm links, frame profiles, C-beam, brackets
    "steel": 7850.0,           # mild-steel sheets, shafts, screws, gears
    "PLA_eff": 1240.0 * 0.55,  # 3D-printed PLA: 3 walls + 30 % infill -> ~0.55 of solid (ASSUMPTION)
    "rubber": 1150.0,          # solid rubber tyre (ASSUMPTION: CAD tyre is solid)
    "PVC": 1400.0,             # pipes / manifold
    "HDPE": 950.0,
    "water": 1000.0,           # pesticide mix ~ water
}
# Student targets (Model_Data_Checklist (1).xlsx, column D = OLD values, mostly assumptions)
TARGET_TOTAL = 35.6
TARGET_COM_STUDENT = np.array([0.3177, 0.0124, 0.2211])   # X from rear axle fwd, Y left, Z above ground
SHEET_ARM = {"PRISMATIC": 0.447, "R1": 0.219, "R2 ": 0.234, "EE": 0.283}
# Tanks (student: 4 separate tanks; CAD has one Tank-1 that was not exported)
TANK_CAP_L = 3.0                       # ASSUMPTION per tank (12 L total)
TANK_INNER = (0.140, 0.110, 0.200)     # x, y, z interior [m] (3.08 L)
TANK_EMPTY_KG = 0.30                   # CAT/EST blow-moulded HDPE 3 L tank + fittings
TANK_XY = [(-0.250, 0.180), (-0.250, 0.060), (-0.250, -0.060), (-0.250, -0.180)]
TANK_Z0 = 0.055                        # tank floor = top of the floor deck (base_link z)

ground_z = -0.2231                     # base_link z of the ground plane
rear_axle_x = -0.200


def box_I(m, sx, sy, sz):
    return np.diag([m * (sy * sy + sz * sz) / 12, m * (sx * sx + sz * sz) / 12, m * (sx * sx + sy * sy) / 12])


def cyl_I(m, r, h, axis):   # solid cylinder, axis index 0/1/2
    a = 0.5 * m * r * r; b = m * (3 * r * r + h * h) / 12
    d = [b, b, b]; d[axis] = a
    return np.diag(d)


class Item:
    def __init__(self, link, group, name, material, source, mass, com, I):
        self.link, self.group, self.name, self.material, self.source = link, group, name, material, source
        self.mass, self.com, self.I = float(mass), np.asarray(com, float), np.asarray(I, float)


def from_shells(link, group, name, material, ts, rho=None, mass=None, source="CAD STL volume (signed tetrahedra)"):
    """Item from one or more triangle soups; density rho or fixed catalog mass (shape-scaled inertia)."""
    props = [mass_props(t) for t in ts]
    V = sum(p[0] for p in props)
    com = sum(p[0] * p[1] for p in props) / V
    Iu = sum(p[2] + p[0] * (np.dot(p[1] - com, p[1] - com) * np.eye(3) - np.outer(p[1] - com, p[1] - com)) for p in props)
    if mass is None:
        mass = V * rho
    I = Iu * (mass / V)
    it = Item(link, group, name, material, source, mass, com, I); it.volume = V
    return it


def composite(items):
    m = sum(i.mass for i in items); c = sum(i.mass * i.com for i in items) / m
    I = sum(i.I + i.mass * (np.dot(i.com - c, i.com - c) * np.eye(3) - np.outer(i.com - c, i.com - c)) for i in items)
    return m, c, I


# ------------------------------------------------------------------ load export
links, joints = load_urdf(os.path.join(SRC, "urdf/Assem6_urdf.urdf"))
W = fk(links, joints)
rows = list(csv.reader(open(os.path.join(SRC, "urdf/Assem6_urdf.csv")))); hdr = rows[0]
CSV = {r[0]: dict(zip(hdr, r)) for r in rows[1:]}


def link_shells(old):
    T = read_tris(os.path.join(SRC, "meshes", links[old]["mesh"].split("/")[-1]))
    r = shells(T); u, inv = np.unique(r, return_inverse=True)
    S = [T[inv == k] for k in range(len(u))]
    S.sort(key=lambda t: -mass_props(t)[0])
    return S


items = []
# ================================================================== base_link (merged mesh -> 82 shells)
B = link_shells("base_link")
def B_(*ids): return [B[i] for i in ids]
base_rules = [  # (shell ids, group, name, material, rho or None, catalog mass or None)
    ((0,), "sheet", "floor deck sheet + edge frame (sheet2/support)", "steel", RHO["steel"], None),
    ((5,), "sheet", "top deck sheet (top-1)", "steel", RHO["steel"], None),
    ((1,), "sheet", "front bulkhead panel + frame (five_hole_back_side / sides)", "steel", RHO["steel"], None),
    ((2,), "frame", "rear-bay U-frame (sides)", "Al6061", RHO["Al6061"], None),
    ((3,), "frame", "lower chassis frame (SQUARE_CUBIC_ASSIMBLY)", "Al6061", RHO["Al6061"], None),
    ((7,), "frame", "rear Pi-frame (back-1)", "Al6061", RHO["Al6061"], None),
    ((14,), "frame", "tower diagonal brace", "Al6061", RHO["Al6061"], None),
    ((20, 21), "frame", "under-floor cross members", "Al6061", RHO["Al6061"], None),
    ((23, 25), "frame", "rear axle bearing rails (rear_bearing_housing)", "Al6061", RHO["Al6061"], None),
    ((29, 30), "frame", "front steering side plates", "Al6061", RHO["Al6061"], None),
    ((26, 27, 31, 33, 38, 41), "frame", "20x20 profile bars", "Al6061", RHO["Al6061"], None),
    ((6,), "tower", "C-beam lift column (clargebeam)", "Al6061", RHO["Al6061"], None),
    ((10,), "tower", "tower top bracket (carrier1/beamstarting)", "Al6061", RHO["Al6061"], None),
    ((24,), "tower", "lift motor mount + coupling (motor_mount)", "Al6061", RHO["Al6061"], None),
    ((32,), "tower", "lift lead screw T8 (spindle)", "steel", RHO["steel"], None),
    ((35, 36), "tower", "lift guide shafts 8 mm", "steel", RHO["steel"], None),
    ((11, 34, 40, 55, 56), "motor", "lift stepper NEMA 23 (76 mm body)", "catalog", None, 1.00),
    ((9, 22, 28), "diff", "open bevel differential, sized (i=3, m2.5 gears + Al housing; drivetrain_sizing.py)", "sized", None, 2.39),
    ((37,), "steering", "steering timing pulley (3709N25)", "Al6061", RHO["Al6061"], None),
    ((48,), "steering", "steering threaded rod M8 (99055A314)", "steel", RHO["steel"], None),
    ((53, 54), "steering", "steering bearing housings", "Al6061", RHO["Al6061"], None),
    ((4, 12), "fluid", "12 V diaphragm pump (Pump-1 + mask-1)", "catalog", None, 0.75),
    ((15, 16, 17, 18, 19), "fluid", "5x Janatics 12 V solenoid valve", "catalog", None, 5 * 0.25),
    ((8,), "fluid", "valve bracket (tank_mount), printed", "PLA_eff", RHO["PLA_eff"], None),
    ((13, 39, 43, 44, 45, 46, 47, 57, 58, 59, 60, 61), "fluid", "manifold, pipes, hoses (PVC)", "PVC", RHO["PVC"], None),
    ((49, 50, 51, 52), "frame", "door hinges / corner blocks", "steel", RHO["steel"], None),
]
used = {i for r in base_rules for i in r[0]}
base_rules.append((tuple(i for i in range(len(B)) if i not in used), "hardware", "small hardware (screws, fittings)", "steel", RHO["steel"], None))
for ids, grp, name, mat, rho, cat in base_rules:
    it = from_shells("base_link", grp, name, mat, B_(*ids), rho=rho, mass=cat,
                     source=("CAT (typical datasheet, not verified); placed on CAD shell" if cat else "CAD STL volume"))
    it.shell_ids = ids; items.append(it)

# frozen steering linkage (visual-only links on base_link): CAD volume x material
for old, mat in [("Steering ", "steel"), ("SJ1 ", "steel"), ("SJ M1", "Al6061"), ("SJ M2", "Al6061")]:
    T = read_tris(os.path.join(SRC, "meshes", links[old]["mesh"].split("/")[-1]))
    v = T.reshape(-1, 3); R = W[old][:3, :3]; p = W[old][:3, 3]
    Tb = (v @ R.T + p).reshape(-1, 3, 3)
    items.append(from_shells("base_link", "steering", f"steering linkage {old.strip()} (frozen, visual-only)", mat, [Tb], rho=RHO[mat]))

# --- buy-in / missing parts NOT in the export meshes (positions = engineering placement, EST)
def add(group, name, mass, com, size, source, link="base_link"):
    items.append(Item(link, group, name, "catalog/est", source, mass, com, box_I(mass, *size)))

add("drive", "drive gearmotor 12 V DC planetary 57 mm, >=7 N.m @ 85 rpm, + mount (sized)", 1.20, (-0.105, -0.030, -0.120), (0.12, 0.045, 0.045), "CAT/EST: not in CAD")
add("steering", "steering stepper NEMA 17 (48 mm) + belt", 0.40, (0.262, -0.110, -0.095), (0.048, 0.042, 0.042), "CAT/EST: not in CAD")
add("electronics", "Jetson Orin Nano devkit", 0.18, (-0.200, 0.000, 0.330), (0.10, 0.08, 0.03), "CAT (typical)")
add("electronics", "Raspberry Pi 4 + case", 0.10, (-0.200, 0.120, 0.330), (0.09, 0.06, 0.03), "CAT (typical)")
add("electronics", "5x TB6600 stepper drivers", 5 * 0.18, (-0.200, -0.050, 0.380), (0.10, 0.25, 0.05), "CAT (typical)")
add("electronics", "BTS7960 + ESP32 + 2x DC-DC + fuses/terminals", 0.40, (-0.200, -0.180, 0.330), (0.10, 0.10, 0.04), "CAT/EST")
add("electronics", "on-robot supply cable 2 m 2x6 mm2 + strain relief", 0.30, (-0.330, 0.000, 0.200), (0.05, 0.10, 0.10), "EST (Cu 53.8 g/m/conductor)")
add("wiring", "wiring harness (motors, sensors, valves)", 0.80, (-0.080, 0.000, 0.150), (0.40, 0.30, 0.30), "EST")
add("hardware", "frame fasteners, T-nuts, corner brackets", 0.60, (-0.050, 0.000, 0.050), (0.60, 0.45, 0.30), "EST")
add("missing", "SK8 x4, 605ZZ x5, GT2 pulley, collars, shoulder screws, nuts (in assembly, not exported)", 0.25, (0.034, 0.000, 0.700), (0.06, 0.15, 0.10), "EST from part names")
# enclosure panels + doors + table + plate + tank enclosure (in assembly, NOT exported; geometry unknown)
# -> modelled as 1 mm mild-steel skin on the rear bay (2 sides + back + 2 doors ~0.62 m2): THE main calibration knob
ENCL_AREA, ENCL_T = 0.62, 0.0010
add("missing", "enclosure panels, doors, table, tank enclosure (not exported)", ENCL_AREA * ENCL_T * RHO["steel"],
    (-0.200, 0.000, 0.230), (0.32, 0.51, 0.37), "EST: 0.62 m2 x 1 mm steel")
for k, (x, y) in enumerate(TANK_XY, 1):
    add("tanks", f"pesticide tank {k} (empty, HDPE 3 L)", TANK_EMPTY_KG, (x, y, TANK_Z0 + 0.105), (0.15, 0.12, 0.21), "CAT/EST")

# ================================================================== wheels / knuckles (shells x materials)
def link_items(old, rules, link=None):
    S = link_shells(old); out = []
    for ids, name, mat, rho, cat in rules:
        if ids == "LAST": ids = (len(S) - 1,)
        if ids == "MIDDLE": ids = tuple(range(1, len(S) - 1))
        it = from_shells(old, "link", name, mat, [S[i] for i in ids if i < len(S)], rho=rho, mass=cat,
                         source="CAT; placed on CAD shell" if cat else "CAD STL volume")
        out.append(it)
    return out

WHEEL_ITEMS = {}
for old in ["RR WHEEL", "RL WHEEL"]:
    WHEEL_ITEMS[old] = link_items(old, [((0,), "solid rubber tyre (rupper)", "rubber", RHO["rubber"], None),
                                        ((1,), "wheel drums/disk", "Al6061", RHO["Al6061"], None),
                                        ((2,), "half-shaft (transimission_shaft)", "steel", RHO["steel"], None)])
for old in ["FL WHEEL", "FR wheel"]:
    WHEEL_ITEMS[old] = link_items(old, [((0,), "solid rubber tyre (rupper)", "rubber", RHO["rubber"], None),
                                        ("MIDDLE", "wheel drums", "Al6061", RHO["Al6061"], None),
                                        ("LAST", "flange bearing BFH12", "steel", RHO["steel"], None)])
KNUCKLE_ITEMS = {old: link_items(old, [((0, 1, 2, 3), "knuckle (steering_angel, housings)", "Al6061", RHO["Al6061"], None)])
                 for old in ["SJ L", "SJ R"]}

# ================================================================== arm (bottom-up, then scaled to spreadsheet masses)
ARM_ITEMS = {
    "PRISMATIC": link_items("PRISMATIC", [((0,), "carriage body incl. 2x NEMA17 (shell merges motors)", "catalog", None, 2 * 0.28 + 0.12),
                                          ((1,), "3-hole plate", "Al6061", RHO["Al6061"], None),
                                          ((2, 3), "SCS8UU linear bearings", "catalog", None, 2 * 0.045),
                                          (tuple(range(4, 25)), "pulleys, shafts, screws", "steel", RHO["steel"], None)]),
    "R1": link_items("R1", [((0,), "link1 plate", "Al6061", RHO["Al6061"], None), ((1,), "GT2 60T pulley", "Al6061", RHO["Al6061"], None)]),
    "R2 ": link_items("R2 ", [((0,), "link2 plate", "Al6061", RHO["Al6061"], None), ((1, 3, 4, 5), "NEMA 11 + bracket", "catalog", None, 0.15),
                              ((2,), "GT2 60T pulley", "Al6061", RHO["Al6061"], None), ((6, 7, 8, 9), "screws", "steel", RHO["steel"], None)]),
    "R3 ": link_items("R3 ", [((0, 2, 3, 4, 5, 6), "cutter body, gears, gear pushers (PLA)", "PLA_eff", RHO["PLA_eff"], None),
                              ((1,), "RealSense D405 + mount", "catalog", None, 0.060)]),
    "RIGHT BLADE ": link_items("RIGHT BLADE ", [((0, 1), "grip arm + linkage (PLA)", "PLA_eff", RHO["PLA_eff"], None)]),
    "LEFT BLADE": link_items("LEFT BLADE", [((0, 1), "grip arm + linkage (PLA)", "PLA_eff", RHO["PLA_eff"], None)]),
}
# shear servo (not modelled as its own shell): MG996R-class 55 g in the servo holder
s = ARM_ITEMS["R3 "][0]
ARM_ITEMS["R3 "].append(Item("R3 ", "link", "shear servo MG996R-class (in servo holder)", "catalog", "CAT (typical)", 0.055, s.com, box_I(0.055, 0.04, 0.02, 0.04)))

# ------------------------------------------------------------------ arm: scale to the spreadsheet masses
arm_est = {k: composite(v) for k, v in ARM_ITEMS.items()}
ee_est = arm_est["R3 "][0] + arm_est["RIGHT BLADE "][0] + arm_est["LEFT BLADE"][0]
arm_scale = {"PRISMATIC": SHEET_ARM["PRISMATIC"] / arm_est["PRISMATIC"][0], "R1": SHEET_ARM["R1"] / arm_est["R1"][0],
             "R2 ": SHEET_ARM["R2 "] / arm_est["R2 "][0]}
for k in ("R3 ", "RIGHT BLADE ", "LEFT BLADE"):
    arm_scale[k] = SHEET_ARM["EE"] / ee_est


# ================================================================== totals in base_link and calibration
def to_base(old, m, c, I):
    R = W[old][:3, :3]; return m, R @ c + W[old][:3, 3], R @ I @ R.T


def robot_totals(base_items, extra=()):
    parts = [composite(base_items)] if base_items else []
    out = [to_base("base_link", *parts[0])] if parts else []
    for old, its in list(WHEEL_ITEMS.items()) + list(KNUCKLE_ITEMS.items()):
        out.append(to_base(old, *composite(its)))
    for old, its in ARM_ITEMS.items():
        m, c, I = composite(its); f = arm_scale[old]
        out.append(to_base(old, m * f, c, I * f))
    out += list(extra)
    M = sum(o[0] for o in out); C = sum(o[0] * o[1] for o in out) / M
    return M, C


def student(c):   # base_link -> student frame (rear-axle midpoint on ground, X fwd, Y left, Z up)
    return np.array([c[0] - rear_axle_x, c[1], c[2] - ground_z])


base_items = [i for i in items if i.link == "base_link"]
M0, C0 = robot_totals(base_items)
est = {"total": M0, "com_student": student(C0)}

# ---- calibration: adjust ONLY uncertain items
# (1) TOTAL MASS: one factor k on the sheet-metal group = the 3 CAD panel shells (steel; their thickness is unknown and
#     the shells merge sheet + frame members) + the unexported enclosure skin. Everything else is kept.
SHEETS = [i for i in base_items if i.group == "sheet" or i.name.startswith("enclosure")]
sheet_m0 = sum(i.mass for i in SHEETS)
k = (TARGET_TOTAL - (M0 - sheet_m0)) / sheet_m0
for i in SHEETS:
    i.mass *= k; i.I = i.I * k
calib = {"sheet_group_mass_before": sheet_m0, "sheet_scale_k": k, "sheet_group_mass_after": sheet_m0 * k,
         "non_CAD_items_mass": sum(i.mass for i in base_items if i.source.startswith(("CAT/EST: not in CAD", "CAT (typical)", "EST")) and i.group != "tanks")}
M1, C1 = robot_totals(base_items)
calib["after_mass_total"] = M1; calib["after_mass_com_student"] = student(C1)
# (2) COM. The spreadsheet values are OLD (not produced with Sheet-2's procedure). Interpretation A (origin = rear-axle
#     midpoint on the ground) is infeasible (needs ~30 kg of front ballast and ~24 kg of low ballast). Interpretation C:
#     origin = rear end of the chassis (x=-0.35) at wheel-axle height (0.103 m above ground) -> fits within the model
#     uncertainty. Converted to the URDF frame (rear-axle midpoint on the ground):
AXLE_H = -0.12016 - ground_z
TARGET_C = np.array([TARGET_COM_STUDENT[0] - 0.150, TARGET_COM_STUDENT[1], TARGET_COM_STUDENT[2] + AXLE_H])
calib["target_com_interpretation_C"] = TARGET_C
# Placement knob: the electronics box (Jetson, Pi, drivers, DC-DC; not in the CAD, so its position is free) is placed on
# the FRONT floor deck (below the arm, z = 0.10 in base_link, |y| <= 0.18, x <= 0.30). Its x and y are solved for the
# COM target; the harness and supply cable stay where they are.
movable = [i for i in base_items if i.group == "electronics" and "cable" not in i.name]
mov_m = sum(i.mass for i in movable)
c_e = sum(i.mass * i.com for i in movable) / mov_m
need = (TARGET_C - student(C1)) * M1
P = c_e + need / mov_m
P = np.array([np.clip(P[0], -0.30, 0.30), np.clip(P[1], -0.15, 0.15), 0.10])
for i in movable:                                       # one compact enclosure (~0.20 x 0.15 x 0.08 m) centred at P
    i.com = P + 0.25 * (i.com - c_e) * np.array([0.0, 1.0, 0.0])
    i.com[1] = np.clip(i.com[1], -0.20, 0.20)
calib["electronics_box_mass_kg"] = mov_m; calib["electronics_box_from"] = c_e; calib["electronics_box_to"] = P
M2, C2 = robot_totals(base_items)
calib["final_total"] = M2; calib["final_com_student"] = student(C2)
calib["com_residual_vs_C_mm"] = 1000 * (student(C2) - TARGET_C)
calib["com_residual_vs_A_mm"] = 1000 * (student(C2) - TARGET_COM_STUDENT)
# what interpretation A (X from rear axle) would need: front ballast at x_student = 0.50 m (front bumper)
xb = 0.50
calib["ballast_needed_for_A_kg"] = M2 * (TARGET_COM_STUDENT[0] - student(C2)[0]) / (xb - TARGET_COM_STUDENT[0])

# ================================================================== outputs
out = {}
def put(old, m, c, I):
    ev = np.linalg.eigvalsh(I)
    assert ev.min() > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-9), (old, ev)
    out[old] = {"mass": float(m), "com": [float(v) for v in c], "I": [[float(v) for v in r] for r in I]}
put("base_link", *composite(base_items))
for old, its in list(WHEEL_ITEMS.items()) + list(KNUCKLE_ITEMS.items()):
    put(old, *composite(its))
for old, its in ARM_ITEMS.items():
    m, c, I = composite(its); f = arm_scale[old]; put(old, m * f, c, I * f)
out["_tanks"] = {"cap_l": TANK_CAP_L, "inner": TANK_INNER, "xy": TANK_XY, "z0": TANK_Z0}
out["_calibration"] = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in calib.items()}
out["_estimate"] = {"total": M0, "com_student": student(C0).tolist()}
json.dump(out, open(os.path.join(HERE, "mass_model.json"), "w"), indent=1)

# ---------------------------------------------------------------- report tables
L = []
L.append("### base_link components (base_link frame; COM in mm)\n")
L.append("| group | part | material | volume source | volume [cm³] | mass [kg] | COM x, y, z |\n|---|---|---|---|---|---|---|")
for i in sorted(base_items, key=lambda i: (i.group, -i.mass)):
    vol = f"{i.volume * 1e6:.1f}" if hasattr(i, "volume") else "-"
    L.append(f"| {i.group} | {i.name} | {i.material} | {i.source} | {vol} | {i.mass:.3f} | {i.com[0]*1e3:.0f}, {i.com[1]*1e3:.0f}, {i.com[2]*1e3:.0f} |")
mb = composite(base_items)[0]
L.append(f"| **sum** | | | | | **{mb:.3f}** | |\n")
L.append("### other links (bottom-up estimate; arm links then scaled to the spreadsheet masses)\n")
L.append("| link | part | material | volume [cm³] | est. mass [kg] |\n|---|---|---|---|---|")
for old, its in list(WHEEL_ITEMS.items()) + list(KNUCKLE_ITEMS.items()) + list(ARM_ITEMS.items()):
    for i in its:
        vol = f"{i.volume * 1e6:.1f}" if hasattr(i, "volume") else "-"
        L.append(f"| {old.strip()} | {i.name} | {i.material} | {vol} | {i.mass:.3f} |")
L.append("\n| arm link | bottom-up [kg] | spreadsheet [kg] | scale applied |\n|---|---|---|---|")
for old in ARM_ITEMS:
    L.append(f"| {old.strip()} | {arm_est[old][0]:.3f} | {arm_est[old][0]*arm_scale[old]:.3f} | {arm_scale[old]:.3f} |")
open(os.path.join(HERE, "work", "mass_model_report.md"), "w").write("\n".join(L) + "\n")

print("ESTIMATE (before calibration): total %.3f kg, COM student frame (mm) %s" % (M0, np.round(1000 * student(C0), 1)))
print("arm bottom-up vs sheet:", {k.strip(): (round(v[0], 3), round(v[0] * arm_scale[k], 3)) for k, v in arm_est.items()})
for k, v in calib.items():
    print(f"  {k}: {np.round(v, 4) if isinstance(v, np.ndarray) else round(v, 4)}")
print("per-link final masses:", {k.strip(): round(v["mass"], 3) for k, v in out.items() if not k.startswith("_")})

if "--groups" in sys.argv:
    g = {}
    for i in base_items: g.setdefault(i.group, []).append(i)
    for k, v in sorted(g.items(), key=lambda kv: -sum(i.mass for i in kv[1])):
        m, c, _ = composite(v); print(f"  {k:12s} {m:7.3f} kg  COM(student frame) {np.round(1000*student(c))}")
    for i in sorted(base_items, key=lambda i: -i.mass)[:12]:
        print(f"     {i.mass:6.3f} {i.name}")
