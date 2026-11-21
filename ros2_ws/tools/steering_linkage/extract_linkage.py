#!/usr/bin/env python3
"""Extract the steering linkage geometry from the SolidWorks export (Assem6_urdf) and write
src/greenhouse_robot_mujoco/config/steering_linkage.yaml (base_link frame = export base frame, metres).

Mechanism (CAD): M8x1.25 lead screw along y (x = 0.26223, z = -0.1243) -> nut (part 'Steering', main shell)
-> coupler (part 'Steering', small shell, pins at N on the nut and A on the bell-crank) -> bell-crank 'SJ1'
(straight bar A-P-C, chassis pivot P) -> tie rods 'SJ M1' / 'SJ M2' sharing pin C -> knuckle arm pins K on
'SJ L' / 'SJ R' -> vertical kingpins (0.19, +-0.14). All pins are vertical (planar linkage).
Pin centres: least-squares circle fits to the wall vertices of the 6 mm / 12.66 mm holes (seeded at the centres
found by a RANSAC hole search, 2026-11-21). The export pose is a left turn (front_left 0.6837 rad, front_right
0.4628 rad, q_export of generate_body.py).
Usage: python3 extract_linkage.py [export_dir]"""
import sys, os, math, datetime, numpy as np, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
from urdf_tools import load_urdf, fk, read_stl
from shells import read_tris, shells, mass_props

SRC = sys.argv[1] if len(sys.argv) > 1 else "/home/ahmednouh/Assem6_urdf"
OUT = os.path.join(HERE, "..", "..", "src", "greenhouse_robot_mujoco", "config", "steering_linkage.yaml")
RHO = {"steel": 7850.0, "Al6061": 2700.0}                     # = tools/mass_model.py (same parts, same materials)
L, J = load_urdf(os.path.join(SRC, "urdf/Assem6_urdf.urdf"))
for j in J.values(): j["parent"] = j["parent"].strip(); j["child"] = j["child"].strip()
L = {k.strip(): v for k, v in L.items()}; W = fk(L, J)
mesh = lambda n: os.path.join(SRC, "meshes", L[n]["mesh"].split("/")[-1])


def world_tris(n):
    t = read_tris(mesh(n)).reshape(-1, 3); T = W[n]
    return (t @ T[:3, :3].T + T[:3, 3]).reshape(-1, 3, 3)


def pin(part, seed, dia_mm):
    """Circle fit (Kasa) to the vertical-wall vertices of the hole of diameter dia_mm near seed (x, y) [m]."""
    dia = dia_mm * 1e-3
    t = world_tris(part); nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-15
    p = np.unique(np.round(t[np.abs(nrm[:, 2]) < 0.05].reshape(-1, 3), 7), axis=0)
    rr = np.hypot(p[:, 0] - seed[0], p[:, 1] - seed[1]); p = p[np.abs(rr - dia / 2) < 0.15e-3]
    assert len(p) >= 12, (part, seed, dia, "near-hole wall vertices:", np.sort(np.abs(rr - dia / 2))[:5])
    A = np.c_[2 * p[:, :2], np.ones(len(p))]; b = (p[:, :2] ** 2).sum(1)
    (cx, cy, c), *_ = np.linalg.lstsq(A, b, rcond=None); r = math.sqrt(c + cx * cx + cy * cy)
    res = np.abs(np.hypot(p[:, 0] - cx, p[:, 1] - cy) - r).max()
    assert len(p) >= 12 and res < 2e-5 and abs(2 * r - dia) < 0.1e-3, (part, seed, len(p), res, r)
    return np.array([cx, cy]), dict(part=part, hole_dia_mm=round(float(2e3 * r), 3), n_vertices=int(len(p)), max_residual_um=round(float(1e6 * res), 2),
                                    z_range=[round(float(p[:, 2].min()), 5), round(float(p[:, 2].max()), 5)])


pts, prov = {}, {}
for key, part, seed, dia in [("N_nut_pin", "Steering", (0.26223, 0.01438), 6.0), ("A_crank_coupler", "SJ1", (0.23454, 0.02592), 6.0),
                             ("P_crank_pivot", "SJ1", (0.19001, 0.0), 6.0), ("C_crank_tip", "SJ1", (0.13083, -0.03445), 6.0),
                             ("C_tierod_left", "SJ M1", (0.13083, -0.03444), 12.66), ("C_tierod_right", "SJ M2", (0.13083, -0.03444), 12.66),
                             ("KL_tierod", "SJ M1", (0.15455, 0.07513), 12.66), ("KL_knuckle", "SJ L", (0.15455, 0.07512), 6.0),
                             ("KR_tierod", "SJ M2", (0.11629, -0.14561), 12.66), ("KR_knuckle", "SJ R", (0.11629, -0.14561), 6.0),
                             ("kingpin_left", "SJ L", (0.19, 0.14), 12.66), ("kingpin_right", "SJ R", (0.19, -0.14), 12.66)]:
    pts[key], prov[key] = pin(part, seed, dia)
# knuckle steer angles at the export pose (same formula as generate_body.py: Rz(theta) (0,1,0) || wheel spin axis)
steer_export = {}
for side, jw in (("left", "FL WHEEL JOINT"), ("right", "FR wheel joint")):
    j = next(v for k, v in J.items() if k.strip() == jw); a = W[j["child"]][:3, :3] @ j["axis"]
    steer_export[side] = math.atan2(a[0], -a[1])
# coincident pins found in two parts must agree (CAD mates)
for a, b in [("C_crank_tip", "C_tierod_left"), ("C_crank_tip", "C_tierod_right"), ("KL_tierod", "KL_knuckle"), ("KR_tierod", "KR_knuckle")]:
    assert np.linalg.norm(pts[a] - pts[b]) < 5e-5, (a, b, pts[a], pts[b])
N, A, P, C = pts["N_nut_pin"], pts["A_crank_coupler"], pts["P_crank_pivot"], pts["C_crank_tip"]
KL, KR, KPL, KPR = pts["KL_knuckle"], pts["KR_knuckle"], pts["kingpin_left"], pts["kingpin_right"]
d = lambda u, v: float(np.linalg.norm(u - v))
cross = lambda u, v: float(u[0] * v[1] - u[1] * v[0])
# screw axis (nut bore, axis y) from the nut part: x, z of the 10 mm thread bore = export 'steering joint' origin
screw_x, screw_z = float(W["Steering"][0, 3]), float(W["Steering"][2, 3])
assert abs(N[0] - screw_x) < 5e-5, (N, screw_x)                 # the nut pin sits on the screw axis (x)

# mass properties of the moving parts (same formula and densities as tools/mass_model.py), base frame, export pose
MESH_DIR = os.path.join(os.path.dirname(OUT), "..", "meshes", "linkage")


def write_stl(path, t):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    rec = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", 9), ("a", "<u2")]); rec["v"] = t.reshape(-1, 9)
    with open(path, "wb") as f: f.write(b"steering linkage part, base_link frame, CAD export pose".ljust(80, b" ")); f.write(np.uint32(len(t)).tobytes()); f.write(rec.tobytes())


def props(key, n, rho, shell=None):
    """Mass properties (base frame, export pose) + the part mesh written in the base frame at the export pose."""
    t = world_tris(n)
    if shell is not None:
        r = shells(t); u, inv = np.unique(r, return_inverse=True); S = sorted([t[inv == k] for k in range(len(u))], key=lambda s: -mass_props(s)[0])
        t = S[shell]
    V, com, Iu = mass_props(t)
    write_stl(os.path.join(MESH_DIR, key + ".stl"), t)
    return dict(mass=float(V * rho), com=[float(v) for v in com], inertia_com=(np.asarray(Iu) * rho).tolist(), volume_cm3=float(V * 1e6),
                material=[k for k, v in RHO.items() if v == rho][0], mesh=f"meshes/linkage/{key}.stl")
parts = {"nut": props("nut", "Steering", RHO["steel"], 0), "coupler": props("coupler", "Steering", RHO["steel"], 1),
         "bell_crank": props("bell_crank", "SJ1", RHO["steel"]), "tie_rod_left": props("tie_rod_left", "SJ M1", RHO["Al6061"]),
         "tie_rod_right": props("tie_rod_right", "SJ M2", RHO["Al6061"])}
assert parts["coupler"]["volume_cm3"] < 5 and abs(parts["nut"]["volume_cm3"] - 33.17) < 0.1

r2 = lambda v: [round(float(x), 6) for x in v]
doc = dict(
    generated=dict(by="tools/steering_linkage/extract_linkage.py", date=str(datetime.date.today()), source=os.path.join(SRC, "urdf/Assem6_urdf.urdf"),
                   frame="base_link (export base frame = URDF base_link frame), metres; pins vertical (z axis)",
                   export_pose="left turn: front_left_steering_joint 0.6837 rad, front_right_steering_joint 0.4628 rad (generate_body.py q_export)"),
    steer_export_rad={k: round(v, 6) for k, v in steer_export.items()},
    screw=dict(axis="y", x=round(screw_x, 6), z=round(screw_z, 6)),
    pins_export_pose={k: r2(v) for k, v in pts.items() if k in ("N_nut_pin", "A_crank_coupler", "P_crank_pivot", "C_crank_tip", "KL_knuckle", "KR_knuckle", "kingpin_left", "kingpin_right")},
    lengths=dict(coupler_NA=round(d(N, A), 6), crank_PA=round(d(P, A), 6), crank_PC=round(d(P, C), 6),
                 crank_straightness_deg=round(math.degrees(math.asin(cross(A - P, C - P) / (d(A, P) * d(C, P)))), 4),
                 tie_rod_left=round(d(C, KL), 6), tie_rod_right=round(d(C, KR), 6),
                 knuckle_arm_left=round(d(KPL, KL), 6), knuckle_arm_right=round(d(KPR, KR), 6)),
    pin_z={k: round(float(np.mean(prov[k]["z_range"])), 5) for k in ("N_nut_pin", "A_crank_coupler", "P_crank_pivot", "C_tierod_left", "C_tierod_right", "KL_knuckle", "KR_knuckle")},
    parts=parts, pin_fits=prov)
os.makedirs(os.path.dirname(OUT), exist_ok=True)
open(OUT, "w").write("# GENERATED by tools/steering_linkage/extract_linkage.py from the CAD export; do not edit by hand.\n"
                     + yaml.safe_dump(doc, sort_keys=False, width=140))
print(doc["steer_export_rad"], doc["lengths"])
print({k: round(v["mass"], 4) for k, v in parts.items()}, "->", OUT)
