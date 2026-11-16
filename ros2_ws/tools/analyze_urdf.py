#!/usr/bin/env python3
"""Analyze a SW2URDF export: tree, joints, inertia sanity, mesh bounds, FK at zero.

Usage: analyze_urdf.py <urdf> <mesh_dir>
"""
import sys, os, struct, math
import xml.etree.ElementTree as ET
import numpy as np

np.set_printoptions(precision=5, suppress=True)
urdf_path, mesh_dir = sys.argv[1], sys.argv[2]
root = ET.parse(urdf_path).getroot()


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def T_from(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*rpy)
    T[:3, 3] = xyz
    return T


def vec(s, default="0 0 0"):
    return np.array([float(v) for v in (s or default).split()])


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack("<I", data[80:84])[0]
    if 84 + n * 50 == len(data):
        arr = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        return arr["v"].reshape(-1, 3).astype(float), n
    # ASCII fallback
    pts = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
    return np.array(pts), len(pts) // 3


links, joints = {}, {}
for l in root.findall("link"):
    d = {"name": l.get("name")}
    inn = l.find("inertial")
    if inn is not None:
        o = inn.find("origin")
        d["com"] = vec(o.get("xyz") if o is not None else None)
        d["com_rpy"] = vec(o.get("rpy") if o is not None else None)
        d["mass"] = float(inn.find("mass").get("value"))
        i = inn.find("inertia").attrib
        d["I"] = np.array([[float(i["ixx"]), float(i["ixy"]), float(i["ixz"])],
                           [float(i["ixy"]), float(i["iyy"]), float(i["iyz"])],
                           [float(i["ixz"]), float(i["iyz"]), float(i["izz"])]])
    m = l.find("visual/geometry/mesh")
    d["mesh"] = m.get("filename") if m is not None else None
    links[d["name"]] = d

for j in root.findall("joint"):
    o = j.find("origin")
    ax = j.find("axis")
    lim = j.find("limit")
    joints[j.get("name")] = {
        "name": j.get("name"), "type": j.get("type"),
        "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
        "xyz": vec(o.get("xyz")), "rpy": vec(o.get("rpy")),
        "axis": vec(ax.get("xyz")) if ax is not None else np.array([1.0, 0, 0]),
        "limit": {k: float(v) for k, v in lim.attrib.items()} if lim is not None else None,
    }

children = {}
for j in joints.values():
    children.setdefault(j["parent"], []).append(j)
child_set = {j["child"] for j in joints.values()}
roots = [l for l in links if l not in child_set]

print("=" * 80)
print("NAMES WITH WHITESPACE / UPPERCASE (invalid as ROS names):")
for n in list(links) + list(joints):
    bad = []
    if n != n.strip(): bad.append("leading/trailing space")
    if " " in n.strip(): bad.append("inner space")
    if n != n.lower(): bad.append("uppercase")
    if bad: print(f"  {n!r}: {', '.join(bad)}")

print("=" * 80)
print("KINEMATIC TREE (roots: %s)" % roots)
world = {roots[0]: np.eye(4)}


def walk(link, depth):
    for j in children.get(link, []):
        T = world[link] @ T_from(j["xyz"], j["rpy"])
        world[j["child"]] = T
        lim = j["limit"]
        ax = j["axis"]
        axw = T[:3, :3] @ ax if np.linalg.norm(ax) > 0 else ax
        print("  " * depth + f"{link!r} --[{j['name']!r} {j['type']}]--> {j['child']!r}")
        print("  " * depth + f"     origin xyz={j['xyz']} rpy={j['rpy']}  axis(local)={ax} |axis|={np.linalg.norm(ax):.4f} axis(base)={axw}")
        if lim: print("  " * depth + f"     limit {lim}")
        print("  " * depth + f"     child frame origin in base_link: {T[:3,3]}")
        walk(j["child"], depth + 1)


walk(roots[0], 0)

print("=" * 80)
print("JOINT PROBLEMS:")
for j in joints.values():
    probs = []
    n = np.linalg.norm(j["axis"])
    if j["type"] in ("revolute", "continuous", "prismatic"):
        if n < 1e-9: probs.append("axis is ZERO vector (invalid)")
        elif abs(n - 1) > 1e-3: probs.append(f"axis not unit (|a|={n:.4f})")
    if j["type"] in ("revolute", "prismatic"):
        L = j["limit"] or {}
        if L.get("effort", 0) <= 0: probs.append("effort=0")
        if L.get("velocity", 0) <= 0: probs.append("velocity=0")
        rng = L.get("upper", 0) - L.get("lower", 0)
        if j["type"] == "revolute" and rng > 2 * math.pi: probs.append(f"range {rng:.1f} rad > 2pi (likely degrees)")
        if j["type"] == "prismatic" and rng > 2.0: probs.append(f"range {rng:.1f} m (likely mm/cm or arbitrary)")
    if probs: print(f"  {j['name']!r} ({j['type']}): " + "; ".join(probs))

print("=" * 80)
print("INERTIA CHECKS  (eig = principal moments; tri = triangle inequality A+B>=C)")
tot = 0
for l in links.values():
    if "I" not in l: print(f"  {l['name']!r}: NO INERTIAL"); continue
    I, m = l["I"], l["mass"]
    tot += m
    ev = np.linalg.eigvalsh(I)
    tri = ev[0] + ev[1] >= ev[2] * (1 - 1e-6)
    offdiag = max(abs(I[0, 1]), abs(I[0, 2]), abs(I[1, 2])) / max(np.diag(I))
    # radius of gyration
    rg = np.sqrt(ev / m)
    flag = []
    if m <= 0: flag.append("mass<=0")
    if ev.min() <= 0: flag.append("NOT positive definite")
    if not tri: flag.append("VIOLATES triangle inequality")
    if ev.min() < 1e-6: flag.append("tiny moment (<1e-6, solver-unfriendly)")
    if offdiag > 0.3: flag.append(f"large products of inertia ({offdiag:.2f} of max diag) -> CoM/frame misaligned or rotated body frame")
    print(f"  {l['name']!r:24s} m={m:9.5f} kg  eig={ev}  r_gyr={rg} m  {'OK' if not flag else ' | '.join(flag)}")
print(f"  TOTAL MASS = {tot:.3f} kg")

print("=" * 80)
print("MESH BOUNDS (in link frame, raw units) and FK-at-zero bounds in base_link")
allpts = []
for l in links.values():
    fn = l["mesh"]
    if not fn: continue
    base = fn.split("/")[-1]
    p = os.path.join(mesh_dir, base)
    if not os.path.exists(p):
        print(f"  {l['name']!r}: mesh MISSING {p!r}"); continue
    v, ntri = read_stl(p)
    lo, hi = v.min(0), v.max(0)
    Tw = world.get(l["name"], np.eye(4))
    vw = (Tw[:3, :3] @ v.T).T + Tw[:3, 3]
    allpts.append(vw)
    print(f"  {l['name']!r:24s} file={base!r:28s} tris={ntri:7d} size={hi-lo} lo={lo} hi={hi}")
    print(f"  {'':24s} base_link-frame lo={vw.min(0)} hi={vw.max(0)} center={(vw.min(0)+vw.max(0))/2}")
    if "com" in l:
        comw = Tw[:3, :3] @ l["com"] + Tw[:3, 3]
        inside = np.all(l["com"] >= lo - 1e-3) and np.all(l["com"] <= hi + 1e-3)
        print(f"  {'':24s} CoM(link)={l['com']} CoM(base)={comw} CoM inside mesh bbox: {inside}")
allp = np.vstack(allpts)
print(f"  WHOLE ROBOT bbox in base_link: lo={allp.min(0)} hi={allp.max(0)}")
print(f"  -> lowest point z = {allp[:,2].min():.4f} m (base_footprint should sit here)")
