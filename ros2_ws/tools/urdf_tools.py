"""Shared helpers: URDF parsing, forward kinematics at zero, STL reading, transforms."""
import math, struct
import xml.etree.ElementTree as ET
import numpy as np


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    # URDF convention R = Rz(y) Ry(p) Rx(r)
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = math.atan2(-R[1, 2], R[1, 1]); y = 0.0
    return np.array([r, p, y])


def T_from(xyz, rpy=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*rpy)
    T[:3, 3] = xyz
    return T


def Rz(a):
    return T_from((0, 0, 0), (0, 0, a))


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def vec(s, default="0 0 0"):
    return np.array([float(v) for v in (s or default).split()])


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack("<I", data[80:84])[0]
    if 84 + n * 50 == len(data):
        arr = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        return arr["v"].reshape(-1, 3).astype(float), n
    pts = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
    return np.array(pts), len(pts) // 3


def load_urdf(path):
    root = ET.parse(path).getroot()
    links, joints = {}, {}
    for l in root.findall("link"):
        d = {"name": l.get("name")}
        inn = l.find("inertial")
        if inn is not None:
            o = inn.find("origin")
            d["com"] = vec(o.get("xyz")); d["com_rpy"] = vec(o.get("rpy"))
            d["mass"] = float(inn.find("mass").get("value"))
            i = {k: float(v) for k, v in inn.find("inertia").attrib.items()}
            d["I"] = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])
        m = l.find("visual/geometry/mesh")
        d["mesh"] = m.get("filename") if m is not None else None
        c = l.find("visual/material/color")
        d["rgba"] = c.get("rgba") if c is not None else "0.8 0.8 0.8 1"
        links[d["name"]] = d
    for j in root.findall("joint"):
        o = j.find("origin"); ax = j.find("axis")
        joints[j.get("name")] = {"name": j.get("name"), "type": j.get("type"),
                                 "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                                 "xyz": vec(o.get("xyz")), "rpy": vec(o.get("rpy")),
                                 "axis": vec(ax.get("xyz")) if ax is not None else np.array([1.0, 0, 0])}
    return links, joints


def fk(links, joints, root="base_link"):
    W = {root: np.eye(4)}
    changed = True
    while changed:
        changed = False
        for j in joints.values():
            if j["parent"] in W and j["child"] not in W:
                W[j["child"]] = W[j["parent"]] @ T_from(j["xyz"], j["rpy"]); changed = True
    return W
