#!/usr/bin/env python3
"""Verify the generated URDF reproduces the CAD geometry: set q = q_export, compute world vertices of
every visual mesh and compare with the original export at its zero pose. Also renders home + CAD pose
and runs inertia sanity checks on the new URDF.
Usage: verify_reframe.py <export_urdf> <export_meshes> <new_urdf> <new_pkg_dir> <out_png>
"""
import sys, os, math
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from urdf_tools import load_urdf, fk, read_stl, T_from, vec

exp_urdf, exp_mesh, new_urdf, pkg, out = sys.argv[1:6]
root = ET.parse(new_urdf).getroot()
J = {}
for j in root.findall("joint"):
    o = j.find("origin"); a = j.find("axis"); m = j.find("mimic")
    J[j.get("name")] = dict(type=j.get("type"), parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                            T=T_from(vec(o.get("xyz")), vec(o.get("rpy"))), axis=vec(a.get("xyz")) if a is not None else np.zeros(3),
                            mimic=m.get("joint") if m is not None else None)


def motion(j, q):
    a = j["axis"]
    if j["type"] == "prismatic": return T_from(a * q)
    if j["type"] in ("revolute", "continuous"):
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        T = np.eye(4); T[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K; return T
    return np.eye(4)


def fk_new(q):
    W = {"base_footprint": np.eye(4)}
    while len(W) < len(J) + 1:
        for n, j in J.items():
            if j["parent"] in W and j["child"] not in W:
                qq = q.get(j["mimic"], 0.0) if j["mimic"] else q.get(n, 0.0)
                W[j["child"]] = W[j["parent"]] @ j["T"] @ motion(j, qq)
    return W


def visuals(W):
    res = []
    for l in root.findall("link"):
        for v in l.findall("visual"):
            m = v.find("geometry/mesh"); o = v.find("origin")
            fn = os.path.join(pkg, "meshes", m.get("filename").split("/")[-1])
            pts, _ = read_stl(fn)
            T = W[l.get("name")] @ T_from(vec(o.get("xyz")), vec(o.get("rpy")))
            res.append((l.get("name"), os.path.basename(fn), (T[:3, :3] @ pts.T).T + T[:3, 3]))
    return res


q_cad = {"front_left_steering_joint": 0.6836961, "front_right_steering_joint": 0.4627934,
         "shoulder_joint": 0.3913567, "elbow_joint": -0.6813227, "wrist_pitch_joint": 0.0085317}
# export world (base_link frame) -> new world is base_footprint, base_link at +0.2231
L, Jx = load_urdf(exp_urdf); Wx = fk(L, Jx)
MAP = {"base_link.stl": "base_link", "rear_right_wheel.stl": "RR WHEEL", "rear_left_wheel.stl": "RL WHEEL",
       "front_left_wheel.stl": "FL WHEEL", "front_right_wheel.stl": "FR wheel", "front_left_knuckle.stl": "SJ L",
       "front_right_knuckle.stl": "SJ R", "steering_rack_nut.stl": "Steering ", "steering_rod.stl": "SJ1 ",
       "steering_link_left.stl": "SJ M1", "steering_link_right.stl": "SJ M2", "lift_carriage.stl": "PRISMATIC",
       "arm_link1.stl": "R1", "arm_link2.stl": "R2 ", "wrist_cutter.stl": "R3 ", "right_blade.stl": "RIGHT BLADE ",
       "left_blade.stl": "LEFT BLADE"}
Wn = fk_new(q_cad)
Tfb = np.linalg.inv(Wn["base_link"])
print("Max vertex deviation new-URDF@CAD-pose vs export (mm):")
worst = 0
for link, fn, pts in visuals(Wn):
    old = MAP[fn]; v, _ = read_stl(os.path.join(exp_mesh, L[old]["mesh"].split("/")[-1]))
    ref = (Wx[old][:3, :3] @ v.T).T + Wx[old][:3, 3]
    p = (Tfb[:3, :3] @ pts.T).T + Tfb[:3, 3]
    d = np.abs(p - ref).max() * 1000; worst = max(worst, d)
    print(f"  {fn:26s} on {link:28s} {d:8.4f}")
print(f"  WORST {worst:.4f} mm")

# home pose checks
W0 = fk_new({})
allp = np.vstack([p for _, _, p in visuals(W0)])
print("HOME: lowest vertex z (base_footprint frame) = %.4f m" % allp[:, 2].min())
for n in ["front_left_wheel_link", "front_right_wheel_link", "rear_left_wheel_link", "rear_right_wheel_link",
          "tool0", "tcp", "camera_link", "camera_color_optical_frame"]:
    T = W0[n]; print(f"  {n:28s} xyz={np.round(T[:3,3],4)}  z-axis={np.round(T[:3,2],3)}  x-axis={np.round(T[:3,0],3)}")
Wc = fk_new(q_cad)
print("CAD pose tcp xyz:", np.round(Wc["tcp"][:3, 3], 4), "(export blade tip region ~[0.665,-0.06,0.437] in footprint)")

# inertia sanity on new URDF
print("New URDF inertials:")
tot = 0
for l in root.findall("link"):
    i = l.find("inertial")
    if i is None: continue
    m = float(i.find("mass").get("value")); tot += m
    a = {k: float(v) for k, v in i.find("inertia").attrib.items()}
    I = np.array([[a["ixx"], a["ixy"], a["ixz"]], [a["ixy"], a["iyy"], a["iyz"]], [a["ixz"], a["iyz"], a["izz"]]])
    ev = np.linalg.eigvalsh(I)
    ok = ev.min() > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-6)
    print(f"  {l.get('name'):28s} m={m:8.4f} eig={np.array2string(ev, precision=3)} {'OK' if ok else 'BAD'}")
print(f"  total mass {tot:.3f} kg")

fig, axs = plt.subplots(2, 3, figsize=(24, 14))
for row, (W, title) in enumerate([(W0, "HOME q=0"), (Wc, "CAD pose")]):
    vis = visuals(W)
    for k, (link, fn, p) in enumerate(vis):
        p = p[:: max(1, len(p) // 20000)]
        for ax, (t, a, b) in zip(axs[row], [("top", 0, 1), ("side", 0, 2), ("front", 1, 2)]):
            ax.scatter(p[:, a], p[:, b], s=0.2, color=plt.get_cmap("tab20")(k % 20))
            ax.set_title(f"{title} {t}"); ax.set_aspect("equal"); ax.grid(True, lw=0.3)
    for n in ["tcp", "camera_link", "tool0"]:
        for ax, (t, a, b) in zip(axs[row], [("top", 0, 1), ("side", 0, 2), ("front", 1, 2)]):
            ax.plot(W[n][a, 3], W[n][b, 3], "k*", ms=12)
            ax.annotate(n, (W[n][a, 3], W[n][b, 3]), fontsize=8)
    for ax in axs[row]: ax.axhline(0 if ax is not axs[row][0] else -99, color="k", lw=1)
plt.tight_layout(); plt.savefig(out, dpi=55); print("saved", out)
