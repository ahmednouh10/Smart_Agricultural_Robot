"""Mesh-level check: rotate wrist_cutter + blades about the wrist pitch axis and count voxel overlaps with arm_link2."""
import sys, os, numpy as np, xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from urdf_tools import read_stl, T_from, vec
urdf, mesh = sys.argv[1], sys.argv[2]
root = ET.parse(urdf).getroot()
def vis(link):
    out = []
    for v in root.find(f"link[@name='{link}']").findall("visual"):
        o = v.find("origin"); p, _ = read_stl(os.path.join(mesh, v.find("geometry/mesh").get("filename").split("/")[-1]))
        T = T_from(vec(o.get("xyz")), vec(o.get("rpy"))); out.append((T[:3,:3] @ p.T).T + T[:3,3])
    return np.vstack(out)
def jT(name):
    j = root.find(f"joint[@name='{name}']"); o = j.find("origin"); return T_from(vec(o.get("xyz")), vec(o.get("rpy")))
Tw = jT("wrist_pitch_joint")                      # arm_link2 -> wrist (q=0)
wrist = np.vstack([vis("wrist_link")] + [(jT(f"{s}_blade_joint")[:3,:3] @ vis(f"{s}_blade_link").T).T + jT(f"{s}_blade_joint")[:3,3] for s in ("right", "left")])
link2 = vis("arm_link2"); V = 0.002
k2 = set(map(tuple, np.unique(np.floor(link2 / V).astype(int), axis=0)))
for q in np.round(np.arange(-1.6, 1.61, 0.1), 2):
    R = np.array([[np.cos(q), 0, np.sin(q)], [0, 1, 0], [-np.sin(q), 0, np.cos(q)]])
    p = (Tw[:3,:3] @ (R @ wrist.T)).T + Tw[:3,3]
    kw = np.unique(np.floor(p / V).astype(int), axis=0)
    print(f"pitch {q:+.1f}: overlap voxels {sum(tuple(r) in k2 for r in kw)}")
