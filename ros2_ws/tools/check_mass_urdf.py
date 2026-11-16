#!/usr/bin/env python3
"""Total mass, COM (q=0, frame = rear-axle midpoint on the ground) and inertia sanity of a generated URDF.
Usage: check_mass_urdf.py <robot.urdf>"""
import sys, math, numpy as np, xml.etree.ElementTree as ET
def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
def T(o):
    t = np.eye(4)
    if o is not None:
        t[:3, :3] = rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()]); t[:3, 3] = [float(v) for v in o.get("xyz", "0 0 0").split()]
    return t
root = ET.parse(sys.argv[1]).getroot()
J = {j.find("child").get("link"): (j.find("parent").get("link"), T(j.find("origin"))) for j in root.findall("joint")}
def world(l):
    return world(J[l][0]) @ J[l][1] if l in J else np.eye(4)
M, S, bad, rows = 0.0, np.zeros(3), [], []
for l in root.findall("link"):
    i = l.find("inertial")
    if i is None: continue
    m = float(i.find("mass").get("value")); a = {k: float(v) for k, v in i.find("inertia").attrib.items()}
    I = np.array([[a["ixx"], a["ixy"], a["ixz"]], [a["ixy"], a["iyy"], a["iyz"]], [a["ixz"], a["iyz"], a["izz"]]])
    ev = np.linalg.eigvalsh(I)
    if not (ev.min() > 0 and ev[0] + ev[1] >= ev[2] * (1 - 1e-9) and m > 0): bad.append(l.get("name"))
    c = (world(l.get("name")) @ T(i.find("origin")))[:3, 3]
    M += m; S += m * c; rows.append((l.get("name"), m))
com = S / M
base = world("base_link")[:3, 3]           # base_footprint -> base_link
rear_x = base[0] - 0.200                    # rear axle at x=-0.200 in base_link
print(f"links with inertia: {len(rows)}; inertia sanity (PD + triangle): {'ALL OK' if not bad else 'BAD: ' + str(bad)}")
print(f"TOTAL MASS {M:.3f} kg")
print(f"COM rear-axle/ground frame: X={1000*(com[0]-rear_x):.1f} Y={1000*com[1]:.1f} Z={1000*com[2]:.1f} mm")
print("per link:", ", ".join(f"{n}={m:.3f}" for n, m in rows))
