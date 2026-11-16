#!/usr/bin/env python3
"""Arm reach envelope vs the greenhouse layout.

Reads the robot URDF (xacro, mock mode) and, if present, the greenhouse parameters written by tools/make_greenhouse.py
(src/greenhouse_robot_bringup/models/greenhouse/params.json). Prints the reach numbers and, with the greenhouse
parameters, checks that the arm reaches the plant lines on both sides of the aisle and the top of the plants; saves
sim_results/greenhouse/reach.png.

Usage (sourced shell):  python3 tools/check_reach.py
"""
import json, math, os, subprocess, sys
import numpy as np
import xml.etree.ElementTree as ET

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARAMS = os.path.join(WS, "src", "greenhouse_robot_bringup", "models", "greenhouse", "params.json")
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]


def load_urdf():
    xacro = os.path.join(WS, "src", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro")
    return ET.fromstring(subprocess.run(["xacro", xacro, "sim_mode:=mock"], capture_output=True, text=True, check=True).stdout)


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def tf(xyz, R=np.eye(3)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = xyz; return M


def axis_rot(a, q):
    a = np.asarray(a, float) / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


class Robot:
    def __init__(self, root):
        self.j = {}
        for j in root.findall("joint"):
            o = j.find("origin"); ax = j.find("axis"); lim = j.find("limit")
            self.j[j.find("child").get("link")] = dict(
                name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
                T=tf([float(v) for v in o.get("xyz", "0 0 0").split()], rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()])),
                axis=[float(v) for v in ax.get("xyz").split()] if ax is not None else [0, 0, 1],
                lo=float(lim.get("lower", 0)) if lim is not None else 0.0, hi=float(lim.get("upper", 0)) if lim is not None else 0.0)
        self.limits = {v["name"]: (v["lo"], v["hi"]) for v in self.j.values()}

    def pose(self, link, q):
        """World (base_footprint) transform of a link for joint values q = {joint name: value}."""
        M = np.eye(4)
        while link in self.j:
            j = self.j[link]; v = q.get(j["name"], 0.0)
            if j["type"] == "prismatic": m = tf(np.asarray(j["axis"]) * v)
            elif j["type"] in ("revolute", "continuous"): m = tf([0, 0, 0], axis_rot(j["axis"], v))
            else: m = np.eye(4)
            M = j["T"] @ m @ M; link = j["parent"]
        return M


def envelope(rb):
    lim = rb.limits
    sh = rb.pose("arm_link1", {})[:3, 3]                       # shoulder axis position (lift 0)
    z0 = rb.pose("tcp", {})[2, 3]; z1 = rb.pose("tcp", {"lift_joint": lim["lift_joint"][1]})[2, 3]
    # lateral reach: largest |y| of the TCP over shoulder/elbow, wrist level
    best = {}
    for side, s in (("left", 1), ("right", -1)):
        ys = []
        for q1 in np.linspace(*lim["shoulder_joint"], 181):
            for q2 in np.linspace(max(lim["elbow_joint"][0], -1.6), min(lim["elbow_joint"][1], 1.6), 161):
                p = rb.pose("tcp", {"shoulder_joint": q1, "elbow_joint": q2})[:3, 3]
                ys.append((s * p[1], q1, q2, p[0]))
        best[side] = max(ys)
    return sh, z0, z1, best


def main():
    rb = Robot(load_urdf()); lim = rb.limits
    sh, z0, z1, best = envelope(rb)
    pitch = min(abs(lim["wrist_pitch_joint"][0]), math.radians(45))
    up = rb.pose("tcp", {"lift_joint": lim["lift_joint"][1], "wrist_pitch_joint": -pitch})[2, 3]
    print(f"shoulder axis (base_footprint): x {sh[0]:.3f}, y {sh[1]:.3f} m")
    print(f"TCP height, wrist level: {z0:.3f} m (lift 0) .. {z1:.3f} m (lift {lim['lift_joint'][1]:.2f}); with 45 deg pitch up: {up:.3f} m")
    for side in ("left", "right"):
        y, q1, q2, x = best[side]
        print(f"max lateral reach {side}: |y| = {y:.3f} m from the robot centre line (shoulder {math.degrees(q1):+.0f} deg, elbow {math.degrees(q2):+.0f} deg, at x = {x:.3f})")
    if not os.path.exists(PARAMS):
        return
    P = json.load(open(PARAMS))
    y_line = P["aisle_width"] / 2 + P["line_from_edge"]        # nearest plant line from the aisle centre
    y_edge = P["aisle_width"] / 2
    z_top = P["bed_height"] + P["plant_height_max"]
    reach = min(best["left"][0], best["right"][0])
    rows = [("nearest plant line (stems) from aisle centre", y_line, reach, reach - y_line),
            ("top of the tallest plant above the floor", z_top, z1, z1 - z_top)]
    print(f"\nGreenhouse: aisle {P['aisle_width']} m, bed {P['bed_width']} m x {P['bed_height']} m high, plant lines {P['line_from_edge']} m "
          f"from the bed edge, plants {P['plant_height_min']}-{P['plant_height_max']} m tall")
    ok = True
    for name, need, have, margin in rows:
        ok &= margin >= 0
        print(f"  {name}: {need:.3f} m; arm reaches {have:.3f} m; margin {margin*1000:+.0f} mm -> {'OK' if margin >= 0 else 'NOT REACHED'}")
    half_w = P.get("robot_half_width", 0.245)
    print(f"  aisle clearance per side: {(y_edge - half_w)*1000:.0f} mm (robot half width {half_w*1000:.0f} mm)")

    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    out = os.path.join(WS, "sim_results", "greenhouse"); os.makedirs(out, exist_ok=True)
    fig, ax = plt.subplots(1, 2, figsize=(12, 5))
    # rear view (y-z): beds, plants, reach envelope at each lift height
    a = ax[0]
    for s in (1, -1):
        a.add_patch(Rectangle((s * y_edge if s > 0 else -y_edge - P["bed_width"], 0), P["bed_width"], P["bed_height"], fc="#7a5a3a", ec="k"))
        for yl in (y_line, y_edge + P["bed_width"] - P["line_from_edge"]):
            a.plot([s * yl, s * yl], [P["bed_height"], z_top], color="g", lw=3)
            a.add_patch(Rectangle((s * yl - P["canopy_radius"], P["bed_height"] + 0.1), 2 * P["canopy_radius"], P["plant_height_max"] - 0.1, fc="g", alpha=0.15, ec="none"))
    a.add_patch(Rectangle((-half_w, 0), 2 * half_w, 0.45, fc="#dde6f0", ec="#335"))
    ys = np.linspace(-reach, reach, 50)
    a.fill_between(ys, z0, z1, color="C0", alpha=0.15, label="TCP workspace, wrist level")
    a.plot([-reach, -reach, reach, reach], [z0, z1, z1, z0], "C0")
    a.axhline(up, color="C0", ls=":", lw=1, label=f"with 45° pitch up: {up:.2f} m")
    a.axhline(z_top, color="g", ls="--", lw=1, label=f"plant top {z_top:.2f} m")
    a.set_xlabel("y from aisle centre [m]"); a.set_ylabel("height above the aisle floor [m]"); a.set_title("Rear view: reach to both sides and to the plant top", fontsize=10)
    a.set_xlim(-1.5, 1.5); a.set_ylim(0, 1.2); a.set_aspect("equal"); a.grid(lw=0.3); a.legend(fontsize=8, loc="upper right")
    # top view (x-y): reachable TCP points at wrist level
    b = ax[1]; pts = []
    for q1 in np.linspace(*lim["shoulder_joint"], 121):
        for q2 in np.linspace(*lim["elbow_joint"], 121):
            p = rb.pose("tcp", {"shoulder_joint": q1, "elbow_joint": q2})[:3, 3]; pts.append((p[0], p[1]))
    pts = np.array(pts); b.scatter(pts[:, 0], pts[:, 1], s=1, color="C0", alpha=0.15)
    for s in (1, -1):
        b.axhline(s * y_edge, color="#7a5a3a", lw=2); b.axhline(s * y_line, color="g", ls="--", lw=1)
    b.add_patch(Rectangle((-0.31, -half_w), 0.70, 2 * half_w, fc="#dde6f0", ec="#335"))
    b.plot(sh[0], sh[1], "k+", ms=10)
    b.set_xlabel("x forward [m]"); b.set_ylabel("y [m]"); b.set_title("Top view: reachable TCP positions\n(brown: bed edge, green dashed: plant line)", fontsize=10)
    b.set_xlim(-0.6, 0.9); b.set_ylim(-0.8, 0.8); b.set_aspect("equal"); b.grid(lw=0.3)
    plt.tight_layout(); plt.savefig(os.path.join(out, "reach.png"), dpi=100); plt.close()
    print(os.path.join(out, "reach.png"))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
