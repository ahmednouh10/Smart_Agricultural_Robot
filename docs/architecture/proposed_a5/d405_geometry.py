#!/usr/bin/env python3
"""D405 -> shear geometry on the final approach, read from the URDF xacro (no hand-typed numbers).

Frames (greenhouse_robot_body.xacro, all fixed on wrist_link, rpy of camera_joint = 0 so the camera views along +x of wrist_link):
  camera_joint  -> D405 front-face centre;  tcp_joint -> cut point (z = approach = +x of wrist_link);
  right/left_blade_joint -> blade pivots; blade collision strip -> jaw tip estimate.
Image model = the simulated D405 (640 x 360, 87 x 58 deg FOV, depth valid 0.07-0.50 m).
Run: python3 d405_geometry.py [--json]"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
XACRO = os.path.join(HERE, "..", "..", "..", "ros2_ws", "src", "greenhouse_robot_description", "urdf", "greenhouse_robot_body.xacro")
W, H, HFOV, VFOV, ZMIN = 640, 360, 87.0, 58.0, 0.07


def joint_xyz(text, name):
    m = re.search(r'<joint name="%s".*?<origin xyz="([^"]+)"' % re.escape(name), text, re.S)
    return tuple(float(v) for v in m.group(1).split())


def blade_tip_x(text):
    pivot = joint_xyz(text, "right_blade_joint")
    m = re.search(r'<link name="right_blade_link">.*?<collision>.*?<origin xyz="([^"]+)".*?<box size="([^"]+)"', text, re.S)
    cx = float(m.group(1).split()[0]); lx = float(m.group(2).split()[0])
    return pivot, pivot[0] + cx + lx / 2.0


def main():
    text = open(XACRO).read()
    cam = joint_xyz(text, "camera_joint"); tcp = joint_xyz(text, "tcp_joint"); pivot, tip_x = blade_tip_x(text)
    fy = (H / 2) / math.tan(math.radians(VFOV / 2))

    def view(x, z):
        d = x - cam[0]; dz = cam[2] - z
        return dict(depth_mm=round(d * 1e3, 1), below_axis_mm=round(dz * 1e3, 1), angle_deg=round(math.degrees(math.atan2(dz, d)), 1),
                    row=round(H / 2 + fy * dz / d, 1), in_fov=bool(math.degrees(math.atan2(dz, d)) <= VFOV / 2), above_min=bool(d >= ZMIN))

    rows = [dict(label=f"cut point, TCP standoff {s} mm", standoff_mm=s, **view(tcp[0] + s / 1e3, tcp[2])) for s in (120, 80, 30, 20, 10, 0)]
    rows.append(dict(label="blade pivot", **view(pivot[0], pivot[2])))
    rows.append(dict(label="blade tips (estimate)", **view(tip_x, 0.0)))
    out = dict(source=os.path.relpath(XACRO, os.path.join(HERE, "..", "..", "..")), camera_xyz_mm=[round(v * 1e3, 1) for v in cam],
               tcp_xyz_mm=[round(v * 1e3, 1) for v in tcp], tcp_ahead_mm=round((tcp[0] - cam[0]) * 1e3, 1), tcp_below_mm=round((cam[2] - tcp[2]) * 1e3, 1),
               image=dict(width=W, height=H, vfov_deg=VFOV, min_depth_mm=ZMIN * 1e3), rows=rows)
    if "--json" in sys.argv: print(json.dumps(out, indent=1))
    else:
        print(f"TCP is {out['tcp_ahead_mm']} mm ahead of the camera and {out['tcp_below_mm']} mm below its axis")
        for r in rows: print(f"{r['label']:32s} depth {r['depth_mm']:6.1f} mm  angle {r['angle_deg']:5.1f} deg  row {r['row']:6.1f}/{H}  in FOV {r['in_fov']}")


if __name__ == "__main__":
    main()
