#!/usr/bin/env python3
"""Export the arm chain base_link -> tcp of the CAD-only robot description as a mesh-free URDF (IKFast generator input only;
the robot description is not modified). Usage: python3 arm_only_urdf.py <out.urdf> [round_decimals]"""
import sys, os, xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from arm_ik import load_urdf_root
CHAIN = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "tcp_joint"]
out = sys.argv[1]; nd = int(sys.argv[2]) if len(sys.argv) > 2 else None
r = load_urdf_root(); J = {j.get("name"): j for j in r.findall("joint")}
robot = ET.Element("robot", name="greenhouse_robot")
links = ["base_link"] + [J[j].find("child").get("link") for j in CHAIN]
for l in links: ET.SubElement(robot, "link", name=l)
fmt = (lambda s: " ".join(f"{round(float(v), nd):.{nd}f}" for v in s.split())) if nd is not None else (lambda s: s)
for jn in CHAIN:
    j = J[jn]; e = ET.SubElement(robot, "joint", name=jn, type=j.get("type"))
    ET.SubElement(e, "parent", link=j.find("parent").get("link")); ET.SubElement(e, "child", link=j.find("child").get("link"))
    o = j.find("origin"); ET.SubElement(e, "origin", xyz=fmt(o.get("xyz", "0 0 0")), rpy=fmt(o.get("rpy", "0 0 0")))
    if j.find("axis") is not None: ET.SubElement(e, "axis", xyz=j.find("axis").get("xyz"))
    if j.find("limit") is not None: ET.SubElement(e, "limit", **{k: v for k, v in j.find("limit").attrib.items()})
ET.ElementTree(robot).write(out, xml_declaration=True, encoding="utf-8"); print("wrote", out, "links:", links)
