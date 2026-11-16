#!/usr/bin/env python3
"""Write the arm chain base_link -> wrist_link of the CAD-only URDF as an OpenRAVE robot XML for IKFast (M2b.1 input only;
the robot description is not modified). The tool frame 'tcp' is the manipulator's local tool transform; the manipulator
direction is the TCP z-axis (blade direction), so TranslationZAxisAngle4D solves TCP position + angle(blade, base z).
Usage: python3 arm_openrave_xml.py <out.robot.xml> [snap]   (snap: mounting angles within 2e-5 rad of k*pi/2 are snapped; lengths stay exact)"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from arm_ik import load_urdf_root, _rpy

CHAIN = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
out = sys.argv[1]; nd = int(sys.argv[2]) if len(sys.argv) > 2 else None
r = load_urdf_root(); J = {j.get("name"): j for j in r.findall("joint")}
v = lambda s: np.array([float(x) for x in (s or "0 0 0").split()])
def snap(a, tol=2e-5):
    """Mounting angles within tol of a multiple of pi/2 are set to it (CAD intent: 1.570796 = truncated pi/2, 1.2e-5 rad roll):
    IKFast otherwise builds degenerate formulas from nearly dependent equations (see M2B_PLAN.md §11). Other angles stay exact."""
    a = np.array(a, float); k = np.round(a / (np.pi / 2)); m = np.abs(a - k * np.pi / 2) < tol
    a[m] = k[m] * np.pi / 2; return a
rd = (lambda a: snap(a)) if nd is not None else (lambda a: a)
keep = lambda a: a                                                     # translations are never rounded
f = lambda a: " ".join(f"{x:.12g}" for x in np.ravel(a))
lines = ['<Robot name="greenhouse_arm">', '  <KinBody>', '    <Body name="base_link" type="dynamic"/>']
for jn in CHAIN:
    j = J[jn]; o = j.find("origin"); par, ch = j.find("parent").get("link"), j.find("child").get("link")
    R = _rpy(*rd(v(o.get("rpy")))); t = keep(v(o.get("xyz")))
    lines += [f'    <Body name="{ch}" type="dynamic">', f'      <offsetfrom>{par}</offsetfrom>', f'      <Translation>{f(t)}</Translation>',
              f'      <RotationMat>{f(R)}</RotationMat>', '    </Body>']
    lim = j.find("limit"); typ = "slider" if j.get("type") == "prismatic" else "hinge"
    lo, hi = float(lim.get("lower")), float(lim.get("upper"))
    lim_tag = f"<limits>{lo} {hi}</limits>" if typ == "slider" else f"<limitsrad>{lo} {hi}</limitsrad>"
    lines += [f'    <Joint name="{jn}" type="{typ}">', f'      <Body>{par}</Body>', f'      <Body>{ch}</Body>', f'      <offsetfrom>{ch}</offsetfrom>',
              f'      <axis>{f(v(j.find("axis").get("xyz")))}</axis>', f'      {lim_tag}', '    </Joint>']
tcp = J["tcp_joint"].find("origin"); Rt = _rpy(*rd(v(tcp.get("rpy")))); tt = keep(v(tcp.get("xyz")))
lines += ['  </KinBody>', '  <Manipulator name="arm">', '    <base>base_link</base>', '    <effector>wrist_link</effector>',
          f'    <Translation>{f(tt)}</Translation>', f'    <RotationMat>{f(Rt)}</RotationMat>', '    <direction>0 0 1</direction>',
          '  </Manipulator>', '</Robot>']
open(out, "w").write("\n".join(lines) + "\n"); print("wrote", out)
