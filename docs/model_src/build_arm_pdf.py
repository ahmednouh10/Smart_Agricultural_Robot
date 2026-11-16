#!/usr/bin/env python3
"""Builds docs/Arm_Model_and_Motor_Sizing.pdf: formal technical report "Dynamic Model and Actuator Sizing of the Greenhouse Robot Arm".
Every number comes from ros2_ws/tools/arm_model.py (run it first; it writes sim_results/arm_sizing/arm_results.json).

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash && python3 docs/model_src/build_arm_pdf.py
"""
import json
import math
import os
import sys
import warnings

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
import numpy as np                                    # noqa: E402
from PIL import Image as PILImage                     # noqa: E402
from reportlab.lib import colors                      # noqa: E402
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY  # noqa: E402
from reportlab.lib.pagesizes import A4                # noqa: E402
from reportlab.lib.styles import ParagraphStyle       # noqa: E402
from reportlab.lib.units import mm                    # noqa: E402
from reportlab.pdfbase import pdfmetrics              # noqa: E402
from reportlab.pdfbase.pdfmetrics import registerFontFamily  # noqa: E402
from reportlab.pdfbase.ttfonts import TTFont          # noqa: E402
from reportlab.platypus import CondPageBreak, Image, KeepTogether, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle  # noqa: E402

warnings.filterwarnings("ignore")
HERE = os.path.dirname(os.path.abspath(__file__)); BUILD = os.path.join(HERE, "build"); os.makedirs(BUILD, exist_ok=True)
OUT = os.path.join(os.path.dirname(HERE), "Arm_Model_and_Motor_Sizing.pdf")
WS = "/home/ahmednouh/Assem6_urdf/ros2_ws"; sys.path.insert(0, os.path.join(WS, "tools"))
import arm_model as A                                 # noqa: E402

FIG = os.path.join(A.OUT, "figures"); os.makedirs(FIG, exist_ok=True)
R = json.load(open(os.path.join(A.OUT, "arm_results.json")))
OI = dict(black="#000000", orange="#E69F00", sky="#56B4E9", green="#009E73", blue="#0072B2", red="#D55E00", purple="#CC79A7")
plt.rcParams.update({"font.size": 9, "axes.labelsize": 9, "legend.fontsize": 7, "xtick.labelsize": 8, "ytick.labelsize": 8,
                     "axes.grid": True, "grid.alpha": 0.3, "grid.linewidth": 0.5, "axes.spines.top": False, "axes.spines.right": False,
                     "savefig.dpi": 300, "pdf.fonttype": 42})


def savefig(fig, name):
    p = os.path.join(FIG, name + ".png"); fig.savefig(p, dpi=300); fig.savefig(os.path.join(FIG, name + ".pdf")); plt.close(fig); return p


# ---------------------------------------------------------------- figures
def fig_torque_vs_elbow():
    """Worst joint torque vs elbow angle (max over shoulder and pitch angles): gravity on the slope, dynamics, contact."""
    q3s = np.linspace(*A.LIMITS["elbow_joint"], 41); V = [A.MOTION[k]["v"] for k in ("lift", "shoulder", "elbow", "pitch")]
    Ac = [A.MOTION[k]["a"] for k in ("lift", "shoulder", "elbow", "pitch")]
    gv = A.gravity_vectors(); slope_keys = [k for k in gv if k.startswith("slope")]
    curves = {j: {c: [] for c in ("slope", "dynamic", "contact")} for j in (1, 2, 3)}
    for q3 in q3s:
        best = {j: {c: 0.0 for c in ("slope", "dynamic", "contact")} for j in (1, 2, 3)}
        for q2 in np.linspace(*A.LIMITS["shoulder_joint"], 7):
            for q4 in np.linspace(*A.LIMITS["wrist_pitch_joint"], 7):
                q = (0.2, q2, q3, q4); z = (0, 0, 0, 0)
                for gk in slope_keys:
                    t = A.inverse_dynamics(q, z, z, gv[gk])
                    for j in (1, 2, 3): best[j]["slope"] = max(best[j]["slope"], abs(t[j]))
                for sv in ((1, 1, 1, 1), (1, -1, 1, -1)):
                    for sa in ((1, 1, 1, 1), (1, -1, -1, 1), (1, 1, -1, -1), (-1, 1, -1, 1)):
                        t = A.inverse_dynamics(q, tuple(np.array(sv) * V), tuple(np.array(sa) * Ac), gv["level"])
                        for j in (1, 2, 3): best[j]["dynamic"] = max(best[j]["dynamic"], abs(t[j]))
                for f in ((A.F_TCP, 0, 0), (0, A.F_TCP, 0), (0, 0, A.F_TCP), (-A.F_TCP, 0, 0), (0, -A.F_TCP, 0), (0, 0, -A.F_TCP)):
                    t = A.inverse_dynamics(q, z, z, gv["level"], f)
                    for j in (1, 2, 3): best[j]["contact"] = max(best[j]["contact"], abs(t[j]))
        for j in (1, 2, 3):
            for c in best[j]: curves[j][c].append(best[j][c])
    fig, ax = plt.subplots(1, 3, figsize=(7.2, 2.4), constrained_layout=True)
    for a, j, name in zip(ax, (1, 2, 3), ("shoulder", "elbow", "wrist pitch")):
        a.plot(np.degrees(q3s), curves[j]["slope"], color=OI["green"], label="static, 5° slope")
        a.plot(np.degrees(q3s), curves[j]["dynamic"], color=OI["blue"], label="all joints at v_max, a_max")
        a.plot(np.degrees(q3s), curves[j]["contact"], color=OI["red"], ls="--", label=f"static + {A.F_TCP:g} N at the TCP")
        a.set_xlabel("elbow angle q₃ [°]"); a.set_ylabel(f"{name} torque [N·m]"); a.set_title(name, fontsize=8)
    ax[0].legend(frameon=False, fontsize=6)
    return savefig(fig, "A1_joint_torque_vs_elbow")


def fig_ratio():
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.6), constrained_layout=True)
    cols = [OI["orange"], OI["green"], OI["blue"], OI["purple"]]
    for a, n in zip(ax, ("shoulder", "elbow")):
        rs = sorted(float(i) for i in R[n]["sweep"]); T = [R[n]["sweep"][str(i) if str(i) in R[n]["sweep"] else repr(i)]["T_motor"] for i in rs]
        a.plot(rs, T, "ko-", ms=3, label="required motor torque")
        for (k, m), c in zip(A.STEPPERS.items(), cols):
            a.axhline(A.RULE["stepper"] * m["hold"], color=c, ls="--", lw=0.9, label=f"50 % of {k.split(' (')[0]} ({m['hold']} N·m)")
        a.axvline(3, color="0.5", lw=0.7, ls=":"); a.text(3.1, a.get_ylim()[1] * 0.92 if a.get_ylim()[1] else 0.6, "CAD 3:1", fontsize=6.5)
        a.set_xlabel("belt / gear ratio i"); a.set_ylabel("motor torque [N·m]"); a.set_title(n, fontsize=8); a.set_ylim(0, 0.75)
    ax[1].legend(frameon=False, fontsize=5.8, loc="upper right")
    return savefig(fig, "A2_ratio_sweep")


def fig_shear():
    fig, ax = plt.subplots(figsize=(3.5, 2.6), constrained_layout=True)
    rs = A.SHEAR_RATIOS
    for f, ls in (("nominal", "-"), ("high", "--")):
        ax.plot(rs, [R["shear"]["servo_torque"][f][str(i) if str(i) in R["shear"]["servo_torque"][f] else repr(i)] for i in rs], "k" + ls, marker="o", ms=3,
                label=f"required, {A.F_CUT[f]:g} N per jaw")
    for (k, m), c in zip(list(A.SERVOS.items())[:4], (OI["orange"], OI["green"], OI["blue"], OI["purple"])):
        ax.axhline(A.RULE["servo_peak"] * m["stall"], color=c, lw=0.9, ls=":", label=f"80 % of {k.split(' (')[0]} stall")
    ax.set_xlabel("gear ratio servo : blades"); ax.set_ylabel("servo torque [N·m]"); ax.set_ylim(0, 4.5); ax.legend(frameon=False, fontsize=5.8)
    return savefig(fig, "A3_shear_servo")


def fig_capacity():
    fig, ax = plt.subplots(figsize=(3.5, 2.6), constrained_layout=True)
    for (k, m), c in zip(A.STEPPERS.items(), (OI["orange"], OI["green"], OI["blue"], OI["purple"])):
        rs = sorted(float(i) for i in R["checks"]["shoulder_capacity"][k])
        ax.plot(rs, [R["checks"]["shoulder_capacity"][k][str(i) if str(i) in R["checks"]["shoulder_capacity"][k] else repr(i)] for i in rs], "o-", ms=3, color=c, label=k.split(" (")[0])
    ax.axhline(A.F_TCP, color="k", lw=0.8, ls="--"); ax.text(10.5, A.F_TCP + 0.2, "design 2 N", fontsize=6.5)
    ax.set_xlabel("shoulder ratio i"); ax.set_ylabel("TCP force held at full reach [N]"); ax.legend(frameon=False, fontsize=6)
    return savefig(fig, "A4_contact_capacity")


# ---------------------------------------------------------------- document helpers
FD = "/usr/share/fonts/truetype/dejavu/"
for name, f in (("Body", "DejaVuSerif.ttf"), ("BodyB", "DejaVuSerif-Bold.ttf"), ("BodyI", "DejaVuSerif-Italic.ttf")):
    pdfmetrics.registerFont(TTFont(name, os.path.join(FD, f)))
registerFontFamily("Body", normal="Body", bold="BodyB", italic="BodyI", boldItalic="BodyB")
ST = dict(
    title=ParagraphStyle("t", fontName="BodyB", fontSize=15, leading=19, alignment=TA_CENTER, spaceAfter=3),
    sub=ParagraphStyle("s", fontName="BodyI", fontSize=9, leading=12, alignment=TA_CENTER, spaceAfter=8, textColor=colors.HexColor("#444")),
    h1=ParagraphStyle("h1", fontName="BodyB", fontSize=11.5, leading=14.5, spaceBefore=8, spaceAfter=3, textColor=colors.HexColor("#1b3a5c")),
    h2=ParagraphStyle("h2", fontName="BodyB", fontSize=9.8, leading=12.5, spaceBefore=5, spaceAfter=2, textColor=colors.HexColor("#1b3a5c")),
    p=ParagraphStyle("p", fontName="Body", fontSize=9, leading=12.2, alignment=TA_JUSTIFY, spaceAfter=3),
    cap=ParagraphStyle("c", fontName="BodyI", fontSize=7.8, leading=10, alignment=TA_CENTER, spaceAfter=5),
    tab=ParagraphStyle("tb", fontName="Body", fontSize=7.8, leading=9.6),
    tabb=ParagraphStyle("tbb", fontName="BodyB", fontSize=7.8, leading=9.6))
story = []; EQN = [0]
h1 = lambda t: story.append(Paragraph(t, ST["h1"]))
h2 = lambda t: story.append(Paragraph(t, ST["h2"]))
para = lambda t: story.append(Paragraph(t, ST["p"]))


def eq(tex):
    EQN[0] += 1; n = EQN[0]
    f = plt.figure(figsize=(0.01, 0.01)); f.text(0, 0, f"${tex}$", fontsize=11)
    pth = os.path.join(BUILD, f"arm_eq{n:02d}.png"); f.savefig(pth, dpi=300, bbox_inches="tight", pad_inches=0.03, transparent=True); plt.close(f)
    w, h = PILImage.open(pth).size; W, H = w / 300 * 72, h / 300 * 72; sc = min(1.0, 150 * mm / W)
    t = Table([[Image(pth, W * sc, H * sc), Paragraph(f"({n})", ST["p"])]], colWidths=[158 * mm, 12 * mm])
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "MIDDLE"), ("ALIGN", (0, 0), (0, 0), "CENTER"), ("ALIGN", (1, 0), (1, 0), "RIGHT")]))
    story.append(t)


def table(rows, widths, hl=()):
    data = [[Paragraph(str(c), ST["tabb"] if i == 0 else ST["tab"]) for c in row] for i, row in enumerate(rows)]
    t = Table(data, colWidths=[x * mm for x in widths], repeatRows=1)
    style = [("GRID", (0, 0), (-1, -1), 0.3, colors.HexColor("#999")), ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e3ebf4")),
             ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2)]
    style += [("BACKGROUND", (0, r), (-1, r), colors.HexColor("#fdf1e3")) for r in hl]
    t.setStyle(TableStyle(style)); story.append(t); story.append(Spacer(1, 4))


def figure(path, width, cap):
    w, h = PILImage.open(path).size
    story.append(KeepTogether([Image(path, width * mm, width * mm * h / w), Paragraph(cap, ST["cap"])]))


def figrow(paths, widths, cap):
    cells = [Image(p, w * mm, w * mm * PILImage.open(p).size[1] / PILImage.open(p).size[0]) for p, w in zip(paths, widths)]
    t = Table([cells], colWidths=[(w + 3) * mm for w in widths]); t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "MIDDLE")]))
    story.append(KeepTogether([t, Paragraph(cap, ST["cap"])]))


def gk(d, i):
    """JSON keys of ratio dicts are strings."""
    return d[str(float(i))] if str(float(i)) in d else d[str(i)]


# ---------------------------------------------------------------- Appendix: the dynamics, step by step
import PyKDL as KDL                                                       # noqa: E402


def _vec(t): return np.array([float(v) for v in (t or "0 0 0").split()])


def _rot(rpy):
    a, b, c = rpy
    Rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    Ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    Rz = np.array([[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


_U = A.urdf_root(); _J = {j.get("name"): j for j in _U.findall("joint")}; _L = {l.get("name"): l for l in _U.findall("link")}


def _inert(link):
    i = _L[link].find("inertial"); I = i.find("inertia"); g = lambda k: float(I.get(k))
    T = np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]])
    o = i.find("origin"); Ro = _rot(_vec(o.get("rpy")))
    return float(i.find("mass").get("value")), _vec(o.get("xyz")), Ro @ T @ Ro.T


def _body(parts):
    m = sum(q[0] for q in parts); c = sum(q[0] * q[1] for q in parts) / m
    Izz = sum(q[2][2, 2] + q[0] * ((q[1][0] - c[0]) ** 2 + (q[1][1] - c[1]) ** 2) for q in parts)
    return m, c, Izz


mA_, cA_, IA_ = _body([_inert("arm_link1")])
_W = _J["wrist_pitch_joint"].find("origin"); _Rw = _rot(_vec(_W.get("rpy"))); _pw = _vec(_W.get("xyz"))
_parts = [_inert("arm_link2")]; _mw, _cw, _Iw = _inert("wrist_link"); _parts.append((_mw, _pw + _Rw @ _cw, _Rw @ _Iw @ _Rw.T))
for _bj in ("right_blade_joint", "left_blade_joint"):
    _o = _J[_bj].find("origin"); _mb, _cb, _Ib = _inert(_J[_bj].find("child").get("link"))
    _parts.append((_mb, _pw + _Rw @ (_vec(_o.get("xyz")) + _cb), _Rw @ _Ib @ _Rw.T))
mB_, cB_, IB_ = _body(_parts)
l_ = _vec(_J["elbow_joint"].find("origin").get("xyz"))


def hand_2link(q3, qd, qdd):
    Rq = np.array([[math.cos(q3), -math.sin(q3)], [math.sin(q3), math.cos(q3)]]); b = Rq @ cB_[:2]; a = cA_[:2]; ll = l_[:2]
    M22 = IB_ + mB_ * b @ b; M12 = IB_ + mB_ * (b @ b + ll @ b); M11 = IA_ + mA_ * a @ a + IB_ + mB_ * ((ll + b) @ (ll + b))
    sx = ll[0] * b[1] - ll[1] * b[0]
    t1 = M11 * qdd[0] + M12 * qdd[1] - mB_ * sx * (2 * qd[0] * qd[1] + qd[1] ** 2)
    t2 = M12 * qdd[0] + M22 * qdd[1] + mB_ * sx * qd[0] ** 2
    return M11, M12, M22, sx, t1, t2



# ================================================================ REPORT (formal structure)
TAB, FIGN = [0], [0]


def tcap(text):
    """Table caption, above the table."""
    TAB[0] += 1
    story.append(Paragraph(f"<b>Table {TAB[0]}.</b> {text}", ST["tcap"]))
    return TAB[0]


def fcap(text):
    FIGN[0] += 1
    return f"<b>Figure {FIGN[0]}.</b> {text}"


def bullets(items):
    for k, t in enumerate(items, 1):
        story.append(Paragraph(f"{k}. {t}", ST["li"]))


ST["tcap"] = ParagraphStyle("tc", fontName="Body", fontSize=8.2, leading=10.5, spaceBefore=4, spaceAfter=2)
ST["li"] = ParagraphStyle("li", parent=ST["p"], leftIndent=10, firstLineIndent=-8, spaceAfter=1.5)
ST["abs"] = ParagraphStyle("ab", parent=ST["p"], leftIndent=14, rightIndent=14, fontSize=8.7, leading=11.6)

F1, F2, F3, F4 = fig_torque_vs_elbow(), fig_ratio(), fig_shear(), fig_capacity()
env = R["envelope"]; L = R["lift"]; SH = R["shoulder"]; EL = R["elbow"]; PI = R["pitch"]; SR = R["shear"]; M = R["masses"]; FN = R["final"]
m_lift = L["m_lift"]; c = R["checks"]
FT58 = A.SERVOS["FT5835M (35.5 kg cm @ 7.4 V)"]; FS = FN["shear"]
q0 = (0.2, 0.0, 0.0, 0.0); _jac = KDL.Jacobian(A.NJ); KDL.ChainJntToJacSolver(A.CHAIN).JntToJac(A._arr(q0), _jac)
Jl = np.array([[_jac[r_, c_] for c_ in range(A.NJ)] for r_ in range(3)])

# ---------------------------------------------------------------- title, abstract
story.append(Paragraph("Dynamic Model and Actuator Sizing of the Greenhouse Robot Arm", ST["title"]))
story.append(Paragraph("Graduation project — greenhouse leaf-pruning robot · Technical report · November 2026", ST["sub"]))
story.append(Paragraph(
    "<b>Abstract.</b> This report sizes the actuators of the robot's four-axis arm (vertical lift, shoulder and elbow about vertical "
    "axes, wrist pitch) and of the leaf shear, with all transmissions fixed by the existing CAD design. Joint loads are obtained by "
    "recursive Newton–Euler inverse dynamics of the CAD-derived model over the complete joint space, for the design motion, a 5° "
    "ground slope, base acceleration and a 2 N contact force at the tool. The model is verified by hand calculation and by an "
    "independent implementation (Pinocchio), which agree to within 10<sup>−14</sup>. The selected actuators, all available from "
    f"Egyptian suppliers, are three 17HS8401S NEMA 17 stepper motors (lift, shoulder, elbow), an MG995 servo (wrist pitch) and an "
    f"FT5835M servo (shear). They meet every motion requirement with a utilisation of at most {FN['shoulder']['pct_motion']:.0f} %. "
    "Three limitations follow from the unchanged design: the lift is not self-locking, the shoulder and elbow resist only about 1–2 N "
    "at the tool, and the shear covers the lower bound of published cutting forces. A bench-test programme to validate these results "
    "is defined.", ST["abs"]))

h1("Nomenclature")
table([["Symbol", "Meaning", "Unit", "Symbol", "Meaning", "Unit"],
       ["q, q̇, q̈", "joint position, velocity, acceleration", "m, rad", "λ, φ", "lead angle, friction angle (screw)", "°"],
       ["τ", "joint torque (force for the lift)", "N·m (N)", "d<sub>m</sub>, l", "screw mean diameter, lead", "m"],
       ["M(q)", "joint-space inertia matrix", "kg·m²", "i, η", "transmission ratio, efficiency", "–"],
       ["C(q, q̇)", "Coriolis and centrifugal matrix", "kg·m²/s", "T<sub>m</sub>", "motor-side torque", "N·m"],
       ["G(q)", "gravity torque vector", "N·m", "T<sub>H</sub>, T<sub>S</sub>", "stepper holding / servo stall torque", "N·m"],
       ["J(q)", "Jacobian of the tool centre point (TCP)", "m", "u", "utilisation = required / available torque", "%"],
       ["F", "force applied to the tool", "N", "F<sub>cut</sub>", "cutting force per jaw", "N"],
       ["m, I<sub>C</sub>", "link mass, inertia tensor at the CoM", "kg, kg·m²", "r<sub>cut</sub>", "cut point distance from blade pivot", "m"]],
      [16, 46, 17, 16, 56, 19])

# ---------------------------------------------------------------- 1 introduction
h1("1. Introduction")
h2("1.1 Objective")
para("To determine the torque, speed and power that each arm joint and the shear must deliver, and to select commercially available "
     "motors that meet these requirements with a defined safety margin.")
h2("1.2 Scope and constraints")
bullets(["The mechanical design and CAD are fixed: 3:1 timing belts at the shoulder and elbow, a T8 lead screw with 8 mm lead at the "
         "lift, and a direct-drive shear. Only the motors are selected.",
         "Motors are restricted to those sold by Egyptian electronics suppliers (survey of 13 November 2026).",
         "The mobile base and its drive motor are treated in a separate report; here the base enters only through its slope and acceleration."])
h2("1.3 Method")
bullets(["Extract the masses, centres of mass, inertia tensors and joint frames from the URDF generated from the CAD.",
         "Compute the joint loads with recursive Newton–Euler inverse dynamics over the full joint space for the load cases of Section 3.",
         "Transfer the joint loads to the motor shafts through the lead screw, belts and shear mechanism.",
         "Compare with candidate motors using the criteria of Table 4, and define the tests that validate the result."])

# ---------------------------------------------------------------- 2 system
h1("2. System Description")
para("The arm is a SCARA-type manipulator mounted on a vertical lift. The shoulder and elbow rotate about vertical axes, so they move the "
     "tool in the horizontal plane; the wrist pitches the shear about a horizontal axis. Link lengths are 0.198 m (shoulder to elbow), "
     "0.209 m (elbow to wrist) and 0.145 m (wrist to TCP); the maximum reach from the lift axis is ≈ 0.55 m. Table 1 lists the joints.")
tcap("Arm joints, ranges, transmissions and moved masses (CAD).")
table([["Joint", "Type and axis", "Range", "Transmission (fixed)", "Moved mass [kg]"],
       ["J1 lift", "prismatic, vertical", "0 – 0.42 m", "T8 lead screw, lead 8 mm", f"{m_lift:.3f}"],
       ["J2 shoulder", "revolute, vertical", "±90°", "GT2 belt 20:60 (i = 3)", f"{M['arm_link1'] + M['arm_link2'] + M['wrist_link']:.3f}"],
       ["J3 elbow", "revolute, vertical", "±143°", "GT2 belt 20:60 (i = 3)", f"{M['arm_link2'] + M['wrist_link']:.3f}"],
       ["J4 wrist pitch", "revolute, horizontal", "±90°", "direct drive", f"{M['wrist_link']:.3f}"],
       ["Shear", "two blades, geared 1:1", "0 – 10°", "direct drive, one servo for both blades", "—"]], [24, 32, 20, 62, 32])

# ---------------------------------------------------------------- 3 requirements
h1("3. Design Requirements and Assumptions")
para("The project specification does not define an arm cycle time; the motion requirements of Table 2 are therefore design values, "
     "equal to the motion-planner limits. With them a 90° shoulder or elbow swing takes ≈ 1.8 s and a 0.2 m lift move ≈ 5.4 s.")
tcap("Motion requirements (per joint, all applied simultaneously in the analysis).")
table([["Joint", "Max. velocity", "Max. acceleration", "Basis"],
       ["Lift", f"{A.MOTION['lift']['v']} m/s", f"{A.MOTION['lift']['a']} m/s²", "300 rpm on the 8 mm screw"],
       ["Shoulder, elbow", f"{A.MOTION['shoulder']['v']} rad/s", f"{A.MOTION['shoulder']['a']} rad/s²", "motion-planner limits"],
       ["Wrist pitch", f"{A.MOTION['pitch']['v']} rad/s", f"{A.MOTION['pitch']['a']} rad/s²", "motion-planner limits"],
       ["Shear", "10° in 0.15 s", "—", "assumed"]], [40, 34, 34, 62])
tcap("Load cases.")
table([["Case", "Definition", "Source"],
       ["L1 Static, level", "gravity only, arm at rest, every pose", "—"],
       ["L2 Static, slope", f"gravity tilted by {A.SLOPE:.0f}° in eight directions; base accelerating at {A.A_BASE} m/s² on the slope", "project specification; base model"],
       ["L3 Dynamic", "all joints at ±v<sub>max</sub> and ±a<sub>max</sub> simultaneously, level or sloped (conservative envelope)", "Table 2"],
       ["L4 Contact", f"static, plus a force of {A.F_TCP:g} N at the TCP in any direction (foliage, stalk alignment)", "assumed"],
       ["L5 Cutting", f"F<sub>cut</sub> = {A.F_CUT['nominal']} N per jaw (tomato pedicel, 4 mm) to {A.F_CUT['high']} N (branch at the stem); r<sub>cut</sub> = {1000*A.R_CUT:.0f} mm",
        "[6], [7]"]], [28, 104, 38])
tcap("Sizing criteria.")
table([["Actuator", "Criterion", "Reason"],
       ["Stepper motor", f"required torque ≤ {100*A.RULE['stepper']:.0f} % of T<sub>H</sub> and speed ≤ {A.RULE['stepper_rpm']} rpm",
        "open loop: an overload causes undetected lost steps; pull-out torque falls with speed and is not published for these motors"],
       ["Servo motor", f"holding ≤ {100*A.RULE['servo_cont']:.0f} % and peak ≤ {100*A.RULE['servo_peak']:.0f} % of T<sub>S</sub>",
        "continuous stall heats the motor; peak margin covers voltage drop"]], [28, 66, 76])
para(f"Further assumptions: joint Coulomb friction {A.TAU_FRICTION['shoulder']} N·m (shoulder, elbow) and {A.TAU_FRICTION['pitch']} N·m "
     f"(pitch); lead-screw friction μ = {A.LIFT['mu']}; lift-guide friction μ<sub>g</sub> = {A.LIFT['guide_mu']} over a bearing span of "
     f"{A.LIFT['guide_span']} m; belt efficiency {A.BELT['eta']}; shear gear efficiency {A.ETA_SHEAR}.")

# ---------------------------------------------------------------- 4 model
h1("4. Mathematical Model")
h2("4.1 Kinematics and Jacobian")
para("The TCP position follows from the lift height and the planar two-link chain; its velocity and the joint torques produced by a tool "
     "force are related through the Jacobian J(q), whose i-th column for a revolute joint with axis ẑ<sub>i</sub> through p<sub>i</sub> is "
     "ẑ<sub>i</sub> × (p<sub>tcp</sub> − p<sub>i</sub>) and for the lift is ẑ:")
eq(r"v_{tcp}=J(q)\,\dot{q},\qquad \tau=J(q)^{T}F")
h2("4.2 Inverse dynamics")
para("The joint torques required for a motion follow from the manipulator equation, where the base acceleration enters as a "
     "modification of the gravity vector:")
eq(r"\tau = M(q)\,\ddot{q} + C(q,\dot{q})\,\dot{q} + G(q,\,g - a_{base}) + J(q)^{T}F")
para("It is evaluated with the recursive Newton–Euler algorithm [1], [2]. The outward pass propagates link velocities and accelerations "
     "from the base to the tool; the Newton and Euler equations give each link's force and moment; the inward pass accumulates them "
     "from the tool to the base and projects them onto the joint axes:")
eq(r"\omega_{i+1}=R^{T}\omega_i+\dot{q}_{i+1}\hat{z},\quad \dot{\omega}_{i+1}=R^{T}\dot{\omega}_i+R^{T}\omega_i\times\dot{q}_{i+1}\hat{z}+\ddot{q}_{i+1}\hat{z},\quad "
   r"\dot{v}_{i+1}=R^{T}[\dot{\omega}_i\times p_{i+1}+\omega_i\times(\omega_i\times p_{i+1})+\dot{v}_i]")
eq(r"F_i=m_i\dot{v}_{C,i},\quad N_i=I_{C,i}\dot{\omega}_i+\omega_i\times I_{C,i}\omega_i,\quad "
   r"f_i=Rf_{i+1}+F_i,\quad n_i=N_i+Rn_{i+1}+p_C\times F_i+p_{i+1}\times Rf_{i+1},\quad \tau_i=n_i\cdot\hat{z}")
para("Gravity is introduced by v̇<sub>0</sub> = −(g − a<sub>base</sub>) and a tool force by f<sub>n+1</sub> = −F. The inertial parameters are "
     "listed in Appendix A. The envelope of each load case is taken over a grid of 9 × 11 × 9 shoulder, elbow and pitch angles with all "
     "sign combinations of velocity and acceleration (≈ 3 × 10<sup>5</sup> evaluations, PyKDL [3]).")
h2("4.3 Transmission models")
para("<b>Lead screw (lift).</b> The axial force is the weight and inertia of the moved mass plus the guide friction produced by the "
     "cantilever moment M<sub>c</sub> of the arm; the motor torque to raise the load and the back-driving torque are [4]:")
eq(r"F=m(g+a)+2\mu_g\frac{M_c}{s},\qquad T_{raise}=F\,\frac{d_m}{2}\tan(\lambda+\varphi),\qquad T_{back}=F\,\frac{d_m}{2}\tan(\lambda-\varphi),\qquad \tan\lambda=\frac{l}{\pi d_m}")
para("The screw is self-locking only if λ ≤ φ. <b>Belts (shoulder, elbow) and shear.</b> The motor-side torque and speed, including "
     "the rotor inertia J<sub>r</sub>, and the shear servo torque for one servo driving both blades are:")
eq(r"T_m=\frac{\tau}{i\,\eta}+J_r\,i\,\ddot{q},\qquad n_m=\frac{30}{\pi}\,i\,\dot{q}_{max},\qquad T_{servo}=\frac{2\,F_{cut}\,r_{cut}}{i\,\eta}")
h2("4.4 Model verification")
para("The model was verified in three independent ways:")
_ex = []
for q3, qd, qdd in ((0.0, (0, 0), (2, 2)), (0.8, (1.5, 1.5), (2, 2)), (-1.7, (1.5, -1.5), (-2, 2))):
    M11, M12, M22, sx, t1, t2 = hand_2link(q3, qd, qdd)
    kk = A.inverse_dynamics((0.2, 0.3, q3, 0.0), (0, qd[0], qd[1], 0), (0, qdd[0], qdd[1], 0), (0, 0, 0))
    _ex.append((q3, qd, qdd, M11, M12, M22, t1, t2, kk[1], kk[2]))
bullets([f"<b>Static hand check.</b> The lift carries the moved mass: {m_lift:.3f} kg × 9.81 m/s² = {m_lift*9.81:.2f} N (model: "
         f"{env['static_level'][0]:.2f} N). The wrist gravity torque m g d ≈ 0.283 × 9.81 × 0.05 = 0.14 N·m (model: {env['static_level'][3]:.3f} N·m).",
         "<b>Dynamic hand check.</b> With the lift and wrist at rest, the shoulder and elbow form an exact planar two-body system whose closed-form "
         "equations (Appendix A) reproduce the model to all printed digits (Table 5).",
         "<b>Independent implementation.</b> Pinocchio 4.1 [5], building its own model from the same URDF, gives the same joint torques and "
         "Jacobian-mapped tool forces for 200 random states (pose, velocity, acceleration, slope, tool force) to within 10<sup>−14</sup>."])
tcap("Dynamic verification: shoulder (τ₂) and elbow (τ₃) torques, closed form vs model.")
table([["q₃ [rad]", "q̇₂, q̇₃ [rad/s]", "q̈₂, q̈₃ [rad/s²]", "M₁₁, M₁₂, M₂₂ [kg·m²]", "τ₂ closed form / model [N·m]", "τ₃ closed form / model [N·m]"]] +
      [[f"{e[0]:.1f}", f"{e[1][0]}, {e[1][1]}", f"{e[2][0]}, {e[2][1]}", f"{e[3]:.4f}, {e[4]:.4f}, {e[5]:.4f}", f"{e[6]:.4f} / {e[8]:.4f}", f"{e[7]:.4f} / {e[9]:.4f}"]
       for e in _ex], [18, 24, 24, 40, 32, 32])
para("These checks confirm the implementation of the model. The correctness of the input data (masses and inertias from the CAD) is "
     "confirmed only by the tests of Section 7.")

# ---------------------------------------------------------------- 5 results
h1("5. Results")
h2("5.1 Joint loads")
tcap("Largest joint load over the joint range, per load case.")
fmt = lambda v, k: f"{v:.2f}" if k == 0 else f"{v:.3f}"
table([["Load case", "Lift [N]", "Shoulder [N·m]", "Elbow [N·m]", "Wrist pitch [N·m]"],
       ["L1 static, level"] + [fmt(v, k) for k, v in enumerate(env["static_level"])],
       ["L2 static, slope and base acceleration"] + [fmt(v, k) for k, v in enumerate(env["static_worst"])],
       ["L3 dynamic (incl. gravity)"] + [fmt(v, k) for k, v in enumerate(env["dynamic"])],
       [f"L4 contact ({A.F_TCP:g} N at the TCP)"] + [fmt(v, k) for k, v in enumerate(env["contact"])],
       ["Torque per newton at the TCP (lever arm)"] + [f"{v:.3f}" + (" m" if k else "") for k, v in enumerate(env["lever"])]], [62, 24, 28, 28, 28])
figure(F1, 168, fcap(f"Largest joint torque versus elbow angle for load cases L2 (slope), L3 (dynamic) and L4 ({A.F_TCP:g} N contact)."))
para("Three observations follow. (i) The shoulder and elbow carry no gravity torque on level ground because their axes are vertical; "
     "on the slope it remains small (≤ 0.2 N·m). (ii) Their load is dominated by the contact force at full reach, through the lever arms "
     f"of {env['lever'][1]:.3f} m and {env['lever'][2]:.3f} m. (iii) The lift and the wrist pitch are dominated by gravity.")
h2("5.2 Actuator requirements")
_sh_motion = FN['shoulder']['T_motion']; _el_motion = FN['elbow']['T_motion']
tcap("Requirements at the motor shaft with the fixed transmissions.")
table([["Actuator", "Requirement", "Torque at the motor", "Speed at the motor"],
       ["Lift", "raise (L1–L3 + guide friction)", f"{L['T_motor']:.3f} N·m (axial force {L['F_total']:.1f} N)", f"{L['rpm']:.0f} rpm"],
       ["Lift", "hold (back-driving)", f"{L['T_hold']:.3f} N·m; screw not self-locking (λ = {L['lam']:.1f}° > φ = {L['phi']:.1f}°)", "—"],
       ["Shoulder", "motion (L3 + friction)", f"{_sh_motion:.3f} N·m", f"{SH['rpm']:.0f} rpm"],
       ["Shoulder", "motion + contact (L3 + L4)", f"{gk(SH['sweep'], 3)['T_motor']:.3f} N·m", f"{SH['rpm']:.0f} rpm"],
       ["Elbow", "motion (L3 + friction)", f"{_el_motion:.3f} N·m", f"{EL['rpm']:.0f} rpm"],
       ["Elbow", "motion + contact (L3 + L4)", f"{gk(EL['sweep'], 3)['T_motor']:.3f} N·m", f"{EL['rpm']:.0f} rpm"],
       ["Wrist pitch", "hold / peak (L2 / L4)", f"{PI['hold']:.3f} / {PI['peak']:.3f} N·m", f"{PI['s_per_60']:.2f} s per 60°"],
       ["Shear", f"cut, {A.F_CUT['nominal']} N / {A.F_CUT['high']} N per jaw", f"{gk(SR['servo_torque']['nominal'], 1):.2f} / {gk(SR['servo_torque']['high'], 1):.2f} N·m",
        f"{SR['s_per_60_needed']:.2f} s per 60°"]], [22, 50, 72, 26])

# ---------------------------------------------------------------- 6 motor selection
h1("6. Motor Selection")
h2("6.1 Candidates")
tcap("Candidate motors from Egyptian suppliers (13 November 2026).")
table([["Motor", "Type", "Rated data", "Supplier, price, availability", "Remark"],
       ["17HS8401S", "NEMA 17 stepper, 48 mm", "T<sub>H</sub> 0.52 N·m, 1.7 A", "Ampere Electronics, 500 EGP, in stock", "standard 5 mm shaft"],
       ["17HS4401", "NEMA 17 stepper, 40 mm", "T<sub>H</sub> 0.40 N·m, 1.7 A", "RAM, 450 EGP, out of stock", "weaker"],
       ["42HS40", "NEMA 17 stepper, 40 mm", "T<sub>H</sub> 0.41–0.45 N·m", "Makers, 590 EGP, in stock", "shaft is an M8 lead screw: unusable"],
       ["57HZ76-13", "NEMA 23 stepper", "T<sub>H</sub> 1.3 N·m, 3 A", "RAM, 1,750 EGP, not available", "does not fit NEMA 17 mounts"],
       ["MG995", "servo, standard size", "T<sub>S</sub> 1.18 N·m at 6 V, 0.16 s/60°", "Makers, 180 EGP, in stock", "—"],
       ["FS5115M", "servo, standard size", "T<sub>S</sub> 1.52 N·m", "RAM, 950 EGP, in stock", "—"],
       ["FT5835M", "servo, standard size", "T<sub>S</sub> 3.48 N·m at 7.4 V, 0.192 s/60°", "RAM, 2,100 EGP, to be ordered", "40 × 20 × 43 mm"],
       ["FT995M", "servo, large frame, 12 V", "T<sub>S</sub> 9.32 N·m", "RAM, 4,950 EGP, in stock", "does not fit the servo pocket"]], [22, 32, 42, 46, 28])
h2("6.2 Selected configuration")
tcap("Selected motors and their utilisation against the criteria of Table 4.")
table([["Actuator", "Selected motor", "Requirement", "Utilisation", "Result"],
       ["Lift", "17HS8401S", "raise", f"{FN['lift']['pct']:.0f} % of T<sub>H</sub>, {L['rpm']:.0f} rpm", "meets criterion"],
       ["Shoulder", "17HS8401S", "motion", f"{FN['shoulder']['pct_motion']:.0f} % of T<sub>H</sub>, {SH['rpm']:.0f} rpm", "meets criterion"],
       ["Shoulder", "17HS8401S", f"motion + {A.F_TCP:g} N contact", f"{FN['shoulder']['pct_design']:.0f} % of T<sub>H</sub>", f"limited: resists {FN['shoulder']['capacity']:.1f} N"],
       ["Elbow", "17HS8401S", "motion", f"{FN['elbow']['pct_motion']:.0f} % of T<sub>H</sub>, {EL['rpm']:.0f} rpm", "meets criterion"],
       ["Elbow", "17HS8401S", f"motion + {A.F_TCP:g} N contact", f"{FN['elbow']['pct_design']:.0f} % of T<sub>H</sub>", f"limited: resists {FN['elbow']['capacity']:.1f} N"],
       ["Wrist pitch", "MG995 (6 V)", "hold / peak", f"{FN['pitch']['pct_cont']:.0f} % / {FN['pitch']['pct_peak']:.0f} % of T<sub>S</sub>", "meets criterion"],
       ["Shear", "FT5835M (7.4 V)", f"cut {A.F_CUT['nominal']} N", f"{100 * gk(SR['servo_torque']['nominal'], 1) / FT58['stall']:.0f} % of T<sub>S</sub>", "meets criterion"],
       ["Shear", "FT5835M (7.4 V)", f"cut {A.F_CUT['high']} N", f"{100 * gk(SR['servo_torque']['high'], 1) / FT58['stall']:.0f} % of T<sub>S</sub>",
        f"limited: cuts ≤ {FS['FT5835M (35.5 kg cm @ 7.4 V)']['F_80']:.0f} N"]], [22, 28, 40, 44, 36], hl=(3, 5, 8))
para("Cost of the five actuators: 3 × 500 + 180 + 2,100 = 3,780 EGP, plus three stepper drivers (≥ 1.7 A) and two converters "
     "(12 → 6 V for the MG995, 12 → 7.4 V, ≥ 4 A, for the FT5835M). The same stepper model is used for the steering, so one spare covers four axes.")
h2("6.3 Limitations of the selected configuration")
bullets(["<b>Lift drop at power loss.</b> The T8 × 8 mm screw is not self-locking. While powered, the stepper holds the arm with "
         f"{FN['lift']['pct_hold']:.0f} % of its holding torque; without power the arm descends. The arm must be lowered to its end stop before shutdown.",
         f"<b>Contact capacity.</b> At full reach the shoulder resists {FN['shoulder']['capacity']:.1f} N and the elbow {FN['elbow']['capacity']:.1f} N "
         "at the tool before exceeding the stepper criterion; larger forces may cause lost steps. Mitigation: slow approach, folded posture "
         "when not cutting, and re-homing after any contact.",
         f"<b>Cutting capacity.</b> The shear delivers up to {FS['FT5835M (35.5 kg cm @ 7.4 V)']['F_80']:.0f} N per jaw within the criterion "
         f"({FS['FT5835M (35.5 kg cm @ 7.4 V)']['F_stall']:.0f} N at stall). This covers the 32.8 N measured for tomato pedicels, not the 66.3 N "
         "measured for branches at the stem junction; the petioles of the target crop must be measured (Test T4)."])

# ---------------------------------------------------------------- 7 validation
h1("7. Experimental Validation Plan")
tcap("Bench tests and acceptance criteria.")
table([["Test", "Procedure", "Predicted value", "Acceptance criterion"],
       ["T1 Pull-out torque", "drive each stepper with its driver and supply; load the shaft through a lever at 50–300 rpm", "required ≤ 50 % of T<sub>H</sub>",
        "pull-out ≥ 2 × requirement at working speed"],
       ["T2 Lift", "raise the complete arm at 0.04 m/s; then remove power", f"{L['T_motor']:.3f} N·m; back-drives", "no lost steps; drop rate recorded"],
       ["T3 Contact", "push the TCP at full reach with a spring scale until a joint slips", f"shoulder {FN['shoulder']['capacity']:.1f} N, elbow {FN['elbow']['capacity']:.1f} N",
        "slip not below the prediction"],
       ["T4 Cutting", "cut petioles of the target crop (4–8 mm); measure force or servo current", "32.8–66.3 N required; ≤ 45 N available",
        "every expected petiole cut without stall"],
       ["T5 Wrist holding", "hold the shear horizontal for 10 min", f"{PI['hold']:.2f} N·m ({FN['pitch']['pct_cont']:.0f} % of T<sub>S</sub>)", "no drift, no overheating"],
       ["T6 Cycle", "move between two targets at the design velocities", "≈ 1.8 s per 90° swing", "no lost steps (end-stop check)"]], [24, 64, 40, 42])

# ---------------------------------------------------------------- 8 conclusions
h1("8. Conclusions")
bullets(["A rigid-body model of the arm derived from the CAD, verified by hand calculation and by an independent implementation, gives "
         "the joint loads for all poses, motions, slope, base acceleration and tool contact.",
         "The shoulder and elbow carry no gravity torque on level ground; their sizing is governed by contact forces at full reach. "
         "The lift and wrist are governed by gravity.",
         f"With the fixed transmissions, three 17HS8401S steppers, an MG995 servo and an FT5835M servo meet all motion requirements "
         f"(utilisation ≤ {max(FN['shoulder']['pct_motion'], FN['elbow']['pct_motion'], FN['lift']['pct']):.0f} % for the steppers).",
         "The configuration has three documented limitations (Section 6.3): lift drop at power loss, low contact capacity of the "
         "shoulder and elbow, and a cutting capacity below the upper published force.",
         "The bench tests of Section 7 are required to validate the input data and the motor capacities before the design is finalised."])

story.append(Spacer(1, 4)); h1("References")
for k, ref in enumerate(["R. Featherstone, <i>Rigid Body Dynamics Algorithms</i>, Springer, 2008.",
                         "J. J. Craig, <i>Introduction to Robotics: Mechanics and Control</i>, 4th ed., Pearson, 2018.",
                         "Orocos Kinematics and Dynamics Library (KDL), ChainIdSolver_RNE.",
                         "R. G. Budynas and J. K. Nisbett, <i>Shigley's Mechanical Engineering Design</i>, McGraw-Hill (power screws).",
                         "J. Carpentier et al., Pinocchio rigid-body dynamics library, version 4.1.",
                         "Tomato pedicel physical characterization for fruit–pedicel separation, <i>Agronomy</i> 14(10):2274, 2024.",
                         "Y. Sun et al., Leaf pruning end-effector for adaptive positioning at the branch–stem junction of tomato plants, <i>Agriculture</i> 14(12):2281, 2024.",
                         "Supplier data: makerselectronics.com, ram-e-shop.com, ampere-electronics.com, read 13 November 2026."], 1):
    story.append(Paragraph(f"[{k}] {ref}", ST["li"]))

# ---------------------------------------------------------------- Appendix A
story.append(CondPageBreak(100 * mm)); h1("Appendix A. Inertial Parameters and Closed-Form Shoulder–Elbow Dynamics")
tcap("Inertial parameters from the URDF (inertia about the centre of mass, in the link frame).")
_rows = [["Link", "Mass [kg]", "CoM [mm]", "I<sub>xx</sub>, I<sub>yy</sub>, I<sub>zz</sub> [10⁻⁴ kg·m²]", "Moved by"]]
for lk, by in (("lift_link", "J1"), ("arm_link1", "J2"), ("arm_link2", "J3"), ("wrist_link", "J4"), ("right_blade_link", "shear"), ("left_blade_link", "shear")):
    m_, c_, I_ = _inert(lk)
    _rows.append([lk, f"{m_:.3f}", ", ".join(f"{1000 * v:.1f}" for v in c_), ", ".join(f"{1e4 * I_[k, k]:.2f}" for k in range(3)), by])
table(_rows, [32, 20, 44, 50, 24])
para(f"For the closed-form check, link 1 forms body A and link 2 with the wrist and blades (wrist level) forms body B: "
     f"m<sub>A</sub> = {mA_:.3f} kg, c<sub>A</sub> = ({1000*cA_[0]:.1f}, {1000*cA_[1]:.1f}) mm, I<sub>A</sub> = {IA_*1e4:.2f}×10⁻⁴ kg·m²; "
     f"m<sub>B</sub> = {mB_:.3f} kg, c<sub>B</sub> = ({1000*cB_[0]:.1f}, {1000*cB_[1]:.1f}) mm, I<sub>B</sub> = {IB_*1e4:.2f}×10⁻⁴ kg·m² "
     f"(inertia about the vertical axis through the CoM); elbow axis l = ({1000*l_[0]:.1f}, {1000*l_[1]:.1f}) mm. With b = R(q₃)c<sub>B</sub> "
     "and s = (l × b)<sub>z</sub>:")
eq(r"M_{11}=I_A+m_A|c_A|^2+I_B+m_B|l+b|^2,\quad M_{12}=I_B+m_B(|b|^2+l\cdot b),\quad M_{22}=I_B+m_B|b|^2")
eq(r"\tau_2=M_{11}\ddot{q}_2+M_{12}\ddot{q}_3-m_Bs(2\dot{q}_2\dot{q}_3+\dot{q}_3^2),\qquad \tau_3=M_{12}\ddot{q}_2+M_{22}\ddot{q}_3+m_Bs\,\dot{q}_2^2")
tcap("TCP Jacobian, linear part, arm stretched (q = 0), base frame.")
table([["Row", "lift", "shoulder", "elbow", "wrist pitch"]] + [[f"v<sub>{ax}</sub> [m/s per unit q̇]"] + [f"{Jl[k, c_]:+.4f}" for c_ in range(A.NJ)]
                                                         for k, ax in enumerate("xyz")], [46, 31, 31, 31, 31])
para(f"A lateral force of {A.F_TCP:g} N along y gives τ = JᵀF = {A.F_TCP * Jl[1, 1]:.3f} N·m at the shoulder and {A.F_TCP * Jl[1, 2]:.3f} N·m at "
     "the elbow. With the elbow straight the shoulder and elbow columns are parallel: the arm is at a singularity in the radial direction.")

# ---------------------------------------------------------------- Appendix B
story.append(CondPageBreak(90 * mm)); h1("Appendix B. Transmission Ratio Study (Not Adopted)")
para("For reference, the effect of the transmission ratio was evaluated; the design is fixed, so these alternatives are not adopted. "
     "Figure 2 shows that the stepper criterion including the contact force would be met at i ≥ 9 (shoulder) and i ≥ 5 (elbow) with the "
     "17HS8401S; Figure 3 (left) gives the corresponding contact capacity, and Figure 3 (right) shows that a 3:1 (32.8 N) to 5:1 (66.3 N) "
     "gear stage would allow a standard MG995 to drive the shear.")
figure(F2, 160, fcap("Required motor torque versus transmission ratio for the shoulder and elbow (motion + contact), with 50 % of each stepper's holding torque."))
figrow([F4, F3], [80, 80], fcap("Left: shoulder contact capacity at full reach versus ratio. Right: shear servo torque versus gear ratio for "
                                f"{A.F_CUT['nominal']} N and {A.F_CUT['high']} N per jaw, with 80 % of each servo's stall torque."))


def on_page(cv, d):
    cv.saveState(); cv.setFont("Body", 7.5); cv.setFillColor(colors.HexColor("#666"))
    cv.drawString(20 * mm, 10 * mm, "Dynamic model and actuator sizing of the greenhouse robot arm"); cv.drawRightString(190 * mm, 10 * mm, str(d.page)); cv.restoreState()


SimpleDocTemplate(OUT, pagesize=A4, leftMargin=20 * mm, rightMargin=20 * mm, topMargin=15 * mm, bottomMargin=15 * mm,
                  title="Dynamic Model and Actuator Sizing of the Greenhouse Robot Arm").build(story, onFirstPage=on_page, onLaterPages=on_page)
print("wrote", OUT, "equations:", EQN[0])
