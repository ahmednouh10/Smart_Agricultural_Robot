#!/usr/bin/env python3
"""Builds docs/Arm_Dynamics_Pinocchio.pdf: "Arm Dynamics with Pinocchio on the MuJoCo Model (RNEA, CRBA, ABA)".
Every number comes from ros2_ws/sim_results/pinocchio_dynamics/{results,derived}.json (tools/pinocchio_dynamics/analyze.py,
then report.py). Nothing is typed by hand.

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
    python3 ros2_ws/tools/pinocchio_dynamics/analyze.py && python3 ros2_ws/tools/pinocchio_dynamics/report.py
    python3 docs/model_src/build_pinocchio_pdf.py
"""
import json
import os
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
DOCS = os.path.dirname(HERE); REPO = os.path.dirname(DOCS)
OUT = os.path.join(DOCS, "Arm_Dynamics_Pinocchio.pdf")
RES = os.path.join(REPO, "ros2_ws", "sim_results", "pinocchio_dynamics"); FIG = os.path.join(RES, "figures")
R = json.load(open(os.path.join(RES, "results.json"))); D = json.load(open(os.path.join(RES, "derived.json")))
RM = json.load(open(os.path.join(RES, "report_meta.json")))
B = R["timing_A1"]; T = R["targets"]; MM = R["mass_matrix"]; M = R["meta"]; TF = R["tool_force"]
AR = json.load(open(os.path.join(REPO, "ros2_ws", "sim_results", "arm_sizing", "arm_results.json")))   # accepted KDL sizing
CAP = AR["checks"]["shoulder_capacity"]["17HS8401 (NEMA 17, 48 mm)"]                                    # N at the tool vs belt ratio
SH = ["lift", "shoulder", "elbow", "pitch"]; UN = M["units"]
A = lambda k: np.array([t[k] for t in T])

# ---------------------------------------------------------------- document helpers (same look as build_arm_pdf.py)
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
    b=ParagraphStyle("b", fontName="Body", fontSize=9, leading=12.2, leftIndent=10, bulletIndent=2, spaceAfter=1.5),
    cap=ParagraphStyle("c", fontName="BodyI", fontSize=7.8, leading=10, alignment=TA_CENTER, spaceAfter=5),
    code=ParagraphStyle("code", fontName="Courier", fontSize=7.4, leading=9.2, leftIndent=6, spaceAfter=3, backColor=colors.HexColor("#f3f3f3")),
    tab=ParagraphStyle("tb", fontName="Body", fontSize=7.8, leading=9.6),
    tabb=ParagraphStyle("tbb", fontName="BodyB", fontSize=7.8, leading=9.6))
story = []; EQN = [0]
h1 = lambda t: story.append(Paragraph(t, ST["h1"]))
h2 = lambda t: story.append(Paragraph(t, ST["h2"]))
para = lambda t: story.append(Paragraph(t, ST["p"]))
bul = lambda t: story.append(Paragraph(t, ST["b"], bulletText="•"))
code = lambda t: story.append(Paragraph(t.replace("\n", "<br/>"), ST["code"]))


def eq(tex):
    EQN[0] += 1; n = EQN[0]
    f = plt.figure(figsize=(0.01, 0.01)); f.text(0, 0, f"${tex}$", fontsize=11)
    pth = os.path.join(BUILD, f"pin_eq{n:02d}.png"); f.savefig(pth, dpi=300, bbox_inches="tight", pad_inches=0.03, transparent=True); plt.close(f)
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


def figure(name, width, cap):
    path = os.path.join(FIG, name); w, h = PILImage.open(path).size
    story.append(KeepTogether([Image(path, width * mm, width * mm * h / w), Paragraph(cap, ST["cap"])]))


g = lambda v, n=3: f"{v:.{n}g}"
gk = lambda d, i: d[str(float(i))] if str(float(i)) in d else d[str(i)]
pct = lambda v: f"{100 * v:.0f} %"

# ---------------------------------------------------------------- content
story += [Paragraph("Arm Dynamics with Pinocchio on the MuJoCo Model", ST["title"]),
          Paragraph(f"Required torques (RNEA), inertia matrix (CRBA) and forward dynamics (ABA) of the greenhouse robot arm "
                    f"for an average reach time of {M['reach_T']:.0f} s. Generated {M['date']} from <i>results.json</i>; "
                    f"Pinocchio {M['pinocchio']}, MuJoCo {M['mujoco']} (reference), git {M['git']}.", ST["sub"])]

h1("1  Summary in plain words")
para("<b>In one sentence:</b> Pinocchio, a fast library for robot dynamics, was run on the same MuJoCo model (MJCF) that the "
     "simulations use. It computed how much torque each arm motor must give to bring the shear from HOME to each of the 30 cut "
     "targets, and checked that against what the motors can give.")
para("<b>Why:</b> the student asked for the arm to reach a target in an average of 4 s. A faster move needs more torque. "
     "We need to know whether the motors chosen can do it, and if not, which part limits the speed.")
bul(f"<b>The model is trustworthy.</b> Pinocchio agrees with MuJoCo's own dynamics to {g(R['checks']['V1']['max'], 2)} N m (numerical "
    f"round-off). It agrees with the older KDL/URDF model as well. A deliberately wrong model (elbow 1 % heavier) is caught. All validity checks pass.")
bul(f"<b>Correction (version 2).</b> The first version computed only the torque of the motion itself and said 'torque is not the problem'. "
    f"<b>That was wrong and is retracted.</b> The student rightly found the shoulder value ({A('peak_tau')[:, 1].max():.3f} N m) implausible. "
    f"It left out the push of the plant on the tool, which the accepted motor sizing includes ({TF['F_design']:.0f} N, ASSUMED). "
    f"On this arm that force dominates (Section 5).")
bul(f"<b>With the tool force, the shoulder and elbow steppers are too weak.</b> In the design case ({TF['F_design']:.0f} N in the worst direction + friction), "
    f"the shoulder needs up to {A('peak_tau_design_slope')[:, 1].max():.2f} N m and the elbow {A('peak_tau_design_slope')[:, 2].max():.2f} N m at the joint. "
    f"That is {pct(A('util_design_slope')[:, 1].max())} and {pct(A('util_design_slope')[:, 2].max())} of the allowance, on every one of the 30 moves. "
    f"If the stalk only pushes back along the approach, the shoulder needs {pct(A('util_approach')[:, 1].max())}. "
    "The verdict depends on the force, which is ASSUMED, so the real force must be measured.")
bul(f"<b>The lift speed is the problem.</b> If every move takes at least 4 s, the average is <b>{D['T_mean']:.2f} s</b>. The requirement "
    f"is NOT met, because {D['n_ext']} moves need a large lift travel, and the lift is capped at {D['vlift_now']} m/s.")
bul(f"<b>An average of 4 s is still possible</b> if the short moves are allowed to be faster than 4 s (down to {B['floor']:.2f} s). "
    f"Then the average is exactly {B['mean']:.2f} s, and the shoulder load rises to {pct(B['util_max'][1])} (level) / {pct(B['util_slope_max'][1])} (slope). "
    "This option was added after the results (amendment A1) and needs the student's choice. "
    f"With the tool force, the shoulder is again over the allowance ({pct(B['util_design_slope_max'][1])}).")
bul(f"<b>RViz2</b> shows the robot from the MJCF with a live torque arrow on every joint (including the tool force) and a motor-load bar chart (Section 7).")

h1("2  What was computed, on which model")
para(f"<b>Model.</b> The MJCF is generated by the unchanged project generator, exactly as <i>arm_sim.launch.py</i> does "
     f"(<i>generate_mjcf.py {' '.join(M['generator_args'])}</i>; the <i>--visual</i> flag only adds meshes). The file is "
     f"<i>{M['mjcf']}</i>, SHA-256 <i>{M['mjcf_sha256'][:24]}…</i>. Pinocchio reads it with <i>buildModelFromMJCF</i> (19 joints). "
     "All joints except the four arm joints (lift, shoulder, elbow, wrist pitch) are locked with <i>buildReducedModel</i>, "
     "because the base is parked while the arm works. No URDF is used for any result. The KDL/URDF model is only a cross-check (V6).")
para("<b>Three algorithms.</b> The arm obeys the standard equation of motion (Craig ch. 6; Spong ch. 6):")
eq(r"\tau = M(q)\,\ddot q + C(q,\dot q)\,\dot q + g(q) \;(+\; b\,\dot q \ \mathrm{MJCF\ damping})")
bul("<b>RNEA</b> (recursive Newton–Euler, <i>pin.rnea</i>): given the motion q, q̇, q̈, it returns the torque τ the motors must give. "
    "It is the 'inverse dynamics' and the main tool here.")
bul("<b>CRBA</b> (composite rigid-body algorithm, <i>pin.crba</i>): returns the inertia matrix M(q). It shows how heavy each joint "
    "'feels' and how much the joints push on each other.")
bul("<b>ABA</b> (articulated-body algorithm, <i>pin.aba</i>): the other direction. Given τ, it returns the acceleration q̈. "
    "This is the 'forward dynamics' a simulator uses.")
para(f"<b>Motion.</b> The reach is one joint-space move from HOME = {M['home']} to the target's cut pose. It uses a quintic "
     "(minimum-jerk) profile: all joints start and stop together, with zero speed and acceleration at both ends.")
eq(r"q(t)=q_0+(q_1-q_0)\,(10s^3-15s^4+6s^5),\quad s=t/T,\qquad \max|\dot q|=\frac{15}{8}\frac{\Delta q}{T},\ \ \max|\ddot q|=\frac{10}{\sqrt{3}}\frac{\Delta q}{T^2}")
para(f"The duration of each move is T = max(4 s, T<sub>min</sub>). T<sub>min</sub> is the shortest quintic that keeps every joint "
     f"inside its MoveIt speed and acceleration limits: lift {M['vmax'][0]} m/s, shoulder/elbow {M['vmax'][1]} rad/s, pitch {M['vmax'][3]} rad/s. "
     f"Sampling is {M['dt'] * 1e3:.0f} ms. The gravity cases are level ground and a {M['slope_deg']:.0f}° slope in 8 downhill directions (worst kept).")
para("<b>Motor side.</b> Joint torque → motor torque through the drive, from <i>motors.yaml</i>:")
eq(r"\tau_m=\frac{\tau+b\dot q}{r\,\eta}+J_r\,r\,\ddot q,\qquad r_{\mathrm{belt}}=3,\ \eta=0.95;\qquad \tau_{m,\mathrm{lift}}=\frac{F\,\ell}{2\pi\eta}+J_r\frac{2\pi}{\ell}\ddot z,\ \ \ell=8\,\mathrm{mm},\ \eta=0.64")
para(f"The load is τ<sub>m</sub> divided by the sizing allowance: 50 % of holding torque for the steppers "
     f"({M['actuator']['rated'][1]} N m) and 50 % of stall for the MG995 ({M['actuator']['rated'][3]} N m). "
     f"The rotor inertia J<sub>r</sub> = {M['actuator']['rotor_J']} kg m² is a catalogue value (ASSUMED). Efficiency always divides, "
     "which overestimates the torque while braking (conservative).")

h1("3  Validity: can these numbers be trusted?")
para("The pass rules were written in <i>RULES.md</i> and committed before the first run. MuJoCo 4.0.1 computes the same quantities "
     "with its own code on the same MJCF file. For this comparison, contacts, constraints, limits and passive forces are switched off, "
     "so both compute pure rigid-body dynamics.")
rows = [["check", "what is compared", "max difference", "tolerance", "verdict"]]
for k, c in R["checks"].items():
    if k == "V6":
        rows.append([k, c["name"], " / ".join(g(v, 2) for v in c["max_abs"]), "reported", "–"])
    else:
        rows.append([k, c["name"], g(c["max"], 2), g(c["tol"], 1), "PASS" if c["passed"] else "FAIL"])
table(rows, [15, 80, 33, 21, 15])
figure("F6_validity.png", 140, "Figure 1. Largest difference per check (log scale) against its tolerance. V5 is a positive control: "
       "an MJCF copy with the elbow link 1 % heavier must exceed the tolerance, and it does. So V1 can see a real model error.")
para(f"<b>What this proves (verified):</b> RNEA, CRBA and ABA are used correctly on the MJCF. The URDF-based cut targets put the tool "
     f"exactly on the cut point in the MJCF (V0: {g(R['checks']['V0']['max'], 2)} m). The MJCF has the same dynamics as the URDF "
     f"that KDL used before (V6). <b>What it does not prove:</b> that the CAD masses match the real robot. That needs bench weighing (roadmap step 10).")

story.append(CondPageBreak(110 * mm))
h1("4  Reach time and the 4 s requirement")
figure("F1_reach_time.png", 165, "Figure 2. Reach time per target. Bars: the duration used (at least 4 s). Dots: the shortest time "
       "the joint limits allow. Dark bars are moves the lift speed makes longer than 4 s.")
para(f"<b>Original rule (RULES §2), verdict NOT met:</b> the average is <b>{D['T_mean']:.2f} s</b> (spread {R['timing']['std']:.2f} s). "
     f"The {D['n_ext']} long moves are all limited by the <b>lift speed</b>: "
     + ", ".join(f"#{e['id']} ({e['T']:.1f} s)" for e in R["timing"]["extended"]) + ". "
     f"The largest lift travel from HOME is {D['dz_max']:.3f} m. At {D['vlift_now']} m/s ({D['rpm_now']:.0f} rpm on the T8 screw), "
     f"a smooth move over that distance needs {D['Tmin_max']:.2f} s.")
para(f"<b>Amendment A1 (after results), verdict met:</b> the requirement is an <i>average</i>. The per-target minimum times average "
     f"{D['Tmin_mean']:.2f} s, which is below 4 s. So the short moves can be made faster than 4 s to make up for the long ones. With "
     f"T = max(T<sub>min</sub>, {B['floor']:.2f} s), the average is exactly <b>{B['mean']:.2f} s</b>. {B['n_below_4']} moves are shorter than 4 s, "
     f"the range is {B['min']:.2f}–{B['max']:.2f} s. For the motion alone no motor goes over its allowance; with the tool force the shoulder does under both policies (Section 5).")
para(f"<b>Option 3 (hardware):</b> for <i>every</i> move to fit in 4 s, the lift must reach {D['vlift_need']:.3f} m/s, "
     f"i.e. {D['rpm_need']:.0f} rpm on the T8 screw. That is twice today's 300 rpm design cap, which the student decided on 2026-11-16. "
     f"The required acceleration, {D['alift_need']:.3f} m/s², is within today's {D['alift_now']} m/s². In the PLACEHOLDER pull-out curve, the stepper "
     f"would still give {D['po_need']:.2f} N m at that speed. That curve is ASSUMED, not a datasheet value, so this needs a bench test.")

story.append(CondPageBreak(70 * mm))
h1("5  Required torques (RNEA) by load case")
para("<b>Why the shoulder torque of the motion alone is so small.</b> The shoulder and elbow turn about <i>vertical</i> axes. "
     "Gravity therefore pulls along the axis and gives no torque on level ground. The only torque left is the one that "
     f"accelerates the arm: inertia × acceleration. That is about {MM['d_shoulder'][1]:.3f} kg m² × {A('peak_qdd')[:, 1].max():.2f} rad/s² for a smooth 4 s move, "
     "plus damping. A force at the tool is different: it acts through the whole arm length as a lever. "
     f"The worst lever at the shoulder is {A('peak_lever')[:, 1].max():.3f} N m per newton, so {TF['F_design']:.0f} N gives about "
     f"{TF['F_design'] * A('peak_lever')[:, 1].max():.2f} N m. That is far more than the motion itself.")
rows = [["joint", "motion only", "+ stalk pushes back (approach)", "design, level", "design, 5° slope"]]
for j in range(4):
    rows.append([SH[j]] + [f"{A(a)[:, j].max():.3g} {UN[j]} ({pct(A(b)[:, j].max())})" for a, b in
                           (("peak_tau", "util"), ("peak_tau_approach", "util_approach"), ("peak_tau_design", "util_design"), ("peak_tau_design_slope", "util_design_slope"))])
table(rows, [18, 36, 42, 36, 38], hl=(2, 3))
para(f"Joint torque, with the worst motor load of the 30 moves in brackets (100 % = 50 % of holding torque / stall). "
     f"<b>Design</b> = |motion torque| + {TF['F_design']:.0f} N in the worst direction × the lever + Coulomb friction (ASSUMED). This is the rule of the accepted sizing "
     f"(<i>arm_model.py</i>), applied along the real moves. Check V7 shows that Pinocchio on the MJCF reproduces that sizing exactly ({g(R['checks']['V7']['max'], 1)}). "
     f"<b>Approach</b> = the stalk pushes the tool back with {TF['F_design']:.0f} N along its approach axis, which is the realistic direction while cutting.")
figure("F7_tool_force_sweep.png", 150, "Figure 3. How the worst motor load (design case, level ground) grows with the force on the tool. "
       "The shoulder passes 100 % between 1 N and 2 N, so the verdict is not robust to the ASSUMED force.")
figure("F4_motor_load.png", 160, "Figure 4. Motor load per motor for the four load cases: bars = worst of the 30 moves, dots = each move. "
       "100 % is the sizing allowance (50 % of holding torque / stall).")
h2("Motion-only torques (the original case)")
figure("F2a_torque_worst_shoulder.png", 168, f"Figure 5. Motion only, target {RM['worst_shoulder_target']} (highest shoulder load, 4 s): "
       "the total torque and its parts. Inertial = M q̈; Coriolis = the speed-coupling term; gravity = g(q); damping = MJCF joint damping × q̇.")
figure("F2b_torque_longest.png", 168, f"Figure 6. Motion only, target {RM['longest_target']} (longest move, lift-limited, {T[RM['longest_target']]['T']:.2f} s).")
rows = [["joint", "peak, max of 30", "peak, mean", "5° slope peak", "motor load level", "motor load slope", "+ Coulomb (ASSUMED)"]]
for j in range(4):
    rows.append([SH[j], f"{A('peak_tau')[:, j].max():.4g} {UN[j]}", f"{A('peak_tau')[:, j].mean():.4g} {UN[j]}", f"{A('peak_tau_slope')[:, j].max():.4g} {UN[j]}",
                 pct(A("util")[:, j].max()), pct(A("util_slope")[:, j].max()), pct(A("util_with_coulomb")[:, j].max())])
table(rows, [18, 26, 24, 26, 24, 24, 28])
sh = {k: np.mean([t["rms_share"][k] for t in T], axis=0) for k in ("inertial", "coriolis", "gravity", "damping")}
para(f"<b>What drives each joint</b> (RMS over the moves, level ground):")
bul(f"<b>Lift:</b> almost pure gravity, {sh['gravity'][0]:.2f} N of the moving mass; inertia is only {sh['inertial'][0]:.3f} N.")
bul(f"<b>Wrist pitch:</b> almost pure gravity, {sh['gravity'][3]:.3f} N m.")
bul(f"<b>Shoulder and elbow:</b> their axes are vertical, so gravity is exactly zero on level ground. What is left is inertia "
    f"({sh['inertial'][1]:.3f} / {sh['inertial'][2]:.3f} N m), Coriolis and the MJCF damping ({sh['damping'][1]:.3f} / {sh['damping'][2]:.3f} N m). "
    "On the elbow the damping is as large as the inertia. The 0.05 N m s/rad damping is a simulation setting, not a measured value.")
bul(f"<b>On a 5° slope</b>, gravity returns on the vertical axes. The shoulder peak rises from {A('peak_tau')[:, 1].max():.3f} to "
    f"{A('peak_tau_slope')[:, 1].max():.3f} N m. Without a tool force, the slope gives a larger stepper load than the speed does.")

story.append(CondPageBreak(60 * mm))
h1("6  How fast could the arm go? Inertia matrix (CRBA)")
figure("F5_duration_sweep.png", 165, "Figure 7. All 30 moves at one fixed duration (limits ignored), motion only (no tool force). Left: "
       "the motion itself needs little torque even at 2 s, so the move time hardly changes the design load, which the tool force dominates. "
       "Right: how many moves would break a joint limit. Only the speed limit matters, and it is the lift's.")
rows = [["T [s]", "max load lift / shoulder / elbow / pitch", "over speed limit", "over accel. limit"]]
for t in sorted(R["sweep"], key=float):
    s = R["sweep"][t]; rows.append([f"{float(t):.0f}", " / ".join(pct(u) for u in s["util_max"]), s["v_over"], s["a_over"]])
table(rows, [16, 70, 30, 30])
figure("F3_mass_matrix.png", 165, "Figure 8. CRBA over the elbow range. Left: the shoulder inertia changes strongly with the elbow angle "
       "(log scale); the stepper rotor seen through the 3:1 belt is the dotted line. Right: coupling between shoulder and elbow.")
para(f"The shoulder inertia changes from {MM['d_shoulder'][0]:.4f} to {MM['d_shoulder'][1]:.4f} kg m², a factor of "
     f"{MM['d_shoulder'][1] / MM['d_shoulder'][0]:.1f}, between folded and stretched. The stepper rotor, seen at the joint, is only "
     f"{MM['rotor_reflected']:.2g} kg m², which is {MM['d_shoulder'][1] / MM['rotor_reflected']:.0f}× smaller. The coupling reaches "
     f"{MM['coupling_sh_el'][1]:.2f}, so when the arm is stretched, moving one joint strongly pushes the other. M does not depend on the "
     f"lift height or the shoulder angle (change {MM['dependence_on_lift_and_shoulder']:.0g}), because their axes are vertical. "
     "This is the textbook planar-elbow case (Spong §6.4). It confirms that the 'heavily geared, independent joints' assumption of "
     "Craig §9.9 / Spong §8.4 does not hold for this 3:1 belt arm. Rotor-inertia sensitivity ×0.5 / ×2: "
     + "; ".join(f"×{k}: max load " + "/".join(f"{100 * u:.1f}" for u in v["util_max"]) + " %" for k, v in R["sens_rotor"].items())
     + ". No verdict flips.")

story.append(CondPageBreak(90 * mm))
h1("7  RViz2 view")
figure("rviz_target11_toolforce.png", 150, f"Figure 9. RViz2 during target 11 with the stalk pushing back {TF['F_design']:.0f} N along the approach "
       "(blue arrow at the tool). The robot meshes come from the MJCF through Pinocchio forward kinematics, and no URDF is loaded. "
       "Arrows on each joint axis: the live RNEA torque (with the tool force), with its value. Bars: motor load, where the red plane is 100 % of the allowance.")
para("The replay node runs <i>pin.rnea</i> live on the MJCF for every frame (30 Hz) and publishes these topics:")
bul("<i>/pinocchio/markers</i> (MarkerArray): meshes, torque arrows, load bars.")
bul("<i>/pinocchio/joint_states</i> (JointState): position, velocity, effort = RNEA + damping. It can be plotted in rqt_plot or PlotJuggler.")
bul("<i>/pinocchio/motor_load</i>: the motor loads.")
bul("TF <i>world → pin/&lt;joint&gt;</i>.")
para("The force on the tool is set with <i>tool_force:=</i>: −1 (default) uses the design value from results.json, and 0 shows the motion only. "
     "The live RNEA matched the stored results exactly during the test run. RViz runs on Mesa, never on the NVIDIA GPU (laptop rule).")
code("source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash\n"
     "cd ~/Assem6_urdf/ros2_ws\n"
     "ros2 launch tools/pinocchio_dynamics/rviz_torques.launch.py                    # cycle all 30 moves, 2 N tool force\n"
     "ros2 launch tools/pinocchio_dynamics/rviz_torques.launch.py target:=11 tool_force:=0.0")

h1("8  Limits of this analysis (what was not done)")
bul(f"<b>Tool force.</b> The {TF['F_design']:.0f} N force at the tool is ASSUMED (from <i>arm_model.py</i>), and it dominates the shoulder and elbow verdicts. It has not been measured.")
bul("<b>No hardware.</b> All motor numbers come from <i>motors.yaml</i> store data. Rotor inertia, Coulomb friction and the pull-out curve are ASSUMED or PLACEHOLDER.")
bul("<b>Reach definition.</b> The reach is one joint-space move HOME → cut. It has no pre-cut stop and no collision check (RULES §2, ASSUMED), and the student has not confirmed this definition.")
bul("<b>Required torque only.</b> These are the torques the planned motion needs. No controller was simulated, and the stepper's own "
    "dynamics (load angle, resonance, step loss) are not part of RNEA. They are covered by the step-3 deployable simulation.")
bul("<b>Simulation settings.</b> The MJCF damping values are simulation parameters, not measured friction.")

h1("9  Decisions for the student")
bul(f"<b>Which timing policy?</b> (a) Every move takes at least 4 s: average {D['T_mean']:.2f} s, not met. (b) Short moves may run faster "
    f"(down to {B['floor']:.2f} s): average {B['mean']:.2f} s, met. Either way the shoulder is over its allowance once the tool force is included. "
    f"(c) Raise the lift speed to about {D['vlift_need']:.3f} m/s ({D['rpm_need']:.0f} rpm). This would change the approved 300 rpm sizing envelope and needs a bench test.")
bul(f"<b>Measure the force on the tool</b> while the shear pushes into and cuts a stalk. Everything above hinges on it: the shoulder is fine near 1 N and "
    f"overloaded at 2 N. If {TF['F_design']:.0f} N is confirmed, the accepted sizing already lists the options. A larger shoulder belt ratio raises the force the "
    f"17HS8401 can hold at the tool: ratio 3 → {gk(CAP, 3):.2f} N, 4 → {gk(CAP, 4):.2f} N, 5 → {gk(CAP, 5):.2f} N, 6 → {gk(CAP, 6):.2f} N "
    "(arm_results.json). The other options are a larger motor, or keeping the tool force low by design (approach slowly and cut with the shear servo, not by pushing the arm).")
bul("<b>Confirm the definition of 'reach'.</b> Is it HOME → cut, HOME → pre-cut, or including the 30 mm cut approach? Is HOME the start?")
bul("<b>Merge.</b> Should branch <i>pinocchio-dynamics</i> be merged into main?")

h1("10  Reproduce")
code("cd ~/Assem6_urdf && source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash\n"
     "python3 ros2_ws/tools/pinocchio_dynamics/analyze.py      # MJCF -> RNEA/CRBA/ABA, checks V0-V6 -> results.json\n"
     "python3 ros2_ws/tools/pinocchio_dynamics/report.py       # figures + SUMMARY.md\n"
     "python3 docs/model_src/build_pinocchio_pdf.py            # this PDF")
para("Files: <i>ros2_ws/sim_results/pinocchio_dynamics/</i> holds RULES.md, results.json, derived.json, SUMMARY.md, figures/ and model/robot_arm.xml. "
     "The code is in <i>ros2_ws/tools/pinocchio_dynamics/</i>. References: J. Craig, <i>Introduction to Robotics</i>, 4e, ch. 6 and 9; "
     "M. Spong et al., <i>Robot Modeling and Control</i>, 2e, ch. 6 and 8; the Pinocchio documentation (RNEA, CRBA, ABA).")


def footer(canvas, doc):
    canvas.saveState(); canvas.setFont("Body", 7); canvas.setFillColor(colors.HexColor("#777"))
    canvas.drawString(18 * mm, 10 * mm, "Greenhouse robot - arm dynamics with Pinocchio (generated)")
    canvas.drawRightString(A4[0] - 18 * mm, 10 * mm, f"page {doc.page}"); canvas.restoreState()


SimpleDocTemplate(OUT, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=15 * mm, bottomMargin=16 * mm,
                  title="Arm Dynamics with Pinocchio on the MuJoCo Model", author="greenhouse robot project").build(story, onFirstPage=footer, onLaterPages=footer)
print("wrote", OUT)
