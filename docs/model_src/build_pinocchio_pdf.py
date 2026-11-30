#!/usr/bin/env python3
"""Builds docs/Arm_Dynamics_Pinocchio.pdf: "Arm Dynamics with Pinocchio on the MuJoCo Model (RNEA, CRBA, ABA)".
Every number comes from ros2_ws/sim_results/pinocchio_dynamics/{results,derived}.json (tools/pinocchio_dynamics/analyze.py,
then report.py). Nothing is typed by hand.

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
    python3 ros2_ws/tools/pinocchio_dynamics/analyze.py && python3 ros2_ws/tools/pinocchio_dynamics/report.py
    python3 docs/model_src/build_pinocchio_pdf.py
"""
import json
import math
import os
import subprocess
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
# ================================================================ 8  cut cycle (4 s per leaf): all numbers from sim_results/cut_cycle/*.json
import re as _re
CYC = os.path.join(REPO, "ros2_ws", "sim_results", "cut_cycle")
RC = json.load(open(os.path.join(CYC, "results.json"))); CD = json.load(open(os.path.join(CYC, "cycle_derived.json")))
CMP = json.load(open(os.path.join(CYC, "comparison_v1_v2.json"))); R1 = json.load(open(os.path.join(CYC, "run1_tomato_constant_radius.json")))
DG = json.load(open(os.path.join(CYC, "diag_accel_scaling.json")))
K2, K1 = CD["calibration"]["v2"], CD["calibration"]["v1"]
sT, sR = CD["sets"]["tomato_aisle"], CD["sets"]["random30"]; CB = CD["budget"]; CM = RC["meta"]
LV, LA = M["vmax"][0], M["amax"][0]                                    # approved lift limits (m/s, m/s^2)
_gm = _re.search(r"GUIDE_MU, GUIDE_SPAN = ([\d.]+), ([\d.]+)", open(os.path.join(REPO, "ros2_ws", "tools", "pinocchio_dynamics", "torque_model.py")).read())
GMU, GSPAN = float(_gm.group(1)), float(_gm.group(2))
import yaml as _yaml
MM_Y = _yaml.safe_load(open(os.path.join(REPO, "ros2_ws", "tools", "pinocchio_dynamics", "motor_masses.yaml")))["motors"]
KIND = dict(cycle="leaf cycle", unstow="unstow", band_change="band change", side_change="side change")
JS = ["L", "S", "E", "P"]
crows = lambda S: [r for sp in S["spots"] for r in sp["rows"]]
lift_only = lambda dz: (dz / LV + LV / LA) if dz >= LV ** 2 / LA else 2 * math.sqrt(dz / LA)   # rest-to-rest trapezoid of the lift alone [s]
ld_s = lambda v: f"{100 * max(v):.0f} {JS[int(np.argmax(v))]}"
t_s = lambda v: "-" if v is None else f"{v:.2f}"
allow_tr = CB["t_budget"] - CB["t_look"] - CB["t_cut"] - sR["cycle_t"]["approach_median"]       # transit allowance with the median approach time
dz_fit = (allow_tr - LV / LA) * LV                                      # lift climb that fills that allowance if ONLY the lift moves

CONST = CD["constants"]; BAND = CONST["band_climb_m"]; BANDCM = f"{100 * BAND:g} cm"; RECON = CD["reconcile"]; SLOPE = f"{M['slope_deg']:.0f}°"
_a6 = _re.search(r"about (\d+) cm above the TCP", open(os.path.join(RES, "RULES.md")).read().split("### A6")[1].split("### A7")[0]); A6_CM = _a6.group(1)   # quoted from RULES A6
def _git(*a):
    try:
        return subprocess.run(["git", "-C", REPO, *a], capture_output=True, text=True, timeout=20).stdout.strip()
    except Exception:
        return ""
CYC_DATE = _git("log", "-1", "--format=%cs", "--", "ros2_ws/sim_results/cut_cycle/results.json") or "unknown date"
BUILD_GIT = (_git("rev-parse", "--short=7", "HEAD") or "unknown") + (" + uncommitted changes" if _git("status", "--porcelain", "--untracked-files=no") else "")
SUP = "superseded on 2026-11-30 by the per-leaf requirement (Section 8)"

# ---------------------------------------------------------------- document helpers (same look as build_arm_pdf.py)
FD = "/usr/share/fonts/truetype/dejavu/"
for name, f in (("Body", "DejaVuSerif.ttf"), ("BodyB", "DejaVuSerif-Bold.ttf"), ("BodyI", "DejaVuSerif-Italic.ttf")):
    pdfmetrics.registerFont(TTFont(name, os.path.join(FD, f)))
registerFontFamily("Body", normal="Body", bold="BodyB", italic="BodyI", boldItalic="BodyB")
ST = dict(
    title=ParagraphStyle("t", fontName="BodyB", fontSize=15, leading=19, alignment=TA_CENTER, spaceAfter=3),
    sub=ParagraphStyle("s", fontName="BodyI", fontSize=9, leading=12, alignment=TA_CENTER, spaceAfter=8, textColor=colors.HexColor("#444")),
    h1=ParagraphStyle("h1", keepWithNext=1, fontName="BodyB", fontSize=11.5, leading=14.5, spaceBefore=8, spaceAfter=3, textColor=colors.HexColor("#1b3a5c")),
    h2=ParagraphStyle("h2", keepWithNext=1, fontName="BodyB", fontSize=9.8, leading=12.5, spaceBefore=5, spaceAfter=2, textColor=colors.HexColor("#1b3a5c")),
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


def table(rows, widths, hl=(), pad=6):
    data = [[Paragraph(str(c), ST["tabb"] if i == 0 else ST["tab"]) for c in row] for i, row in enumerate(rows)]
    t = Table(data, colWidths=[x * mm for x in widths], repeatRows=1)
    style = [("GRID", (0, 0), (-1, -1), 0.3, colors.HexColor("#999")), ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e3ebf4")),
             ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
             ("LEFTPADDING", (0, 0), (-1, -1), pad), ("RIGHTPADDING", (0, 0), (-1, -1), pad)]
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
                    f"against the requirement of at most {CB['t_budget']:.0f} s per leaf (cut cycle, Section 8; the earlier average of {M['reach_T']:.0f} s from HOME to cut is {SUP}). Dynamics results {M['date']} (<i>results.json</i>); "
                    f"Pinocchio {M['pinocchio']}, MuJoCo {M['mujoco']} (reference); dynamics analysis git {M['git']}; cut-cycle results {CYC_DATE}; PDF built at git {BUILD_GIT}.", ST["sub"])]

h1("1  Summary in plain words")
para("<b>In one sentence:</b> Pinocchio, a fast library for robot dynamics, was run on the same MuJoCo model (MJCF) that the "
     "simulations use. It computed how much torque each arm motor must give to bring the shear from HOME to each of the 30 cut "
     "targets, and checked that against what the motors can give.")
para(f"<b>Why:</b> the requirement is now <b>at most {CB['t_budget']:.0f} s per leaf</b>, from leaving the previous pose until the shear closes (spec 2026-11-30, Section 8). "
     f"This analysis started from an earlier requirement, an <i>average</i> of {M['reach_T']:.0f} s from HOME to the cut pose (Sections 2-7, amendment A1). "
     f"The average policy is <b>{SUP}</b>, because an average can hide a leaf that takes more than {CB['t_budget']:.0f} s. It is kept below as history. "
     "A faster move needs more torque. We need to know whether the motors chosen can do it, and if not, which part limits the speed.")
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
    f"<b>Reconciliation with Section 8.</b> These numbers are the {SLOPE} slope case with the {TF['F_design']:.0f} N applied along the <i>whole</i> HOME → cut motion. "
    f"Recomputed on level ground, the same whole-motion case gives {pct(RECON['path_level'][1])} (shoulder) and {pct(RECON['path_level'][2])} (elbow); "
    f"with the {TF['F_design']:.0f} N only at the cut pose it gives {pct(RECON['cut_only'][1])} and {pct(RECON['cut_only'][2])}, and at HOME alone the shoulder is already at {pct(RECON['home'][1])}. "
    f"So the whole-motion peak is an early pose of the move, not a pose where a leaf is cut. Section 8 applies the force only in the approach and the cut hold (poses in front of the leaf and at the leaf, level ground) "
    f"and finds {pct(sR['load']['approach_2N']['per_joint'][1])} (shoulder) and {pct(sR['load']['approach_2N']['per_joint'][2])} (elbow) at {CD['tool_force']['worst']:g} N on the random 30, "
    f"{pct(sT['load']['approach_2N']['per_joint'][1])} (shoulder) on the tomato aisle. "
    "The verdict depends on the force, which is ASSUMED, so the real force must be measured.")
bul(f"<b>The lift speed is the problem</b> (earlier average requirement, {SUP}). If every move takes at least 4 s, the average is <b>{D['T_mean']:.2f} s</b>. The requirement "
    f"is NOT met, because {D['n_ext']} moves need a large lift travel, and the lift is capped at {D['vlift_now']} m/s.")
bul(f"<b>An average of 4 s is still possible</b> ({SUP}; kept as history) if the short moves are allowed to be faster than 4 s (down to {B['floor']:.2f} s). "
    f"Then the average is exactly {B['mean']:.2f} s, and the shoulder load rises to {pct(B['util_max'][1])} (level) / {pct(B['util_slope_max'][1])} (slope). "
    "This option was added after the results (amendment A1). A per-leaf requirement does not allow it: a fast leaf cannot pay for a slow one. "
    f"With the tool force, the shoulder is again over the allowance ({pct(B['util_design_slope_max'][1])}).")
if os.path.exists(os.path.join(REPO, "ros2_ws", "sim_results", "cut_cycle", "cycle_derived.json")):
    _CD = json.load(open(os.path.join(REPO, "ros2_ws", "sim_results", "cut_cycle", "cycle_derived.json"))); _sR, _sT = _CD["sets"]["random30"], _CD["sets"]["tomato_aisle"]
    bul(f"<b>Cut cycle per leaf (Section 8).</b> The full cycle (transit, look, approach, cut) was planned with MoveIt paths and Jacobian/DLS timing. "
        f"Random 30 targets: {_sR['rule']['OK']} of {_sR['cycle_moves']} leaf cycles are within 4 s (slowest clean leaf {_sR['cycle_t']['worst']:.2f} s, {_sR['cycle_t']['margin']:.2f} s under the limit), {_sR['rule']['FAILED']} failed, {_sR['rule']['not_clean']} not clean. "
        f"Tomato aisle: all {_sT['moves']} moves are repositioning steps (the leaves are far apart in height) and all {_sT['strict']['OVER_TIME']} are over 4 s: "
        f"<b>with the lift at {M['vmax'][0]:g} m/s a leaf far above the last one cannot be reached within 4 s.</b>")
bul(f"<b>RViz2</b> shows the robot from the MJCF with a live torque arrow on every joint (including the tool force) and a motor-load bar chart (Section 9).")
if os.path.exists(os.path.join(RES, 'analytic_dynamics.json')):
    _AD = json.load(open(os.path.join(RES, 'analytic_dynamics.json')))
    bul("<b>Analytic dynamics (Section 7).</b> The inverse and forward dynamics were derived in closed form, both with Newton–Euler and with Lagrange. "
        f"The two give identical equations (largest difference {_AD['checks']['V9']['max']:.0e}) and match Pinocchio to {_AD['checks']['V10']['max']:.0e}. "
        f"Along the way, simulating the arm with no controller showed that the wrist pitch is gravity-unstable when unheld "
        f"(errors grow e-fold every {_AD['sim']['wrist_lambda']['e_fold_s']:.2f} s), so its servo must actively hold it.")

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
para(f"<b>Note (2026-11-30):</b> the average-based verdicts of this section are {SUP}. They are kept to show how the analysis went; the current verdict is in Section 8.")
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


# ---------------------------------------------------------------- 7 analytic dynamics (RULES A3), from analytic_dynamics.json
import re  # noqa: E402

ADp = os.path.join(RES, "analytic_dynamics.json")
AD = json.load(open(ADp)) if os.path.exists(ADp) else None


def tx(line):
    """Scientific notation of the generated coefficients for mathtext: 1.2e-5 -> 1.2\\times10^{-5}."""
    return re.sub(r"(\d(?:\.\d+)?)e([+-])(\d+)", lambda m: r"%s\times10^{%s%s}" % (m.group(1), "-" if m.group(2) == "-" else "", m.group(3)), line)


def eqblock(lines, label=None, width=165):
    """Several mathtext lines rendered as one left-aligned image (long closed-form expressions)."""
    EQN[0] += 1; n = EQN[0]
    f = plt.figure(figsize=(0.01, 0.01))
    f.text(0, 0, "\n".join("$%s$" % tx(l) for l in lines), fontsize=10, linespacing=1.75, ha="left", va="bottom")
    pth = os.path.join(BUILD, f"pin_eqb{n:02d}.png"); f.savefig(pth, dpi=300, bbox_inches="tight", pad_inches=0.03, transparent=True); plt.close(f)
    w, h = PILImage.open(pth).size; W, H = w / 300 * 72, h / 300 * 72; sc = min(1.0, width * mm / W)
    t = Table([[Image(pth, W * sc, H * sc), Paragraph(f"({n})", ST["p"])]], colWidths=[162 * mm, 12 * mm])
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "MIDDLE"), ("ALIGN", (0, 0), (0, 0), "LEFT"), ("ALIGN", (1, 0), (1, 0), "RIGHT")]))
    story.append(t)


if AD is not None:
    TXD = AD["tex"]; CH = AD["checks"]
    story.append(CondPageBreak(90 * mm))
    h1("7  Analytic dynamics: Newton–Euler and Lagrange")
    para("The equations of motion of the 4-joint arm were derived <b>symbolically</b> (SymPy " + AD["meta"]["sympy"] + ") in two independent ways, "
         "Lagrange (energy) and Newton–Euler (forces, link by link). Both use the exact parameters Pinocchio reads from the MJCF. "
         "Joint angles enter as c<sub>i</sub> = cos q<sub>i</sub> and s<sub>i</sub> = sin q<sub>i</sub>, and every expression is reduced with "
         "s<sub>i</sub>² + c<sub>i</sub>² = 1. That means all trigonometric identities are applied exactly, not numerically. q<sub>1</sub> is the lift height [m]; "
         "q<sub>2</sub>, q<sub>3</sub> and q<sub>4</sub> are the shoulder, elbow and wrist-pitch angles [rad]. These are rigid-body equations: the MJCF damping (b q̇) and "
         "a tool force (−Jᵀf, Section 5) are added on top of them.")
    h2("7.1  Model parameters (from the MJCF)")
    rows = [["joint", "type, axis", "frame origin in parent [mm]", "mass [kg]", "COM in joint frame [mm]", "I at COM: xx, yy, zz [10⁻⁴ kg m²]"]]
    for Lp in AD["params"]:
        Rp = np.array(Lp["Rp"]); yaw = math.degrees(math.atan2(Rp[1, 0], Rp[0, 0])); Ic = np.array(Lp["Ic"]) * 1e4
        rows.append([Lp["name"].replace("_joint", ""), ("prismatic " if Lp["kind"] == "P" else "revolute ") + Lp["axis"].lower(),
                     ", ".join(f"{1e3 * v:.1f}" for v in Lp["p"]) + (f"; yaw {yaw:.2f}°" if abs(yaw) > 1e-3 else ""),
                     f"{Lp['m']:.3f}", ", ".join(f"{1e3 * v:.1f}" for v in Lp["com"]), ", ".join(f"{v:.2f}" for v in np.diag(Ic))])
    table(rows, [20, 22, 40, 15, 34, 40])
    para("Products of inertia and the full rotation matrices are in <i>analytic_dynamics.json</i> and are used in the derivation. "
         "The wrist row includes the two blades, which are locked in the reduced model.")
    h2("7.2  Lagrange")
    eq(r"K=\frac{1}{2}\sum_i\left(m_i\,v_{c_i}^T v_{c_i}+\omega_i^T R_i I_{c_i} R_i^T\omega_i\right)=\frac{1}{2}\dot q^T M(q)\,\dot q,\qquad P=\sum_i m_i\,g\,z_{c_i}")
    eq(r"M(q)=\sum_i\left(m_i J_{v_i}^T J_{v_i}+J_{\omega_i}^T R_i I_{c_i} R_i^T J_{\omega_i}\right),\qquad J_{v_i}=\frac{\partial c_i(q)}{\partial q}")
    eq(r"\frac{d}{dt}\frac{\partial L}{\partial \dot q_k}-\frac{\partial L}{\partial q_k}=\tau_k\ \Rightarrow\ \sum_j M_{kj}\ddot q_j+\sum_{i,j}c_{ijk}\dot q_i\dot q_j+g_k=\tau_k")
    eq(r"c_{ijk}=\frac{1}{2}\left(\frac{\partial M_{kj}}{\partial q_i}+\frac{\partial M_{ki}}{\partial q_j}-\frac{\partial M_{ij}}{\partial q_k}\right),\qquad h_k=\sum_{i,j}c_{ijk}\dot q_i\dot q_j,\qquad g_k=\frac{\partial P}{\partial q_k}")
    h2("7.3  Newton–Euler (Craig's iterative form)")
    para("Outward, from the base to the wrist. Velocities and accelerations are expressed in each joint frame; R is the rotation from frame i+1 to frame i, "
         "and p<sub>i+1</sub> is the origin of frame i+1 in frame i. Gravity enters as a base acceleration of +g.")
    eq(r"\omega_{i+1}=R^T\omega_i+\dot q_{i+1}\hat z,\qquad \dot\omega_{i+1}=R^T\dot\omega_i+R^T\omega_i\times\dot q_{i+1}\hat z+\ddot q_{i+1}\hat z,\qquad \dot v_0=-g")
    eq(r"\dot v_{i+1}=R^T\left(\dot\omega_i\times p_{i+1}+\omega_i\times(\omega_i\times p_{i+1})+\dot v_i\right)\ \left[+\,2\,\omega_{i+1}\times\dot q_{i+1}\hat z+\ddot q_{i+1}\hat z\ \mathrm{(prismatic)}\right]")
    eq(r"\dot v_{c_i}=\dot\omega_i\times c_i+\omega_i\times(\omega_i\times c_i)+\dot v_i,\qquad F_i=m_i\dot v_{c_i},\qquad N_i=I_{c_i}\dot\omega_i+\omega_i\times I_{c_i}\omega_i")
    para("Inward, from the wrist to the base, giving the joint torque or force:")
    eq(r"f_i=R\,f_{i+1}+F_i,\qquad n_i=N_i+R\,n_{i+1}+c_i\times F_i+p_{i+1}\times R\,f_{i+1},\qquad \tau_i=n_i^T\hat z\ \ (f_i^T\hat z\ \mathrm{lift})")
    h2("7.4  Closed form of the inverse dynamics: τ = M(q) q̈ + h(q, q̇) + g(q)")
    para(f"Notation: c<sub>i</sub> = cos q<sub>i</sub>, s<sub>i</sub> = sin q<sub>i</sub>. Coefficients are SI, printed to 4 significant figures. Terms whose largest possible size "
         f"(|trig| ≤ 1, speeds and accelerations at their limits) is below {AD['meta']['print_threshold']:g} are left out of the print only; nothing is left out of the checks. "
         "M is symmetric (M<sub>ji</sub> = M<sub>ij</sub>). It does not depend on the lift height q<sub>1</sub> or the shoulder angle q<sub>2</sub>, because their axes are vertical, "
         "and M<sub>12</sub> = M<sub>13</sub> = 0: the lift is not coupled to the shoulder or the elbow.")
    eqblock(TXD["M11"][0] + TXD["M12"][0] + TXD["M13"][0] + TXD["M14"][0])
    eqblock(TXD["M22"][0] + TXD["M23"][0] + TXD["M24"][0])
    eqblock(TXD["M33"][0] + TXD["M34"][0] + TXD["M44"][0])
    para("Velocity terms h = C(q, q̇) q̇ (centrifugal and Coriolis), from the Christoffel symbols:")
    for k in range(1, 5):
        eqblock(TXD[f"h{k}"][0])
    para("Gravity terms g = ∂P/∂q:")
    eqblock(TXD["g1"][0] + TXD["g2"][0] + TXD["g3"][0] + TXD["g4"][0])
    para(f"On level ground g<sub>2</sub> = g<sub>3</sub> = 0, so gravity gives the shoulder and elbow no torque (vertical axes, Section 5). "
         f"g<sub>1</sub> is the weight of everything the lift carries.")
    h2("7.5  The same torques from Newton–Euler")
    para("Newton–Euler gives the joint torques directly, in one expression per joint. For the shoulder and the elbow:")
    eqblock(TXD["tauNE2"][0]); eqblock(TXD["tauNE3"][0])
    para(f"After the same exact reduction, all four Newton–Euler torques are <b>identical</b> to the Lagrange τ = M q̈ + h + g. The largest coefficient of the "
         f"difference is {CH['V9']['max']:.1g} (check V9). Number of terms per joint torque (Lagrange / Newton–Euler): "
         + ", ".join(f"τ<sub>{k}</sub> {AD['nterms'][f'tau_L_{k}']} / {AD['nterms'][f'tau_NE_{k}']}" for k in range(1, 5)) + ".")
    h2("7.6  Forward dynamics, analytically")
    eq(r"\ddot q=M(q)^{-1}\left(\tau-h(q,\dot q)-g(q)\right)=\frac{\mathrm{adj}\,M(q)}{\det M(q)}\left(\tau-h-g\right)")
    para(f"<b>Lagrange:</b> M is inverted in closed form through its adjugate and determinant ({AD['nterms']['adjM_total']} terms in all 16 adjugate entries; "
         f"full expressions in the JSON). Its determinant (terms smaller than 0.1 % of the largest are not printed; all {AD['nterms']['detM']} are used):")
    eqblock(TXD["det"][0])
    para("<b>Newton–Euler</b> (Walker–Orin method): the same recursion gives the forward dynamics without the energy. Run it with q̈ = 0 to get the bias h + g. "
         "Run it once per joint, with gravity off, q̇ = 0 and q̈ = e<sub>j</sub>, to get column j of M:")
    eq(r"h+g=\mathrm{NE}(q,\dot q,0),\qquad M_{:,j}=\mathrm{NE}_{g=0}(q,0,e_j),\qquad \ddot q=M^{-1}\left(\tau-(h+g)\right)")
    para(f"Both routes agree with each other and with Pinocchio's ABA to {CH['V11']['max']:.1g} rad/s² (check V11).")
    para(f"<b>Simulation test.</b> As a last test, the analytic forward dynamics was integrated with RK4 and driven, with no controller, by the analytic "
         f"inverse-dynamics torque of target {AD['sim']['target']}. The check as first written (V12, 1 ms steps) <b>failed</b>: the error was {CH['V12']['max']:.1g} rad, "
         f"against a tolerance of {CH['V12']['tol']:.0e}. The cause was measured, not assumed (amendment A4):")
    bul(f"<b>The wrist pitch is gravity-unstable when nothing holds it</b>, like a pencil balanced on its tip. d(q̈<sub>4</sub>)/dq<sub>4</sub> is positive "
        f"(λ = {AD['sim']['wrist_lambda']['min']:.1f}–{AD['sim']['wrist_lambda']['max']:.1f} s⁻¹), so any tiny error grows like e<sup>λt</sup> "
        f"and multiplies by e as fast as every {AD['sim']['wrist_lambda']['e_fold_s']:.2f} s.")
    bul("Over the 4 s move, the integrator's own 1e-14 step error therefore grows to about 1e-4. The model is not wrong: V10 and V11 already match Pinocchio "
        "to round-off.")
    bul(f"With 0.25 ms steps the error is {CH['V12b']['max']:.1g} rad, inside the unchanged tolerance (V12b). Halving the step shrinks the error by 2^p with "
        f"p = {', '.join(f'{o_:.2f}' for o_ in AD['sim']['orders'])}: RK4's 4th order (V12c). So the forward and inverse models are exact inverses of each other, "
        "and the only error is the integrator's.")
    para("For the real robot, this means the MG995's position loop must actively hold the wrist against gravity. A simulation of the wrist always needs "
         "the servo's feedback in the loop.")
    figure("F8_analytic_forward_sim.png", 162, f"Figure 9. Forward dynamics from the analytic model. Left: the arm simulated with the analytic q̈ under the "
           f"analytic torque (thin, 0.25 ms) lies on the planned move (wide). Right: the error for four RK4 step sizes grows exponentially "
           f"(open-loop wrist) and drops about 16× each time the step is halved.")
    h2("7.7  Checks of the analytic model (RULES A3, written before the run)")
    rows = [["check", "what is compared", "max", "tolerance", "verdict"]]
    for k, c_ in CH.items():
        tol_s = "3.5–4.5" if k == "V12c" else g(c_["tol"], 1)
        verdict = ("FAIL (see A4)" if "superseded" in c_ else "FAIL") if not c_["passed"] else "PASS"
        rows.append([k, c_["name"], ", ".join(f"{o_:.2f}" for o_ in c_["orders"]) if k == "V12c" else g(c_["max"], 2), tol_s, verdict])
    table(rows, [14, 90, 24, 20, 21])

_gaps = []
for _sp in RC["sets"]["tomato_aisle"]["spots"]:
    for _side in ("left", "right"):
        _z = {}
        for _r in _sp["rows"]:
            if _r["side"] == _side: _z.setdefault(_r["band"], []).append(_r["cut"][2])
        _b = sorted(_z)
        _gaps += [100 * (min(_z[b2]) - max(_z[b1])) for b1, b2 in zip(_b[:-1], _b[1:])]
GAPMIN, GAPMAX = min(_gaps), max(_gaps)
story.append(CondPageBreak(120 * mm))
h1("8  Cut cycle: can the arm do one leaf in 4 s? (Jacobian/DLS check)")
para("<b>Why this section exists.</b> Sections 1-7 timed one move from HOME to a cut pose. The real work is a <i>cycle</i> for every leaf, in the "
     f"order the robot would use. The student's design says one cycle must take at most <b>{CB['t_budget']:.0f} s</b>, counted from leaving the previous pose "
     f"until the shear closes: <b>transit</b> to a point in front of the leaf, <b>look</b> ({CB['t_look']} s), slow <b>approach</b>, and <b>cut</b> ({CB['t_cut']} s). "
     "The check below plans those motions the way the robot will run them, times them, and computes the motor loads in each phase.")
para("<b>Words used here.</b> The <i>Jacobian</i> J is the table that turns the joint speeds into the speed of the tool. <i>DLS</i> (damped least "
     "squares) is a safe way to invert J: near a fully stretched arm J loses a direction (a <i>singularity</i>), and DLS gives up a little accuracy there "
     "instead of asking for huge joint speeds. A <i>leaf cycle</i> is a move between two leaves at nearly the same height. A <i>repositioning step</i> is "
     "any other move: <i>unstow</i> (the first move out of the folded pose), <i>band change</i> (the lift climbs more than " + BANDCM + ") and <i>side change</i> "
     "(to the other side of the aisle). The <i>allowance</i> of a motor is 50 % of its holding or stall torque (as in Section 5).")

h2("8.1  The answer in short")
bul(f"<b>Random 30 targets (a stress test, not a real plant; median of {sR['n_runs']} runs).</b> Rule view: of {sR['cycle_moves']} leaf cycles, "
    f"{sR['rule']['OK']} are OK and {sR['rule']['OVER_TIME']} are over 4 s; {sR['rule']['FAILED']} failed (no path or end point not reached) and {sR['rule']['not_clean']} is "
    f"\"not clean\" (explained in 8.5). The slowest clean leaf cycle takes <b>{sR['cycle_t']['worst']:.2f} s</b> ({sR['cycle_t']['worst_id']}), only {sR['cycle_t']['margin']:.2f} s under the limit; "
    f"the median is {sR['cycle_t']['median']:.2f} s. Strict view (every move judged): {sR['strict']['OK']} OK, {sR['strict']['OVER_TIME']} over 4 s, {sR['strict']['FAILED']} failed, "
    f"{sR['strict']['not_clean']} not clean. {sR['strict']['OVER_TIME'] - sR['rule']['OVER_TIME']} of the {sR['strict']['OVER_TIME']} moves over 4 s are repositioning steps (the rule view judges leaf cycles only).")
bul(f"<b>Tomato aisle (the real layout, 12 leaves; median of {sT['n_runs']} runs).</b> <b>Every one of the {sT['moves']} moves is a repositioning step</b>, because the leaves on "
    f"one side are about {GAPMIN:.0f} to {GAPMAX:.0f} cm apart in height. So the rule view is <b>empty</b>, and an empty view is not a pass. In the strict view <b>all {sT['strict']['OVER_TIME']} moves are over 4 s</b> "
    f"(median {sT['all_t']['median']:.2f} s, worst {sT['all_t']['worst']:.2f} s, {sT['all_t']['worst_id']}). No leaf cycle exists on this aisle to judge.")
bul(f"<b>Motor loads (1 N at the tool, 100 % = allowance).</b> The worst is the shoulder at <b>{100 * sR['load']['approach_1N']['value']:.0f} %</b> (random 30, {sR['load']['approach_1N']['id']}) and "
    f"{100 * sT['load']['approach_1N']['value']:.0f} % on the tomato aisle: under the allowance. At the 2 N worst case the shoulder reaches {100 * sR['load']['approach_2N']['value']:.0f} % and "
    f"{100 * sT['load']['approach_2N']['value']:.0f} %: {sR['n_over_2N']} of {sR['n_clean']} clean random moves and {sT['n_over_2N']} of {sT['n_clean']} tomato moves are over the allowance. "
    "The force at the tool is ASSUMED, so the load verdict is only as good as that number.")
bul(f"<b>What limits the time.</b> The joint limits, not the tool speed: in the transit calibration all {K2['n_limit_bound']} of {K2['n']} straight transits were held back by a joint limit "
    f"(median speed scale {K2['scale_median']:.2f}), so the tool never reached {K2['speed']} m/s. The lift ({LV:g} m/s) sets the time of every band change (8.7).")

h2("8.2  Method")
bul("<b>Goal poses</b> come from the analytic inverse kinematics (Section 7 notation): a pose at the leaf (cut) and one in front of it (pre-cut), with one wrist pitch per height band.")
bul(f"<b>MoveIt gives the path only</b> (OMPL with CHOMP, and OMPL alone as the fallback). MoveIt's own time scaling is never used: "
    f"MoveIt is stochastic, so the check was run {CM['runs']['random30']} times on the random 30 and {CM['runs']['tomato_aisle']} times on the tomato aisle, and the stored headline is the median run of each move.")
para("<b>Joint speeds from the Jacobian with DLS</b>, for every motion (transit, approach, retract). With the task error e (the distance between where the tool should be and where it is), "
     "the tool path speed ẋ and a gain K, the joint speed is:")
eq(r"\dot q \;=\; J^{T}\left(J J^{T}+\lambda^{2} I\right)^{-1}\left(\dot x + K\,e\right)")
eq(r"\lambda^{2}=\left(1-\frac{\sigma_{\min}^{2}}{\varepsilon^{2}}\right)\lambda_{\max}^{2}\ \ (\sigma_{\min}<\varepsilon),\qquad \lambda^{2}=0\ \ (\sigma_{\min}\geq\varepsilon)")
para(f"σ<sub>min</sub> is the smallest singular value of the shoulder-elbow block of J: it is small when the arm is stretched. "
     f"The damping λ is zero away from the singularity, so the tool follows the path exactly there. Settings: <b>transit</b> ε {CM['prm_transit']['eps']}, λ<sub>max</sub> {CM['prm_transit']['lmax']}, K {CM['prm_transit']['K']:g} "
     f"at {CM['speeds']['transit'][0]} m/s and {CM['speeds']['transit'][1]} m/s²; <b>approach</b> ε {CM['prm_approach']['eps']}, λ<sub>max</sub> {CM['prm_approach']['lmax']}, K {CM['prm_approach']['K']:g} "
     f"at {CM['speeds']['approach'][0]} m/s and {CM['speeds']['approach'][1]} m/s².")
bul(f"<b>Time profile.</b> The tool speed follows a trapezoid along the path length. If any joint would pass its <b>approved</b> limit "
    f"(shoulder and elbow {M['vmax'][1]:g} rad/s and {M['amax'][1]:g} rad/s², wrist {M['vmax'][3]:g} and {M['amax'][3]:g}, lift {M['vmax'][0]:g} m/s and {M['amax'][0]:g} m/s²), "
    "the whole motion is slowed down until it fits. The approved limits are not changed.")
bul(f"<b>Safety.</b> Every executed DLS motion is collision-checked again in the MoveIt scene. It must stay within {CM['dev_mm']['transit']:g} mm of the planned path "
    f"({CM['dev_mm']['approach']:g} mm on the approach) and reach its end pose (error below {CONST['end_max_mm']:g} mm). Otherwise the corner blend is reduced, the path is re-planned (up to {CM['max_replans']} times) or the move is marked FAILED. "
    f"Largest deviation found: {sT['max_dev_mm']:.1f} mm (tomato aisle), {sR['max_dev_mm']:.1f} mm (random 30).")
para("<b>Motor loads per phase.</b> The motion torque comes from Pinocchio RNEA on the MJCF (Section 2), plus friction. The force of the stalk on the tool is added as a <i>static</i> torque, "
     "without damping:")
eq(r"\tau_{\mathrm{tool}} \;=\; J^{T} f")
para(f"Transit has no tool force. Approach and the cut hold use <b>{CM['tool_force_N']['design']:g} N</b> in the worst direction (the design case); <b>{CM['tool_force_N']['worst']:g} N</b> is reported as the worst case and "
     "does not decide the verdict. The worse of the two phases decides OK or OVER_LOAD (OVER_LOAD means a load of 100 % or more). Each verdict is also computed again with the bottom-up masses and "
     f"with a {SLOPE} slope (worst of 8 downhill directions); if the verdict flips, the move is labelled <b>not robust</b>.")
para("<b>Masses and friction (labels as in the project rules).</b> The link masses come from the spreadsheet. Motors and camera are added as point masses: "
     + "; ".join(f"{m['name'].replace('_', ' ')} {1000 * m['mass_kg']:.0f} g ({m['label']})" for m in MM_Y)
     + f". The lift guide friction depends on the pose (coefficient {GMU:g}, bearing span {1000 * GSPAN:.0f} mm, ASSUMED). Nothing was weighed on the robot. "
     f"The look ({CB['t_look']} s) and cut ({CB['t_cut']} s) times are ASSUMED budget items.")

h2("8.3  The order of the leaves and the time budget")
bul("<b>One aisle side at a time</b>; both sides <b>bottom to top</b> in height bands (a band changes when the lift must climb more than " + BANDCM + ").")
bul("Inside a band the <b>nearest leaf</b> comes next, and the wrist uses <b>one pitch per band</b>.")
bul(f"<b>Budget per leaf cycle:</b> transit + {CB['t_look']} s look + approach + {CB['t_cut']} s cut ≤ {CB['t_budget']:.0f} s. With the median approach of {sR['cycle_t']['approach_median']:.2f} s, "
    f"the transit may take about {allow_tr:.2f} s. The retract overlaps the next transit.")
bul("<b>Two views, both reported.</b> Rule view: only leaf cycles are judged against 4 s; repositioning steps are listed with their times but not counted as leaf cycles. "
    "Strict view: every move is judged. Neither view is averaged: the slowest leaf is always named.")

h2("8.4  Calibration: the joint limits bind every straight transit")
para(f"Before the main runs, the transit DLS settings were chosen on {K2['n']} straight transits (a grid of ε, λ<sub>max</sub> and K; the rule: end point reached, deviation ≤ {CONST['dev_max_mm']:g} mm). "
     f"The selected setting is <b>ε {K2['prm']['eps']}, λ<sub>max</sub> {K2['prm']['lmax']}, K {K2['prm']['K']:g}</b>: {100 * K2['success']:.1f} % of the transits succeeded, the median transit takes "
     f"<b>{K2['dur_med']:.2f} s</b>, and the largest deviation is {K2['dev_max']:.1f} mm.")
para(f"<b>Finding:</b> in <b>{K2['n_limit_bound']} of {K2['n']}</b> transits a joint limit, not the tool speed, set the duration. The median speed scale is <b>{K2['scale_median']:.2f}</b>: "
     f"the tool moves at about {K2['scale_median'] * K2['speed']:.2f} m/s at the most, not {K2['speed']} m/s. Raising the tool speed would therefore change nothing. "
     "The success rate describes straight transits between random joint poses only; the MoveIt-planned transits of the main runs have another mix of poses and need not behave the same.")

_fj = sorted({SH[j] for r in crows(RC["sets"]["random30"]) if r.get("not_robust") for j in range(4) if max(r["sens_slope"]["approach"][j], r["sens_slope"]["transit"][j]) >= 1.0})
story.append(CondPageBreak(60 * mm))
h2("8.5  Results: random 30 targets")
rows_c = [["set / view", "judged", "OK", "OVER_TIME", "OVER_LOAD", "FAILED", "not clean"]]
for sn, sd in (("random30", sR), ("tomato_aisle", sT)):
    for view in ("rule", "strict"):
        v = sd[view]; rows_c.append([f"{sn} / {view}", v["judged"], v["OK"], v["OVER_TIME"], v["OVER_LOAD"], v["FAILED"], v["not_clean"]])
table(rows_c, [50, 20, 18, 24, 24, 20, 20], pad=3)
para(f"Counts of the median run per move. Stability over the {sR['n_runs']} runs (random 30): strict view {sR['stability']['strict_stable']} of {sR['stability']['moves']} moves keep the same status "
     f"({'no flips' if not sR['stability']['strict_flips'] else 'flips: ' + ', '.join(sR['stability']['strict_flips'])}); rule view {sR['stability']['rule_stable']} of {sR['stability']['rule_cycle_moves']} "
     f"({'no flips' if not sR['stability']['rule_flips'] else 'flips: ' + ', '.join(sR['stability']['rule_flips'])}). Tomato aisle ({sT['n_runs']} runs): strict view {sT['stability']['strict_stable']} of {sT['stability']['moves']} stable.")
para("<b>Failed moves</b> (counted as failures, not hidden):")
for f_ in sR["failed"]:
    bul(f"<b>{f_['id']}</b> ({KIND[f_['kind']]}): {f_['reason']}.")
para("<b>Not clean moves.</b> A move that starts right after a FAILED move starts from a pose the robot never reached. It is marked NOT_CLEAN, keeps its raw numbers, and is left out of every count and every time figure (rule A8):")
for n_ in sR["not_clean"]:
    bul(f"<b>{n_['id']}</b> ({KIND[n_['kind']]}, after {n_['after']}): raw transit {n_['t_transit']:.1f} s, cycle {n_['t_cycle']:.1f} s; it would have been {n_['status_would_be'].replace('NOT_TIMED', 'not timed')} (rule view) and {n_['status_strict_would_be']} (strict view).")
para(f"<b>Loads.</b> Worst at 1 N: {100 * sR['load']['approach_1N']['value']:.0f} % ({sR['load']['approach_1N']['joint']}, {sR['load']['approach_1N']['id']}); worst at 2 N: {100 * sR['load']['approach_2N']['value']:.0f} % "
     f"({sR['load']['approach_2N']['joint']}, {sR['load']['approach_2N']['id']}). <b>Not robust:</b> the load verdict of {len(sR['not_robust'])} moves "
     f"({', '.join(sR['not_robust'])}) flips from OK to OVER_LOAD under the {SLOPE} slope"
     f"{'' if not sR['flip_bottom_up'] else ' or with bottom-up masses'}. Joint over the allowance in the slope case: {', '.join(_fj)}.")
_fr = sR["flag_reach"]; _byid = {r["id"]: r for r in crows(RC["sets"]["random30"])}
if _fr:
    _wl = sR["load"]["approach_1N"]["id"]
    para(f"<b>Reach flags.</b> {len(_fr)} of the {sR['moves']} leaves are beyond the {CM['reach_flag_m']} m reach (mark R in the table): "
         + ", ".join(f"{i} ({_byid[i]['reach_m']:.2f} m, {_byid[i]['status'].replace('NOT_TIMED', 'not timed')})" for i in _fr)
         + ". The stretched arm is the weak direction of the radial approach, so these are the leaves most likely to fail."
         + (f" {_wl} is the worst-load move of the set and is flagged." if _wl in _fr else "")
         + "".join(f" {i} is the failed approach ({_byid[i]['reason']})." for i in _fr if _byid[i]["status"] == "FAILED")
         + f" Of the {len(sR['not_robust'])} not-robust moves, {len([i for i in sR['not_robust'] if i in _fr])} are flagged.")
else:
    para(f"<b>Reach flags.</b> No random-30 leaf is beyond the {CM['reach_flag_m']} m reach.")
figure("F9_cycle_times.png", 172, "Figure 10. Time of every move, split into its phases, against the 4 s limit (dashed). A bar above the line is over 4 s; its total is printed. "
       "FAILED moves have no bar; not clean moves are hatched with their raw time. Nothing is averaged.")
def _over(sd, key):
    return [SH[j] for j in range(4) if sd["load"][key]["per_joint"][j] >= 1.0]
_o1 = {n_: _over(sd, "approach_1N") for n_, sd in (("tomato_aisle", sT), ("random30", sR))}; _o2 = {n_: _over(sd, "approach_2N") for n_, sd in (("tomato_aisle", sT), ("random30", sR))}
figure("F10_phase_loads.png", 172, "Figure 11. Worst motor load over the clean moves of each set, per joint and phase (dots = single moves). 100 % is the allowance. "
       + ("At 1 N every joint stays under it; " if not any(_o1.values()) else "At 1 N the joints over it are " + "; ".join(f"{n_}: {', '.join(v) or 'none'}" for n_, v in _o1.items()) + "; ")
       + "at 2 N the joints over it are " + "; ".join(f"{n_}: {', '.join(v) or 'none'}" for n_, v in _o2.items()) + ".")

def per_leaf_table(rows, cap):
    para(cap)
    tb = [["id", "kind", "transit", "approach", "cycle", "load 0 N", "load 1 N", "load 2 N", "rule view", "strict view", "marks"]]; hl = []
    mk = lambda r: ("R" if r.get("flag_reach") else "") + ("N" if r.get("not_robust") else "")
    for i, r in enumerate(rows, 1):
        if r["status"] == "FAILED":
            tb.append([r["id"], KIND[r["kind"]], "-", "-", "-", "-", "-", "-", "FAILED", "FAILED", mk(r)]); hl.append(i); continue
        rule = (r["status"] if r["kind"] == "cycle" or r["status"] != "NOT_TIMED" else "not timed")
        if r["status"] == "NOT_CLEAN":
            rule = "NOT_CLEAN"; hl.append(i)
        elif r["status_strict"] != "OK":
            hl.append(i)
        tb.append([r["id"], KIND[r["kind"]], t_s(r["t_transit"]), t_s(r["t_approach"]), t_s(r["t_cycle"]), ld_s(r["peak_load_transit"]), ld_s(r["peak_load_approach"]),
                   ld_s(r["peak_load_approach_2N"]), rule, r["status_strict"], mk(r)])
    table(tb, [13, 19, 14, 17, 12, 15, 15, 15, 21, 21, 12], hl=hl, pad=3)

story.append(CondPageBreak(80 * mm))
per_leaf_table(crows(RC["sets"]["random30"]), f"Table: every random-30 move in the order the robot would cut them (median run). cycle = transit + {CB['t_look']} s look + approach + {CB['t_cut']} s cut. "
                f"Times are in s. Loads are the worst joint in % of its allowance (L lift, S shoulder, E elbow, P pitch); 0 N is the transit, 1 N and 2 N the approach with the cut hold. "
                f"Marks: R = leaf beyond the {CM['reach_flag_m']} m reach, N = load verdict not robust (flips under the {SLOPE} slope or with bottom-up masses). "
                "Shaded rows are not OK in the strict view. A NOT_CLEAN row shows its raw numbers for information only.")

story.append(CondPageBreak(70 * mm))
h2("8.6  Results: the tomato aisle")
_spots = RC["sets"]["tomato_aisle"]["spots"]; _seq = [tuple(r["kind"] for r in sp["rows"]) for sp in _spots]
_per = ", ".join(str(len(sp["rows"])) for sp in _spots); _nb = sorted({len({r["band"] for r in sp["rows"]}) for sp in _spots})
_order = (f"in every spot the moves are, in order: {', '.join(KIND[k] for k in _seq[0])}" if len(set(_seq)) == 1
          else "; ".join(f"{sp['name']}: {', '.join(KIND[k] for k in q)}" for sp, q in zip(_spots, _seq)))
para(f"The tomato-aisle set has {len(_spots)} parked spots ({', '.join(sp['name'] for sp in _spots)}) with {_per} leaves, {RC['sets']['tomato_aisle']['n_runs']} runs. The leaves of one side are in "
     f"{'/'.join(str(n) for n in _nb)} height bands about {GAPMIN:.0f} to {GAPMAX:.0f} cm apart, so {_order}. <b>There is no leaf cycle.</b> The rule view has nothing to judge. "
     f"The verdict therefore rests on the strict view: <b>{sT['strict']['OVER_TIME']} of {sT['strict']['judged']} moves are over 4 s</b>. The loads are low (worst {100 * sT['load']['approach_1N']['value']:.0f} % at 1 N, "
     f"{sT['load']['approach_1N']['joint']}); {sT['n_over_2N']} of {sT['n_clean']} moves are over the allowance at 2 N. {'No leaf was flagged as beyond the ' + str(CM['reach_flag_m']) + ' m reach.' if not sT['flag_reach'] else 'Leaves flagged beyond the ' + str(CM['reach_flag_m']) + ' m reach: ' + ', '.join(sT['flag_reach']) + '.'}")
per_leaf_table(crows(RC["sets"]["tomato_aisle"]), f"Table: the {len(crows(RC['sets']['tomato_aisle']))} tomato-aisle moves (spots {', '.join(sp['name'] for sp in RC['sets']['tomato_aisle']['spots'])}, in this order; median run). Same columns as the table of the random 30 (times in s).")

story.append(CondPageBreak(90 * mm))
h2("8.7  What this means for the 4 s requirement")
lift_rep = sorted([(x["lift_travel_m"], x["id"], x["kind"], x["t_cycle"], x["status_strict"], "tomato" if x["id"].startswith("a") else "random") for sd_ in (sT, sR) for x in sd_["repositioning"] if x["kind"] == "band_change"])
para(f"<b>Plain answer:</b> with the lift at {LV:g} m/s and {LA:g} m/s², the arm <b>cannot</b> move between leaves that are far apart in height inside 4 s. "
     f"The lift alone needs {lift_only(BAND):.2f} s for a {BANDCM} climb. With the median approach of {sR['cycle_t']['approach_median']:.2f} s, the transit may use {allow_tr:.2f} s, "
     f"and the lift alone fills it at a climb of about <b>{100 * dz_fit:.1f} cm</b>. Any other joint moving at the same time makes it worse. "
     f"The rule of the order (a band changes above {BANDCM} of climb) is therefore a design choice that sits below this limit, not at it.")
tb = [["set", "move", "lift climb cm", "lift alone s", "transit s", "cycle s", "joint-limit floor s", "strict view"]]; hl = []
for i, (dz, id_, kd, tc, st_, sn) in enumerate(lift_rep, 1):
    xr = next(x for sd_ in (sT, sR) for x in sd_["repositioning"] if x["id"] == id_)
    tb.append([sn, f"{id_} ({KIND[kd]})", f"{100 * dz:.1f}", f"{lift_only(dz):.2f}", f"{xr['t_transit']:.2f}", f"{tc:.2f}", f"{xr['floor_t_cycle']:.2f}", st_]); hl += [i] if st_ != "OK" else []
table(tb, [16, 40, 19, 19, 16, 16, 26, 22], hl=hl, pad=3)
para("Table: every band change, sorted by lift climb. \"lift alone\" is the time the lift would need if nothing else moved (rest-to-rest at the approved limits). "
     "\"joint-limit floor\" is the shortest cycle the approved limits allow for that move, with the same approach, look and cut: no controller can beat it. "
     f"The tomato-aisle climbs are {100 * min(x['lift_travel_m'] for x in sT['repositioning'] if x['kind'] == 'band_change'):.0f} to {100 * max(x['lift_travel_m'] for x in sT['repositioning'] if x['kind'] == 'band_change'):.0f} cm, "
     "so even the floor is over 4 s." + "".join(f" For {x['id']} the floor ({x['floor_t_cycle']:.2f} s) would fit in 4 s but the measured {x['t_cycle']:.2f} s does not." for x in sR["repositioning"] if x["kind"] == "band_change" and x["floor_t_cycle"] <= CB["t_budget"] < x["t_cycle"]))
other = [x for x in sT["repositioning"] + sR["repositioning"] if x["kind"] != "band_change"]
para("<b>The other repositioning steps</b> (not leaf cycles): " + "; ".join(f"{x['id']} ({KIND[x['kind']]}) {x['t_cycle']:.2f} s" for x in other) +
     ". The unstow and the side change happen once per parked spot, not per leaf.")

story.append(CondPageBreak(80 * mm))
h2("8.8  History kept visible (RULES A6, A7, A8)")
n_r1 = sum(1 for r in crows(R1["sets"]["tomato_aisle"]) if r["status"] == "FAILED")
bul(f"<b>Run 1 of the tomato aisle (stem scene, A6).</b> The first scene modelled each stem as one cylinder of the base radius. <b>{n_r1} of {len(crows(R1['sets']['tomato_aisle']))} moves FAILED</b>, mostly because "
    f"MoveIt saw the wrist touching a stem about {A6_CM} cm above the tool (RULES A6), where the real stem is thinner; later moves failed because their start was already in collision. "
    f"The scene was changed to a tapered stack of {CONST['stem_segments']} cylinders (never thinner than the real stem). The run-1 file is kept (<i>run1_tomato_constant_radius.json</i>) and is not replaced.")
_alt = ", ".join(f"{x['line_alt']:.2f}" for x in DG["tomato_aisle"]["moves"] if x["line_alt"])
_com = ", ".join(f"{x['line_committed']:.2f}" for x in DG["tomato_aisle"]["moves"] if x["line_committed"])
bul("<b>The v1 scaling defect (A7).</b> When only the lift speed limit bound, the tracker also cut the acceleration far too much, so the lift ramps took seconds. "
    "The tracker erred only on the slow side: OK verdicts stayed valid, but every OVER_TIME time of v1 was inflated. A check with the acceleration cut removed gave band changes of "
    f"{_alt} s instead of {_com} s on the tomato aisle, within {100 * (DG['tomato_aisle']['max_alt_over_floor'] - 1):.0f} % of the joint-limit floor. "
    "After the fix the calibration and both runs were repeated; the v1 files are kept.")
_V2S = json.load(open(os.path.join(CYC, "results_v2_single.json")))
_nc = sR["not_clean"][0]; _r_single = next(r for r in crows(_V2S["sets"]["random30"]) if r["id"] == _nc["id"])
_nc2 = [n_["id"] for n_ in sR["not_clean"][1:]]
bul(f"<b>The NOT_CLEAN rule (A8).</b> The first v2 run had reported a rule-view OVER_TIME of {_r_single['t_cycle']:.1f} s for {_nc['id']}. Its start was the planned pose of {_nc['after']}, which had failed, "
    "so that number was not a real cycle. The rule removes such moves from the counts and lists them separately" + (f" (also {', '.join(_nc2)})." if _nc2 else ".") +
    " The single-run files are kept.")
tb = [["quantity", "set", "v1", "v2 single run", "v2 median run"]]
for sn in ("random30", "tomato_aisle"):
    c = CMP[sn]
    for view in ("rule", "strict"):
        for st_ in ("OK", "OVER_TIME", "FAILED", "NOT_CLEAN"):
            tb.append([f"{view} view {st_}", sn, c["v1"][view][st_], c["v2_single"][view][st_], c["v2_median"][view][st_]])
    for key, lab in (("all_t_transit", "all moves, transit median / worst s"), ("all_t_cycle", "all moves, cycle median / worst s")):
        tb.append([lab, sn] + [f"{c[v][key]['median']:.2f} / {c[v][key]['worst']:.2f} (n={c[v][key]['n']})" for v in ("v1", "v2_single", "v2_median")])
    if c["v2_median"]["cycle_t_cycle"]["n"]:
        tb.append(["leaf cycles, cycle median / worst s", sn] + [f"{c[v]['cycle_t_cycle']['median']:.2f} / {c[v]['cycle_t_cycle']['worst']:.2f} (n={c[v]['cycle_t_cycle']['n']})" for v in ("v1", "v2_single", "v2_median")])
table(tb, [58, 26, 30, 30, 30], hl=[], pad=3)
para(f"Table: v1 (tracker defect) against v2 (fixed). Transit setting v1: ε {K1['prm']['eps']}, median transit {K1['dur_med']:.2f} s; v2: ε {K2['prm']['eps']}, {K2['dur_med']:.2f} s. "
     + ("The v2 single run and the median of the repeats give the same counts. " if all(CMP[_sn]["v2_single"][_v] == CMP[_sn]["v2_median"][_v] for _sn in CMP for _v in ("rule", "strict"))
        else "The v2 single run and the median of the repeats differ in some counts (see the table). ") +
     "The tracker fix lowered the times of the band changes and the moves that follow them (A7).")

h2("8.9  Limits of this check")
bul("<b>The leaves are not in the MoveIt scene</b> of the tomato aisle (only beds and stems), so a collision-free verdict ignores contact between the arm and a leaf.")
bul(f"<b>Masses are not weighed.</b> Motor and camera masses are shop or catalogue values; the link masses come from the spreadsheet. The tool force ({CM['tool_force_N']['design']:g} N, {CM['tool_force_N']['worst']:g} N), the guide friction, the {CB['t_look']:g} s look and the {CB['t_cut']:g} s cut are ASSUMED.")
bul("<b>The random 30 targets are not a real plant.</b> They stress the arm over its reach; they do not describe the tomato aisle.")
bul(f"<b>MoveIt is random.</b> Only {sR['n_runs']} runs (random 30) and {sT['n_runs']} (tomato aisle) were made. A move that failed in none of them may still fail on another run.")
bul(f"<b>Laptop temperature.</b> The CPU peaked at {K2['peak_cpu_temp_c']:.1f} °C during one calibration (the thermal guard only checks between settings, not inside one); the runs peaked at {sR['cpu_peak_c']:.1f} °C and {sT['cpu_peak_c']:.1f} °C. The calibration code now waits for a CPU at or below 70 °C before it starts and uses 2 processes (RULES A9); the stored calibrations were not repeated.")
bul(f"<b>The cut is a fixed time.</b> The cut is a budget item of {CB['t_cut']:g} s (ASSUMED). The stall timeout of the shear servo (about 0.15 s in the spec) and the simulated servo torque build-up are <b>not modelled here</b>: spec goal 8 was deferred out of this branch, because it belongs to the MuJoCo simulation and firmware path, which is step-gated (RULES A9).")
bul("<b>Nothing was measured on the robot.</b> Contact force, cut time, masses, the look time on the Pi 4 and the D405 on the Pi 4 are bench items.")

story.append(CondPageBreak(150 * mm))
h1("9  RViz2 view")
figure("rviz_target11_toolforce.png", 150, f"Figure 12. RViz2 during target 11 with the stalk pushing back {TF['F_design']:.0f} N along the approach "
       "(blue arrow at the tool). The robot meshes come from the MJCF through Pinocchio forward kinematics, and no URDF is loaded. "
       "Arrows on each joint axis: the live RNEA torque (with the tool force), with its value. Bars: motor load, where the red plane is 100 % of the allowance.")
para("The replay node runs <i>pin.rnea</i> live on the MJCF for every frame (30 Hz) and publishes these topics:")
bul("<i>/pinocchio/markers</i> (MarkerArray): meshes, torque arrows, load bars.")
bul("<i>/pinocchio/joint_states</i> (JointState): position, velocity, effort = RNEA + damping. It can be plotted in rqt_plot or PlotJuggler.")
bul("<i>/pinocchio/motor_load</i>: the motor loads.")
bul("TF <i>world → pin/&lt;joint&gt;</i>.")
para("The force on the tool is set with <i>tool_force:=</i>: −1 (default) uses the design value from results.json, and 0 shows the motion only. "
     "The live RNEA matched the stored results exactly during the test run. RViz runs on Mesa, never on the NVIDIA GPU (laptop rule).")
para(f"<b>Live view with MoveIt.</b> <i>moveit_torques.launch.py</i> shows the same torques and motor loads while MoveIt plans and executes (mock hardware). "
     f"It uses the cut-cycle design model: spreadsheet masses and datasheet motors (SHOP / CATALOG labels), with the pose-dependent lift guide friction (ASSUMED). "
     f"Its default tool force is now <b>{CM['tool_force_N']['design']:g} N</b>, the approach design of the cut-cycle check (Section 8); the title in RViz2 reads "
     f"\"{CM['tool_force_N']['design']:.1f}N_approach_design\". Use <i>tool_force:={CM['tool_force_N']['worst']:.1f}</i> for the worst case and <i>tool_force:=0.0</i> for motion and friction only. "
     "<b>Not the cut-cycle verdict:</b> this view is <b>MoveIt-timed</b>. It follows the time parameterization that MoveIt gives the motion, while the cut-cycle check times every motion with the Jacobian/DLS tracker and the approved joint limits. "
     "The loads shown here are therefore a visual aid for the poses and the forces, not the numbers of Section 8.")
code("source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash\n"
     "cd ~/Assem6_urdf/ros2_ws\n"
     "ros2 launch tools/pinocchio_dynamics/rviz_torques.launch.py                    # cycle all 30 moves, 2 N tool force\n"
     "ros2 launch tools/pinocchio_dynamics/rviz_torques.launch.py target:=11 tool_force:=0.0")

h1("10  Limits of this analysis (what was not done)")
bul(f"<b>Tool force.</b> The {TF['F_design']:.0f} N force at the tool is ASSUMED (from <i>arm_model.py</i>), and it dominates the shoulder and elbow verdicts. It has not been measured.")
bul("<b>No hardware.</b> All motor numbers come from <i>motors.yaml</i> store data. Rotor inertia, Coulomb friction and the pull-out curve are ASSUMED or PLACEHOLDER.")
bul("<b>Reach definition.</b> The reach is one joint-space move HOME → cut. It has no pre-cut stop and no collision check (RULES §2, ASSUMED), and the student has not confirmed this definition.")
bul("<b>Required torque only.</b> These are the torques the planned motion needs. No controller was simulated, and the stepper's own "
    "dynamics (load angle, resonance, step loss) are not part of RNEA. They are covered by the step-3 deployable simulation.")
bul("<b>Simulation settings.</b> The MJCF damping values are simulation parameters, not measured friction.")
bul("<b>Cut-cycle check.</b> Its own limits (leaves missing from the MoveIt scene, masses not weighed, random targets, few runs, laptop temperature) are listed in Section 8.9.")

story.append(CondPageBreak(70 * mm))
h1("11  Decisions for the student")
bul(f"<b>Timing policy (earlier average requirement; {SUP}; kept as history).</b> (a) Every move takes at least 4 s: average {D['T_mean']:.2f} s, not met. (b) Short moves may run faster "
    f"(down to {B['floor']:.2f} s): average {B['mean']:.2f} s, met under the old requirement only; a per-leaf limit does not allow it. Either way the shoulder is over its allowance once the tool force is included. "
    f"(c) Raise the lift speed to about {D['vlift_need']:.3f} m/s ({D['rpm_need']:.0f} rpm). This would change the approved 300 rpm sizing envelope and needs a bench test.")
bul(f"<b>Measure the force on the tool</b> while the shear pushes into and cuts a stalk. Everything above hinges on it: the shoulder is fine near 1 N and "
    f"overloaded at 2 N. If {TF['F_design']:.0f} N is confirmed, the accepted sizing already lists the options. A larger shoulder belt ratio raises the force the "
    f"17HS8401 can hold at the tool: ratio 3 → {gk(CAP, 3):.2f} N, 4 → {gk(CAP, 4):.2f} N, 5 → {gk(CAP, 5):.2f} N, 6 → {gk(CAP, 6):.2f} N "
    "(arm_results.json). The other options are a larger motor, or keeping the tool force low by design (approach slowly and cut with the shear servo, not by pushing the arm).")
bul("<b>Confirm the definition of 'reach'.</b> Is it HOME → cut, HOME → pre-cut, or including the 30 mm cut approach? Is HOME the start?")
para("<b>From the cut-cycle check (Section 8):</b>")
_climb = [x for x in sT["repositioning"] if x["kind"] == "band_change"]
_dz = [x["lift_travel_m"] for x in _climb]
bul(f"<b>The lift speed and the band spacing against the 4 s rule.</b> On the real aisle the band changes need lift climbs of {100 * min(_dz):.1f} to {100 * max(_dz):.1f} cm (measured; the cut heights of the two bands differ by {GAPMIN:.0f} to {GAPMAX:.0f} cm), "
    f"and the transit of such a climb takes {min(x['t_transit'] for x in _climb):.2f} s or more with the lift at {LV:g} m/s. "
    f"Options: accept that a band change is a separate step outside the 4 s (as the rule view does); raise the lift speed (the joint-limit floor of the whole cycle for these climbs is {min(x['floor_t_cycle'] for x in _climb):.2f} s or more, so the lift is what limits); "
    "or choose a plant layout or a pick order with leaves less than the limit of Section 8.7 apart. Which does the student want to judge the 4 s requirement by?")
bul(f"<b>Are DLS-timed transits the right choice?</b> The calibration measured a speed scale of {K2['scale_median']:.2f}: the joint limits, not the {K2['speed']:g} m/s tool speed, set the time, and the median transit takes {K2['dur_med']:.2f} s. "
    "Joint-space timing (MoveIt's own) was ruled out by the design, but the question is open whether the straight-line tool path is worth that. Keep DLS timing, or allow a faster joint-space transit between leaves?")
bul(f"<b>Cutting on a slope.</b> {len(sR['not_robust'])} random-30 loads flip to OVER_LOAD on a {SLOPE} slope (joint: {', '.join(_fj)}). Must the robot cut on a slope, or is level ground a design condition?")
bul(f"<b>The 4 s limit has little margin.</b> The slowest random-30 leaf cycle is {sR['cycle_t']['worst']:.2f} s. The {CB['t_look']:g} s look and {CB['t_cut']:g} s cut are assumed; if either grows by {sR['cycle_t']['margin']:.2f} s, that leaf is over. They are bench items.")
bul(f"<b>Open item: the cut itself (spec goal 8, deferred).</b> The check uses a fixed {CB['t_cut']:g} s cut. The stall timeout of the shear servo (about 0.15 s in the spec) and the simulated servo torque build-up belong to the MuJoCo simulation and firmware path (step-gated) and were not done in this branch. Does the student confirm that they stay a separate step, with the real cut time measured on the bench?")
bul("<b>Merge.</b> Should branch <i>pinocchio-dynamics</i> be merged into main?")

h1("12  Reproduce")
code("cd ~/Assem6_urdf && source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash\n"
     "python3 ros2_ws/tools/pinocchio_dynamics/analyze.py      # MJCF -> RNEA/CRBA/ABA, checks V0-V6 -> results.json\n"
     "python3 ros2_ws/tools/pinocchio_dynamics/analytic_dynamics.py  # symbolic NE + Lagrange -> analytic_dynamics.json\n"
     "# --- cut-cycle check (Section 8): one heavy job at a time, CPU at or below 70 C first ---\n"
     "nice -n 10 python3 ros2_ws/tools/pinocchio_dynamics/calibrate_transit_dls.py   # Section 8.4, no MoveIt needed\n"
     "# terminal 2: MoveIt on mock hardware, planners OMPL+CHOMP with OMPL as fallback (the launch default is OMPL only)\n"
     "ROS_DOMAIN_ID=81 nice -n 10 ros2 launch greenhouse_robot_moveit_config mock_moveit.launch.py pipelines:=ompl_chomp,ompl\n"
     "# terminal 1: the runs, one after the other\n"
     "ROS_DOMAIN_ID=81 nice -n 10 python3 ros2_ws/tools/pinocchio_dynamics/cycle_check.py --set random30 --run 1\n"
     "ROS_DOMAIN_ID=81 nice -n 10 python3 ros2_ws/tools/pinocchio_dynamics/cycle_check.py --set random30 --run 2\n"
     "ROS_DOMAIN_ID=81 nice -n 10 python3 ros2_ws/tools/pinocchio_dynamics/cycle_check.py --set random30 --run 3\n"
     "ROS_DOMAIN_ID=81 nice -n 10 python3 ros2_ws/tools/pinocchio_dynamics/cycle_check.py --set tomato_aisle --run 1\n"
     "ROS_DOMAIN_ID=81 nice -n 10 python3 ros2_ws/tools/pinocchio_dynamics/cycle_check.py --set tomato_aisle --run 2\n"
     "python3 ros2_ws/tools/pinocchio_dynamics/cycle_check.py --aggregate   # results.json, cycles.csv, cycle_summary.md from the stored runs\n"
     "python3 ros2_ws/tools/pinocchio_dynamics/compare_cycle_versions.py     # v1 vs v2 table\n"
     "python3 ros2_ws/tools/pinocchio_dynamics/report.py       # figures + SUMMARY.md\n"
     "python3 docs/model_src/build_pinocchio_pdf.py            # this PDF")
para("<b>Notes.</b> <i>--set</i> without <i>--run</i> writes run 1 and <b>overwrites</b> an existing run 1. Each run re-aggregates automatically; <i>--aggregate</i> alone rebuilds the aggregate from the stored runs without MoveIt "
     "(no MoveIt is needed to rebuild the report and this PDF from the stored runs). The live view of Section 9 is started with <i>ros2 launch tools/pinocchio_dynamics/moveit_torques.launch.py</i>.")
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
