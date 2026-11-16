#!/usr/bin/env python3
"""Builds docs/Mathematical_Model.pdf: a simple analytical model of the greenhouse robot
(Ackermann base, one rear motor + open differential, 4 pesticide tanks, lift arm), written in the
style of Atwa et al. (AMR-BPS): each calculation is introduced by a short paragraph (what, why, how),
followed by simple statics/kinematics and the numerical result.

Usage:  python3 -I build_model_pdf.py      -> writes ../Mathematical_Model_full.pdf (the concise ../Mathematical_Model.pdf: build_summary_pdf.py)
Edit the PARAMETERS block and re-run to update every number and figure.
"""
import os, sys, json, math, warnings
warnings.filterwarnings("ignore")
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle
from PIL import Image as PILImage

from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib import colors
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_JUSTIFY, TA_CENTER
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image, Table, TableStyle, KeepTogether, CondPageBreak
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase.pdfmetrics import registerFontFamily

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "build"); os.makedirs(BUILD, exist_ok=True)
OUT = os.path.join(os.path.dirname(HERE), "Mathematical_Model_full.pdf")   # full version; the concise one: build_summary_pdf.py

FD = "/usr/share/fonts/truetype/dejavu/"
for name, f in (("Body", "DejaVuSerif.ttf"), ("BodyB", "DejaVuSerif-Bold.ttf"), ("BodyI", "DejaVuSerif-Italic.ttf")):
    pdfmetrics.registerFont(TTFont(name, os.path.join(FD, f)))
registerFontFamily("Body", normal="Body", bold="BodyB", italic="BodyI", boldItalic="BodyB")
plt.rcParams.update({"mathtext.fontset": "dejavuserif", "font.family": "DejaVu Serif", "font.size": 10})

# ============================================================================ PARAMETERS
g = 9.81
M_e = 35.6          # kg  robot mass, empty tanks (data checklist, row 1)
V_tank = 3.08       # L   per tank, 4 tanks (assumed, same as URDF)
M_f = M_e + 4 * V_tank * 1.0   # kg with 4 full tanks (water density)
L = 0.390           # m   wheelbase (CAD)
T = 0.440           # m   track width (CAD)
w_k = 0.280         # m   distance between the two steering pivots (kingpins)
r = 0.103           # m   wheel radius (CAD)
b = 0.050           # m   tyre width
e_s = 0.079         # m   scrub radius (kingpin to tyre centre)
X_e, H_e = 0.167, 0.317     # m CoM empty: ahead of rear axle, above ground (URDF)
X_f, H_f = 0.111, 0.333     # m CoM, tanks full (URDF)
mus = (0.3, 0.4, 0.5)       # wheel-soil friction (paper, agricultural soil)
C_rr = 0.10                 # rolling resistance coefficient, soil (assumed)
theta_max = 5.0             # deg max slope (checklist row 16)
v = 0.2                     # m/s working speed (checklist row 14)
a = 0.4                     # m/s2 start-up acceleration (0 -> 0.2 m/s in 0.5 s)
n_d, eta = 2.0, 0.85        # final drive (motor turns per wheel turn; student 2026-11-11) and drivetrain efficiency
SIM = "/home/ahmednouh/Assem6_urdf/ros2_ws/sim_results"
sys.path.insert(0, "/home/ahmednouh/Assem6_urdf/ros2_ws/tools")
import single_motor_model as SM                     # the same model as the simulation study (VALIDATION.md)
import traction_model as TM
SMOT = SM.motor(); SREQ = SM.requirements(); SCHK = SM.motor_check(SMOT)
SRES = json.load(open(os.path.join(SIM, "single_motor", "results.json")))
SGEAR = json.load(open(os.path.join(SIM, "single_motor", "gear_check.json")))
SFIG = os.path.join(SIM, "single_motor", "figures")
delta_max = 20.0            # deg max steering angle (checklist row 13)
m_lift = 0.447 + 0.219 + 0.234 + 0.282   # kg carriage + link 1 + link 2 + end-effector (checklist row 24)
p_lead, d_lead, mu_s = 0.008, 0.008, 0.15  # m lead-screw lead, diameter, thread friction (assumed T8)

def props(fill):
    """Mass and CoM for a tank fill fraction 0..1 (linear between the URDF empty/full cases)."""
    M = M_e + fill * (M_f - M_e)
    if fill <= 0: return M, X_e, H_e
    x_l = (M_f * X_f - M_e * X_e) / (M_f - M_e); h_l = (M_f * H_f - M_e * H_e) / (M_f - M_e)
    return M, (M_e * X_e + (M - M_e) * x_l) / M, (M_e * H_e + (M - M_e) * h_l) / M

def axle_loads(M, X, H, theta=0.0, acc=0.0):
    Nf = M * (g * math.cos(theta) * X - (g * math.sin(theta) + acc) * H) / L
    return Nf, M * g * math.cos(theta) - Nf

def T_required(M, theta, acc):
    return (M * g * math.sin(theta) + C_rr * M * g * math.cos(theta) + M * acc) * r

# ============================================================================ NUMBERS
th = math.radians(theta_max)
R = {}
for tag, (M, X, H) in (("e", (M_e, X_e, H_e)), ("f", (M_f, X_f, H_f))):
    Nf, Nr = axle_loads(M, X, H)
    Nf5, Nr5 = axle_loads(M, X, H, th, a)
    R[tag] = dict(M=M, X=X, H=H, Nf=Nf, Nr=Nr, Nr5=Nr5,
                  cap={mu: mu * Nr5 * r for mu in mus}, cap0={mu: mu * Nr * r for mu in mus},
                  Treq0=T_required(M, 0, 0), Treq=T_required(M, th, a))
E, F = R["e"], R["f"]
w_w = v / r
T_worst = max(E["Treq"], F["Treq"])
Tm_req = T_worst / (n_d * eta)
P_req = T_worst * w_w / eta
R_turn = L / math.tan(math.radians(delta_max)) + w_k / 2
d_o = math.degrees(math.atan(1 / (1 / math.tan(math.radians(delta_max)) + w_k / L)))
v_slide = math.sqrt(0.3 * g * R_turn)
tip_back = math.degrees(math.atan(X_f / H_f))          # worst: CoM furthest back and highest (full tanks)
tip_fwd = math.degrees(math.atan((L - X_e) / H_e))     # worst: CoM furthest forward (empty tanks)
tip_side = math.degrees(math.atan((T / 2) / H_f))      # worst: CoM highest (full tanks)
M_steer = 0.5 * E["Nf"] / 2 * math.sqrt(b ** 2 / 8 + e_s ** 2)
F_lift = m_lift * g
lam = math.atan(p_lead / (math.pi * d_lead)); phi = math.atan(mu_s / math.cos(math.radians(15)))
eta_l = math.tan(lam) / math.tan(lam + phi)
T_lift = F_lift * p_lead / (2 * math.pi * eta_l)
ok_e = [mu for mu in mus if E["cap"][mu] >= E["Treq"]]
def p_req(M, theta):                     # motor shaft power needed at v = 0.2 m/s, constant speed
    return T_required(M, theta, 0) * w_w / eta
P_cases = [("flat, empty", p_req(M_e, 0)), ("flat, 4 full tanks", p_req(M_f, 0)),
           (f"{theta_max:.0f}° climb, empty", p_req(M_e, th)), (f"{theta_max:.0f}° climb, full", p_req(M_f, th))]
mu_need = E["Treq"] / (E["Nr5"] * r)

# ============================================================================ FIGURES
FIG = {}
def savefig(fig, name):
    p = os.path.join(BUILD, name + ".png"); fig.savefig(p, dpi=200, bbox_inches="tight"); plt.close(fig); FIG[name] = p

def fig_fbd():
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    ax.plot([-0.25, 0.65], [0, 0], "k", lw=1.5)
    for x in np.linspace(-0.23, 0.63, 22): ax.plot([x, x - 0.02], [0, -0.025], "k", lw=0.6)
    ax.add_patch(Polygon([(-0.08, 0.12), (0.47, 0.12), (0.47, 0.27), (-0.08, 0.27)], fc="#dde6f0", ec="#335"))
    ax.add_patch(Rectangle((0.18, 0.27), 0.04, 0.33, fc="#eee", ec="#555")); ax.plot([0.20, 0.55], [0.52, 0.52], color="#555", lw=3)
    ax.text(0.40, 0.55, "arm", fontsize=8, color="#555")
    ax.add_patch(Rectangle((-0.075, 0.27), 0.10, 0.12, fc="#cfe8cf", ec="#363")); ax.text(-0.07, 0.40, "tanks", fontsize=8, color="#363")
    for xw, lab, ha, dx in ((0.0, "rear wheels\n(driven)", "right", -0.13), (0.39, "front wheels\n(steered)", "left", 0.13)):
        ax.add_patch(Circle((xw, 0.103), 0.103, fc="#444")); ax.add_patch(Circle((xw, 0.103), 0.02, fc="w"))
        ax.text(xw + dx, 0.06, lab, ha=ha, fontsize=8)
    G = np.array([X_e, H_e]); ax.plot(*G, "o", ms=9, mfc="w", mec="k"); ax.plot(*G, "+k", ms=9)
    ax.text(G[0] + 0.02, G[1] + 0.02, "CoM", fontsize=9)
    def arr(p, d, t, c, off=(0.01, 0)):
        ax.add_patch(FancyArrowPatch(p, (p[0] + d[0], p[1] + d[1]), arrowstyle="-|>", mutation_scale=12, color=c, lw=1.4))
        ax.text(p[0] + d[0] + off[0], p[1] + d[1] + off[1], t, color=c, fontsize=10)
    arr(G, (0, -0.2), r"$Mg$", "k")
    arr((0.0, 0.0), (0, 0.16), r"$N_r$", "C0"); arr((0.39, 0.0), (0, 0.16), r"$N_f$", "C0")
    arr((0.0, 0.0), (0.13, 0), r"$F_f$", "C2", (0, -0.045))
    ax.annotate("", (0.39, -0.14), (0, -0.14), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text(0.195, -0.19, "L", ha="center")
    ax.annotate("", (X_e, 0.035), (0, 0.035), arrowprops=dict(arrowstyle="<->", lw=0.8, color="C1")); ax.text(0.09, 0.045, "X", color="C1", fontsize=9)
    ax.annotate("", (0.52, G[1]), (0.52, 0), arrowprops=dict(arrowstyle="<->", lw=0.8, color="C1")); ax.plot([X_e, 0.53], [G[1], G[1]], ":", color="C1", lw=0.8); ax.text(0.535, 0.15, "H", color="C1", fontsize=9)
    ax.set_xlim(-0.40, 0.75); ax.set_ylim(-0.22, 0.62); ax.set_aspect("equal"); ax.axis("off")
    savefig(fig, "fbd")

def fig_ackermann():
    fig, ax = plt.subplots(figsize=(4.0, 3.6))
    Rc = R_turn
    ax.add_patch(Rectangle((-0.06, -0.19), 0.52, 0.38, fc="#eef", ec="#335"))
    for y in (-0.22, 0.22): ax.add_patch(Rectangle((-0.103, y - 0.025), 0.206, 0.05, fc="#444"))
    for y in (-w_k / 2, w_k / 2):
        kp = np.array([L, y]); d = math.atan2(L, Rc - y); c, s = math.cos(d), math.sin(d)
        pts = np.array([[-0.103, -0.025], [0.103, -0.025], [0.103, 0.025], [-0.103, 0.025]]) @ np.array([[c, s], [-s, c]]) + kp
        ax.add_patch(Polygon(pts, fc="#777")); ax.plot([kp[0], 0], [kp[1], Rc], ":", color="C1")
    ax.plot([0, 0], [-0.25, Rc], ":", color="C1"); ax.plot(0, Rc, "o", color="C1"); ax.text(0.04, Rc, "turning centre", color="C1", fontsize=8)
    ax.text(-0.13, Rc / 2, "R", color="C1"); ax.text(0.45, 0.22, r"$\delta_i$"); ax.text(0.45, -0.30, r"$\delta_o$")
    ax.annotate("", (L, -0.36), (0, -0.36), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text(L / 2, -0.43, "L", ha="center")
    ax.annotate("", (L + 0.12, w_k / 2), (L + 0.12, -w_k / 2), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text(L + 0.14, 0, "w", fontsize=9)
    ax.set_xlim(-0.25, 0.7); ax.set_ylim(-0.5, 1.3); ax.set_aspect("equal"); ax.axis("off")
    savefig(fig, "ackermann")

def fig_torque():
    fill = np.linspace(0, 1, 41)
    fig, ax = plt.subplots(1, 2, figsize=(7.4, 2.9), sharey=True)
    for k, (theta, acc, title) in enumerate(((0.0, 0.0, "flat ground, constant speed"),
                                            (th, a, f"{theta_max:.0f}° slope, starting (a = {a} m/s²)"))):
        Ms = [props(f)[0] for f in fill]
        ax[k].plot(Ms, [T_required(props(f)[0], theta, acc) for f in fill], "k", lw=2, label="required torque")
        for mu, c in zip(mus, ("C3", "C1", "C2")):
            ax[k].plot(Ms, [mu * axle_loads(*props(f), theta, acc)[1] * r for f in fill], color=c, label=fr"traction limit, $\mu$ = {mu}")
        ax[k].set_title(title, fontsize=9); ax[k].set_xlabel("robot mass with liquid [kg]"); ax[k].grid(alpha=0.3)
    ax[0].set_ylabel("rear-axle torque [N m]"); ax[0].legend(fontsize=7)
    savefig(fig, "torque")

fig_fbd(); fig_ackermann(); fig_torque()

# ============================================================================ DOCUMENT (formal report)
ST = dict(
    title=ParagraphStyle("t", fontName="BodyB", fontSize=15, leading=19, alignment=TA_CENTER, spaceAfter=3),
    sub=ParagraphStyle("s", fontName="BodyI", fontSize=9, leading=12, alignment=TA_CENTER, spaceAfter=8, textColor=colors.HexColor("#444")),
    h1=ParagraphStyle("h1", fontName="BodyB", fontSize=11.5, leading=14.5, spaceBefore=8, spaceAfter=3, textColor=colors.HexColor("#1b3a5c")),
    h2=ParagraphStyle("h2", fontName="BodyB", fontSize=9.8, leading=12.5, spaceBefore=5, spaceAfter=2, textColor=colors.HexColor("#1b3a5c")),
    p=ParagraphStyle("p", fontName="Body", fontSize=9, leading=12.2, alignment=TA_JUSTIFY, spaceAfter=3),
    cap=ParagraphStyle("c", fontName="BodyI", fontSize=7.8, leading=10, alignment=TA_CENTER, spaceAfter=5),
    tcap=ParagraphStyle("tc", fontName="Body", fontSize=8.2, leading=10.5, spaceBefore=4, spaceAfter=2),
    tab=ParagraphStyle("tb", fontName="Body", fontSize=7.8, leading=9.6),
    tabb=ParagraphStyle("tbb", fontName="BodyB", fontSize=7.8, leading=9.6))
ST["li"] = ParagraphStyle("li", parent=ST["p"], leftIndent=10, firstLineIndent=-8, spaceAfter=1.5)
ST["abs"] = ParagraphStyle("ab", parent=ST["p"], leftIndent=14, rightIndent=14, fontSize=8.7, leading=11.6)
story = []; EQN = [0]; TAB = [0]; FIGN = [0]
h1 = lambda t: story.append(Paragraph(t, ST["h1"]))
h2 = lambda t: story.append(Paragraph(t, ST["h2"]))
para = lambda t: story.append(Paragraph(t, ST["p"]))


def bullets(items):
    for k, t in enumerate(items, 1): story.append(Paragraph(f"{k}. {t}", ST["li"]))


def eq(tex):
    EQN[0] += 1; n = EQN[0]
    f = plt.figure(figsize=(0.01, 0.01)); f.text(0, 0, f"${tex}$", fontsize=11)
    p = os.path.join(BUILD, f"drv_eq{n:02d}.png"); f.savefig(p, dpi=300, bbox_inches="tight", pad_inches=0.03, transparent=True); plt.close(f)
    w, h = PILImage.open(p).size; W, H = w / 300 * 72, h / 300 * 72; sc = min(1.0, 150 * mm / W)
    t = Table([[Image(p, W * sc, H * sc), Paragraph(f"({n})", ST["p"])]], colWidths=[158 * mm, 12 * mm])
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "MIDDLE"), ("ALIGN", (0, 0), (0, 0), "CENTER"), ("ALIGN", (1, 0), (1, 0), "RIGHT")]))
    story.append(t)


def tcap(text):
    TAB[0] += 1; story.append(Paragraph(f"<b>Table {TAB[0]}.</b> {text}", ST["tcap"]))


def table(rows, widths, hl=()):
    data = [[Paragraph(str(c), ST["tabb"] if i == 0 else ST["tab"]) for c in row] for i, row in enumerate(rows)]
    t = Table(data, colWidths=[x * mm for x in widths], repeatRows=1)
    style = [("GRID", (0, 0), (-1, -1), 0.3, colors.HexColor("#999")), ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e3ebf4")),
             ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2)]
    style += [("BACKGROUND", (0, r), (-1, r), colors.HexColor("#fdf1e3")) for r in hl]
    t.setStyle(TableStyle(style)); story.append(t); story.append(Spacer(1, 4))


def fig(path, width, text):
    FIGN[0] += 1; w, h = PILImage.open(path).size
    story.append(KeepTogether([Image(path, width * mm, width * mm * h / w), Paragraph(f"<b>Figure {FIGN[0]}.</b> {text}", ST["cap"])]))


SF = lambda n: os.path.join(SFIG, n)
r_ = lambda k: SRES[k]


def thr(fill):
    ok = None
    for mu in [round(0.40 - 0.02 * k, 2) for k in range(16)]:
        if not SRES[f"T4_fill{fill}_mu{mu:.2f}"]["climbs"]: break
        ok = mu
    return ok


steer_pct = 100 * 2 * M_steer / (176 * 0.30) / 0.52
t9 = lambda f, mu: SRES[f"T9_fill{f}_mu{mu}"]

# ---------------------------------------------------------------- title, abstract, nomenclature
story.append(Paragraph("Mathematical Model, Drive Sizing and Simulation-Based Validation of the Greenhouse Robot Mobile Base", ST["title"]))
story.append(Paragraph("Graduation project — greenhouse leaf-pruning robot · Technical report · November 2026", ST["sub"]))
story.append(Paragraph(
    "<b>Abstract.</b> This report models the Ackermann-steered mobile base of the greenhouse robot, sizes its rear drive (one DC motor, "
    "open differential, 2:1 final drive) and validates the model by multibody simulation. A quasi-static force model, following Atwa et "
    "al. [1], gives the axle loads, the required torque and power, the friction needed for traction, the steering torque and the "
    f"tipping limits. The drive must provide {SREQ['T_rated_min']:.2f} N·m continuously and {SREQ['T_peak']:.2f} N·m at the ramp start at "
    f"{SREQ['rpm_min']:.1f} rpm; the SG775125000-60K geared motor (RAM Electronics) was selected. In Gazebo, 86 runs tested every "
    "prediction that the simulation computes independently (wheel loads, start-up torque, traction thresholds, motion, drawbar pull, "
    "differential behaviour); 42 of 43 quantitative comparisons are within 4.9 % and one lies at the 10 % limit. The selected motor holds "
    f"0.2 m/s in all cases but operates at {SCHK['cont_pct_rated']:.0f} % of its rated torque in full-tank cruise. The decisive "
    "remaining uncertainty is the rolling resistance of the greenhouse soil, which two terramechanics models place between 0.05 and "
    "0.18; a field measurement is specified.", ST["abs"]))

h1("Nomenclature")
table([["Symbol", "Meaning", "Unit", "Symbol", "Meaning", "Unit"],
       ["M", "robot mass", "kg", "C<sub>rr</sub>", "rolling resistance coefficient", "–"],
       ["X, H", "CoM ahead of the rear axle, CoM height", "m", "μ", "tyre–soil friction coefficient", "–"],
       ["L, T, r", "wheelbase, track width, wheel radius", "m", "n, η", "final-drive ratio, drivetrain efficiency", "–"],
       ["N<sub>f</sub>, N<sub>r</sub>", "front / rear axle normal force", "N", "T<sub>d</sub>, T<sub>m</sub>", "axle torque, motor torque", "N·m"],
       ["θ, a", "slope angle, acceleration", "°, m/s²", "T<sub>s</sub>, ω<sub>0</sub>", "motor stall torque, no-load speed", "N·m, rad/s"],
       ["V", "travel speed", "m/s", "DP", "drawbar pull", "N"],
       ["δ<sub>i</sub>, δ<sub>o</sub>, R", "inner / outer steering angle, turning radius", "°, m", "s", "travel reduction (slip ratio)", "–"]],
      [16, 52, 14, 16, 54, 18])

# ---------------------------------------------------------------- 1
h1("1. Introduction")
h2("1.1 Objective")
para("To establish the force model of the mobile base, to size its drive and steering actuators, and to validate the model by "
     "simulation so that the motor can be purchased with known margins and known uncertainties.")
h2("1.2 Scope and constraints")
bullets(["The base is driven by one DC motor through an open differential with a 2:1 final drive (wheels at half the motor speed); "
         "steering is by one NEMA 17 stepper through a linkage. The arm and its actuators are treated in a separate report.",
         "The mechanical design follows the CAD; the simulation model contains only parts present in the CAD.",
         "Motors are restricted to Egyptian suppliers."])
h2("1.3 Method")
bullets(["Formulate the quasi-static force model (Section 4) and derive the actuator requirements (Section 5).",
         "Select the drive motor from a supplier survey (Section 6).",
         "Test every prediction that the simulation computes independently, with pass rules fixed before the runs (Section 7).",
         "State the remaining uncertainties and the field tests that resolve them (Sections 8 and 9)."])

# ---------------------------------------------------------------- 2
h1("2. System Description")
tcap("Vehicle parameters.")
table([["Parameter", "Value", "Source"],
       ["Mass, empty / four tanks full", f"{M_e:.1f} / {M_f:.1f} kg", "part estimate calibrated to the project data sheet"],
       ["CoM ahead of the rear axle X, height H (empty / full)", f"{X_e*1e3:.0f} / {X_f*1e3:.0f} mm; {H_e*1e3:.0f} / {H_f*1e3:.0f} mm", "URDF from the CAD"],
       ["Wheelbase L, track T, wheel radius r", f"{L*1e3:.0f} mm, {T*1e3:.0f} mm, {r*1e3:.0f} mm", "CAD"],
       ["Tank volume", f"4 × {V_tank:.2f} L", "assumed (CAD shows one tank)"],
       ["Rear drive", "one DC motor → open bevel differential, n = 2", "student specification"],
       ["Steering", "NEMA 17 17HS8401 (0.52 N·m) → belt 2:1 → M8 screw → bell-crank (overall 176:1, η 0.30)", "motor: student; linkage ratio: proposal"]],
      [62, 66, 42])
fig(FIG["fbd"], 112, "Free-body diagram (side view): weight at the CoM, axle normal forces and the traction force on the driven rear wheels.")

# ---------------------------------------------------------------- 3
h1("3. Requirements and Assumptions")
tcap("Operating requirements.")
table([["Requirement", "Value", "Source"],
       ["Travel speed V", f"{v} m/s", "project data sheet"],
       ["Start-up acceleration a", f"{a} m/s² (0 → 0.2 m/s in 0.5 s)", "reference paper [1]"],
       ["Maximum slope θ", f"{theta_max:.0f}°, a short ramp crossed in a few seconds", "student"],
       ["Row length and time", "24.16 m in 120.8 s", "greenhouse layout"],
       ["Steering", f"±{delta_max:.0f}° inner wheel; no U-turns", "student"]], [52, 70, 48])
tcap("Environmental and model parameters.")
table([["Parameter", "Value", "Status"],
       ["Tyre–soil friction μ", "0.3 – 0.5", "literature [1]"],
       ["Rolling resistance C<sub>rr</sub>", f"{C_rr}", "<b>assumed</b>; to be measured (Section 9)"],
       ["Drivetrain efficiency η", f"{eta}", "assumed"],
       ["Tyre contact stiffness, damping (simulation)", "500 kN/m, 3 kN·s/m", "Yoo et al., as used in [1]"]], [62, 50, 58])
tcap("Sizing criteria.")
table([["Quantity", "Criterion"],
       ["Continuous motor torque", "≤ rated torque (continuous load = full-tank flat cruise, since the slope is a short ramp)"],
       ["Peak motor torque", "≤ 80 % of stall torque"],
       ["Motor speed", f"≥ {SREQ['rpm_min']:.1f} rpm at the continuous load (0.2 m/s)"],
       ["Steering stepper", "≤ 50 % of holding / pull-out torque (open loop)"]], [52, 118])

# ---------------------------------------------------------------- 4
h1("4. Mathematical Model")
para("Assumptions: straight motion with no lateral forces; point contact at each wheel; identical wheels; CoM on the centre line, so "
     "left and right wheels carry equal load; rigid tank liquid.")
h2("4.1 Axle loads")
para("Moments about the rear contact point on a slope θ while accelerating at a give the front and rear axle loads:")
eq(r"N_f=\frac{M\,[\,g X\cos\theta-(g\sin\theta+a)\,H\,]}{L},\qquad N_r=M g\cos\theta-N_f,\qquad N_{r1}=N_{r2}=\frac{N_r}{2}")
h2("4.2 Required driving torque and power")
eq(r"T_d=(M g\sin\theta+C_{rr}M g\cos\theta+M a)\,r,\qquad T_m=\frac{T_d}{n\,\eta},\qquad \omega_m=\frac{n\,V}{r},\qquad P_m=T_m\,\omega_m")
h2("4.3 Traction limit and drawbar pull")
para("The rear wheels can transmit the drive torque while the friction they need stays below μ. Two forms are used: the <i>design</i> "
     "form charges all rolling resistance to grip (safe on deformable soil); the <i>traction-only</i> form treats the driven wheels' own "
     "rolling resistance as an internal moment, as the simulation does. With a rearward drawbar pull DP at hitch height h:")
eq(r"\mu_{design}=\frac{T_d/r}{N_r},\quad \mu_{traction}=\frac{M g\sin\theta+M a+C_{rr}N_f}{N_r},\quad DP_{max}=\frac{M g\,[\mu(L-X)-C_{rr}X]}{L-(\mu+C_{rr})\,h}")
h2("4.4 Drive motor")
para("A DC geared motor follows a straight torque–speed line; its current follows from the torque constant k<sub>t</sub>, obtained from "
     "the no-load and rated points:")
eq(r"T_m\leq T_s\left(1-\frac{\omega_m}{\omega_0}\right),\qquad I=I_0+\frac{T_m}{k_t},\qquad k_t=\frac{T_{rated}}{I_{rated}-I_0}")
h2("4.5 Effect of the tank liquid")
eq(r"X=\frac{M_e X_e+m_{liq}\,x_{liq}}{M_e+m_{liq}},\qquad H=\frac{M_e H_e+m_{liq}\,h_{liq}}{M_e+m_{liq}}")
h2("4.6 Steering")
para("Ackermann geometry with kingpin spacing w, the condition for no lateral sliding, and the standing steering torque per wheel "
     "with tyre width b and scrub radius e:")
eq(r"\cot\delta_o-\cot\delta_i=\frac{w}{L},\qquad v\leq\sqrt{\mu\,g\,R},\qquad M_s=\mu\,N_{fi}\sqrt{\frac{b^2}{8}+e^2}")
h2("4.7 Stability")
eq(r"\theta_{back}<\arctan\frac{X}{H},\qquad \theta_{front}<\arctan\frac{L-X}{H},\qquad \psi_{side}<\arctan\frac{T/2}{H}")

# ---------------------------------------------------------------- 5
h1("5. Analytical Results")
h2("5.1 Drive requirements")
tcap("Drive requirements per load case (n = 2, η = 0.85, C<sub>rr</sub> = 0.10).")
rows = [["Load case", "T<sub>d</sub> [N·m]", "T<sub>m</sub> [N·m]", "P<sub>m</sub> [W]", "N<sub>r</sub> [N]", "μ design / traction-only"]]
for name, fill_, th_, a_ in SM.CASES:
    mu_ = SM.mu_needed(fill_, th_, a_)
    rows.append([name, f"{SM.axle_torque(fill_, th_, a_):.2f}", f"{SM.motor_torque(fill_, th_, a_):.2f}", f"{SM.motor_torque(fill_, th_, a_) * SM.motor_speed():.1f}",
                 f"{SM.axle_loads(fill_, th_, a_)[1]:.0f}", f"{mu_['design']:.2f} / {mu_['traction_only']:.2f}"])
table(rows, [46, 22, 22, 20, 20, 40], hl=(5, 8))
para(f"Requirements (Table 4): rated torque ≥ {SREQ['T_rated_min']:.2f} N·m (full-tank flat cruise), stall torque ≥ {SREQ['T_stall_min']:.1f} N·m "
     f"(ramp start {SREQ['T_peak']:.2f} N·m), speed ≥ {SREQ['rpm_min']:.1f} rpm, output ≥ {SREQ['P_cont']:.1f} W continuous and "
     f"{SREQ['P_ramp']:.1f} W on the ramp. The empty robot is the critical traction case: it needs μ ≥ {SM.mu_needed(0,5,0.4)['design']:.2f} "
     "(design form) to start on the ramp.")
fig(SF("F1_required_torque.png"), 85, "Required motor torque versus slope for 0, 50 and 100 % tank fill, steady (solid) and accelerating (dashed); markers: simulation (Section 7).")
h2("5.2 Steering and stability")
tcap("Steering and stability results.")
table([["Quantity", "Result", "Assessment"],
       ["Outer steering angle at δ<sub>i</sub> = 20°; turning radius", f"{d_o:.1f}°; R = {R_turn:.2f} m", "—"],
       ["Speed limit for lateral sliding (μ = 0.3)", f"{v_slide:.1f} m/s", f"≫ {v} m/s: no sliding"],
       ["Standing steering torque, both wheels (μ = 0.5)", f"{2*M_steer:.1f} N·m", f"stepper at ≈ {steer_pct:.0f} % of holding torque"],
       ["Tipping angle backward / forward / sideways", f"{tip_back:.1f}° / {tip_fwd:.1f}° / {tip_side:.1f}°", f"≥ {min(tip_back, tip_fwd, tip_side)/theta_max:.1f} × the 5° slope: stable"]],
      [70, 46, 54])
fig(FIG["ackermann"], 52, "Ackermann steering geometry: both front wheels point at the turning centre on the rear-axle line.")
h2("5.3 Rolling resistance: independent estimates")
para("Because C<sub>rr</sub> governs the continuous drive load, it was estimated with two terramechanics models: the Brixius equations "
     "[3] (motion resistance at zero slip, 1/B<sub>n</sub> + 0.04, as a function of the soil cone index) and Bekker's rigid-wheel compaction "
     "resistance [4] with published soil constants [5].")
tcap("Rolling resistance of the robot.")
table([["Model", "Empty", "Full tanks"],
       ["Brixius, cone index 300 kPa (soft)", f"{TM.robot_crr_brixius(0, 300e3):.3f}", f"{TM.robot_crr_brixius(1, 300e3):.3f}"],
       ["Brixius, cone index 1500 kPa (firm)", f"{TM.robot_crr_brixius(0, 1500e3):.3f}", f"{TM.robot_crr_brixius(1, 1500e3):.3f}"]] +
      [[f"Bekker, {s_}", f"{TM.robot_crr_bekker(0, s_):.3f}", f"{TM.robot_crr_bekker(1, s_):.3f}"] for s_ in TM.BEKKER_SOILS] +
      [["Value assumed in this report", "0.100", "0.100"]], [90, 40, 40], hl=(5,))
para("The assumed 0.10 lies inside the range of the two models (0.05–0.18). Both models are outside their calibrated range for a "
     "0.206 m wheel; the value must be measured (Section 9).")

# ---------------------------------------------------------------- 6
h1("6. Drive Motor Selection")
para("A survey of six Egyptian suppliers (11 November 2026) found no motor in stock meeting the requirements; two RAM Electronics "
     "geared motors meet them. The student selected the lower-cost SG775125000-60K.")
tcap("Candidate drive motors.")
table([["Motor", "No-load", "Rated", "Stall", "Price, availability", "Assessment"],
       ["SG775125000-60K (775 + spur gearbox)", "83 rpm, 0.5 A", "2.79 N·m at 63 rpm, 4 A", f"{SMOT['T_stall']} N·m (estimate), 14 A", "1,950 EGP, to be ordered", "<b>selected</b>; marginal continuous rating"],
       ["PG45775126500-71.2K (planetary)", "100 rpm, < 2 A", "5.2 N·m at 83 rpm, < 8 A", "not published", "2,950 EGP, to be ordered", "comfortable margin (55 %)"],
       ["32GP-31ZY, 30 rpm", "30 rpm", "3.34 N·m", "12.2 N·m", "1,250 EGP, in stock", "too slow at n = 2 (≈ 0.12 m/s)"],
       ["36GP-555, 118 rpm", "118 rpm", "1.08 N·m", "3.63 N·m", "1,500 EGP, in stock", "too weak (38 % of required)"]], [36, 20, 30, 28, 28, 28])
tcap("Check of the selected motor against the criteria of Table 4.")
table([["Criterion", "SG775125000-60K", "Result"],
       ["Continuous torque, full tanks, flat", f"{SCHK['cont_pct_rated']:.0f} % of rated ({SCHK['cont_pct_rated_empty']:.0f} % empty)", "<b>marginal (+2 %)</b>"],
       ["Peak torque, full tanks, ramp start", f"{SCHK['peak_pct_stall']:.0f} % of estimated stall", "meets criterion"],
       ["Speed at load, full tanks: flat / ramp", f"{SCHK['rpm_flat_full']:.0f} / {SCHK['rpm_ramp_full']:.0f} rpm", "meets criterion (≥ 37.1 rpm)"],
       ["Current, full tanks: flat / ramp / start", f"{SCHK['I_flat_full']:.1f} / {SCHK['I_ramp_full']:.1f} / {SCHK['I_peak']:.1f} A", "driver ≥ 15 A, current limit ≈ 10 A"],
       ["2:1 bevel gears and differential (ISO 10300, at motor stall)", f"S<sub>F</sub> = {SGEAR['final']['S_F 42CrMo4 QT']:.2f} / {SGEAR['spider']['S_F 42CrMo4 QT']:.2f}", "meets criterion (≥ 1.4)"]],
      [70, 56, 44], hl=(1,))
para("The stall torque of the SG775 is not published; it is estimated from the supplier's currents as k<sub>t</sub>(I<sub>stall</sub> − I<sub>0</sub>) "
     f"= {SMOT['k_t']:.3f} × 13.5 = {SMOT['T_stall']} N·m.")
fig(SF("F2_motor_map.png"), 82, "SG775 torque–speed line (grey: range of the stall-torque estimate) with the required (×, bars) and simulated (markers) operating points.")

# ---------------------------------------------------------------- 7
h1("7. Simulation-Based Validation")
h2("7.1 Method")
para("The URDF generated from the CAD was simulated in Gazebo 11 (ODE, 1 ms step) under ROS 2 Humble. The rear wheels are torque-driven "
     "through one speed loop, an equal torque split (open differential) and the motor's torque–speed line; rolling resistance is applied "
     "as a wheel-joint friction torque C<sub>rr</sub>N<sub>i</sub>r; the slope is produced by tilting gravity. Before the runs, every "
     "prediction was classified as <i>independent</i> (computed by the simulation from dynamics and contact) or <i>by construction</i> (an "
     "input, e.g. the flat-ground torque, which follows from C<sub>rr</sub>), and the pass rule was fixed at ±10 % for independent "
     "quantities and ±0.02 for friction thresholds. 86 runs were performed; the complete comparison is given in Appendix A.")
h2("7.2 Results")
tcap("Summary of the independent comparisons.")
table([["Test", "Model", "Simulation", "Result"],
       ["T1/T2 axle loads, static, slope and start (8 cases)", "Eq. 1", "within 0.2 %", "pass"],
       ["T3 start-up torque at the measured acceleration (4 cases)", "Eq. 2", "+1.9 to +3.1 %", "pass"],
       ["T4 lowest μ to start on 5°, empty / full", f"{SM.mu_needed(0,5,0.4)['traction_only']:.2f} / {SM.mu_needed(1,5,0.4)['traction_only']:.2f}", f"{thr(0):.2f} / {thr(1):.2f}", "pass (within 0.02)"],
       ["T5 row of 24.16 m at 2V/d = 111.25 °/s, empty / full", "24.11 m", f"{r_('T5_fill0_mu0.4')['distance']:.2f} / {r_('T5_fill1_mu0.4')['distance']:.2f} m", "pass"],
       ["T6 constant rated torque: end speed, distance", "0.360 m/s, 22.03 m", f"{r_('T6_fill0_mu0.5')['v_end']:.3f} m/s, {r_('T6_fill0_mu0.5')['distance']:.1f} m", "pass"],
       ["T7 SG775 speed: flat and 5° ramp, empty and full", "0.200 m/s", "0.200 m/s", "pass"],
       ["T8 one rear tyre at μ 0.10 / 0.15 on the ramp", "stuck / climbs", "stuck / climbs", "pass"],
       ["T9 drawbar-pull limit, μ 0.3–0.5 (6 cases)", "Eq. 3", f"within 4.1 %", "pass"],
       ["T9 drawbar load transfer dN<sub>r</sub>/dDP (6 cases)", "0.264", "0.238 – 0.267", "5 pass, 1 at −10.0 %"],
       ["C1–C3 time step, repeatability, contact stiffness", "—", "≤ 1.6 % change", "pass"]], [72, 30, 40, 28], hl=(9,))
fig(SF("F9_normal_forces_parity.png"), 70, "Axle normal forces, simulation versus Eq. 1; grey band ±10 %.")
fig(SF("F8_distance_vs_mu.png"), 80, "Distance climbed in 10 s from rest on the 5° ramp versus friction; dashed: traction-only threshold, dotted: design threshold.")
fig(SF("F3_E1_displacement_speed.png"), 160, "Test T5 (constant wheel speed for 120.8 s, SG775): displacement and speed, empty and full tanks.")
fig(SF("F6_E2_constant_torque.png"), 160, "Test T6 (constant rated motor torque): displacement and speed for μ = 0.5, 0.4 and 0.3, with the model.")
fig(SF("F13_drawbar_pull_coulomb.png"), 160, "Test T9: drawbar pull versus travel reduction (left) and rear axle load versus drawbar pull (right).")
fig(SF("F10_unequal_grip.png"), 160, "Test T8: wheel and robot speeds on the 5° ramp with the left rear tyre at μ = 0.15 (a) and 0.10 (b).")
para("The force model is confirmed wherever the simulation computes independently. The start-up torque is 2–3 % above Eq. 2 because "
     "the wheels' rotational inertia is not included in the model. The simulated traction thresholds lie between the values for a "
     "start with and without acceleration: near the threshold the robot slips briefly and then climbs with a reduced acceleration. "
     "Test T8 shows that with an open differential one wheel on low grip limits the whole drive, independent of motor size.")

# ---------------------------------------------------------------- 8
h1("8. Limitations")
bullets(["Rolling resistance and tyre–soil friction are inputs; the simulation cannot predict them (Section 5.3).",
         "The slope is produced by tilting gravity; the transition at the foot of a real ramp is not simulated.",
         "Gazebo uses one friction coefficient per contact and a stick/slide (Coulomb) model; real tyres develop traction through slip.",
         "Rolling resistance modelled as joint friction also acts as a brake at standstill and does not consume grip, so simulated thresholds are of the traction-only form.",
         "The motor is a straight torque–speed line at 12 V, without heating or cable voltage drop; its stall torque is estimated.",
         "Dragging the 25 m supply cable (≈ 17 N, not modelled) would add ≈ 1.0 N·m at the motor, raising the full-tank cruise load to ≈ 139 % of rated."])

# ---------------------------------------------------------------- 9
h1("9. Field and Bench Validation Plan")
tcap("Tests on the physical robot and acceptance criteria.")
table([["Test", "Procedure", "Prediction", "Acceptance criterion"],
       ["F1 Rolling resistance", "tow the unpowered robot slowly with a spring scale on the greenhouse soil, empty and full, dry and wet", "assumed 0.10; estimates 0.05–0.18",
        "C<sub>rr</sub> ≤ 0.098 keeps the SG775 within its rating; otherwise use the PG45"],
       ["F2 Motor stall", "lock the output shaft at 12 V; measure torque (lever and scale) and current", f"≈ {SMOT['T_stall']} N·m, 14 A", f"T<sub>s</sub> ≥ {SREQ['T_stall_min']:.1f} N·m"],
       ["F3 Row run, full tanks", "drive 24.16 m at 0.2 m/s; log time, current and motor case temperature", f"120.8 s; ≈ {SCHK['I_flat_full']:.1f} A", "time within 1 %; current ≤ 4 A; temperature within the manufacturer's limit"],
       ["F4 Ramp start, full tanks", "stop and restart on the 5° ramp; log current and speed", f"0.2 m/s; peak ≈ {SCHK['I_peak']:.0f} A", "climbs without slip; current within the driver limit"],
       ["F5 Drawbar pull", "drive against a scale tied to a fixed post; increase the load; compute slip from encoder and distance",
        f"limit ≈ {t9(0,0.4)['dp_max']:.0f} / {t9(1,0.4)['dp_max']:.0f} N at μ 0.4", "measured curve replaces μ in the model"],
       ["F6 Soil strength", "hand penetrometer, 0–150 mm", "600 kPa assumed", "locates the soil in Table 7"],
       ["F7 Unequal grip", "start on the ramp with one rear wheel on wetted soil", "μ 0.10: stuck; μ 0.15: climbs", "decision on a limited-slip differential"]],
      [26, 64, 36, 44])

# ---------------------------------------------------------------- 10
h1("10. Conclusions")
bullets([f"The drive requires {SREQ['T_rated_min']:.2f} N·m continuously and {SREQ['T_peak']:.2f} N·m at the ramp start at {SREQ['rpm_min']:.1f} rpm "
         "(n = 2, η = 0.85, C<sub>rr</sub> = 0.10).",
         "The force model is confirmed by the simulation within 4.9 % in 42 of 43 independent comparisons; one load-transfer slope lies at the 10 % limit.",
         f"The SG775125000-60K holds 0.2 m/s in all simulated cases, including full tanks on the ramp, but runs at {SCHK['cont_pct_rated']:.0f} % of its "
         "rated torque in full-tank cruise. The PG45775126500-71.2K is the fallback with ample margin.",
         f"Traction, not motor torque, limits the ramp: the empty robot needs μ ≥ {SM.mu_needed(0,5,0.4)['design']:.2f} (design form), and one wheel on low "
         "grip stops the robot because of the open differential.",
         "Steering torque, turning and tipping have large margins.",
         "Rolling resistance is the decisive unknown; the field tests of Section 9 must be completed before the motor is purchased."])

h1("References")
for k, ref in enumerate([
        "W. Atwa, Z. Ismail, M. Egela, M. G. Alkalla, “Teleoperated Mobile Robot for Pesticide Spraying and Greenhouse Navigation: Numerical Analysis,” <i>Mansoura Engineering Journal</i>, 2026, doi:10.58491/2735-4202.3519.",
        "J. Y. Wong, <i>Theory of Ground Vehicles</i>, 4th ed., Wiley, 2008.",
        "W. W. Brixius, “Traction prediction equations for bias ply tires,” ASAE Paper 871622, 1987; ASABE Standard D497.",
        "M. G. Bekker, <i>Introduction to Terrain-Vehicle Systems</i>, University of Michigan Press, 1969.",
        "NASA TM-20250006958, <i>An Overview of Tire–Ground Contact Modeling Approaches</i> (Bekker–Wong soil constants).",
        "ISO 10300-3, Calculation of load capacity of bevel gears — tooth root strength.",
        "W. L. Oberkampf and C. J. Roy, <i>Verification and Validation in Scientific Computing</i>, Cambridge University Press, 2010.",
        "Supplier data: ram-e-shop.com, makerselectronics.com (read 11 November 2026)."], 1):
    story.append(Paragraph(f"[{k}] {ref}", ST["li"]))

# ---------------------------------------------------------------- Appendix A
story.append(CondPageBreak(80 * mm)); h1("Appendix A. Complete Comparison of Model and Simulation")
para("Generated from the simulation results (ros2_ws/sim_results/single_motor/results_table.md). Evidence classes: <i>independent</i> "
     "(computed by the simulation), <i>by construction</i> (follows from an input), <i>calibrated</i> (the slip model was fitted to Brixius), "
     "<i>analytical</i>, <i>numerical</i>.")
_md = [l for l in open(os.path.join(SIM, "single_motor", "results_table.md")).read().splitlines() if l.startswith("|") and not l.startswith("|---")]
_rows = [[c.strip() for c in l.strip("|").split("|")] for l in _md]
tcap("All comparisons.")
table(_rows, [10, 62, 26, 26, 16, 18, 12])


def on_page(c, d):
    c.saveState(); c.setFont("Body", 7.5); c.setFillColor(colors.HexColor("#666"))
    c.drawString(20 * mm, 10 * mm, "Mobile base: model, drive sizing and validation"); c.drawRightString(190 * mm, 10 * mm, str(d.page)); c.restoreState()
SimpleDocTemplate(OUT, pagesize=A4, leftMargin=20 * mm, rightMargin=20 * mm, topMargin=16 * mm, bottomMargin=16 * mm,
                  title="Mathematical Model, Drive Sizing and Simulation-Based Validation of the Greenhouse Robot Mobile Base").build(story, onFirstPage=on_page, onLaterPages=on_page)
print("wrote", OUT, "equations:", EQN[0])
print({k: round(v_, 2) for k, v_ in dict(Treq0=E["Treq0"], TreqE=E["Treq"], TreqF=F["Treq"], Tm=Tm_req, P=P_req, R=R_turn, mu_need=mu_need,
                                           vslide=v_slide, Ms=M_steer, tipb=tip_back, tipf=tip_fwd, tips=tip_side, Tlift=T_lift).items()},
      {mu: round(E["cap"][mu], 2) for mu in mus}, {mu: round(F["cap"][mu], 2) for mu in mus})
