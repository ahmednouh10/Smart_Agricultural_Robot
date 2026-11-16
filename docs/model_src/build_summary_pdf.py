#!/usr/bin/env python3
"""Builds docs/Mathematical_Model.pdf: the CONCISE model and validation summary of the greenhouse robot's drive.
Only the results that matter for building and physically validating the robot. Every number comes from the model
(ros2_ws/tools/single_motor_model.py, traction_model.py) or the simulation results (ros2_ws/sim_results/single_motor).
The full 11-page version is docs/Mathematical_Model_full.pdf (build_model_pdf.py); the study is ros2_ws/VALIDATION.md.

Usage:  python3 -I build_summary_pdf.py
"""
import json
import math
import os
import sys
import warnings

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
from PIL import Image as PILImage                     # noqa: E402
from reportlab.lib import colors                      # noqa: E402
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY  # noqa: E402
from reportlab.lib.pagesizes import A4                # noqa: E402
from reportlab.lib.styles import ParagraphStyle       # noqa: E402
from reportlab.lib.units import mm                    # noqa: E402
from reportlab.pdfbase import pdfmetrics              # noqa: E402
from reportlab.pdfbase.pdfmetrics import registerFontFamily  # noqa: E402
from reportlab.pdfbase.ttfonts import TTFont          # noqa: E402
from reportlab.platypus import Image, KeepTogether, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle  # noqa: E402

warnings.filterwarnings("ignore")
HERE = os.path.dirname(os.path.abspath(__file__)); BUILD = os.path.join(HERE, "build"); os.makedirs(BUILD, exist_ok=True)
OUT = os.path.join(os.path.dirname(HERE), "Mathematical_Model.pdf")
WS = "/home/ahmednouh/Assem6_urdf/ros2_ws"; sys.path.insert(0, os.path.join(WS, "tools"))
import single_motor_model as SM                       # noqa: E402
import traction_model as TM                           # noqa: E402

SIM = os.path.join(WS, "sim_results", "single_motor"); FIG = os.path.join(SIM, "figures")
R = json.load(open(os.path.join(SIM, "results.json"))); G = json.load(open(os.path.join(SIM, "gear_check.json")))
M = SM.motor(); REQ = SM.requirements(); CHK = SM.motor_check(M); P = SM.P; g = SM.g

FD = "/usr/share/fonts/truetype/dejavu/"
for name, f in (("Body", "DejaVuSerif.ttf"), ("BodyB", "DejaVuSerif-Bold.ttf"), ("BodyI", "DejaVuSerif-Italic.ttf")):
    pdfmetrics.registerFont(TTFont(name, os.path.join(FD, f)))
registerFontFamily("Body", normal="Body", bold="BodyB", italic="BodyI", boldItalic="BodyB")
plt.rcParams.update({"mathtext.fontset": "dejavuserif", "font.family": "DejaVu Serif"})
ST = dict(
    title=ParagraphStyle("t", fontName="BodyB", fontSize=15, leading=19, alignment=TA_CENTER, spaceAfter=3),
    sub=ParagraphStyle("s", fontName="BodyI", fontSize=9, leading=12, alignment=TA_CENTER, spaceAfter=8, textColor=colors.HexColor("#444")),
    h1=ParagraphStyle("h1", fontName="BodyB", fontSize=11.5, leading=14.5, spaceBefore=8, spaceAfter=3, textColor=colors.HexColor("#1b3a5c")),
    p=ParagraphStyle("p", fontName="Body", fontSize=9, leading=12.2, alignment=TA_JUSTIFY, spaceAfter=3),
    cap=ParagraphStyle("c", fontName="BodyI", fontSize=7.8, leading=10, alignment=TA_CENTER, spaceAfter=5),
    tab=ParagraphStyle("tb", fontName="Body", fontSize=7.9, leading=9.8),
    tabb=ParagraphStyle("tbb", fontName="BodyB", fontSize=7.9, leading=9.8))
story = []; EQN = [0]
h1 = lambda t: story.append(Paragraph(t, ST["h1"]))
para = lambda t: story.append(Paragraph(t, ST["p"]))


def eq(tex):
    EQN[0] += 1; n = EQN[0]
    f = plt.figure(figsize=(0.01, 0.01)); f.text(0, 0, f"${tex}$", fontsize=11)
    pth = os.path.join(BUILD, f"sum_eq{n:02d}.png"); f.savefig(pth, dpi=300, bbox_inches="tight", pad_inches=0.03, transparent=True); plt.close(f)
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


def img(name, width):
    pth = os.path.join(FIG, name); w, h = PILImage.open(pth).size
    return Image(pth, width * mm, width * mm * h / w)


def figrow(items, cap):
    """Figures side by side with one caption."""
    cells = [img(n, w) for n, w in items]
    t = Table([cells], colWidths=[(w + 3) * mm for _, w in items]); t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "MIDDLE")]))
    story.append(KeepTogether([t, Paragraph(cap, ST["cap"])]))


# ---------------------------------------------------------------- numbers used in the text
E_, F_ = SM.case(0), SM.case(1)
mu_des = SM.mu_needed(0, 5.0, 0.4)["design"]
tip_back = math.degrees(math.atan(P["X_f"] / P["H_f"])); tip_fwd = math.degrees(math.atan((P["L"] - P["X_e"]) / P["H_e"]))
tip_side = math.degrees(math.atan((P["T"] / 2) / P["H_f"]))
Nf_e = SM.axle_loads(0)[0]; M_steer = 0.5 * Nf_e / 2 * math.sqrt(0.05 ** 2 / 8 + 0.079 ** 2); steer_pct = 100 * 2 * M_steer / (176 * 0.30) / 0.52
lam = math.atan(0.008 / (math.pi * 0.008)); phi = math.atan(0.15 / math.cos(math.radians(15)))
r_ = lambda k: R[k]


def thr(fill):
    ok = None
    for mu in [round(0.40 - 0.02 * k, 2) for k in range(16)]:
        if not R[f"T4_fill{fill}_mu{mu:.2f}"]["climbs"]: break
        ok = mu
    return ok


# ---------------------------------------------------------------- document
story.append(Paragraph("Greenhouse Robot Drive: Model and Validation Summary", ST["title"]))
story.append(Paragraph("One DC motor, open differential, 2:1 final drive. Concise version: key results and the physical tests "
                       "that remain. Full derivations: Mathematical_Model_full.pdf; full study: VALIDATION.md.", ST["sub"]))

h1("1. Inputs")
table([["Quantity", "Value", "Status"],
       ["Mass, empty / 4 full tanks", f"{P['M_e']:.1f} / {P['M_f']:.1f} kg", "estimated, calibrated to the spreadsheet"],
       ["CoM ahead of rear axle X, height H", f"{P['X_e']*1e3:.0f} / {P['X_f']*1e3:.0f} mm; {P['H_e']*1e3:.0f} / {P['H_f']*1e3:.0f} mm", "URDF (empty / full)"],
       ["Wheelbase L, track, wheel radius r", f"{P['L']} m, {P['T']} m, {P['r']} m", "CAD"],
       ["Final drive n, efficiency η", f"{P['n']:.0f}:1, {P['eta']}", "n: student; η: assumed"],
       ["Speed, start acceleration, ramp", f"{P['V']} m/s, {P['a']} m/s², 5° (short ramp)", "student"],
       ["Rolling resistance C<sub>rr</sub>", f"{P['C_rr']}", "<b>assumed — the decisive unknown</b>"],
       ["Tyre–soil friction μ", "0.3 – 0.5", "literature (reference paper)"]], [62, 60, 48], hl=(6,))

h1("2. Model")
para("Axle loads on a slope θ while accelerating at a, the axle torque the motor must supply (gravity, rolling resistance, inertia), "
     "the motor torque and speed through the final drive, and the DC motor line:")
eq(r"N_f=\frac{M[gX\cos\theta-(g\sin\theta+a)H]}{L},\quad N_r=Mg\cos\theta-N_f,\quad "
   r"T_d=(Mg\sin\theta+C_{rr}Mg\cos\theta+Ma)\,r")
eq(r"T_m=\frac{T_d}{n\,\eta},\quad \omega_m=\frac{n\,V}{r},\quad T_m\leq T_s\left(1-\frac{\omega_m}{\omega_0}\right),\quad I=I_0+\frac{T_m}{k_t}")
para("Traction: the rear wheels drive as long as the friction they need is below μ. With a rearward drawbar pull DP at hitch height h, "
     "the largest pull before the tyres slide is:")
eq(r"\mu_{min}=\frac{T_d/r}{N_r}\ \ (\mathrm{design}),\qquad DP_{max}=\frac{Mg\,[\mu(L-X)-C_{rr}X]}{L-(\mu+C_{rr})\,h}")

h1("3. Requirements and motor")
table([["Load case (Eq. 1–2)", "Motor torque", "Motor power", "Traction needs μ ≥ (design)"],
       ["full tanks, flat cruise (continuous)", f"{SM.motor_torque(1):.2f} N m", f"{REQ['P_cont']:.1f} W", f"{SM.mu_needed(1)['design']:.2f}"],
       ["full tanks, 5° climb (short)", f"{SM.motor_torque(1, 5):.2f} N m", f"{REQ['P_ramp']:.1f} W", f"{SM.mu_needed(1, 5)['design']:.2f}"],
       ["full tanks, 5° start, a = 0.4 (peak)", f"{REQ['T_peak']:.2f} N m", "—", f"{SM.mu_needed(1, 5, 0.4)['design']:.2f}"],
       ["empty, 5° start (worst traction)", f"{SM.motor_torque(0, 5, 0.4):.2f} N m", "—", f"{mu_des:.2f}"]], [62, 32, 30, 46])
para(f"<b>Requirements:</b> rated torque ≥ {REQ['T_rated_min']:.2f} N m at ≥ {REQ['rpm_min']:.1f} rpm, stall ≥ {REQ['T_stall_min']:.1f} N m "
     f"(peak ≤ 80 % of stall), ≥ {REQ['P_cont']:.0f} W continuous. No motor in stock in six Egyptian stores met them; the selected motor is the "
     f"<b>SG775125000-60K</b> (RAM Electronics, 1,950 EGP; 83 rpm, 2.79 N m rated at 4 A, 14 A stall; stall torque estimated "
     f"{M['T_stall']} N m). The PG45775126500-71.2K (2,950 EGP, 5.2 N m rated) is the fallback.")
table([["Check", "SG775", "Rule", "Result"],
       ["continuous torque, full tanks, flat", f"{CHK['cont_pct_rated']:.0f} % of rated", "≤ 100 %", "<b>marginal (+2 %)</b>"],
       ["peak torque, full tanks, 5° start", f"{CHK['peak_pct_stall']:.0f} % of stall (estimate)", "≤ 80 %", "pass"],
       ["speed on motor line, full: flat / ramp", f"{CHK['rpm_flat_full']:.0f} / {CHK['rpm_ramp_full']:.0f} rpm", "≥ 37.1 rpm", "pass"],
       ["current, full: flat / ramp / start", f"{CHK['I_flat_full']:.1f} / {CHK['I_ramp_full']:.1f} / {CHK['I_peak']:.1f} A", "driver ≥ 15 A", "pass"],
       ["2:1 bevel gears + differential (ISO 10300)", f"S<sub>F</sub> {G['final']['S_F 42CrMo4 QT']:.1f} / {G['spider']['S_F 42CrMo4 QT']:.1f}", "≥ 1.4", "pass at stall torque"]],
      [62, 44, 26, 38], hl=(1,))

h1("4. Validation in Gazebo (86 runs)")
para("The URDF from the CAD (no added parts) was simulated in Gazebo 11 with the motor's torque–speed line, an open-differential torque "
     "split and soil contact k = 500 kN/m, c = 3 kN s/m. Only quantities Gazebo computes itself count as evidence (<i>independent</i>); "
     "flat and steady-climb torques agree <i>by construction</i> because C<sub>rr</sub> is an input. Pass rule ±10 %, fixed before the runs.")
t9 = lambda f, mu: R[f"T9_fill{f}_mu{mu}"]
table([["Independent check", "Model", "Gazebo", "Result"],
       ["Axle normal forces, static and 5° start (8 cases)", "Eq. 1", "within 0.2 %", "pass"],
       ["Start-up torque, flat and 5° (4 cases)", "Eq. 1", "+1.9 to +3.1 %", "pass"],
       ["Lowest μ that climbs 5° from rest, empty / full", f"{SM.mu_needed(0,5,0.4)['traction_only']:.2f} / {SM.mu_needed(1,5,0.4)['traction_only']:.2f}",
        f"{thr(0):.2f} / {thr(1):.2f}", "pass (one 0.02 step)"],
       ["Row 24.16 m at 2V/d = 111.25 °/s, 120.8 s, empty / full", "24.11 m", f"{r_('T5_fill0_mu0.4')['distance']:.2f} / {r_('T5_fill1_mu0.4')['distance']:.2f} m", "pass"],
       ["Constant rated torque: end speed, distance", "0.360 m/s, 22.03 m", f"{r_('T6_fill0_mu0.5')['v_end']:.3f} m/s, {r_('T6_fill0_mu0.5')['distance']:.1f} m", "pass"],
       ["SG775 holds 0.2 m/s: flat and 5° ramp, empty and full", "0.200 m/s", "0.200 m/s", "pass"],
       ["Drawbar pull limit, μ 0.3–0.5, empty and full (6)", f"{TM.dp_max_coulomb(0,0.3)['traction_only']:.0f}–{TM.dp_max_coulomb(1,0.5)['traction_only']:.0f} N",
        f"{t9(0,0.3)['dp_max']:.0f}–{t9(1,0.5)['dp_max']:.0f} N, within 4.1 %", "pass"],
       ["Drawbar load transfer dN<sub>r</sub>/dDP (6)", "0.264", "0.238–0.267", "5 pass, 1 at −10 %"],
       ["One rear tyre at μ 0.10 / 0.15 on the 5° ramp", "stuck / climbs", "stuck / climbs", "pass"],
       ["Time step ½, 3 repeats, contact stiffness ½ and 2×", "—", "≤ 1.6 % change", "pass"]], [72, 30, 40, 28], hl=(8,))
figrow([("F2_motor_map.png", 80), ("F8_distance_vs_mu.png", 84)],
       "Fig. 1. Left: SG775 torque–speed line with the required (×, bars) and simulated (markers) operating points. "
       "Right: distance climbed on 5° in 10 s vs friction; dashed/dotted: traction-only and design thresholds.")
figrow([("F13_drawbar_pull_coulomb.png", 166)],
       "Fig. 2. Drawbar pull vs travel reduction (left) and the load the pull moves onto the rear axle (right): Gazebo vs the model.")
para("With a gradual-slip contact calibrated to the Brixius tyre equations the robot climbs the ramp with about 3 % travel reduction and the "
     "limits stay the same: <b>grip (μ), not the slip model, sets them</b>. With the open differential one wheel on wet soil (μ ≈ 0.1) stops "
     "the robot on the ramp whatever the motor.")

h1("5. What decides the physical design")
figrow([("F17_rolling_resistance_estimates.png", 70)],
       "Fig. 3. Rolling resistance estimated by Brixius (vs soil cone index) and Bekker (two soils) against the assumed 0.10 and the "
       "SG775 rating limit (full tanks).")
para(f"The model and the simulation agree; what they cannot fix is the <b>soil</b>. Two soil models give a rolling resistance of "
     f"{min(TM.robot_crr_brixius(0, 1500e3), TM.robot_crr_brixius(1, 1500e3)):.2f}–{max(TM.robot_crr_bekker(1, s) for s in TM.BEKKER_SOILS):.2f}; the SG775 is within its rating only "
     f"below 0.098 (full tanks), so the motor choice stands or falls with one measurement. A dragged 25 m supply cable (+17 N, +1.0 N m) "
     f"or a 30 % supply voltage sag would also push it beyond its rating.")

h1("6. Physical validation tests (acceptance criteria)")
table([["Test on the real robot", "How", "Model / simulation prediction", "Accept if"],
       ["1. Rolling resistance (towing)", "pull the unpowered robot slowly with a luggage scale on the greenhouse soil, empty and full, dry and wet",
        f"assumed 0.10; estimates 0.05–0.18", "C<sub>rr</sub> ≤ 0.098 → SG775; otherwise PG45"],
       ["2. Motor stall test", "lock the output shaft at 12 V; lever + scale; read the current", f"≈ {M['T_stall']} N m, 14 A", f"T<sub>s</sub> ≥ {REQ['T_stall_min']:.1f} N m"],
       ["3. Row run, full tanks", "drive 24.16 m at 0.2 m/s; time it; log current; motor case temperature", f"120.8 s; ≈ {CHK['I_flat_full']:.1f} A",
        "time within 1 %, current ≤ 4 A (rated), temperature within the maker's limit"],
       ["4. Ramp start, full tanks", "stop and restart on the 5° ramp; log current and speed", f"0.2 m/s; peak ≈ {CHK['I_peak']:.0f} A", "climbs without slipping; peak current ≤ driver limit"],
       ["5. Drawbar test", "drive against a scale tied to a post; raise the load; wheel turns (encoder) and distance give the slip",
        f"pull limit ≈ {t9(0,0.4)['dp_max']:.0f} / {t9(1,0.4)['dp_max']:.0f} N at μ 0.4; ≈ 3 % slip at working loads", "measured curve used to replace μ and the slip model"],
       ["6. Soil cone index", "hand penetrometer, 0–150 mm", "600 kPa assumed", "places the soil on Fig. 3"],
       ["7. One wheel on wet soil", "start on the ramp with one rear wheel on a wetted patch", "μ 0.10: stuck; μ 0.15: climbs", "decide on a locking / limited-slip differential"],
       ["8. Lift arm power-off", "switch off the lift motor with the arm raised", f"T8 screw not self-locking (λ {math.degrees(lam):.1f}° > φ {math.degrees(phi):.1f}°)", "arm must not drop: brake or finer lead"]],
      [36, 54, 42, 38])

h1("7. Other checks (unchanged)")
table([["Check", "Result", "Conclusion"],
       ["Tipping angle back / forward / sideways", f"{tip_back:.1f}° / {tip_fwd:.1f}° / {tip_side:.1f}°", "≥ 3.6 × the 5° slope: stable"],
       ["Steering torque (standing, μ 0.5)", f"{2*M_steer:.1f} N m at the kingpins", f"NEMA 17 at ≈ {steer_pct:.0f} % of holding torque"],
       ["Turning at 0.2 m/s, R = 1.21 m", "slides only above 1.9 m/s", "safe"]], [62, 52, 56])
para("<b>Limitations.</b> Slope by tilted gravity; one friction coefficient per contact; C<sub>rr</sub> modelled as wheel-joint friction "
     "(also a brake at standstill); motor as a straight line at 12 V without heating or voltage drop; stall torque and Brixius coefficients "
     "to be confirmed; liquid in the tanks rigid.")
para("<b>References.</b> Atwa et al., Mansoura Eng. J. 2026; Wong, <i>Theory of Ground Vehicles</i> 2008; Bekker 1969; Brixius, "
     "ASAE 871622 (1987) / ASABE D497; NASA TM-20250006958; ISO 10300-3; Oberkampf &amp; Roy, <i>V&amp;V in Scientific Computing</i> 2010.")


def on_page(c, d):
    c.saveState(); c.setFont("Body", 7.5); c.setFillColor(colors.HexColor("#666"))
    c.drawString(20 * mm, 10 * mm, "Greenhouse robot – drive model and validation (concise)"); c.drawRightString(190 * mm, 10 * mm, str(d.page)); c.restoreState()


SimpleDocTemplate(OUT, pagesize=A4, leftMargin=20 * mm, rightMargin=20 * mm, topMargin=15 * mm, bottomMargin=15 * mm,
                  title="Greenhouse Robot Drive: Model and Validation Summary").build(story, onFirstPage=on_page, onLaterPages=on_page)
print("wrote", OUT, "equations:", EQN[0])
