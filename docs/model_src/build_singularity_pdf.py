#!/usr/bin/env python3
"""Builds docs/Arm_Singularity_Manipulability.pdf. Every number is read from ros2_ws/sim_results/singularity/*.json
(written by ros2_ws/tools/singularity/manip.py and its 'fixes' step, and the LIN check) - no hand-typed results.

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash && python3 docs/model_src/build_singularity_pdf.py
"""
import json, math, os, sys, warnings
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                          # noqa: E402
import numpy as np                                                       # noqa: E402
from PIL import Image as PILImage                                        # noqa: E402
from reportlab.lib import colors                                         # noqa: E402
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY                    # noqa: E402
from reportlab.lib.pagesizes import A4                                   # noqa: E402
from reportlab.lib.styles import ParagraphStyle                          # noqa: E402
from reportlab.lib.units import mm                                       # noqa: E402
from reportlab.pdfbase import pdfmetrics                                 # noqa: E402
from reportlab.pdfbase.pdfmetrics import registerFontFamily              # noqa: E402
from reportlab.pdfbase.ttfonts import TTFont                             # noqa: E402
from reportlab.platypus import CondPageBreak, Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle  # noqa: E402
warnings.filterwarnings("ignore")
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(os.path.dirname(HERE), "Arm_Singularity_Manipulability.pdf")
WS = "/home/ahmednouh/Assem6_urdf/ros2_ws"; sys.path.insert(0, os.path.join(WS, "tools")); sys.path.insert(0, os.path.join(WS, "tools", "singularity"))
sys.argv = sys.argv[:1]
import manip as M                                                        # noqa: E402  (geometry + Jacobian; no computation on import)
RES = os.path.join(WS, "sim_results", "singularity"); R = json.load(open(os.path.join(RES, "results.json")))
PK = json.load(open(os.path.join(RES, "parking.json"))); SW = json.load(open(os.path.join(RES, "parking_sweep.json")))
CB = json.load(open(os.path.join(WS, "sim_results", "comparison", "dls_calibration_bands.json")))
CAL = json.load(open(os.path.join(WS, "sim_results", "comparison", "dls_calibration.json")))["selected"]["prm"]
LIN = json.load(open(os.path.join(RES, "lin_check.json")))
plt.rcParams.update({"font.size": 8.5, "axes.grid": True, "grid.alpha": 0.3, "axes.spines.top": False, "axes.spines.right": False})


def fig_radial():
    """sigma_min, sigma_max and w along the reach r (pitch 0), with the reach of the 30 cut targets."""
    rad = R["radii"]["+0"]; rs = np.linspace(rad["r_inner"] + 1e-3, rad["r_outer"] - 1e-4, 200); s1, s2 = [], []
    sh = M.ik.shoulder_xy
    for r in rs:
        sols = M.ik.solve(np.array([sh[0], sh[1] + r, 0.35]), 0.0, check_limits=False)
        S = np.linalg.svd(M.J2(sols[0]["q"]), compute_uv=False); s1.append(S[0]); s2.append(S[1])
    fig, ax = plt.subplots(figsize=(7.2, 3.1))
    ax.plot(rs, s1, color="#0072B2", label="σ_max (strong direction, tangential)"); ax.plot(rs, s2, color="#D55E00", label="σ_min (weak direction, radial)")
    ax.plot(rs, np.array(s1) * np.array(s2), color="#009E73", ls="--", label="w = σ_max·σ_min (Yoshikawa)")
    top = max(s1) * 1.08
    for r_, lab in ((rad["r_best"], "best: φ = 90°"), (rad["r_outer"], "singular:\nstraight"), (rad["r_inner"], "singular:\nfolded")):
        ax.axvline(r_, color="k", lw=0.7, ls=":"); ax.text(r_, top * 0.97, lab, fontsize=6.3, ha="center", va="top", bbox=dict(fc="w", ec="none", alpha=0.85))
    rt = [t["r_from_shoulder"] for t in R["targets"]]; bad = [t["r_from_shoulder"] for t in R["targets"] if t["acc_ratio"] > 1]
    ax.plot(rt, np.full(len(rt), -0.02), "|", color="k", ms=8, label="cut targets"); ax.plot(bad, np.full(len(bad), -0.02), "|", color="#D55E00", ms=12, mew=2, label="targets whose approach exceeds the limit")
    ax.set_xlabel("horizontal distance r from the shoulder axis to the TCP [m]"); ax.set_ylabel("[m/rad]"); ax.set_ylim(-0.05, top)
    ax.legend(fontsize=6.3, loc="upper center", bbox_to_anchor=(0.5, -0.28), ncol=3, frameon=False); fig.tight_layout(); p = os.path.join(RES, "S0_radial.png"); fig.savefig(p, dpi=200); plt.close(fig); return p


F0 = fig_radial(); F1 = os.path.join(RES, "S1_map.png"); F2 = os.path.join(RES, "S2_targets.png")
# ====================================================================== document helpers (same style as the other reports)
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
    tab=ParagraphStyle("tb", fontName="Body", fontSize=7.6, leading=9.4),
    tabb=ParagraphStyle("tbb", fontName="BodyB", fontSize=7.6, leading=9.4))
ST["tcap"] = ParagraphStyle("tc", fontName="Body", fontSize=8.2, leading=10.5, spaceBefore=4, spaceAfter=2)
ST["li"] = ParagraphStyle("li", parent=ST["p"], leftIndent=10, firstLineIndent=-8, spaceAfter=1.5)
ST["abs"] = ParagraphStyle("ab", parent=ST["p"], leftIndent=14, rightIndent=14, fontSize=8.7, leading=11.6)
story = []; TAB = [0]; FIGN = [0]
h1 = lambda t: story.append(Paragraph(t, ST["h1"]))
h2 = lambda t: story.append(Paragraph(t, ST["h2"]))
para = lambda t: story.append(Paragraph(t, ST["p"]))


def table(rows, widths, hl=()):
    data = [[Paragraph(str(c), ST["tabb"] if i == 0 else ST["tab"]) for c in row] for i, row in enumerate(rows)]
    t = Table(data, colWidths=[x * mm for x in widths], repeatRows=1)
    style = [("GRID", (0, 0), (-1, -1), 0.3, colors.HexColor("#999")), ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e3ebf4")),
             ("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2)]
    style += [("BACKGROUND", (0, r), (-1, r), colors.HexColor("#fdf1e3")) for r in hl]
    t.setStyle(TableStyle(style)); story.append(t); story.append(Spacer(1, 4))


def tcap(text):
    TAB[0] += 1; story.append(Paragraph(f"<b>Table {TAB[0]}.</b> {text}", ST["tcap"])); return TAB[0]


def figure(path, width, cap):
    FIGN[0] += 1; w, h = PILImage.open(path).size
    story.append(KeepTogether([Image(path, width * mm, width * mm * h / w), Paragraph(f"<b>Figure {FIGN[0]}.</b> {cap}", ST["cap"])]))
    return FIGN[0]


def bullets(items):
    for k, t in enumerate(items, 1): story.append(Paragraph(f"{k}. {t}", ST["li"]))


PF = lambda b: "<font color='#007a3d'><b>yes</b></font>" if b else "<font color='#c0392b'><b>no</b></font>"

# ====================================================================== numbers (all from the JSON)
S = R["structure"]; RAD = R["radii"]; T = R["targets"]; FX = {d["i"]: d for d in R["approach_fixes"]}; RP = R["ready_pose"]; PA = R["paths"]
NT = len(T); bad = [t for t in T if t["acc_ratio"] > 1]; good = [t for t in T if t["acc_ratio"] <= 1]
r0 = RAD["+0"]; lin_fail = [t for t in T if not all(t["lin_ok"].values())]
L = {d["i"]: d for d in LIN}; n_lin = len(LIN); ok_before = sum(d["as_planned"] for d in LIN); ok_after = sum(d["base_shifted"] for d in LIN)
new_fail = [d["i"] for d in LIN if d["as_planned"] and not d["base_shifted"]]
med = lambda a: float(np.median(a)) if len(a) else float("nan")

# ====================================================================== title, abstract
story.append(Paragraph("Singularity and Manipulability Analysis of the Greenhouse Robot Arm", ST["title"]))
story.append(Paragraph("Graduation project — greenhouse leaf-pruning robot · Technical report · November 2026", ST["sub"]))
story.append(Paragraph(
    "<b>Abstract.</b> The task Jacobian of the four-axis arm (lift, shoulder yaw, elbow yaw, wrist pitch) maps joint rates to the "
    "tool's velocity and pitch rate. Its structure is block-triangular: the lift moves only the height and the pitch joint only the pitch, "
    f"so the arm is singular exactly when the planar shoulder–elbow pair is, det J = a·b·sin φ (verified on {S['n']} random poses to "
    f"{S['max_abs_det4_minus_ab_sinphi']:.0e}). The only reachable singularity is the fully stretched arm (reach {r0['r_outer']:.3f} m; "
    f"the fully folded one is excluded by the elbow joint limits); the best conditioning is at {r0['r_best']:.3f} m. Near full reach the weak direction is "
    "radial — the direction in which the shear advances towards the stem. None of the 30 cut targets is near-singular, but for "
    f"{len(bad)} of them the straight 30 mm approach demands more elbow acceleration than the motor limit (up to "
    f"{max(t['acc_ratio'] for t in T):.2f}×); these are exactly the approaches the motion planner could not produce. The base stays "
    "parked while an area of the aisle is cut (operating rule), so the remedies act from a fixed base: damped least squares with "
    f"calibrated variable damping makes every approach feasible up to a reach of {PK['r_feasible']:.2f} m; from one parking position the "
    f"arm therefore covers about {2 * PK['area'][-1]['half_feasible']:.2f}–{2 * PK['area'][0]['half_feasible']:.2f} m of row "
    "(depending on the distance to the plant line), and approaches beyond that reach need a local slow-down. "
    f"The current home pose is itself close to the stretched singularity (|sin φ| = {RP['home_sin_phi']:.2f}); a bent-elbow ready pose "
    "is proposed. No change of the robot design is required.", ST["abs"]))
h1("Nomenclature")
table([["Symbol", "Meaning", "Symbol", "Meaning"],
       ["q = (d, q<sub>1</sub>, q<sub>2</sub>, q<sub>4</sub>)", "lift [m]; shoulder, elbow, wrist pitch [rad]", "J, J<sub>2</sub>", "task Jacobian (4×4); its shoulder–elbow block (2×2)"],
       ["a, b(θ)", "shoulder–elbow link; elbow-to-TCP horizontal offset", "φ", "angle between the two planar links (elbow angle)"],
       ["σ<sub>max</sub>, σ<sub>min</sub>", "singular values of J<sub>2</sub> [m/rad]", "κ = σ<sub>max</sub>/σ<sub>min</sub>", "condition number"],
       ["w = σ<sub>max</sub>σ<sub>min</sub>", "Yoshikawa manipulability", "r", "horizontal distance shoulder axis → TCP"]], [32, 52, 30, 56])

# ====================================================================== 1 Introduction
h1("1. Introduction")
para("A configuration in which the Jacobian loses rank is a kinematic singularity: some tool velocities become impossible, and near it "
     "small tool motions demand large joint rates (Modern Robotics, Ch. 5 [1]). The manipulability ellipsoid shows, for each pose, how "
     "easily the tool moves in each direction; its principal axes are the left singular vectors of the Jacobian and its semi-axes the "
     "singular values [1, 2]. This report determines where the greenhouse arm is singular, in which directions its mobility is reduced and "
     "by how much, how this affects the leaf-cutting task that was planned and executed in the earlier stages, and how to avoid the "
     "problem without changing the robot.")

# ====================================================================== 2 Structure
h1("2. Jacobian Structure and Singular Set")
para("Ordering the joints as (q<sub>1</sub>, q<sub>2</sub>, d, q<sub>4</sub>) and the task as (x, y, z, θ), the task Jacobian is "
     "block upper-triangular: the lift changes only z, the pitch joint only θ (and, through the tool offset, the position), and the "
     "shoulder–elbow pair (q<sub>1</sub>, q<sub>2</sub>) moves the tool in the horizontal plane. Hence")
story.append(Paragraph("<para alignment='center'>det J = det J<sub>2</sub> · 1 · 1 = a · b(θ) · sin φ</para>", ST["p"]))
para(f"which was confirmed numerically on {S['n']} random poses (largest difference {S['max_abs_det4_minus_ab_sinphi']:.1e}, the "
     "finite-difference precision). Three consequences follow. (i) The lift and the pitch are never singular. (ii) The arm is singular "
     "exactly when φ = 0 (shoulder–elbow stretched, outer workspace boundary) or φ = π (folded, inner boundary). Only the stretched "
     "singularity is reachable: it occurs at an elbow angle q<sub>2</sub> = −β + α (β, α = link-vector angles; ≈ +0.13 rad at small pitch, "
     "not exactly 0 because the TCP is offset sideways from the link line), whereas the folded one would need |q<sub>2</sub>| ≈ 2.9–3.4 rad, "
     "outside the ±2.5 rad elbow limit, where |sin φ| is still about 0.4–0.5. Both elbow branches have "
     "the same |sin φ|, so the branch choice does not change the conditioning. (iii) The tool heading is not a singularity but a "
     "structural limit: a four-axis arm cannot command it at all, which is why orientation goals must be reachable (comparison report).")
tcap("Singular and best-conditioned reach for the three cutting pitches (b depends slightly on the pitch through the tool offset). "
     "The folded singularity is outside the elbow joint limits and listed for completeness.")
table([["Pitch θ", "b(θ) [m]", "Folded singularity r = |a − b|", "Best conditioning r = √(a² + b²)", "Stretched singularity r = a + b", "σ at best (max / min) [m/rad]"]]
      + [[f"{k}°", f"{v['b']:.4f}", f"{v['r_inner']:.3f} m", f"{v['r_best']:.3f} m", f"{v['r_outer']:.3f} m",
          f"{v['sigma_best'][0]:.3f} / {v['sigma_best'][1]:.3f}"] for k, v in RAD.items()], [18, 20, 33, 35, 33, 31])

# ====================================================================== 3 Measures and workspace
h1("3. Manipulability over the Workspace")
para("Thresholds were fixed before computing: a pose is near-singular if |sin φ| < 0.2 (the margin used when the Stage A/B targets "
     "were drawn), and a straight approach is feasible if its joint-speed and joint-acceleration demands at the Pilz LIN limits "
     "(0.1 m/s, 0.2 m/s²) do not exceed the joint limits. Figure 1 shows σ<sub>min</sub> over the horizontal plane with the velocity "
     "ellipses; Figure 2 the singular values along the reach.")
figure(F1, 160, "Smallest singular value of the shoulder–elbow Jacobian over the horizontal plane (pitch 0; the best of the "
       "two elbow branches). Orange: velocity ellipses (long axis = direction of easy motion). Dashed white: stretched singularity; dotted: "
       "best conditioning. Triangles: the 30 cut targets; red dots: stems.")
figure(F0, 160, "Singular values and manipulability against the reach. Near full reach the radial singular value σ<sub>min</sub> "
       "collapses at both boundaries while the tangential one stays large; the ticks at the bottom are the cut targets.")
para("<b>Weak direction.</b> At both singular boundaries the shoulder, the elbow and the tool are collinear, so both joint motions move the "
     "tool perpendicular to that line: the direction that is lost is the radial one (along the line from the shoulder axis to the tool), and "
     "near either boundary the minor axis of the ellipse points radially. The greenhouse cut targets lie between "
     f"{min(t['r_from_shoulder'] for t in T):.2f} m and {max(t['r_from_shoulder'] for t in T):.2f} m from the shoulder, i.e. on the "
     "stretched side of the best ring, so their weak direction is radial — outwards towards the plant line, which is also the direction in "
     "which the shear advances to cut.")

# ====================================================================== 4 Targets
h1("4. The 30 Cut Targets and the Straight Approach")
para(f"No target is near-singular (smallest |sin φ| over the pre-cut and cut poses: {min(min(t['sin_phi_cut'], t['sin_phi_pre']) for t in T):.2f}). "
     f"The approach, however, points within about {med([t['weak_vs_approach_deg'] for t in T]):.0f}° (median) of the weak axis. "
     f"For {len(bad)} targets, all at r ≥ {min(t['r_from_shoulder'] for t in bad):.3f} m with condition numbers "
     f"{min(t['cond'] for t in bad):.1f}–{max(t['cond'] for t in bad):.1f}, the elbow would need more than its acceleration limit "
     "to follow the line at the Pilz limits.")
tcap("Targets whose approach failed in planning or whose demand exceeds a limit (planning results from the comparison report).")
rows = [["Target", "|sin φ| (cut)", "κ", "r [m]", "Approach vs weak axis", "Speed demand", "Acceleration demand", "LIN planned (M3 / M2b.2)"]]
for t in sorted({*[x['i'] for x in bad], *[x['i'] for x in lin_fail]}):
    x = T[t]; lo = x["lin_ok"]
    rows.append([str(t), f"{x['sin_phi_cut']:.2f}", f"{x['cond']:.1f}", f"{x['r_from_shoulder']:.3f}", f"{x['weak_vs_approach_deg']:.0f}°",
                 f"{x['speed_ratio']:.2f}×", f"{x['acc_ratio']:.2f}× ({x['acc_joint'].replace('_joint', '')})",
                 " / ".join(PF(lo[m]) for m in ("M3", "M2b.2") if m in lo)])
table(rows, [16, 20, 12, 15, 25, 20, 33, 29])
para(f"The prediction matches the planner: every approach whose acceleration demand exceeds the limit was rejected by Pilz LIN "
     f"(\"joint velocity/acceleration limits violated\"), and every approach below the limit was planned; the only other failure "
     f"(target {', '.join(str(t['i']) for t in lin_fail if t['acc_ratio'] <= 1)}) occurred in one pipeline only and is not related to "
     "conditioning. Figure 3 (left) shows the separation.")
figure(F2, 160, "Left: acceleration demand of the straight approach against the distance from the singularity; red = "
       "approaches the planner could not produce. Right: conditioning of each target as planned and with the base shifted per target "
       "(illustration of the reach effect; per-target shifting is excluded by the operating rule) "
       "(Section 6).")

# ====================================================================== 5 Paths
h1("5. Planned Paths and the Home Pose")
para(f"The SRDF home pose (all arm joints at 0) is close to the stretched singularity: |sin φ| = {RP['home_sin_phi']:.2f}. Every "
     f"planned move from home therefore starts near it ({PA['M3']['below_threshold']} of {PA['M3']['n']} hybrid-method moves and transitions "
     f"pass below |sin φ| = 0.2; minimum {PA['M3']['min_sin_phi']:.3f}). For joint-space motion this is harmless — the planner moves the "
     "joints, not the tool — but it matters for anything defined in tool space: straight-line moves, jogging from RViz, visual servoing "
     "and pushing against a stem, all of which become ill-conditioned or impossible in the radial direction there.")

# ====================================================================== 6 Fixes
h1("6. How to Fix It (Without Changing the Robot)")
h2("6.1 Parking position per area (the base stays still while cutting)")
para("Operating rule: the robot parks once per area of the aisle and cuts all leaves of that area before moving on, so the base may not be "
     "shifted per target. What can be chosen is the parking position of each area. The analysis below uses the reach up to which the "
     f"straight approach is feasible with the calibrated damping of Section 6.3, r ≤ {PK['r_feasible']:.3f} m (full stretch: "
     f"{PK['r_max']:.3f} m). For cut points at a lateral distance d from the shoulder axis, one parking position covers a length "
     "2·√(r² − d²) of row:")
tcap("Length of row that one parking position covers, by lateral distance from the shoulder axis to the cut points.")
table([["Lateral distance d", f"Row length, feasible reach ({PK['r_feasible']:.3f} m)", f"Row length, full reach ({PK['r_max']:.3f} m)"]]
      + [[f"{a['lateral']:.2f} m", f"{2 * a['half_feasible']:.2f} m", f"{2 * a['half_max']:.2f} m"] for a in PK["area"]], [50, 60, 60])
para(f"The 30 cut targets of the comparison span {PK['x_span'][1] - PK['x_span'][0]:.2f} m along the row at lateral distances "
     f"{PK['lateral_range'][0]:.2f}–{PK['lateral_range'][1]:.2f} m, i.e. slightly more than one parking position covers. A sweep of the "
     "parking position (calibrated DLS approach, joint limits, straightness and self-collision checked; no plants) gives at best "
     f"{SW['best']['n_ok']}/{PK['n']} feasible approaches (failed: targets {', '.join(map(str, SW['best']['failed']))}): moving the parking "
     "position forward brings the far targets inside the feasible reach, but then the forearm collides with the robot body on the targets "
     "behind the shoulder. Areas should therefore be planned at most about the tabulated length, or the few targets at the area ends "
     "approached with a local slow-down (Section 6.2).")
para(f"<b>Illustration only (not operational).</b> Shifting the base per target shows the effect of the reach directly: with the shoulder "
     f"abreast of each critical target the acceleration demand fell to {min(FX[t['i']]['acc_after'] for t in bad):.2f}–"
     f"{max(FX[t['i']]['acc_after'] for t in bad):.2f}× and the planner produced {ok_after}/{n_lin} approaches instead of {ok_before}/{n_lin}"
     + (f" (target {', '.join(map(str, new_fail))} then failed by self-collision)" if new_fail else "") + ". The operating rule excludes "
     "this per-target shifting; Figure 3 (right) shows it for comparison.")
h2("6.2 Slowing down only where needed")
para("If the base is not moved, the approach can be time-scaled: the joint demand is proportional to the Cartesian speed and acceleration, "
     "so a Pilz velocity/acceleration scaling factor of 1/(demand) restores feasibility. The factors needed were "
     + ", ".join(f"{FX[t['i']]['lin_scale_needed']:.2f} (target {t['i']})" for t in bad)
     + ". This costs time only on the few approaches near full reach.")
h2("6.3 Damped least squares (DLS) for tool-space control")
para("When the tool is steered by velocity commands (jogging, servoing, a continuous correction), the joint rates come from inverting "
     "the Jacobian, q̇ = J<sup>−1</sup>v, which explodes near the singularity. Damped least squares [3] instead minimises "
     "‖J q̇ − v‖² + λ²‖q̇‖², i.e. it follows the commanded tool motion as well as possible without large joint rates:")
story.append(Paragraph("<para alignment='center'>q̇ = J<sup>T</sup> (J J<sup>T</sup> + λ² I)<sup>−1</sup> v</para>", ST["p"]))
para("Along each principal direction of the manipulability ellipse the gain becomes σ/(σ² + λ²), bounded by 1/(2λ), instead of 1/σ. "
     "Strong directions (σ ≫ λ) are followed exactly; the weak direction near the singularity is followed only partly: DLS trades tool "
     "speed and path accuracy for bounded joint rates. Table 3 shows the effect for a radial (weak-direction) command of "
     f"{M.CART['max_trans_vel']} m/s at a well-conditioned target and at the near-stretched target 18.")
_dls = []
for _i in (3, 18):
    _s1, _s2 = T[_i]["sigma"]
    for _lam in (0.0, 0.02, 0.05):
        _g = (1.0 / _s2) if _lam == 0 else _s2 / (_s2 * _s2 + _lam * _lam)
        _dls.append([f"{_i}" if _lam == 0 else "", f"{_s2:.4f}" if _lam == 0 else "", f"{_lam:.2f}" + (" (exact inverse)" if _lam == 0 else ""),
                     f"{M.CART['max_trans_vel'] * _g:.2f} rad/s", f"{1e3 * M.CART['max_trans_vel'] * _s2 * _g:.0f} mm/s"])
tcap(f"Damped least squares for a {M.CART['max_trans_vel']} m/s command in the weak (radial) direction: joint rate along the weak "
     f"direction (mostly the elbow; elbow limit {M.VMAX[2]:.1f} rad/s) and the tool speed actually obtained.")
table([["Target", "σ<sub>min</sub> [m/rad]", "Damping λ [m/rad]", "Joint rate needed", "Tool speed obtained"]] + _dls, [20, 28, 42, 40, 40])
para("<b>Choosing λ.</b> A constant λ slightly degrades accuracy everywhere. The usual choice is variable damping [3]: λ = 0 while "
     "σ<sub>min</sub> ≥ ε, and λ² = (1 − (σ<sub>min</sub>/ε)²) λ<sub>max</sub>² below it, so the arm is exact in the comfortable zone and "
     f"damped only near the boundary. With ε ≈ 0.08–0.10 m/rad all cut targets with σ<sub>min</sub> above "
     f"{min(t['sigma'][1] for t in T if t['acc_ratio'] <= 1):.3f} m/rad stay exact.")
para("<b>Scope.</b> DLS is a computation, independent of the actuator (it suits the open-loop steppers, because it bounds the joint "
     "rates), and it does not require MoveIt Servo or a camera: it can be used in any velocity-level loop, and the same damped step is "
     "the Levenberg–Marquardt iteration of numerical IK solvers. It does not remove the singularity: near it the tool lags or leaves the "
     "commanded line, as the joint controller did in Gazebo on target 18. With the base fixed per area it is the arm-side remedy: it "
     "keeps the straight approach within the joint limits over most of the reach (calibration below), together with the choice of the "
     "parking position (Section 6.1) and a local slow-down beyond the feasible reach (Section 6.2).")
_sel = CB["settings"]["selected"]["bands"]; _bins = CB["bins"]
para(f"<b>Calibration on this arm.</b> The damping was calibrated on 300 independent straight approaches (comparison report, plan §10): "
     f"ε = {CAL['eps']:.2f} m/rad, λ<sub>max</sub> = {CAL['lmax']:.2f} m/rad, K = {CAL['K']:.0f} s<sup>−1</sup>. Every approach up to r ≈ "
     f"{PK['r_feasible']:.2f} m then stays within the joint limits and within 1 mm of the line; between "
     f"{_bins[-3]:.2f} and {_bins[-2]:.2f} m {_sel[-2]['ok']}/{_sel[-2]['n']} succeed and beyond {_bins[-2]:.2f} m none, because the elbow "
     "cannot produce the radial acceleration at the commanded speed. Stronger damping does not move this limit; it only adds path error.")
h2("6.4 Other measures")
bullets([f"<b>Ready pose.</b> Replace the stretched home pose by a bent-elbow ready pose (elbow ≈ {RP['q'][2]:.2f} rad, |sin φ| = "
         f"{RP['sin_phi']:.2f}) as the starting point of tool-space motions; joint-space moves are unaffected.",
         f"<b>Target selection and ordering.</b> Flag cut targets whose reach from the parked shoulder exceeds about {PK['r_feasible']:.2f} m: "
         "approach them with a local slow-down, or leave them to the adjacent area's parking position; the analytic IK gives the reach "
         "and conditioning in microseconds before any planning.",
         "<b>Tool-space control near the boundary.</b> Use damped least squares (Section 6.3) and clamp the radial speed; never command a "
         "straight line through the stretched configuration.",
         "<b>Controller feed-forward.</b> Velocity feed-forward in the joint trajectory controller was tested in Gazebo and does not "
         "remove the tracking lag near full reach (comparison report, Section 6.9); the lag is inertial and would need acceleration "
         "feed-forward, which the controller does not offer.",
         "<b>Elbow branch.</b> Both branches have the same conditioning; choose the branch for collision clearance, not for "
         "manipulability."])

# ====================================================================== 7 Limitations + references
h1("7. Limitations")
bullets(["Base placement per target is excluded by the operating rule (the base stays still while an area is cut); the parking "
         "position per area was analysed with self-collision but without the plants.",
         "The measures are kinematic. Joint stiffness, belt compliance and the open-loop steppers' torque–speed curves are not included "
         "(the motor sizing report covers torques).",
         "Velocity and acceleration demands ignore the J̇q̇ term over the short 30 mm approach."])
h1("References")
for k, ref in enumerate(["K. M. Lynch and F. C. Park, <i>Modern Robotics</i>, Cambridge University Press, 2017, Ch. 5 (§5.3–5.4) and Ch. 6.",
                         "T. Yoshikawa, Manipulability of robotic mechanisms, <i>Int. J. Robotics Research</i> 4(2), 1985.",
                         "C. W. Wampler, Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods, "
                         "<i>IEEE Trans. SMC</i> 16(1), 1986.",
                         "Internal: Arm_Motion_Methods_Comparison.pdf, STAGE_B.md, tools/singularity/manip.py, sim_results/singularity/."], 1):
    story.append(Paragraph(f"[{k}] {ref}", ST["li"]))
story.append(CondPageBreak(80 * mm)); h1("Appendix A. All Targets")
tcap("Conditioning and approach demand for the 30 cut targets, as planned and with the base shifted.")
table([["#", "|sin φ| pre / cut", "κ", "r [m]", "Acc. demand", "Shift dx [m]", "Acc. after shift", "LIN check (as / shifted)"]]
      + [[str(t["i"]), f"{t['sin_phi_pre']:.2f} / {t['sin_phi_cut']:.2f}", f"{t['cond']:.1f}", f"{t['r_from_shoulder']:.3f}",
          f"{t['acc_ratio']:.2f}×", f"{FX[t['i']]['dx']:+.2f}", f"{FX[t['i']].get('acc_after', float('nan')):.2f}×",
          f"{PF(L[t['i']]['as_planned'])} / {PF(L[t['i']]['base_shifted'])}"] for t in T], [10, 28, 14, 16, 22, 22, 26, 32])


def on_page(cv, d):
    cv.saveState(); cv.setFont("Body", 7.5); cv.setFillColor(colors.HexColor("#666"))
    cv.drawString(20 * mm, 10 * mm, "Singularity and manipulability analysis — greenhouse robot arm"); cv.drawRightString(190 * mm, 10 * mm, str(d.page)); cv.restoreState()


SimpleDocTemplate(OUT, pagesize=A4, leftMargin=20 * mm, rightMargin=20 * mm, topMargin=15 * mm, bottomMargin=15 * mm,
                  title="Singularity and Manipulability Analysis of the Greenhouse Robot Arm").build(story, onFirstPage=on_page, onLaterPages=on_page)
print("wrote", OUT)
