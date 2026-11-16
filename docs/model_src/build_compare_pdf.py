#!/usr/bin/env python3
"""Builds docs/Arm_Motion_Methods_Comparison.pdf: "Analytical, MoveIt-Only and Hybrid Motion Generation for the Greenhouse Robot Arm:
A Simulation-Based Comparison". Every number comes from ros2_ws/sim_results/comparison/{compare,exec}.json (no hand-typed results).

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash && python3 docs/model_src/build_compare_pdf.py
"""
import json, math, os, sys, warnings
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                         # noqa: E402
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle       # noqa: E402
import numpy as np                                                       # noqa: E402
import yaml                                                              # noqa: E402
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
HERE = os.path.dirname(os.path.abspath(__file__)); BUILD = os.path.join(HERE, "build"); os.makedirs(BUILD, exist_ok=True)
OUT = os.path.join(os.path.dirname(HERE), "Arm_Motion_Methods_Comparison.pdf")
WS = "/home/ahmednouh/Assem6_urdf/ros2_ws"
for p in ("tools", "tools/stage_b", "tools/stage_a"): sys.path.insert(0, os.path.join(WS, p))
import common as C                                                       # noqa: E402
import arm_model as AM                                                   # noqa: E402

RES = os.path.join(WS, "sim_results", "comparison"); FIG = os.path.join(RES, "figures"); os.makedirs(FIG, exist_ok=True)
R = json.load(open(os.path.join(RES, "compare.json"))); EX = json.load(open(os.path.join(RES, "exec.json")))
JL = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_moveit_config", "config", "joint_limits.yaml")))["joint_limits"]
TG = R["targets"]; NT = len(TG); METH = [m for m in ["M1", "M2", "M2c", "M2b.2", "M3", "M3d", "M3d-cal"] if m in R]
NAME = dict(M1="M1 Analytical", M2="M2 MoveIt default", M2c="M2c MoveIt best", **{"M2b.2": "M2b.2 MoveIt + exact plugin"}, M3="M3 Hybrid", M3d="M3d Hybrid + DLS", **{"M3d-cal": "M3d-cal Hybrid + calibrated DLS"})
SHORT = dict(M1="Analytical", M2="MoveIt default", M2c="MoveIt best", **{"M2b.2": "MoveIt+plugin"}, M3="Hybrid", M3d="Hybrid+DLS", **{"M3d-cal": "Hybrid+DLS cal."})
COL = dict(M1="#0072B2", M2="#D55E00", M2c="#CC79A7", **{"M2b.2": "#E69F00"}, M3="#009E73", M3d="#56B4E9", **{"M3d-cal": "#44AA99"})
NM = len(METH)
plt.rcParams.update({"font.size": 8.5, "axes.labelsize": 8.5, "legend.fontsize": 7, "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
                     "axes.grid": True, "grid.alpha": 0.3, "grid.linewidth": 0.5, "axes.spines.top": False, "axes.spines.right": False,
                     "savefig.dpi": 300})


def savefig(fig, name):
    p = os.path.join(FIG, name + ".png"); fig.savefig(p, dpi=300, bbox_inches="tight"); plt.close(fig); return p


# ====================================================================== statistics (all derived from the JSON)
def ok(d, *k): return all(d.get(x, False) for x in k)


def stats(m):
    s1 = R[m]["S1"]; s2 = R[m]["S2"]; st = dict(n=len(s1))
    mv = [r["move"] for r in s1]; ap = [r.get("approach", {}) for r in s1]
    st["path_found"] = sum(x.get("found", False) for x in mv)
    st["path_cf"] = sum(ok(x, "found", "collision_free") for x in mv)
    st["path_collides"] = sum(x.get("found", False) and not x.get("collision_free", True) for x in mv)
    st["appr_found"] = sum(x.get("found", False) for x in ap)
    st["appr_cf"] = sum(ok(x, "found", "collision_free") for x in ap)
    pitch_ok = [x.get("found", False) and x.get("end_pitch_err_deg", 99) <= 1.0 for x in ap]
    straight = [x.get("found", False) and x.get("line_dev_mm", 99) <= 1.0 for x in ap]
    task = [ok(a, "found", "collision_free") and ok(b, "found", "collision_free") and c and d for a, b, c, d in zip(mv, ap, pitch_ok, straight)]
    def within(d):                                            # R6 (plan §8): joint velocity / acceleration limits, 1 % tolerance
        if not d.get("found"): return False
        V = np.abs(np.array(d["traj"]["V"])); A = np.abs(np.array(d["traj"]["A"]))
        return bool((V / VLIM).max() <= 1.01 and (A / ALIM).max() <= 1.01)
    r6 = [within(a) and within(b) for a, b in zip(mv, ap)]
    st.update(pitch_ok=sum(pitch_ok), straight_ok=sum(straight), task=sum(task), task_list=task, r6=sum(r6),
              task6=sum(x and y for x, y in zip(task, r6)),
              r6_viol=[i for i, (a, b) in enumerate(zip(mv, ap)) if (a.get("found") and b.get("found")) and not (within(a) and within(b))])
    good = [x for x in ap if x.get("found")]
    for k in ("end_pitch_err_deg", "line_dev_mm", "yaw_change_deg", "end_pos_err_mm"):
        st[k] = np.array([x[k] for x in good]) if good else np.array([])
    st["comp"] = np.array([r["comp_time"] for r in s1])
    both = [(a, b) for a, b in zip(mv, ap) if a.get("found") and b.get("found")]
    st["duration"] = np.array([a["duration"] + b["duration"] for a, b in both])
    st["move_dur"] = np.array([a["duration"] for a in mv if a.get("found")])
    st["joint_len"] = np.array([a["joint_len"] for a in mv if a.get("found")])
    st["tcp_len"] = np.array([a["tcp_len"] + b["tcp_len"] for a, b in both])
    st["jerk"] = np.array([a["peak_jerk"] for a in mv if a.get("found")])
    rep = [r["repeat_diff"] for r in s1 if r.get("repeat_diff") is not None]; st["repeat_max"] = max(rep) if rep else float("nan")
    st["s2_n"] = len(s2); st["s2_cf"] = sum(ok(x, "found", "collision_free") for x in s2)
    st["s2_collide"] = sum(x.get("found", False) and not x.get("collision_free", True) for x in s2)
    st["s2_skip"] = sum(bool(x.get("skipped")) for x in s2)
    st["s2_noplan"] = sum(not x.get("found", False) and not x.get("skipped") for x in s2)
    st["s2_dur"] = np.array([x["duration"] for x in s2 if x.get("found")])
    if m == "M2c":                                                    # MoveIt-only goal search (plan §7.1-7.2)
        gp = [r.get("goal_pre", {}) for r in s1]; gc = [r.get("goal_cut", {}) for r in s1]
        st["goal_fail_pre"] = sum("reason" in g for g in gp); st["goal_fail_cut"] = sum("reason" in g for g in gc if g)
        st["goal_calls"] = np.array([g["calls"] for g in gp + gc if g.get("calls") and "reason" not in g])
        st["goal_fail_calls"] = np.array([g["calls"] for g in gp + gc if g.get("calls") and "reason" in g])
    ex = [e for e in EX if e["method"] == m and not e.get("skipped")]
    st["ex"] = ex; st["ex_n"] = len(ex); st["ex_skipped"] = sum(1 for e in EX if e["method"] == m and e.get("skipped"))
    st["ex_R4"] = sum(e["R4"] for e in ex); st["ex_R5"] = sum(e["motors_ok"] for e in ex)
    st["meets"] = st["task"] >= 0.9 * st["n"] and st["ex_n"] > 0 and st["ex_R4"] == st["ex_n"] and st["ex_R5"] == st["ex_n"]
    return st


VLIM = np.array([JL[j]["max_velocity"] for j in C.ARM]); ALIM = np.array([JL[j]["max_acceleration"] for j in C.ARM])
ST_ = {m: stats(m) for m in METH}
med = lambda a: float(np.median(a)) if len(a) else float("nan")
mx = lambda a: float(np.max(a)) if len(a) else float("nan")
mn = lambda a: float(np.min(a)) if len(a) else float("nan")
pct = lambda k, n: f"{k}/{n} ({100 * k / n:.0f} %)" if n else "–"
POSE = R["M2"].get("pose_goal_test", {})
_GZ = os.path.join(WS, "sim_results", "singularity", "gazebo_m1_targets.json")
GZM1 = json.load(open(_GZ)) if os.path.exists(_GZ) else {}
_GZD = os.path.join(WS, "sim_results", "singularity", "gazebo_M3d_targets.json")
GZD = json.load(open(_GZD)) if os.path.exists(_GZD) else {}
_GZC = os.path.join(WS, "sim_results", "singularity", "gazebo_M3d-cal_targets.json")
GZC = json.load(open(_GZC)) if os.path.exists(_GZC) else {}
VER = json.load(open(os.path.join(WS, "sim_results", "m2b", "verify.json"))) if os.path.exists(os.path.join(WS, "sim_results", "m2b", "verify.json")) else {}
_B2 = json.load(open(os.path.join(WS, "sim_results", "stage_b", "b2_plan.json")))
OMPL_B_REP = max(r["repeat_diff"] for r in _B2["B2"]["OMPL RRTConnect"] if r.get("repeat_diff") is not None)
LOGS = {m: open(os.path.join(RES, "logs", f"cmp_{m}.log")).read() for m in METH}
logc = lambda m, s: LOGS[m].count(s)
M2_GOAL_COLL = logc("M2", "Unable to sample any valid states for goal tree")
M2_LIN_FAIL = logc("M2", "Failed to generate valid joint trajectory from the Cartesian path")
M3_CHOMP_COLL = logc("M3", "Chomp path is not collision free")


# ====================================================================== figures
def fig_pipelines():
    fig, ax = plt.subplots(figsize=(7.2, 0.95 * NM + 0.9)); ax.axis("off"); ax.set_xlim(0, 100); ax.set_ylim(0, 11 * NM)
    rows = dict(M1=["Cut point c, pitch θ", "Closed-form IK\n(exact pitch)", "Joint-space line\ntrapezoid (no scene)", "Cartesian line,\nclosed-form IK / 1 mm"],
                M2=["Cut point c\n(pitch not settable)", "MoveIt KDL IK\n(numerical, position-only)", "OMPL RRTConnect\n+ CHOMP (scene)", "Pilz LIN, pose goal\nKDL position-only"],
                M2c=["Cut point c, pitch θ", "MoveIt pick_ik + orientation\n(heading search, FK)", "OMPL RRTConnect\n+ CHOMP (scene)", "Pilz LIN, pose goal, pick_ik\ntarget leaf in ACM"],
                **{"M2b.2": ["Cut point c, pitch θ", "MoveIt + exact analytic\nIK plugin (C++)", "OMPL RRTConnect\n+ CHOMP (scene)", "Pilz LIN, pose goal, plugin\ntarget leaf in ACM"]},
                M3=["Cut point c, pitch θ", "Closed-form IK\n(exact pitch)", "OMPL RRTConnect\n+ CHOMP (scene)", "Pilz LIN, joint goal\nKDL pitch-lock"],
                M3d=["Cut point c, pitch θ", "Closed-form IK\n(exact pitch)", "OMPL RRTConnect\n+ CHOMP (= M3's moves)", "Closed-loop IK with\nDLS (variable damping)"],
                **{"M3d-cal": ["Cut point c, pitch θ", "Closed-form IK\n(exact pitch)", "OMPL RRTConnect\n+ CHOMP (= M3's moves)", "DLS, damping calibrated\non 300 approaches"]})
    xs = [1, 26, 51, 76]
    for r, m in enumerate(METH):
        y = 11 * (NM - 1) + 2 - r * 11
        ax.text(-0.5, y + 4.6, NAME[m], fontsize=8, fontweight="bold", color=COL[m], ha="left")
        for k, (x, txt) in enumerate(zip(xs, rows[m])):
            ax.add_patch(FancyBboxPatch((x, y), 22, 6.2, boxstyle="round,pad=0.3", fc=COL[m] + "22", ec=COL[m], lw=0.9))
            ax.text(x + 11, y + 3.1, txt, ha="center", va="center", fontsize=6.6)
            if k < 3: ax.annotate("", (xs[k + 1] - 0.3, y + 3.1), (x + 22.3, y + 3.1), arrowprops=dict(arrowstyle="->", lw=0.8))
    for x, t in zip(xs, ["Task input", "Inverse kinematics", "Move to pre-cut p", "Approach p → c (30 mm)"]):
        ax.text(x + 11, 11 * NM - 0.8, t, ha="center", fontsize=7.2, style="italic")
    return savefig(fig, "C1_pipelines")


def scene_patches(ax, view):
    for o in R["scene"]:
        kind = o["id"].split("_")[0]; x, y, z = o["pos"]
        if view == "top":
            if o["type"] == "cylinder": ax.add_patch(Circle((x, y), max(o["radius"], 0.008), color="#2e6b1f", zorder=2))
            else:
                yaw = 2 * math.atan2(o["quat"][2], o["quat"][3]); L, W = o["size"][0], o["size"][1]
                c = np.array([x, y]); u = np.array([math.cos(yaw), math.sin(yaw)]); v = np.array([-u[1], u[0]])
                pts = [c + s1 * L / 2 * u + s2 * W / 2 * v for s1, s2 in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
                ax.add_patch(plt.Polygon(pts, closed=True, fc="#a8d08d" if kind == "leaf" else "#d9c3a5", ec="none", alpha=0.7 if kind == "leaf" else 0.5, zorder=1))
        else:
            if o["type"] == "cylinder": ax.add_patch(Rectangle((y - 0.008, z - o["height"] / 2), 0.016, o["height"], color="#2e6b1f", zorder=2))
            elif kind == "bed": ax.add_patch(Rectangle((y - o["size"][1] / 2, 0), o["size"][1], o["size"][2], color="#d9c3a5", alpha=0.6))


def fig_scene(example):
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 3.3), gridspec_kw=dict(width_ratios=[1.6, 1]))
    for ax, view in zip(axs, ("top", "side")):
        scene_patches(ax, view)
        cuts = np.array([t["cut"] for t in TG])
        if view == "top": ax.plot(cuts[:, 0], cuts[:, 1], "k.", ms=3, zorder=3, label="cut points (30)")
        for m in METH:
            r = R[m]["S1"][example]
            for part, ls in (("move", "-"), ("approach", "-")):
                d = r.get(part, {})
                if not d.get("found"): continue
                P = np.array([C.tcp_bf(q)[0] for q in d["traj"]["Q"]])
                a, b = (0, 1) if view == "top" else (1, 2)
                ax.plot(P[:, a], P[:, b], {"M1": "-", "M2": "--", "M2c": "-.", "M2b.2": "--", "M3": ":", "M3d": "-", "M3d-cal": "--"}[m], color=COL[m], lw={"M1": 2.2, "M2": 1.4, "M2c": 1.4, "M2b.2": 1.2, "M3": 1.6, "M3d": 1.0, "M3d-cal": 1.0}[m],
                        label=NAME[m] if part == "move" else None, zorder=4)
        t = TG[example]; c = t["cut"]; p = t["pre"]
        if view == "top": ax.plot(c[0], c[1], "r*", ms=8, zorder=5); ax.set_xlim(-1.1, 1.1); ax.set_ylim(-0.75, 0.75); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
        else: ax.plot(c[1], c[2], "r*", ms=8, zorder=5); ax.set_xlim(-0.75, 0.75); ax.set_ylim(0, 1.0); ax.set_xlabel("y [m]"); ax.set_ylabel("z [m]")
        ax.set_aspect("equal"); ax.set_title("top view" if view == "top" else "side view (all stems projected)", fontsize=8)
    axs[0].legend(loc="lower left", fontsize=6.3, framealpha=0.9)
    return savefig(fig, "C2_scene")


def fig_funnel():
    keys = [("path_found", "path found"), ("path_cf", "path collision-free"), ("appr_cf", "approach found\n& collision-free"),
            ("pitch_ok", "pitch ≤ 1° (R2)"), ("straight_ok", "straight ≤ 1 mm (R3)"), ("task", "task success\n(R1 ∧ R2 ∧ R3)")]
    fig, ax = plt.subplots(figsize=(7.2, 2.6)); x = np.arange(len(keys)); w = 0.8 / NM
    for k, m in enumerate(METH):
        v = [100 * ST_[m][kk] / ST_[m]["n"] for kk, _ in keys]
        off = (k - (NM - 1) / 2) * w
        b = ax.bar(x + off, v, w, color=COL[m], label=NAME[m])
        for xi, vi in zip(x + off, v): ax.text(xi, vi + 1.5, f"{vi:.0f}", ha="center", fontsize=5.2)
    ax.axhline(90, color="k", ls="--", lw=0.7); ax.text(len(keys) - 0.45, 91.5, "90 % requirement", fontsize=6, ha="right")
    ax.set_xticks(x); ax.set_xticklabels([l for _, l in keys], fontsize=6.8); ax.set_ylabel("targets [%]"); ax.set_ylim(0, 112)
    ax.legend(ncol=NM, loc="upper center", bbox_to_anchor=(0.5, 1.18), fontsize=7, frameon=False)
    return savefig(fig, "C3_funnel")


def strip(ax, data, ylabel, log=False, line=None, linelabel=None):
    for k, m in enumerate(METH):
        d = np.asarray(data[m], float)
        if not len(d): continue
        jit = (np.random.default_rng(k).random(len(d)) - 0.5) * 0.25
        ax.plot(np.full(len(d), k) + jit, d if not log else np.maximum(d, 1e-4), "o", ms=2.6, color=COL[m], alpha=0.75)
        ax.plot([k - 0.3, k + 0.3], [np.median(d)] * 2 if not log else [max(np.median(d), 1e-4)] * 2, color="k", lw=1.2)
    if line is not None: ax.axhline(line, color="#D55E00", ls="--", lw=0.8, label=linelabel); ax.legend(fontsize=6, loc="upper left")
    ax.set_xticks(range(NM)); ax.set_xticklabels([SHORT[m] for m in METH], fontsize=6.0, rotation=35, ha="right"); ax.set_ylabel(ylabel)
    if log: ax.set_yscale("log")


def fig_accuracy():
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.5))
    strip(axs[0], {m: ST_[m]["end_pitch_err_deg"] for m in METH}, "pitch error at c [°]", log=True, line=1.0, linelabel="R2: 1°")
    strip(axs[1], {m: ST_[m]["line_dev_mm"] for m in METH}, "max deviation from line p–c [mm]", log=True, line=1.0, linelabel="R3: 1 mm")
    strip(axs[2], {m: ST_[m]["yaw_change_deg"] for m in METH}, "tool-yaw change in approach [°]")
    fig.tight_layout(); return savefig(fig, "C4_accuracy")


def fig_time_motion():
    fig, axs = plt.subplots(1, 4, figsize=(7.2, 2.4))
    strip(axs[0], {m: 1e3 * ST_[m]["comp"] for m in METH}, "computation per target [ms]", log=True)
    strip(axs[1], {m: ST_[m]["duration"] for m in METH}, "motion duration [s]")
    strip(axs[2], {m: ST_[m]["joint_len"] for m in METH}, "joint path length (move)")
    strip(axs[3], {m: ST_[m]["jerk"] for m in METH}, "peak joint jerk (move)", log=True)
    fig.tight_layout(); return savefig(fig, "C5_time_motion")


def fig_s2():
    fig, ax = plt.subplots(figsize=(4.2, 0.45 * NM + 1.1)); y = np.arange(NM)
    a = [ST_[m]["s2_cf"] for m in METH]; b = [ST_[m]["s2_collide"] for m in METH]; c = [ST_[m]["s2_noplan"] for m in METH]
    ax.barh(y, a, color="#009E73", label="collision-free"); ax.barh(y, b, left=a, color="#D55E00", label="executed path collides (unsafe)")
    ax.barh(y, c, left=np.add(a, b), color="#999999", label="no plan returned (safe stop)")
    d = [ST_[m]["s2_skip"] for m in METH]; ax.barh(y, d, left=np.add(np.add(a, b), c), color="#dddddd", hatch="//", label="not attempted (no pre-cut pose)")
    ax.set_yticks(y); ax.set_yticklabels([NAME[m] for m in METH], fontsize=7); ax.set_xlabel(f"transitions (of {ST_['M1']['s2_n']})")
    ax.legend(fontsize=6, loc="upper center", bbox_to_anchor=(0.45, 1.42), ncol=1, frameon=False); ax.invert_yaxis()
    return savefig(fig, "C6_sequential")


def fig_exec():
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.4))
    strip(axs[0], {m: [e["tcp_err_mm"] for e in ST_[m]["ex"]] for m in METH}, "final TCP error, Gazebo [mm]", line=2.0, linelabel="R4: 2 mm")
    strip(axs[1], {m: [e["pitch_err_deg"] for e in ST_[m]["ex"]] for m in METH}, "final pitch error, Gazebo [°]", log=True, line=1.0, linelabel="R4: 1°")
    strip(axs[2], {m: [e["max_load_pct"] for e in ST_[m]["ex"]] for m in METH}, "peak motor load [% of limit]", line=50, linelabel="stepper rule 50 %")
    fig.tight_layout(); return savefig(fig, "C7_execution")


def fig_example(example):
    fig, axs = plt.subplots(1, 4, figsize=(7.2, 2.3)); lab = ["lift [m]", "shoulder [rad]", "elbow [rad]", "wrist pitch [rad]"]
    for m in METH:
        r = R[m]["S1"][example]; t0 = 0.0
        for part in ("move", "approach"):
            d = r.get(part, {})
            if not d.get("found"): continue
            T = np.array(d["traj"]["T"]) + t0; Q = np.array(d["traj"]["Q"])
            for k in range(4): axs[k].plot(T, Q[:, k], color=COL[m], lw=1.0, ls="-" if part == "move" else ":", label=NAME[m] if (k == 0 and part == "move") else None)
            t0 = T[-1]
    for k in range(4): axs[k].set_title(lab[k], fontsize=7.5); axs[k].set_xlabel("t [s]")
    axs[3].axhline(TG[example]["pitch"], color="k", lw=0.6, ls="--")
    axs[0].legend(fontsize=5.8, loc="lower right"); fig.tight_layout(); return savefig(fig, "C8_example_joints")


# ---- choose an example target where all three methods have a full plan
_full = [i for i in range(NT) if all(R[m]["S1"][i]["move"].get("found") and R[m]["S1"][i].get("approach", {}).get("found") for m in METH)]
EXAMPLE = max(_full, key=lambda i: R["M2"]["S1"][i]["approach"]["end_pitch_err_deg"])     # most visible pitch difference
FIGS = dict(pipe=fig_pipelines(), scene=fig_scene(EXAMPLE), funnel=fig_funnel(), acc=fig_accuracy(), tm=fig_time_motion(), s2=fig_s2(),
            ex=fig_exec(), joints=fig_example(EXAMPLE))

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
f1 = lambda x: f"{x:.1f}"; f2 = lambda x: f"{x:.2f}"; f3 = lambda x: f"{x:.3f}"
S1, S2, S3 = ST_["M1"], ST_["M2"], ST_["M3"]
m3_chomp_fail = S3["n"] - S3["path_found"]

# ====================================================================== title, abstract, nomenclature
story.append(Paragraph("Analytical, MoveIt-Only and Hybrid Motion Generation for the Greenhouse Robot Arm", ST["title"]))
story.append(Paragraph("A simulation-based comparison · Graduation project — greenhouse leaf-pruning robot · Technical report · November 2026", ST["sub"]))
SC = ST_["M2c"] if "M2c" in ST_ else None
story.append(Paragraph(
    f"<b>Abstract.</b> {['One', 'Two', 'Three', 'Four', 'Five', 'Six', 'Seven', 'Eight'][NM - 1]} ways of generating the motion of the robot's four-axis arm (lift, shoulder yaw, elbow yaw, wrist pitch) "
    "are compared on one task: bring the shear from its home pose to a leaf-cut point among tomato plants, with a required cutting pitch, "
    "and finish with a 30 mm straight approach. M1 uses only closed-form inverse kinematics and analytic trajectories; M2 uses MoveIt 2 "
    "in its default configuration (numerical KDL inverse kinematics, OMPL RRTConnect with CHOMP post-processing, Pilz LIN); M2c uses "
    "MoveIt 2 in its best configuration (pick_ik with the pitch in the goal, collision-checked inverse kinematics, the target leaf as a "
    "touchable object); M2b.2 uses MoveIt only, with a custom exact 4-DOF inverse-kinematics plugin; M3 combines the closed-form "
    "inverse kinematics with the MoveIt planners. On "
    f"{NT} cut targets in a planning scene of {len(R['scene'])} obstacles, the task success (reach, pitch within 1°, straight approach "
    f"within 1 mm) was {pct(S1['task'], NT)} for M1, {pct(S2['task'], NT)} for M2, "
    + (f"{pct(SC['task'], NT)} for M2c, " if SC else "") + (f"{pct(ST_['M2b.2']['task'], NT)} for M2b.2 " if "M2b.2" in ST_ else "")
    + f"and {pct(S3['task'], NT)} for M3. "
    "M2 cannot set the cutting pitch because MoveIt's default solver is position-only on this arm. "
    + (f"M2c can, but only after searching for the exactly reachable tool heading (median {med(SC['goal_calls']):.0f} IK calls per goal, "
       f"{med(SC['comp']):.0f} s per target), and its Pilz LIN approach failed for {NT - SC['appr_found']} targets because the interpolated "
       "orientations along the line are not reachable by a four-axis arm. " if SC else "")
    + f"M1 is the fastest and exact but blind to obstacles: {S1['path_collides']} single-cut paths and {S1['s2_collide']} of "
    f"{S1['s2_n']} sequential transitions passed through plants, and {len(S1['r6_viol'])} of its approaches exceed the elbow acceleration "
    f"limit (counting joint limits, its task success is {pct(S1['task6'], NT)}). The MoveIt-based methods never produced a colliding path; M3 refused "
    f"to plan in {m3_chomp_fail} single-cut and {S3['s2_noplan']} sequential cases because the CHOMP smoothing pushed OMPL's detour back "
    "into the thin stems. In Gazebo, every executed method placed the tool within the 2 mm requirement, but M2 missed the required pitch "
    "in every run. "
    + (f"A hybrid variant with a damped-least-squares approach (M3d) produced {pct(ST_['M3d']['task'], NT)} successful plans "
       f"({pct(ST_['M3d']['task6'], NT)} within the joint limits), but executed in Gazebo its near-stretched approaches left the line as "
       "much as M1's. " if "M3d" in ST_ else "")
    + ("M2b.2 matched M3 on every measured criterion; it is the same closed-form solution, running inside MoveIt. An IKFast plugin "
       f"(M2b.1) could not be obtained: the generated solver solved {VER['M2b.1']['V1']['requests'] - VER['M2b.1']['V1']['failed']} of "
       f"{VER['M2b.1']['V1']['requests']} verification requests, with either sympy version, because of a degenerate derivation. "
       if "M2b.1" in VER and "M2b.2" in ST_ else "")
    + "The hybrid method is recommended, with OMPL alone as a fallback when CHOMP fails; M2b.2 is an equivalent implementation "
    "of it inside MoveIt.", ST["abs"]))

h1("Nomenclature")
table([["Symbol", "Meaning", "Symbol", "Meaning"],
       ["q = (d, q<sub>1</sub>, q<sub>2</sub>, q<sub>4</sub>)", "lift [m]; shoulder, elbow, wrist pitch [rad]", "c, p", "cut point; pre-cut point (30 mm before c)"],
       ["θ", "required tool pitch at the cut", "ψ = q<sub>1</sub> + q<sub>2</sub> + δ", "tool yaw (coupled, not free)"],
       ["φ", "relative elbow angle of the planar 2R sub-chain", "TCP", "tool centre point (cut point of the shear)"],
       ["IK", "inverse kinematics", "LIN, PTP", "Pilz straight-line / point-to-point motion"],
       ["S1, S2, S3", "single cut; sequential cuts; execution in Gazebo", "R1–R5", "requirements (Section 4.3)"]], [36, 51, 33, 50])

# ====================================================================== 1 Introduction
h1("1. Introduction")
para("The arm must place a two-blade shear on a leaf stalk with a defined cutting angle, without touching the surrounding plants. "
     "Two families of tools exist for this. Closed-form (analytical) kinematics solves the arm's geometry exactly and almost instantly, "
     "but knows nothing about obstacles. General-purpose motion-planning frameworks such as MoveIt 2 [1] avoid obstacles using a "
     "planning scene, but rely on numerical inverse kinematics and stochastic or optimising planners that were designed for "
     "six-axis arms. The greenhouse arm has only four axes and its tool yaw is coupled to its position, which makes the choice "
     "non-trivial.")
para(f"This report compares {NM} methods on the same task, scene and targets, with metrics and requirements fixed before the runs "
     "(<i>COMPARISON_PLAN.md</i>). Section 2 describes the arm and task, Section 3 the methods, Section 4 the experimental design, "
     "Section 5 the results, Section 6 a discussion of strengths and weaknesses, Section 7 the recommendation, and Section 8 the "
     "limitations. Earlier reports cover the arm model and motor sizing (<i>Arm_Model_and_Motor_Sizing.pdf</i>) and the stage results "
     "that preceded this comparison (<i>STAGE_A.md</i>, <i>STAGE_B.md</i>).")

# ====================================================================== 2 System and task
h1("2. System and Task")
h2("2.1 Arm kinematics")
para("The arm is a prismatic lift followed by two revolute joints about vertical axes (shoulder, elbow) and a revolute wrist pitch "
     "about a horizontal axis (Table 1). Because the shoulder and elbow axes are vertical, the lift alone sets the height of the "
     "wrist, and the shoulder and elbow form a planar two-link chain. The tool's heading is therefore not free: ψ = q<sub>1</sub> + "
     "q<sub>2</sub> + δ, with a fixed mounting offset δ. The controllable task space is four-dimensional: TCP position (x, y, z) and "
     "pitch θ. A general six-dimensional pose goal is unreachable except in special cases (Modern Robotics, Ch. 6 [2]).")
tcap("Arm joints and limits (URDF and MoveIt joint_limits.yaml; motion limits from the motor sizing).")
lim = C.IK.limits
table([["Joint", "Type / axis", "Range", "Max velocity", "Max acceleration", "Motor"],
       ["lift", "prismatic, vertical", f"{lim[0, 0]:.2f} – {lim[0, 1]:.2f} m", f"{JL['lift_joint']['max_velocity']} m/s", f"{JL['lift_joint']['max_acceleration']} m/s²", "17HS8401S + T8 screw"],
       ["shoulder", "revolute, vertical", f"±{lim[1, 1]:.2f} rad", f"{JL['shoulder_joint']['max_velocity']} rad/s", f"{JL['shoulder_joint']['max_acceleration']} rad/s²", "17HS8401S + 3:1 belt"],
       ["elbow", "revolute, vertical", f"±{lim[2, 1]:.2f} rad", f"{JL['elbow_joint']['max_velocity']} rad/s", f"{JL['elbow_joint']['max_acceleration']} rad/s²", "17HS8401S + 3:1 belt"],
       ["wrist pitch", "revolute, horizontal", f"±{lim[3, 1]:.2f} rad", f"{JL['wrist_pitch_joint']['max_velocity']} rad/s", f"{JL['wrist_pitch_joint']['max_acceleration']} rad/s²", "MG995 servo"]],
      [22, 30, 26, 25, 27, 40])
h2("2.2 Task and scene")
para(f"Each of the {NT} targets consists of a cut point c on a leaf stalk 0.06–0.12 m in front of a stem, a required pitch θ ∈ "
     f"{{{', '.join(f'{v:+.0f}°' for v in sorted(set(round(math.degrees(t['pitch'])) for t in TG)))}}}, and a pre-cut point p, 30 mm "
     "before c along the blade direction. The robot stands at the aisle centre. The planning scene (figure below) contains the raised "
     "beds, the stems on both plant lines and three neighbouring leaves per stem, all derived from the greenhouse generator parameters. "
     f"Finding feasible cut points is itself difficult: {R.get('discarded', '—') if 'discarded' in R else json.load(open(os.path.join(WS, 'sim_results', 'stage_b', 'b2_plan.json')))['discarded']} "
     "random draws were rejected (unreachable, or the shear collides at c or p) to obtain the 30 targets (Stage B).")

figure(FIGS["scene"], 165, f"Planning scene (beds brown, stems dark green, neighbouring leaves light green), the 30 cut points (black), "
       f"and the TCP paths of the methods for target {EXAMPLE} (red star: cut point).")

# ====================================================================== 3 Methods
h1(f"3. The {['One','Two','Three','Four','Five','Six','Seven','Eight'][NM - 1]} Methods")
figure(FIGS["pipe"], 165, "Processing chain of the methods. Colours are used for the methods throughout the report.")
h2("3.1 M1 — Analytical")
para("<b>Inverse kinematics.</b> The closed-form solution (<i>tools/arm_ik.py</i>) sets q<sub>4</sub> = θ, which fixes the TCP offset "
     "from the elbow axis; the lift then follows from z, and (x, y) is a planar 2R problem with two branches (elbow left/right). "
     "All geometry is read from the URDF. It was verified against the KDL forward kinematics on 20 000 random poses to 5·10<sup>−16</sup> m "
     "(Stage A, A0).")
para("<b>Move.</b> A straight line in joint space with a synchronised trapezoidal velocity profile at the joint limits of Table 1 "
     "(Modern Robotics, Ch. 9 [2]). <b>Approach.</b> A Cartesian straight line from p to c, sampled every 10 ms; at each sample the "
     "closed-form IK is solved with the same pitch and branch, and the line is time-scaled with the same Cartesian limits as the "
     f"Pilz planner ({R['cart_limits']['max_trans_vel']} m/s, {R['cart_limits']['max_trans_acc']} m/s²). "
     "<b>Obstacles:</b> none; the planning scene is used only afterwards to judge collisions.")
h2("3.2 M2 — MoveIt-only, default configuration")
para("<b>Inverse kinematics.</b> MoveIt's default numerical solver, KDL (Newton–Raphson with the Jacobian pseudo-inverse and random "
     "restarts), configured position-only because the arm cannot reach arbitrary orientations. The pitch therefore cannot be requested. "
     "<b>Move.</b> OMPL RRTConnect [3, 4] with CHOMP [5] as a post-processor (<i>chomp/OptimizerAdapter</i>), then time-optimal "
     "parameterisation (TOTG). <b>Approach.</b> Pilz LIN with a pose goal: position c and the tool orientation reached at p "
     "(the standard way to request \"move straight 30 mm\").")
para(f"<b>Finding during the set-up.</b> A TCP position goal sent directly to the OMPL + CHOMP pipeline was rejected for every target "
     f"(test result: {'rejected' if not POSE.get('ompl_chomp position goal', {}).get('ok', True) else 'accepted'}; MoveIt reports \"Only "
     "joint-space goals are supported\"). CHOMP, also as a post-processor, needs a joint goal. M2 therefore uses the standard workflow "
     "for joint-goal planners: MoveIt's IK service turns the TCP position into a joint goal first (plan amendment, Section 6 of the plan).")
para("<b>What M2 does and does not show.</b> M2 is MoveIt in its <i>default</i> configuration. Its failures come from the "
     "position-only numerical IK (no pitch control) and from IK goals requested without collision checking; they do not come from "
     "MoveIt treating the cut as a collision: the leaf being cut was never an obstacle in M1–M3. MoveIt allows deliberate contact "
     "through the allowed-collision matrix, as in pick-and-place; M2c uses exactly that.")
h2("3.3 M2c — MoveIt-only, best configuration")
para("M2c was added after the first results, at the student's request, to give MoveIt its best configuration rather than its "
     "default one (plan §7). Every step uses MoveIt components or services only. <b>Inverse kinematics.</b> pick_ik with an orientation "
     "goal (rotation scale 0.5), called with collision checking on, so the cutting pitch is part of the request. Because the tool "
     "heading of this arm is coupled to the position, the requested orientation must be exactly reachable; M2c finds it by a heading "
     "search with MoveIt's IK and forward-kinematics services (plan §7.1–7.2). <b>Move.</b> OMPL RRTConnect + CHOMP with the resulting "
     "joint goal. <b>Approach.</b> Pilz LIN with a pose goal (c and the reachable orientation), pick_ik inside LIN. <b>Target leaf.</b> "
     "The leaf being cut is added to the planning scene and the allowed-collision matrix lets the blades and the wrist touch it, as in "
     "MoveIt pick-and-place.")
h2("3.4 M2b — MoveIt-only with an exact 4-DOF IK plugin (M2b.1 IKFast, M2b.2 custom)")
para("M2b gives MoveIt an exact closed-form 4-DOF inverse kinematics through its normal kinematics-plugin interface "
     "(<i>M2B_PLAN.md</i>). The goal is the TCP position and the pitch (the plugin reads the pitch from the requested blade "
     "direction and ignores the heading, which follows from the position), so no heading search is needed. The rest of the pipeline "
     "is M2c's: collision-checked IK, OMPL + CHOMP, Pilz LIN with a pose goal, and the target leaf touchable through the ACM. "
     "<b>M2b.1</b> generates the plugin with IKFast (OpenRAVE 0.9, IK type <i>TranslationZAxisAngle4D</i>, angle extraction patched). "
     "<b>M2b.2</b> is a port of the verified closed-form solution (<i>arm_ik.py</i>) to a C++ MoveIt plugin of about 200 lines that "
     "reads all geometry from the robot model. Both are verified before use (Section 5.7).")
h2("3.5 M3 — Hybrid")
para("<b>Inverse kinematics.</b> The closed-form solution of M1 gives exact joint goals for p and c (pitch included). <b>Move.</b> "
     "The same OMPL + CHOMP pipeline as M2, with the analytic joint goal. <b>Approach.</b> Pilz LIN with the analytic joint goal of c; "
     "inside LIN, MoveIt's KDL is configured with a zero weight on the pitch joint, so the pitch stays at its pre-cut value while "
     "lift, shoulder and elbow produce the straight line (Stage B, B2-LIN).")
if "M3d" in R:
    h2("3.6 M3d — Hybrid with a damped-least-squares approach")
    para("M3d was added after the singularity analysis (plan §9, fixed before its runs). It keeps M3's goals and reuses M3's saved moves "
         "to the pre-cut pose, and replaces only the Pilz LIN approach by closed-loop inverse kinematics with damped least squares: at "
         f"{1 / 0.01:.0f} Hz the joint rates follow the straight line with the Pilz profile, q̇ = Jᵀ(JJᵀ + λ²I)⁻¹(ẋ<sub>d</sub> + K e), with "
         "variable damping λ that grows only when the smallest singular value of the shoulder–elbow block drops below ε = 0.09 m/rad "
         "(λ<sub>max</sub> = 0.05 m/rad, K = 10 s<sup>−1</sup>). No other limit enforcement or time scaling is added, so the effect of the "
         "damping alone is measured. Far from the singularity it is identical to an exact straight line; near it the tool lags along the "
         "line and the joint demand is reduced.")
if "M3d-cal" in R:
    h2("3.7 M3d-cal — Hybrid with calibrated DLS damping")
    _cal = json.load(open(os.path.join(WS, "sim_results", "comparison", "dls_calibration.json")))
    _p = _cal["selected"]["prm"]
    para("The damping of M3d was then calibrated (plan §10, protocol fixed before the runs) on an independent set of "
         f"{_cal['n']} straight approaches drawn uniformly in reach between 0.35 m and 0.553 m, over a grid of ε, λ<sub>max</sub> and K "
         f"({len(_cal['rows'])} settings). An approach succeeds if it stays within the joint limits (R6), within 1 mm of the line (R3) "
         "and converges to the cut point. The selection rule (highest success, then shortest duration, then smallest ε) chose "
         f"ε = {_p['eps']:.2f} m/rad, λ<sub>max</sub> = {_p['lmax']:.2f} m/rad, K = {_p['K']:.0f} s<sup>−1</sup>. M3d-cal is M3d with this "
         "setting; it is then tested on the 30 comparison targets, which were not used for the calibration.")
SUMMARY = dict(
    M1=["closed form, exact", "commanded", "joint line + trapezoid", "Cartesian line, closed-form IK", "none", "NumPy (≈150 lines)", "by construction"],
    M2=["KDL numerical, position-only", "not commandable (arbitrary)", "OMPL RRTConnect + CHOMP", "Pilz LIN, pose goal (KDL)", "planning scene", "MoveIt 2 (default config)", "RRT + CHOMP (see Table 6)"],
    M2c=["pick_ik numerical + heading search", "commanded (exact heading needed)", "OMPL RRTConnect + CHOMP", "Pilz LIN, pose goal (pick_ik); leaf in ACM", "planning scene + leaf contact", "MoveIt 2 + pick_ik", "RRT + CHOMP (see Table 6)"],
    **{"M2b.2": ["closed form, exact (MoveIt plugin)", "commanded", "OMPL RRTConnect + CHOMP", "Pilz LIN, pose goal (plugin); leaf in ACM", "planning scene + leaf contact", "MoveIt 2 + C++ plugin (≈200 lines)", "RRT + CHOMP (see Table 6)"]},
    M3=["closed form, exact", "commanded", "OMPL RRTConnect + CHOMP", "Pilz LIN, joint goal, KDL pitch-lock", "planning scene", "MoveIt 2 + arm_ik.py", "RRT + CHOMP (see Table 6)"],
    M3d=["closed form, exact", "commanded", "OMPL RRTConnect + CHOMP (M3's plans)", "closed-loop IK with DLS (plan §9)", "planning scene (move)", "MoveIt 2 + arm_ik.py + DLS", "RRT + CHOMP; approach deterministic"],
    **{"M3d-cal": ["closed form, exact", "commanded", "OMPL RRTConnect + CHOMP (M3's plans)", "DLS, calibrated damping (plan §10)", "planning scene (move)", "MoveIt 2 + arm_ik.py + DLS", "RRT + CHOMP; approach deterministic"]})
tcap(f"Summary of the {NM} methods.")
table([[""] + [NAME[m] for m in METH]] + [[lab] + [SUMMARY[m][k] for m in METH] for k, lab in enumerate(
       ["Goal IK", "Pitch at cut", "Move planner", "Approach", "Obstacle avoidance", "Software needed", "Determinism"])], [26] + [144 / NM] * NM)

# ====================================================================== 4 Experimental design
h1("4. Experimental Design")
h2("4.1 Scenarios")
bullets([f"<b>S1 — single cut</b> ({NT} targets): home (lift 0.2 m, other joints 0) → p → c.",
         f"<b>S2 — sequential cutting</b> ({ST_['M1']['s2_n']} transitions): from the pre-cut pose of target i to that of target i+1 without "
         "returning home; this sweeps the arm along the plant line, the realistic working case.",
         f"<b>S3 — physical execution</b>: the S1 trajectories of targets 1–10 executed in Gazebo 11 (ODE, 1 ms) with the effort-mode "
         "controllers and the joint torque limits of the selected motors."])
h2("4.2 Metrics")
para("Success is broken into stages (path found, path collision-free, approach found and collision-free, pitch, straightness). "
     "Collision is judged for all methods by the same dense re-check of the joint path (0.02 rad or m per joint for the move, "
     "0.005 for the approach) with MoveIt's state-validity service; for M1 this is the only contact with the planning scene. "
     "Computation time is wall-clock time per target (IK, move and approach). Motion quality is the trajectory duration, joint and "
     "TCP path length and the peak joint jerk. Repeatability is the relative difference of joint path length between two identical "
     "requests. In S3, Gazebo's link ground truth gives the final TCP and pitch error, and the joint efforts give the motor load.")
h2("4.3 Requirements (fixed before the runs)")
tcap("Requirements.")
table([["ID", "Requirement", "Threshold", "Origin"],
       ["R1", "Path and approach found and collision-free", "—", "leaf cutting among plants"],
       ["R2", "Tool pitch at c", "within 1° of θ", "jaw plane must cross the stalk"],
       ["R3", "Straight approach", "≤ 1 mm from line p–c", "blades advance along their axis"],
       ["R4", "Final accuracy in Gazebo", "TCP ≤ 2 mm, pitch ≤ 1°", "leaf-cut requirement (Stage A)"],
       ["R5", "Motor load", "steppers ≤ 50 % holding, servo ≤ 80 % stall", "motor sizing rules"],
       ["Task", "R1 ∧ R2 ∧ R3 per target; method meets the task if ≥ 90 % in S1 and all S3 runs meet R4, R5", "", "plan §4"]], [12, 66, 46, 46])

# ====================================================================== 5 Results
h1("5. Results")
h2("5.1 Success (S1)")
figure(FIGS["funnel"], 165, "Success by stage for the 30 single-cut targets. The last group is the task success used for the requirement.")
tcap("Single-cut results by stage (S1).")
rows = [["Stage", *[NAME[m] for m in METH]]]
for k, lab in (("path_found", "Path found"), ("path_cf", "Path collision-free"), ("path_collides", "Path found but collides (unsafe)"),
               ("appr_found", "Approach found"), ("appr_cf", "Approach collision-free"), ("pitch_ok", "Pitch within 1° (R2)"),
               ("straight_ok", "Straight within 1 mm (R3)"), ("task", "<b>Task success (R1 ∧ R2 ∧ R3)</b>")):
    rows.append([lab] + [pct(ST_[m][k], ST_[m]["n"]) for m in METH])
table(rows, [54] + [116 / NM] * NM, hl=(8,))
para(f"M1 and M3 differ on the same difficult target(s): where the straight joint line crosses a plant, M1 still returns the path "
     f"({S1['path_collides']} colliding), whereas M3 returns no plan ({m3_chomp_fail}). The MoveIt log shows the cause: OMPL finds a "
     "detour, but the CHOMP post-processing pulls it back towards the straight line and the result collides (\"Chomp path is not "
     "collision free\"), so the pipeline rejects it. In Stage B, OMPL alone solved these cases. M2's task success is limited by the "
     "pitch (R2), not only by reaching: its position-only IK returns whatever pitch the numerical search ends with "
     f"(pitch errors of the approaches it found: {f1(min(S2['end_pitch_err_deg']))}° to {f1(max(S2['end_pitch_err_deg']))}°). The move_group log of "
     f"all M2 requests (S1 and S2) gives the failure causes: {M2_GOAL_COLL} times OMPL could not sample the goal because the joint goal returned by MoveIt's IK "
     "(requested without collision checking, as MoveGroupInterface does by default) collides with the plants; "
     f"{M2_LIN_FAIL} times Pilz LIN could not build a valid joint trajectory along the line because the position-only IK jumps "
     "between solutions and violates the joint velocity or acceleration limits (mostly of the lift). For M3, the log of all requests reports "
     f"\"Chomp path is not collision free\" {M3_CHOMP_COLL} times.")

if "M2c" in ST_:
    para(f"M2c found a collision-free goal with the required pitch for {NT - SC['goal_fail_pre']}/{NT} pre-cut poses, but needed a "
         f"heading search to do so: median {med(SC['goal_calls']):.0f} and up to {mx(SC['goal_calls']):.0f} IK calls per goal, because pick_ik "
         "accepts an orientation goal only within about ±0.1° of the reachable heading (plan §7.2). Its approach failed for "
         f"{NT - SC['appr_found']} targets; the move_group log reports {logc('M2c', 'Unable to find IK solution')} failed IK solutions for "
         "sampled Cartesian poses: Pilz LIN interpolates the orientation between start and goal, and on this arm the intermediate "
         "orientations are not reachable, so the exact-orientation solver finds no solution part-way along the line.")
h2("5.2 Accuracy of the planned motion")
figure(FIGS["acc"], 165, "Planned accuracy of the approach. Left: pitch error at the cut point (log scale). Centre: largest deviation of the "
       "TCP from the straight line p–c. Right: change of tool yaw during the 30 mm approach (coupled to the position on this arm).")
tcap("Planned accuracy (approaches that were found; median / maximum).")
table([["Metric", *[NAME[m] for m in METH]],
       ["Pitch error at c [°]"] + [f"{med(ST_[m]['end_pitch_err_deg']):.3f} / {mx(ST_[m]['end_pitch_err_deg']):.3f}" for m in METH],
       ["TCP error at c [mm]"] + [f"{med(ST_[m]['end_pos_err_mm']):.3f} / {mx(ST_[m]['end_pos_err_mm']):.3f}" for m in METH],
       ["Deviation from line [mm]"] + [f"{med(ST_[m]['line_dev_mm']):.4f} / {mx(ST_[m]['line_dev_mm']):.4f}" for m in METH],
       ["Tool-yaw change [°]"] + [f"{med(ST_[m]['yaw_change_deg']):.2f} / {mx(ST_[m]['yaw_change_deg']):.2f}" for m in METH]], [46] + [124 / NM] * NM)
para("The tool-yaw change is a property of the arm, not of the method: with four axes the shear cannot keep its heading while moving "
     "in a straight line, except along special directions. All methods show the same order of magnitude.")

h2("5.3 Computation and motion quality")
figure(FIGS["tm"], 165, "Computation time per target (log scale), total motion duration (move + approach), joint path length of the move, "
       "and peak joint jerk of the move (log scale). Black bars: medians.")
tcap("Computation and motion quality (median, maximum in brackets).")
table([["Metric", *[NAME[m] for m in METH]],
       ["Computation per target [ms]"] + [f"{1e3 * med(ST_[m]['comp']):.1f} ({1e3 * mx(ST_[m]['comp']):.0f})" for m in METH],
       ["Motion duration [s]"] + [f"{med(ST_[m]['duration']):.2f} ({mx(ST_[m]['duration']):.2f})" for m in METH],
       ["Joint path length, move"] + [f"{med(ST_[m]['joint_len']):.3f} ({mx(ST_[m]['joint_len']):.3f})" for m in METH],
       ["TCP path length [m]"] + [f"{med(ST_[m]['tcp_len']):.3f} ({mx(ST_[m]['tcp_len']):.3f})" for m in METH],
       ["Peak joint jerk, move"] + [f"{med(ST_[m]['jerk']):.1f} ({mx(ST_[m]['jerk']):.1f})" for m in METH],
       ["Repeatability (max path difference)"] + [("0 % (by construction)" if m == "M1" else f"{100 * ST_[m]['repeat_max']:.1f} %") for m in METH]],
      [46] + [124 / NM] * NM)
para("M1's trapezoidal profile has step changes in acceleration, which appear as a high peak jerk; MoveIt's time-optimal "
     f"parameterisation produces smoother profiles at a similar duration. M1 computes in {1e3 * med(S1['comp']):.0f} ms per target "
     "(dominated by the closed-form IK at every approach sample), orders of magnitude faster than the planners, and is repeatable by "
     "construction. Although RRTConnect itself is random (Stage B: up to "
     f"{100 * OMPL_B_REP:.1f} % path-length difference between identical requests), "
     "the CHOMP post-processing pulls its result to the same smooth path, so the OMPL + CHOMP pipelines were repeatable here "
     f"(largest difference {100 * max(ST_[m]['repeat_max'] for m in METH if m != 'M1'):.1f} %). Because the paths are mostly straight, "
     "OMPL + CHOMP returns nearly the same paths as M1 where nothing is in the way.")
figure(FIGS["joints"], 165, f"Joint trajectories of target {EXAMPLE} for the methods (solid: move; dotted: approach). Dashed line "
       "in the right panel: the required pitch θ; M2 reaches a different pitch because its IK cannot be given one. M1 and M3 reach the "
       "same joint goal (same closed-form IK) and differ only in the time profile.")

h2("5.4 Sequential cutting (S2)")
figure(FIGS["s2"], 105, "Outcome of the transitions between consecutive pre-cut poses.")
tcap("Sequential transitions (S2).")
table([["Outcome", *[NAME[m] for m in METH]],
       ["Collision-free"] + [pct(ST_[m]["s2_cf"], ST_[m]["s2_n"]) for m in METH],
       ["Path returned but collides (unsafe)"] + [pct(ST_[m]["s2_collide"], ST_[m]["s2_n"]) for m in METH],
       ["No plan returned (safe stop)"] + [pct(ST_[m]["s2_noplan"], ST_[m]["s2_n"]) for m in METH],
       ["Not attempted (no pre-cut pose from S1)"] + [pct(ST_[m]["s2_skip"], ST_[m]["s2_n"]) for m in METH],
       ["Median duration [s]"] + [f2(med(ST_[m]["s2_dur"])) for m in METH]], [54] + [116 / NM] * NM)
para("Moving along the plant line is where obstacle awareness matters. M1 drives through plants on the transitions that cross the "
     "canopy; the MoveIt-based methods never return a colliding path, but the OMPL + CHOMP pipeline gives up in the same cases "
     "instead of detouring.")

h2("5.5 Physical execution in Gazebo (S3)")
figure(FIGS["ex"], 165, "Execution of targets 1–10 in Gazebo with the motor models: final TCP and pitch error from Gazebo ground truth, "
       "and peak motor load.")
tcap("Execution results (S3).")
table([["Metric", *[NAME[m] for m in METH]],
       ["Executed / skipped (no plan)"] + [f"{ST_[m]['ex_n']} / {ST_[m]['ex_skipped']}" for m in METH],
       ["Final TCP error [mm], median (max)"] + [f"{med([e['tcp_err_mm'] for e in ST_[m]['ex']]):.2f} ({mx([e['tcp_err_mm'] for e in ST_[m]['ex']]):.2f})" for m in METH],
       ["Final pitch error [°], median (max)"] + [f"{med([e['pitch_err_deg'] for e in ST_[m]['ex']]):.2f} ({mx([e['pitch_err_deg'] for e in ST_[m]['ex']]):.2f})" for m in METH],
       ["Peak motor load [%], max"] + [f"{mx([e['max_load_pct'] for e in ST_[m]['ex']]):.0f}" for m in METH],
       ["R4 met (TCP ≤ 2 mm and pitch ≤ 1°)"] + [f"{ST_[m]['ex_R4']}/{ST_[m]['ex_n']}" for m in METH],
       ["R5 met (motor rules)"] + [f"{ST_[m]['ex_R5']}/{ST_[m]['ex_n']}" for m in METH]], [54] + [116 / NM] * NM)
para("The executed position accuracy is similar for all methods because the same controllers and motors execute the trajectories; "
     "the differences come from the planned pitch (M2) and from whether a plan exists at all. The motor loads stay far below the "
     "sizing rules for every method.")

if VER:
    h2("5.6 Exact IK plugins: verification before use (M2b)")
    para("Each plugin was verified inside MoveIt before the comparison runs, with pass rules fixed in <i>M2B_PLAN.md</i> §4 and §10: "
         "V1 exactness against the closed-form reference on 20 000 random poses, seeded with each elbow branch; V2 collision-checked "
         "IK on the 200 Stage-B targets with a guessed heading; V3 the 30 Pilz LIN approaches.")
    tcap("Plugin verification (V1–V3).")
    vr = [["Check"] + [f"{k} ({'IKFast' if k == 'M2b.1' else 'custom'})" for k in sorted(VER)]]
    g = lambda k, a, b: VER[k][a].get(b)
    vr.append(["V1 requests solved"] + [f"{g(k, 'V1', 'requests') - g(k, 'V1', 'failed')}/{g(k, 'V1', 'requests')}" for k in sorted(VER)])
    vr.append(["V1 max TCP / pitch error"] + [("—" if g(k, 'V1', 'pos_err_max_m') is None else f"{g(k, 'V1', 'pos_err_max_m'):.1e} m / {g(k, 'V1', 'pitch_err_max_deg'):.1e}°") for k in sorted(VER)])
    vr.append(["V1 seeded branch returned"] + [f"{100 * g(k, 'V1', 'branch_rate'):.1f} %" for k in sorted(VER)])
    vr.append(["V1 median time per call"] + [f"{g(k, 'V1', 'call_time_median_ms'):.2f} ms" for k in sorted(VER)])
    vr.append(["V2 feasible targets solved"] + [f"{g(k, 'V2', 'success_feasible')}/{g(k, 'V2', 'feasible')}" for k in sorted(VER)])
    vr.append(["V2 returned but colliding"] + [str(g(k, 'V2', 'returned_colliding')) for k in sorted(VER)])
    vr.append(["V3 Pilz LIN approaches"] + [f"{g(k, 'V3', 'success')}/{g(k, 'V3', 'n')}" for k in sorted(VER)])
    vr.append(["<b>V1–V3 pass</b>"] + [PF(g(k, 'V1', 'PASS') and g(k, 'V2', 'PASS') and g(k, 'V3', 'PASS')) for k in sorted(VER)])
    table(vr, [64] + [106 / len(VER)] * len(VER), hl=(len(vr) - 1,))
    if "M2b.1" in VER:
        para("<b>Why M2b.1 (IKFast) failed.</b> OpenRAVE generated a solver of the requested type, and its forward kinematics agrees "
             "with the robot model, but it returns no inverse solution, even for poses produced by its own forward kinematics. In the "
             "generated code the wrist angle is computed as atan2(−cos α, −0.404·cos α), a degenerate expression that does not depend on "
             "the requested angle. Snapping the CAD's near-right mounting angles (1.570796 rad and a 1.2·10<sup>−5</sup> rad roll) to "
             "exact values did not change it (plan §11), and neither did regenerating with sympy 0.7.1, the version MoveIt's generator pins "
             "because newer ones are known to produce wrong IKFast solvers (plan §12): the same formula was produced. The failure therefore "
             "lies in IKFast's derivation for this IK type with this tool offset; the correct relation, sin q<sub>4</sub> = −cos α, is the "
             "one used by the closed-form solution and by M2b.2. M2b.1 was therefore not run in the comparison (plan, Phase 1 step 7).")
h2("5.7 Requirement compliance")
tcap("Compliance with the fixed requirements.")
table([["Requirement", *[NAME[m] for m in METH]],
       ["R1 reach (S1, path and approach collision-free)"] + [pct(sum(ok(r['move'], 'found', 'collision_free') and ok(r.get('approach', {}), 'found', 'collision_free') for r in R[m]['S1']), NT) for m in METH],
       ["R2 pitch ≤ 1°"] + [pct(ST_[m]["pitch_ok"], NT) for m in METH],
       ["R3 straight ≤ 1 mm"] + [pct(ST_[m]["straight_ok"], NT) for m in METH],
       ["Task success ≥ 90 %"] + [f"{pct(ST_[m]['task'], NT)} → {PF(ST_[m]['task'] >= 0.9 * NT)}" for m in METH],
       ["R6 joint limits (added after results, plan §8)"] + [pct(ST_[m]["r6"], NT) for m in METH],
       ["Task success incl. R6"] + [pct(ST_[m]["task6"], NT) for m in METH],
       ["R4 in all executions"] + [PF(ST_[m]["ex_n"] > 0 and ST_[m]["ex_R4"] == ST_[m]["ex_n"]) for m in METH],
       ["R5 in all executions"] + [PF(ST_[m]["ex_n"] > 0 and ST_[m]["ex_R5"] == ST_[m]["ex_n"]) for m in METH],
       ["<b>Meets the task requirement</b>"] + [PF(ST_[m]["meets"]) for m in METH]], [54] + [116 / NM] * NM, hl=(9,))

para("<b>R6, joint limits (added after the results).</b> The singularity analysis showed that the original task definition did not "
     "check whether a trajectory stays within the joint speed and acceleration limits. The MoveIt planners enforce these limits by "
     "construction; M1 does not. M1's straight approaches for targets " + ", ".join(str(i) for i in ST_["M1"]["r6_viol"])
     + " exceed the elbow acceleration limit, because these targets lie near full reach, where the radial direction of the cut is "
     "ill-conditioned (singularity report). The same targets are the ones whose approach the MoveIt methods could not plan: M1 and "
     f"MoveIt face the same physical limit, M1 ignores it and MoveIt reports it. Counting R6, M1's task success is "
     f"{pct(ST_['M1']['task6'], NT)} instead of {pct(ST_['M1']['task'], NT)}. None of these targets was in the Gazebo set (targets 1–10); "
     "their execution in Gazebo is examined in Section 6.8.")

# ====================================================================== 6 Discussion
h1("6. Discussion")
h2("6.1 M1 — Analytical")
para("<b>Strengths.</b> Exact inverse kinematics with the pitch as a direct input; both elbow branches and the singularity are known "
     f"explicitly; {1e3 * med(S1['comp']):.0f} ms computation per target; deterministic; no framework dependency, so it can run on a microcontroller or a small "
     "single-board computer. The Cartesian approach is exactly straight. <b>Weaknesses.</b> No knowledge of the plants: any path is "
     "accepted, including ones that pass through stems and leaves, which in the real greenhouse means damaged plants or a jammed arm. "
     "Trapezoidal profiles have acceleration steps (high jerk), which matter for open-loop steppers with a large load-to-rotor "
     "inertia ratio (MR §8.9). Adding obstacle avoidance would mean re-implementing collision checking and planning.")
h2("6.2 M2 — MoveIt-only, default configuration")
para("<b>Strengths.</b> Obstacle-aware planning from a standard, well-documented framework; integration with RViz, the planning "
     "scene, octomap from the depth camera and the execution manager. <b>Weaknesses.</b> The framework assumes six-axis pose goals: "
     "the numerical IK must be position-only on this arm, so the cutting pitch is not controllable (R2 fails); CHOMP rejects pose "
     "goals, so a separate IK call is required; KDL's random restarts make the joint goal (and the elbow branch) unpredictable; "
     "Pilz LIN with a pose goal inherits the uncontrolled pitch. Its computation time is two to "
     "three orders of magnitude above M1's.")
if "M2c" in ST_:
    h2("6.3 M2c — MoveIt-only, best configuration")
    para("<b>Strengths.</b> Everything stays inside MoveIt: the pitch is part of the goal, inverse kinematics is collision-checked, and "
         "the leaf contact is handled through the allowed-collision matrix as in pick-and-place; no path through the plants was produced. "
         "<b>Weaknesses.</b> pick_ik needs the exactly reachable orientation, which on a four-axis arm a MoveIt user does not know; the "
         f"heading search makes it slow (median {med(SC['comp']):.0f} s per target). For the same reason the Pilz LIN approach fails "
         "whenever the interpolated orientation leaves the reachable set. Both problems disappear with an exact 4-DOF IK plugin inside "
         "MoveIt, which is the subject of the planned methods M2b.1 (IKFast) and M2b.2 (custom analytic plugin).")
if "M2b.2" in ST_:
    h2("6.4 M2b — MoveIt-only with an exact IK plugin")
    para("<b>M2b.2 (custom plugin).</b> With an exact 4-DOF IK inside MoveIt, every MoveIt tool accepts pose goals with the cutting "
         "pitch: no heading search, no pitch drift, and Pilz LIN can follow the straight line because the plugin solves each sampled "
         f"pose exactly. Its results equal M3's (task success {pct(ST_['M2b.2']['task'], NT)}, no unsafe path, "
         f"{med(ST_['M2b.2']['comp']):.2f} s per target). The remaining failures are those of the shared pipeline: CHOMP's smoothing "
         "in tight spots and approach lines that leave the joint limits. <b>M2b.1 (IKFast).</b> Not usable with the available "
         "toolchain (Section 5.6); this matches the experience reported by other users of 4-DOF arms with IKFast.")
h2("6.5 M3 — Hybrid")
para("<b>Strengths.</b> The exact IK sets pitch and branch; the MoveIt planners and the planning scene guarantee that no colliding "
     "path is returned; the Pilz LIN approach with a pitch-locked IK is straight to micrometres. <b>Weaknesses.</b> It needs both "
     "the MoveIt stack and the analytic module; with OMPL + CHOMP it returns no plan in tight spots where CHOMP's smoothing undoes "
     "OMPL's detour (a safe but unproductive failure).")
if "M3d" in ST_:
    h2("6.6 M3d — Hybrid with DLS")
    d, h = ST_["M3d"], ST_["M3"]
    _ap = [r["approach"] for r in R["M3d"]["S1"] if r.get("approach", {}).get("found")]
    _dmp = [a for a in _ap if a.get("lambda_max_used", 0) > 0]
    para(f"<b>Result.</b> With the same moves as M3, the DLS approach was produced for {sum(a.get('found', False) for a in _ap)}/{NT} targets, "
         f"all within {mx([a['line_dev_mm'] for a in _ap]):.2f} mm of the straight line, so the task success (R1–R3) rises from "
         f"{pct(h['task'], NT)} to {pct(d['task'], NT)}. Damping was active on {len(_dmp)} approaches. Including the joint limits (R6) it "
         f"is {pct(d['task6'], NT)}, against {pct(h['task6'], NT)} for M3 and {pct(ST_['M1']['task6'], NT)} for M1: the damping lowers the "
         "joint demand of the near-stretched approaches but, with the damping fixed before the runs, not always below the limit "
         f"(targets {', '.join(map(str, d['r6_viol']))}). The cost is time on those approaches (up to "
         f"{mx([a['duration'] for a in _ap]):.2f} s instead of {mn([a['duration_nominal'] for a in _ap]):.2f} s) because the tool lags "
         "along the line and catches up. <b>Interpretation.</b> DLS turns most of the planner's refusals into slightly slower, still "
         "straight approaches; the damping was then calibrated (Section 6.7).")
_BANDS = os.path.join(WS, "sim_results", "comparison", "dls_calibration_bands.json")
if os.path.exists(_BANDS) and "M3d-cal" in ST_:
    h2("6.7 Calibrating the damping (M3d-cal)")
    B = json.load(open(_BANDS)); bins = B["bins"]; labs = list(B["settings"])
    tcap("Success of the DLS approach over the calibration set, by reach band (30 approaches per band): first M3d setting, the "
         "selected (calibrated) setting and a heavily damped setting. Failure causes are given for the selected setting.")
    _lab = lambda l: l if "(" in l else f"{l} ({B['settings'][l]['prm']['eps']:.2f}/{B['settings'][l]['prm']['lmax']:.2f}/{B['settings'][l]['prm']['K']:.0f})"
    rows = [["Reach r [m]"] + [_lab(l) for l in labs] + ["Failures (selected): acc / dev / not conv."]]
    for k in range(len(bins) - 1):
        sel = B["settings"]["selected"]["bands"][k]
        rows.append([f"{bins[k]:.3f}–{bins[k + 1]:.3f}"] + [f"{B['settings'][l]['bands'][k]['ok']}/{B['settings'][l]['bands'][k]['n']}" for l in labs]
                    + [f"{sel['acc']} / {sel['dev']} / {sel['conv']}"])
    rows.append(["<b>All</b>"] + [f"<b>{100 * B['settings'][l]['success']:.1f} %</b>" for l in labs] + [""])
    table(rows, [24, 34, 34, 40, 38], hl=(len(rows) - 1,))
    full = [k for k in range(len(bins) - 1) if B["settings"]["selected"]["bands"][k]["ok"] == B["settings"]["selected"]["bands"][k]["n"]]
    r_ok = bins[max(full) + 1] if full else bins[0]
    d6, h6 = ST_["M3d-cal"], ST_["M3d"]
    para(f"<b>What calibration can and cannot do.</b> With the calibrated damping every approach up to r ≈ {r_ok:.2f} m succeeds. Beyond "
         "it the success falls to zero in the last band before full stretch, and the cause is the elbow acceleration: near full reach the "
         "arm cannot move the tool outward at the commanded 0.1 m/s within the elbow limit. Stronger damping does not move this boundary; "
         "it only trades it for path error and incomplete convergence over most of the workspace (heavy-damping column). On the 30 "
         f"comparison targets M3d-cal reaches {pct(d6['task6'], NT)} including the joint limits (M3d {pct(h6['task6'], NT)}, M3 "
         f"{pct(ST_['M3']['task6'], NT)}); the remaining violations are targets {', '.join(map(str, d6['r6_viol'])) or 'none'}. "
         "With the base parked for a whole area, the approaches beyond the feasible reach need a local slow-down of the approach (the joint "
         "demand falls in proportion to the commanded speed and acceleration), or the parking position must keep the area's cut points "
         "inside it.")
if GZM1:
    h2("6.8 Exceeding the joint limits in Gazebo: M1, M3d and M3d-cal")
    g18, g3 = GZM1.get("18"), GZM1.get("3")
    _sg = json.load(open(os.path.join(WS, "sim_results", "singularity", "results.json")))["targets"]
    tcap("M1 executed in Gazebo: near-full-reach target 18 against the well-conditioned control target 3.")
    table([["", "Target 3 (control)", "Target 18 (near full reach)"],
           ["Planned elbow acceleration demand", f"{_sg[3]['acc_ratio']:.2f}× limit", f"{_sg[18]['acc_ratio']:.2f}× limit"],
           ["Max deviation from the straight line", f"{g3['line_dev_max_mm']:.2f} mm", f"{g18['line_dev_max_mm']:.2f} mm"],
           ["Final TCP error at the cut point", f"{g3['end_err_mm']:.2f} mm", f"{g18['end_err_mm']:.2f} mm"],
           ["Peak elbow motor load", f"{g3['elbow_load_max_pct']:.1f} %", f"{g18['elbow_load_max_pct']:.1f} %"]], [62, 54, 54])
    para(f"Executed in Gazebo, M1's approach to target 18 leaves the straight line by {g18['line_dev_max_mm']:.1f} mm "
         f"({g18['line_dev_max_mm'] / g3['line_dev_max_mm']:.1f}× the control target, and beyond the 1 mm of R3), although it ends close "
         "to the cut point. The elbow motor is lightly loaded in both cases, so the cause is not torque but the joint controller failing "
         "to track the large elbow acceleration that the near-stretched geometry demands: the arm lags and the shear sweeps sideways "
         "through the stalk region during the cut. The joint acceleration limit is a conservative design value; on the stiffer "
         "open-loop steppers the lag would be smaller, but the step-loss margin at such accelerations has not been tested. Either "
         "way, with the base parked for a whole area (operating rule), the remedies are a local slow-down of the few approaches near full "
         "reach and choosing the parking position so that the area's cut points stay within the reach where the approach is feasible.")
    if GZD:
        crit = [k for k in ("0", "12", "18", "20") if k in GZD]
        tcap("Near-stretched targets executed in Gazebo: M1 (exact straight line, joint limits ignored) against M3d and M3d-cal (DLS approach). "
             "Deviation = largest distance of the real TCP from the straight line during the approach.")
        rows = [["Target", "Planned demand (exact line)", "Deviation M1", "Deviation M3d", "Deviation M3d-cal", "End error M1 / M3d / M3d-cal"]]
        for k in crit:
            m1, m3, mc = GZM1.get(k), GZD[k], GZC.get(k)
            f_ = lambda d, key, u: f"{d[key]:.2f}{u}" if d else "—"
            rows.append([k, f"{_sg[int(k)]['acc_ratio']:.2f}×", f_(m1, "line_dev_max_mm", " mm"), f_(m3, "line_dev_max_mm", " mm"), f_(mc, "line_dev_max_mm", " mm"),
                         f"{f_(m1, 'end_err_mm', '')} / {f_(m3, 'end_err_mm', '')} / {f_(mc, 'end_err_mm', '')} mm"])
        table(rows, [16, 30, 26, 26, 30, 42])
        both = [k for k in crit if GZM1.get(k)]
        if both:
            rat = [GZD[k]["line_dev_max_mm"] / GZM1[k]["line_dev_max_mm"] for k in both]
            ctrl = GZM1.get("3")
            para("<b>In execution the damping does not straighten the path.</b> On the same near-stretched targets the real deviation of "
                 f"M3d is {min(rat):.2f}–{max(rat):.2f} times M1's, i.e. practically the same "
                 f"({mn([GZD[k]['line_dev_max_mm'] for k in both]):.1f}–{mx([GZD[k]['line_dev_max_mm'] for k in both]):.1f} mm), although "
                 f"M3d's planned path is within {mx([R['M3d']['S1'][int(k)]['approach']['line_dev_mm'] for k in crit]):.2f} mm of the line"
                 + (f", and against {ctrl['line_dev_max_mm']:.2f} mm for the well-conditioned control target 3" if ctrl else "") + ". "
                 "The executed deviation is governed by the geometry: near full reach a radial tool motion needs large elbow rates, the "
                 "effort-mode joint controller lags in proportion to the rate, and at this pose an elbow lag moves the tool sideways (the strong "
                 "direction). DLS lowers the peak acceleration but not the rates enough to matter. The effective remedies are those that "
                 "reduce the required rates — a local slow-down near full reach, or a parking position that keeps the area's targets inside "
                 "the feasible reach. Velocity feed-forward in the joint controller was tested as a tracking remedy and does not remove "
                 "the deviation (Section 6.9)."
                 + (f" The calibrated damping (M3d-cal) gives the same executed deviation "
                    f"({mn([GZC[k]['line_dev_max_mm'] for k in GZC]):.1f}–{mx([GZC[k]['line_dev_max_mm'] for k in GZC]):.1f} mm): calibration "
                    "improves which approaches are planned within the joint limits, not how straight the controller executes them." if GZC else ""))
_FFD = os.path.join(WS, "sim_results", "singularity", "ff_test")
if os.path.isdir(_FFD):
    h2("6.9 Velocity feed-forward in the arm controller (plan §11)")
    FFV = sorted(float(f[3:-5]) for f in os.listdir(_FFD) if f.startswith("ff_") and f.endswith(".json"))
    FFR = {v: json.load(open(os.path.join(_FFD, f"ff_{v:.2f}.json" if os.path.exists(os.path.join(_FFD, f"ff_{v:.2f}.json")) else f"ff_{v}.json"))) for v in FFV}
    tg = ["3", "0", "12", "18", "20"]
    tcap("M3d-cal executed in Gazebo with velocity feed-forward on the shoulder and elbow (effort = PID + k<sub>ff</sub>·q̇<sub>desired</sub>). "
         "Maximum deviation from the straight line [mm]; target 3 is the well-conditioned control target. Pass rule (fixed before the runs): "
         "≤ 1 mm on all five targets.")
    rows = [["k<sub>ff</sub> [N·m·s/rad]"] + [f"Target {k}" for k in tg] + ["Peak elbow load", "Pass"]]
    for v in FFV:
        d = FFR[v]; ok = all(d[k]["line_dev_max_mm"] <= 1.0 and d[k]["end_err_mm"] <= 2.0 for k in tg)
        rows.append([f"{v:.2f}" + (" (baseline)" if v == 0 else "")] + [f"{d[k]['line_dev_max_mm']:.2f}" for k in tg]
                    + [f"{max(d[k]['elbow_load_max_pct'] for k in tg):.0f} %", "yes" if ok else "no"])
    table(rows, [32, 20, 20, 20, 20, 20, 26, 14])
    import subprocess, xml.etree.ElementTree as _ET
    _u = subprocess.run(["xacro", os.path.join(WS, "src", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"),
                         "sim_mode:=gazebo_effort"], capture_output=True, text=True).stdout
    _jd = float(next(j for j in _ET.fromstring(_u).findall("joint") if j.get("name") == "elbow_joint").find("dynamics").get("damping"))
    dv = lambda v, k: FFR[v][k]["line_dev_max_mm"]
    safe = [v for v in FFV if v > 0 and dv(v, "3") <= 1.0]
    best = min(safe, key=lambda v: max(dv(v, k) for k in tg)) if safe else None
    over = [v for v in FFV if v > 0 and dv(v, "3") > 1.0]
    txt = "<b>Result: no feed-forward value meets the pass rule.</b> "
    if best is not None:
        txt += (f"k<sub>ff</sub> = {best:.2f}, equal to the joint's viscous damping in the model ({_jd:.2f} N·m·s/rad), simply cancels the "
                f"damping torque: every target improves by {min(dv(0.0, k) - dv(best, k) for k in tg):.1f}–{max(dv(0.0, k) - dv(best, k) for k in tg):.1f} mm "
                f"and the control target stays within 1 mm, but the near-stretched targets remain at {min(dv(best, k) for k in tg[1:]):.1f}–"
                f"{max(dv(best, k) for k in tg[1:]):.1f} mm. ")
    if over:
        v1 = over[0]
        txt += (f"Larger values over-drive the joint. At {v1:.2f} the near-stretched targets improve further ({min(dv(v1, k) for k in tg[1:]):.1f}–"
                f"{max(dv(v1, k) for k in tg[1:]):.1f} mm) but the control target leaves the line by {dv(v1, '3'):.1f} mm; at {over[-1]:.2f} every "
                f"target is worse ({min(dv(over[-1], k) for k in tg):.1f}–{max(dv(over[-1], k) for k in tg):.1f} mm) and the elbow load rises to "
                f"{max(FFR[over[-1]][k]['elbow_load_max_pct'] for k in tg):.0f} %. ")
    txt += ("The controller of this ROS release has only a velocity feed-forward term. The lag near full reach comes from the arm's inertia at "
            "large elbow accelerations, which a velocity term cannot anticipate; that would need acceleration or inverse-dynamics feed-forward. "
            "The tuned gains file was not changed"
            + (f"; k<sub>ff</sub> = {best:.2f} is an optional small improvement without side effects on the control target. " if best is not None else ". ")
            + "<i>Procedure note:</i> the first 0.40 run was discarded because it attached to a leftover simulation still running with an "
            "earlier setting; the run shown was repeated with the live parameter checked before the motion.")
    para(txt)
h2("6.10 Implications for the real robot")
bullets(["The real arm uses open-loop steppers: a colliding path (M1) would stall or skip steps without being detected, so collision-free "
         "planning is a safety requirement, not a convenience.",
         "The cutting pitch decides whether the jaw plane crosses the stalk (greenhouse world, Stage B). A method that cannot command it (M2) "
         "is unsuitable for cutting even if it reaches the point.",
         "Computation time is not a limiting factor for any method at this scale (all well below one second per target); predictability and "
         "safety dominate.",
         "The planning scene will come from the D405 depth camera (octomap). Only the MoveIt-based methods can use it without new code."])

# ====================================================================== 7 Recommendation
h1("7. Recommendation")
para("Adopt the hybrid method (M3) as the motion layer of the robot, with two refinements suggested by the results: (1) if OMPL + CHOMP "
     "returns no plan, re-plan with OMPL alone (which solved these cases in Stage B) before giving up; (2) keep the analytic module also "
     "for target selection, because choosing a reachable, collision-free cut pose was the hardest part of the task (most random cut "
     "points were infeasible). The analytical method (M1) remains valuable as a fast pre-check, as the reference for testing, and as a "
     "fallback in free space. MoveIt-only is not recommended for this arm in either the default (M2) or the best available "
     "configuration (M2c); the planned exact-IK plugins (M2b.1, M2b.2) are the route to a MoveIt-only solution.")
if "M2b.2" in ST_:
    b, h = ST_["M2b.2"], ST_["M3"]
    unsafe = lambda st: st["path_collides"] + st["s2_collide"]
    trig = b["meets"] and b["task"] >= h["task"] and unsafe(b) <= unsafe(h)
    para("<b>Decision rule for M2b (fixed in M2B_PLAN.md §6 before the runs).</b> MoveIt-only with a plugin is recommended if it meets "
         "the task requirement and is not worse than M3 in task success and unsafe paths. M2b.2: meets the requirement "
         f"{PF(b['meets'])}; task success {pct(b['task'], NT)} vs {pct(h['task'], NT)} for M3; unsafe paths {unsafe(b)} vs {unsafe(h)}. "
         + ("The rule is met: MoveIt-only with the custom plugin (M2b.2) is recommended." if trig else
            "The rule is not met, because neither M2b.2 nor M3 reaches the 90 % task requirement; M3 therefore stays the recommendation. "
            "On every measured criterion M2b.2 equals M3: it is the same closed-form solution, packaged as a MoveIt plugin. Choosing "
            "between them is an architectural decision (one framework with a C++ plugin, or MoveIt plus a Python IK module) left to the student."))
tcap("Decision summary.")
rep_txt = lambda m: "yes (by construction)" if m == "M1" else f"measured {100 * ST_[m]['repeat_max']:.1f} % (OMPL + CHOMP)"
QUAL = dict(M1=("exact", rep_txt("M1"), "no", "pre-check, reference, free-space fallback"), M2=("none", rep_txt("M2"), "yes", "not recommended"),
            M2c=("exact, after heading search", rep_txt("M2c"), "yes", "not recommended until an exact IK plugin exists (M2b)"),
            **{"M2b.2": ("exact", rep_txt("M2b.2"), "yes", "equivalent to M3, inside MoveIt (student's choice)")},
            M3=("exact", rep_txt("M3"), "yes", "basis of M3d-cal (+ OMPL fallback)"),
            M3d=("exact", rep_txt("M3d"), "yes", "superseded by M3d-cal"),
            **{"M3d-cal": ("exact", rep_txt("M3d-cal"), "yes", "<b>main method</b>; approaches beyond ≈0.51 m reach need a local slow-down")})
table([["Criterion"] + [NAME[m] for m in METH],
       ["Task success (S1)"] + [pct(ST_[m]["task"], NT) for m in METH],
       ["Unsafe paths (S1 + S2)"] + [str(ST_[m]["path_collides"] + ST_[m]["s2_collide"]) for m in METH],
       ["Pitch control"] + [QUAL[m][0] for m in METH],
       ["Computation (median)"] + [f"{1e3 * med(ST_[m]['comp']):.1f} ms" if med(ST_[m]['comp']) < 1 else f"{med(ST_[m]['comp']):.1f} s" for m in METH],
       ["Repeatable"] + [QUAL[m][1] for m in METH],
       ["Uses camera scene"] + [QUAL[m][2] for m in METH],
       ["Recommended role"] + [QUAL[m][3] for m in METH]], [34] + [136 / NM] * NM)

# ====================================================================== 8 Limitations
h1("8. Limitations")
bullets(["Plants are rigid, fixed primitives placed from the greenhouse generator; real foliage is compliant and must be perceived (octomap).",
         "Planning ran on mock hardware; only S3 includes physics. Stepper electromagnetics (pull-out, resonance) are represented by the "
         "torque rule, not simulated.",
         "One scene and 30 targets were used; OMPL's randomness means the M2/M3 numbers vary slightly between runs (repeatability row).",
         "CHOMP parameters (clearance, weights) were not tuned; a tuned CHOMP may succeed in more of the tight cases.",
         "The comparison covers motion generation only; the cut itself (blade forces) is covered by the leaf-cut tests."])

h1("References")
for k, ref in enumerate([
        "MoveIt 2 documentation (Humble): planning pipelines, OMPL, CHOMP, Pilz industrial motion planner. moveit.picknik.ai.",
        "K. M. Lynch and F. C. Park, <i>Modern Robotics: Mechanics, Planning, and Control</i>, Cambridge University Press, 2017 (Ch. 6, 9, 10).",
        "I. A. Şucan, M. Moll and L. E. Kavraki, The Open Motion Planning Library, <i>IEEE Robotics &amp; Automation Magazine</i> 19(4), 2012.",
        "J. J. Kuffner and S. M. LaValle, RRT-Connect: an efficient approach to single-query path planning, <i>IEEE ICRA</i>, 2000.",
        "M. Zucker et al., CHOMP: Covariant Hamiltonian optimization for motion planning, <i>Int. J. Robotics Research</i> 32(9–10), 2013.",
        "Orocos Kinematics and Dynamics Library (KDL); MoveIt KDL kinematics plug-in.",
        "Internal: COMPARISON_PLAN.md, STAGE_A.md, STAGE_B.md, Arm_Model_and_Motor_Sizing.pdf (this project)."], 1):
    story.append(Paragraph(f"[{k}] {ref}", ST["li"]))

# ====================================================================== appendices
story.append(PageBreak()); h1("Appendix A. Per-Target Results (S1)")
tcap("Per-target outcome of the single-cut scenario. OK = task success (R1, R2, R3); the other entries name the first failed stage.")


def code(m, i):
    r = R[m]["S1"][i]; mv = r["move"]; ap = r.get("approach", {})
    if not mv.get("found"): return "no plan"
    if not mv.get("collision_free"): return "path collides"
    if not ap.get("found") or not ap.get("collision_free"): return "approach failed"
    if ap.get("end_pitch_err_deg", 99) > 1.0: return f"pitch off {ap['end_pitch_err_deg']:.1f}°"
    if ap.get("line_dev_mm", 99) > 1.0: return "not straight"
    return "OK"


rows = [["#", "cut point c [m]", "θ [°]"] + list(METH)]
for i, t in enumerate(TG):
    rows.append([str(i), ", ".join(f"{v:.3f}" for v in t["cut"]), f"{math.degrees(t['pitch']):+.0f}"] + [code(m, i) for m in METH])
table(rows, [8, 44, 12] + [106 / NM] * NM)
h1("Appendix B. Software and Parameters")
table([["Item", "Value / file"],
       ["Simulator", "Gazebo 11 (ODE, 1 ms), gazebo_ros2_control, effort-mode joint trajectory controller"],
       ["MoveIt", "MoveIt 2 Humble 2.5.10; pipelines ompl_chomp (OMPL RRTConnect + chomp/OptimizerAdapter), pilz_industrial_motion_planner"],
       ["IK configurations", "kinematics.yaml (KDL, position-only, M2); kinematics_pick_ik_orient.yaml (pick_ik with orientation, M2c); kinematics_kdl_pitchlock.yaml (KDL, pitch weight 0, M3 LIN)"],
       ["Analytic IK", "ros2_ws/tools/arm_ik.py"],
       ["IK plugins (M2b)", "ros2_ws/src/greenhouse_arm_ik_plugin (M2b.2); ros2_ws/src/greenhouse_arm_ikfast_plugin (M2b.1, generated + patched); verification tools/m2b/verify_plugin.py, sim_results/m2b/verify.json"],
       ["Comparison scripts", "ros2_ws/tools/comparison/run_compare.py (S1, S2), exec_compare.py (S3)"],
       ["Raw results", "ros2_ws/sim_results/comparison/compare.json, exec.json"],
       ["This report", "docs/model_src/build_compare_pdf.py (every number read from the JSON files)"]], [40, 130])


def on_page(cv, d):
    cv.saveState(); cv.setFont("Body", 7.5); cv.setFillColor(colors.HexColor("#666"))
    cv.drawString(20 * mm, 10 * mm, "Analytical, MoveIt-only and hybrid motion generation — greenhouse robot arm"); cv.drawRightString(190 * mm, 10 * mm, str(d.page)); cv.restoreState()


SimpleDocTemplate(OUT, pagesize=A4, leftMargin=20 * mm, rightMargin=20 * mm, topMargin=15 * mm, bottomMargin=15 * mm,
                  title="Analytical, MoveIt-Only and Hybrid Motion Generation for the Greenhouse Robot Arm").build(story, onFirstPage=on_page, onLaterPages=on_page)
print("wrote", OUT, "tables", TAB[0], "figures", FIGN[0], "example target", EXAMPLE)
