#!/usr/bin/env python3
"""Render docs/rnd/2026-12-05/A5_REFINEMENT_DESIGN.md from the template and the four analysis JSON files.

Every number in the note is a {{expression:format}} placeholder that reads a JSON file (G geometry, L latency, S stroke/singularity, T leaf time).
Hand-typed numbers exist only where the source is a cited file line (labelled in the text). Run run_all.py to regenerate everything."""
import json
import os
import re

from _common import OUT_DIR, REPO

TEMPLATE = os.path.join(REPO, "docs", "rnd", "2026-12-05", "drafts", "servo", "A5_REFINEMENT_DESIGN.tmpl.md")
OUT = os.path.join(REPO, "docs", "rnd", "2026-12-05", "A5_REFINEMENT_DESIGN.md")


class D(dict):
    __getattr__ = dict.__getitem__


def wrap(o):
    if isinstance(o, dict):
        return D({k: wrap(v) for k, v in o.items()})
    if isinstance(o, list):
        return [wrap(v) for v in o]
    return o


def load(n):
    with open(os.path.join(OUT_DIR, n)) as f:
        return wrap(json.load(f))


G, L, S, T = load("geometry_final30.json"), load("latency_budget.json"), load("stroke_singularity.json"), load("leaf_time_budget.json")


def load_phase2(n):
    """Phase 2 test outputs (optional: absent before the tests ran)."""
    p = os.path.join(os.path.dirname(OUT_DIR), "phase2", n)
    if not os.path.exists(p):
        return wrap({})
    with open(p) as f:
        return wrap(json.load(f))


N, PS = load_phase2("test_numbers.json"), load_phase2("pytest_summary.json")


def f2(x, n=2):
    return "-" if x is None else ("%." + str(n) + "f") % x


def tbl_delays():
    out = ["| Item | min | typ | max | label |", "|---|---|---|---|---|"]
    rows = list(L.delays["measure"]) + [L.delays["yolo"]]
    fit = L.delays["fit"]
    for r in rows:
        if r[1] is None:
            out.append("| petiole refit_local() (depth only, 430 points) | - | %s | %s | MEASURED in this analysis (median / p95, synthetic cloud, laptop CPU) |" % (f2(fit["time_ms_median"] / 1e3, 3), f2(fit["time_ms_p95"] / 1e3, 3)))
        else:
            out.append("| %s | %s | %s | %s | %s |" % (r[0], f2(r[1], 3), f2(r[2], 3), f2(r[3], 3), r[4]))
    out.append("| **measure chain, no YOLO (sum, refit at 0.09 s typ)** | %s | %s | %s | sum |" % tuple(f2(x, 3) for x in L.totals["loop_delay_no_yolo_s"]) if False else
               "| **measure chain without YOLO** | %s | %s | %s | sum of the rows above (refit counted once at its typical time) |" % tuple(f2(x, 3) for x in L.loop["chain"]["measure_s"]))
    for r in L.delays["act"]:
        out.append("| %s | %s | %s | %s | %s |" % (r[0], f2(r[1], 3), f2(r[2], 3), f2(r[3], 3), r[4]))
    out.append("| **actuation chain** | %s | %s | %s | sum |" % tuple(f2(x, 3) for x in L.loop["chain"]["act_s"]))
    out.append("| **whole loop delay, no YOLO** | %s | %s | %s | sum |" % tuple(f2(x, 3) for x in L.totals["loop_delay_no_yolo_s"]))
    return "\n".join(out)


def tbl_loop():
    out = ["| delay case | latency compensation | K (1/s) | exit time median (s) | overshoot median (mm) | max error after exit, p95 (mm) |", "|---|---|---|---|---|---|"]
    for x in L.loop["table"]:
        if x["case"] in ("typ", "max") and x["K_per_s"] in (1.0, 2.0, 4.0, 8.0):
            out.append("| %s | %s | %g | %s | %s | %s |" % (x["case"], "yes" if x["compensated"] else "no", x["K_per_s"], f2(x["t_exit_median"], 3), f2(x["overshoot_mm_median"]), f2(x["max_after_exit_mm_p95"])))
    return "\n".join(out)


def tbl_moving():
    out = ["| speed | label | stale error, uncompensated typ / max (mm) | compensated max (mm) | over the 2.39 mm capture? |", "|---|---|---|---|---|"]
    for m in L.moving:
        out.append("| %s mm/s | %s | %s / %s | %s | %s |" % (f2(m["v_mm_s"], 1), m["label"], f2(m["stale_err_uncompensated_mm_typ"]), f2(m["stale_err_uncompensated_mm_max"]), f2(m["stale_err_compensated_mm_max"]),
                                                          "yes" if m["over_capture_uncompensated"] else "no"))
    return "\n".join(out)


def tbl_budget():
    out = ["| item | min (s) | typ (s) | max (s) | boundary | label |", "|---|---|---|---|---|---|"]
    lab = {"retract_30mm": ("M", "retract 30 mm along the approach axis (same joint-space path as the stroke, measured 30 mm stroke)", "verified (integrated sim)"),
           "transit_to_look_pose_same_band": ("M", "transit to the next leaf's look pose, same band (random-30 planner model, OK rows)", "verified (planner model)"),
           "look_to_precut": ("M", "look pose to pre-cut pose (0.10 m horizontal pull-back, lower bound)", "inferred (computed here; look pose ASSUMED)"),
           "stroke_30mm": ("M", "30 mm stroke", "verified (integrated sim)"),
           "shear_close": ("M", "shear close until the jaws are through", "verified (integrated sim)")}
    for k, v in T.motor_only_items_same_band_s.items():
        out.append("| motor: %s | %s | %s | %s | %s | %s |" % (k, f2(v["min"]), f2(v["typ"]), f2(v["max"]), lab[k][1], lab[k][2]))
    tm = T.motor_only_total_same_band_s
    out.append("| **motor-only total, same band** | **%s** | **%s** | **%s** | gate 4.0 s | sum |" % (f2(tm["min"]), f2(tm["typ"]), f2(tm["max"])))
    lab2 = {"look_settle": ("arm still after the look move (SettlePose 0.3 s in the mission; max ASSUMED)", "verified min/typ, ASSUMED max"),
            "look_frame_yolo_fit": ("frame + depth + YOLO + petiole fit (latency chain with YOLO)", "inferred (latency_budget.json), YOLO max ASSUMED"),
            "align": ("RefineTargetAtStandoff: Servo alignment until aligned", "simulated here (P-law, K = 2/s, compensated)"),
            "verify": ("VerifyDetached frame: settle + frame + depth ROI", "ASSUMED")}
    for k, v in T.camera_only_items_s.items():
        out.append("| camera: %s | %s | %s | %s | %s | %s |" % (k, f2(v["min"]), f2(v["typ"]), f2(v["max"]), lab2[k][0], lab2[k][1]))
    tc = T.camera_only_total_s
    out.append("| **camera-only total** | **%s** | **%s** | **%s** | | sum |" % (f2(tc["min"]), f2(tc["typ"]), f2(tc["max"])))
    ti = T.camera_included_total_same_band_s
    out.append("| **camera-included, same band** | **%s** | **%s** | **%s** | gate 10 s, max 15 s | motor + camera |" % (f2(ti["min"]), f2(ti["typ"]), f2(ti["max"])))
    t5 = T.camera_included_total_band_change_5cm_s; t12 = T.camera_included_total_band_change_12cm_s
    out.append("| camera-included, band change of 5 cm | %s | %s | %s | gate 10 s, max 15 s | adds the 5 cm lift time (upper bound, sum) |" % (f2(t5["min"]), f2(t5["typ"]), f2(t5["max"])))
    out.append("| camera-included, band change of 12 cm | %s | %s | %s | gate 10 s, max 15 s | adds the 12 cm lift time (upper bound, sum) |" % (f2(t12["min"]), f2(t12["typ"]), f2(t12["max"])))
    return "\n".join(out)


def tbl_stroke():
    out = ["| r from the shoulder (m) | distance to the outer singularity (mm) | sin(phi) | Pilz LIN accel ratio at 0.2 m/s^2 | at acceleration scaling 0.5 | limiting joint | M3d-cal stroke time (s) | 6x4 condition number at the pre-cut pose |", "|---|---|---|---|---|---|---|---|"]
    for r in S.sweeps.pitch_0_deg["rows"]:
        if r.get("stroke") and round(r["r"] * 100) in (30, 40, 45, 49, 53, 54, 55):
            out.append("| %s | %s | %s | %s | %s | %s | %s | %s |" % (f2(r["r"]), f2(r["dist_to_outer_mm"], 0), f2(r["sin_phi"]), f2(r["stroke"]["acc_ratio"]), f2(r["stroke"]["acc_ratio_if_scaling_0p5"]), r["stroke"]["limiting_joint"], f2(r["stroke"]["T_m3d_s"]), f2(r["cond6_pre"], 1)))
    return "\n".join(out)


def tbl_check():
    out = ["| target | r from the shoulder (m) | recorded accel ratio (results.json) | this analysis, nearest row | recorded LIN ok |", "|---|---|---|---|---|"]
    for c in S.cross_check_vs_results_json:
        out.append("| %s | %s | %s | %s (row r = %s) | %s |" % (c["i"], f2(c["r"], 3), f2(c["recorded_acc_ratio"]), f2(c["mine_acc_ratio"]), f2(c["row_r"]), c["recorded_lin_ok"]))
    return "\n".join(out)


NS = dict(G=G, L=L, S=S, T=T, N=N, PS=PS, tbl_delays=tbl_delays, tbl_loop=tbl_loop, tbl_moving=tbl_moving, tbl_budget=tbl_budget, tbl_stroke=tbl_stroke, tbl_check=tbl_check, f2=f2, abs=abs, min=min, max=max, round=round)
PAT = re.compile(r"\{\{(.+?)\}\}")


def sub(m):
    e = m.group(1).strip(); fmt = ""
    mm = re.search(r":([.0-9]*[fgd%e])$", e)
    if mm:
        fmt = mm.group(1); e = e[:mm.start()]
    v = eval(e, {"__builtins__": {}}, NS)
    return format(v, fmt) if fmt else str(v)


def main():
    with open(TEMPLATE) as f:
        t = f.read()
    out = PAT.sub(sub, t)
    with open(OUT, "w") as f:
        f.write(out)
    print("wrote", OUT, len(out.splitlines()), "lines")


if __name__ == "__main__":
    main()
