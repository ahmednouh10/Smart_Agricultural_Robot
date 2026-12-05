#!/usr/bin/env python3
"""A5 analysis 4: per-leaf time budget (motor-only and camera-included) with measurement boundaries.

Inputs (all read from files; the only typed-in numbers are the labelled ASSUMED items below):
  - sim_results/mujoco_integrated/results.json: phase durations of 12 leaves in the integrated mission (verified: measured in simulation, stand-in perception).
  - sim_results/cut_cycle on git branch cut-cycle-dls: cycles_v2_single.csv, same-band transit of the random-30 set (planner model).
  - manifest joint solutions (cut, precut) for the look-to-pre-cut move (committed trapezoid model, a lower bound).
  - drafts/servo/analysis/latency_budget.json: alignment exit time of the P-law (simulated by a5_latency_budget.py; run that first).
Writes drafts/servo/analysis/leaf_time_budget.json."""
import csv
import io
import json
import math
import os

import numpy as np

from _common import MANIFEST, OUT_DIR, WS, git_show, joint_limits_moveit, load_arm_ik, load_json, sync_move_time, trapezoid_time, write_json

LIFT_V, LIFT_A = 0.04, 0.1          # joint_limits.yaml / motors.yaml (approved)
ASSUMED = dict(
    settle_s=(0.3, 0.3, 0.5),        # SettlePose 0.3 s is the mission value (verified in the timeline); 0.5 s is ASSUMED for the real arm
    yolo_s=(0.057, 0.057, 0.15),     # 57 ms on the RTX 3050 (PERCEPTION_DESIGN.md line 175, measured in sim); 0.15 s ASSUMED for the real link
    look_back_m=0.10,                # the look pose is 0.10 m behind the pre-cut pose along the approach axis (camera depth 0.25 m vs 0.15 m): ASSUMED
    verify_extra_s=0.1,              # ASSUMED: the VerifyDetached frame needs no YOLO, only a depth ROI
)
STATS = ("min", "typ", "max")


def phases(tl):
    """Phase durations per leaf from the integrated mission timeline (events that carry a 'target')."""
    out = {}
    names = ["MoveToPreCut", "RefineTargetAtStandoff", "CartesianApproach", "ActuateShear", "RetractToSafe"]
    for i, e in enumerate(tl):
        if e.get("state") != "MoveToPreCut":
            continue
        tid = e["target"]; ev = {e["state"]: e["t"]}
        for f in tl[i + 1:i + 8]:
            if f.get("state") in names and f.get("target") == tid:
                ev[f["state"]] = f["t"]
            elif f.get("state") == "InspectWindow":
                ev["end"] = f["t"]; break
        if all(n in ev for n in names) and "end" in ev:
            out[tid] = dict(transit=ev["RefineTargetAtStandoff"] - ev["MoveToPreCut"], refine_standin=ev["CartesianApproach"] - ev["RefineTargetAtStandoff"],
                            stroke=ev["ActuateShear"] - ev["CartesianApproach"], shear=ev["RetractToSafe"] - ev["ActuateShear"], retract_to_safe=ev["end"] - ev["RetractToSafe"])
    return out


def stats(v):
    v = np.array(v, float); return dict(min=float(v.min()), median=float(np.median(v)), max=float(v.max()), n=int(len(v)))


def triple(d):
    return (d["min"], d["median"], d["max"])


def lift_time(dz):
    return trapezoid_time(dz, LIFT_V, LIFT_A)


def tri_dict(t):
    return dict(zip(STATS, [float(x) for x in t]))


def look_moves(dz):
    """Look pose = the pre-cut pose pulled back look_back_m along the HORIZONTAL part of the approach axis, with the lift offset by dz (band centre vs leaf height).
    (Pulling back along the full 60 deg nose-down axis would need a lift move of 0.087 m at 0.04 m/s: that is the reason for the horizontal pull-back.) Move time = lower bound."""
    ik = load_arm_ik(); man = load_json(MANIFEST); lim = joint_limits_moveit(); mv = []
    for ar in man["areas"]:
        for side in ("left", "right"):
            for t in ar["sides"][side]:
                q = np.array(t["ik_at_stop"]["precut"]); p, R = ik.fk(q); a = R[:, 2]; h = np.array([a[0], a[1], 0.0]); h /= max(np.linalg.norm(h), 1e-9)
                s = ik.best(p - ASSUMED["look_back_m"] * h + np.array([0, 0, dz]), float(q[3]), seed=q, branch=t["ik_at_stop"]["branch"], min_sin_phi=0.02)
                if s is not None:
                    mv.append(sync_move_time(s["q"] - q, lim)[0])
    return mv


def main():
    res = dict(assumed=ASSUMED)
    r = load_json(os.path.join(WS, "sim_results", "mujoco_integrated", "results.json")); ph = phases(r["timeline"])
    cols = {k: [d[k] for d in ph.values()] for k in ("transit", "refine_standin", "stroke", "shear", "retract_to_safe")}
    P = {k: stats(v) for k, v in cols.items()}; res["integrated_mission_phases_s"] = P; res["integrated_mission_n_leaves"] = len(ph)
    res["integrated_mission_leaf_cycle_s"] = stats([t["cycle_s"] for t in r["C2"]["targets"]])
    res["integrated_mission_source"] = "sim_results/mujoco_integrated/results.json (timeline + C2): stand-in perception (ground truth), 12 leaves in 3 aisle areas"
    txt = git_show("cut-cycle-dls:ros2_ws/sim_results/cut_cycle/cycles_v2_single.csv"); rows = list(csv.DictReader(io.StringIO(txt)))
    cyc = [x for x in rows if x["set"] == "random30" and x["kind"] == "cycle" and x["status"] == "OK"]; n_bad = sum(1 for x in rows if x["set"] == "random30" and x["kind"] == "cycle" and x["status"] != "OK")
    res["random30_cycle_moves"] = dict(n=len(cyc), n_excluded_failed_or_over_time=n_bad, t_transit_s=stats([float(x["t_transit"]) for x in cyc]), t_approach_s=stats([float(x["t_approach"]) for x in cyc]),
                                       source="git cut-cycle-dls:ros2_ws/sim_results/cut_cycle/cycles_v2_single.csv (planner model)")
    rep = [x for x in rows if x["set"] == "tomato_aisle"]
    res["aisle_repositioning_transit_s"] = {k: stats([float(x["t_transit"]) for x in rep if x["kind"] == k]) for k in ("unstow", "band_change", "side_change")}
    lm = {"dz_%.4f" % dz: stats(look_moves(dz)) for dz in (0.0, 0.0125, 0.025)}
    res["look_to_precut_move_s"] = dict(by_lift_offset_m=lm, look_back_m=ASSUMED["look_back_m"], note="lower bound: slowest joint, trapezoid at the approved limits, rest to rest; lift offset = leaf height minus the 5 cm band centre (0 / 1.25 / 2.5 cm)")
    res["stroke_lift_limited_note"] = "At the 60 deg nose-down approach the 30 mm stroke needs 26 mm of lift: 0.026 m at 0.04 m/s and 0.1 m/s^2 takes about %.2f s, which is the measured 1.255 s" % lift_time(0.0260)
    res["lift_time_s"] = {"%d_cm" % c: lift_time(c / 100.0) for c in (5, 10, 12, 15, 20, 35)}
    sin60 = math.sin(math.radians(60.0)); res["lift_component_m"] = dict(stroke_30mm=0.03 * sin60, look_back_along_axis=ASSUMED["look_back_m"] * sin60)
    res["lift_time_s"]["stroke_component"] = lift_time(0.03 * sin60); res["lift_time_s"]["look_back_along_axis_component"] = lift_time(ASSUMED["look_back_m"] * sin60)
    # camera-only items
    lb = load_json(os.path.join(OUT_DIR, "latency_budget.json")); T = lb["loop"]["table"]
    typ = [x for x in T if x["case"] == "typ" and x["compensated"] and abs(x["K_per_s"] - 2.0) < 1e-9][0]
    mx = [x for x in T if x["case"] == "max" and x["compensated"] and abs(x["K_per_s"] - 2.0) < 1e-9][0]
    chain = lb["totals"]["measure_with_yolo_s"]; chain0 = lb["totals"]["measure_no_yolo_s"]
    cam = dict(look_settle=ASSUMED["settle_s"],
               look_frame_yolo_fit=tuple(chain[i] - 0.057 + ASSUMED["yolo_s"][i] for i in range(3)),
               align=(0.8 * typ["t_exit_median"], typ["t_exit_median"], mx["t_exit_p95"]),
               verify=tuple(ASSUMED["settle_s"][i] + chain0[i] + ASSUMED["verify_extra_s"] for i in range(3)))
    res["camera_only_items_s"] = {k: tri_dict(v) for k, v in cam.items()}
    res["camera_only_total_s"] = {s: float(sum(v[i] for v in cam.values())) for i, s in enumerate(STATS)}
    # motor-only composition for a same-band leaf (retract 30 mm + move to look pose + look-to-pre-cut + stroke 30 mm + shear)
    same = res["random30_cycle_moves"]["t_transit_s"]; LM = res["look_to_precut_move_s"]["by_lift_offset_m"]; M = dict(min=LM["dz_0.0000"]["median"], median=LM["dz_0.0125"]["median"], max=LM["dz_0.0250"]["max"])
    mo = dict(retract_30mm=triple(P["stroke"]), transit_to_look_pose_same_band=triple(same), look_to_precut=triple(M), stroke_30mm=triple(P["stroke"]), shear_close=triple(P["shear"]))
    res["motor_only_items_same_band_s"] = {k: tri_dict(v) for k, v in mo.items()}
    res["motor_only_total_same_band_s"] = {s: float(sum(v[i] for v in mo.values())) for i, s in enumerate(STATS)}
    fixed = {s: float(sum(v[i] for k, v in mo.items() if k != "transit_to_look_pose_same_band")) for i, s in enumerate(STATS)}
    res["motor_only_without_transit_s"] = fixed
    res["time_left_for_transit_under_4s_s"] = {s: 4.0 - fixed[s] for s in STATS}
    res["stroke_plus_shear_s"] = {s: float(mo["stroke_30mm"][i] + mo["shear_close"][i]) for i, s in enumerate(STATS)}
    res["camera_included_total_same_band_s"] = {s: res["motor_only_total_same_band_s"][s] + res["camera_only_total_s"][s] for s in STATS}
    res["camera_included_total_band_change_5cm_s"] = {s: res["camera_included_total_same_band_s"][s] + lift_time(0.05) for s in STATS}
    res["camera_included_total_band_change_12cm_s"] = {s: res["camera_included_total_same_band_s"][s] + lift_time(0.12) for s in STATS}
    res["gate_motor_only_s"] = 4.0; res["gate_camera_included_s"] = [10.0, 15.0]
    res["note_lift_additive"] = "band-change totals add the lift time to the same-band total: an upper bound, because the lift runs while the shoulder and elbow move (the sync lower bound would be max, not sum)."
    write_json(res, "leaf_time_budget.json"); return res


if __name__ == "__main__":
    r = main()
    for k in ("integrated_mission_phases_s", "integrated_mission_leaf_cycle_s", "random30_cycle_moves", "aisle_repositioning_transit_s", "look_to_precut_move_s", "lift_time_s",
              "camera_only_items_s", "camera_only_total_s", "motor_only_items_same_band_s", "motor_only_total_same_band_s", "motor_only_without_transit_s",
              "time_left_for_transit_under_4s_s", "stroke_plus_shear_s", "camera_included_total_same_band_s", "camera_included_total_band_change_5cm_s", "camera_included_total_band_change_12cm_s"):
        print(k, json.dumps(r[k], default=float)[:430])
