#!/usr/bin/env python3
"""Where the time of one CutLeaf goes (generated, no hand-typed numbers): per child step of the CutLeaf subtree, and per MoveArm goal its
parts (Servo gate before the goal, MoveGroup planning, JTC execution, the rest = arm-server overhead). Input: one A5 run dir.

  python3 tools/a5_sim/cut_breakdown.py <run_dir> [--json out.json]"""
import argparse
import json
import os
import statistics as st
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p3_report as P  # noqa: E402

STEPS = ["MoveToLookPose", "CloseUpConfirm", "MoveToBackupView", "MoveToPreCut", "RefineTargetAtStandoff", "ScopedAllowOctomap",
         "CartesianApproach", "ActuateShear", "LinearRetract", "VerifyDetached", "RetractToSafe"]


def intervals(R, ids, t0, t1):
    """[(id, start, end)] of node activations (IDLE -> RUNNING ... -> SUCCESS/FAILURE) inside [t0, t1]."""
    out, open_ = [], {}
    for e in R["bt"] or []:
        if e.get("id") not in ids or not (t0 - 1e-6 <= e["t_ros"] <= t1 + 1e-6):
            continue
        if e["prev"] == "IDLE" and e["status"] == "RUNNING":
            open_[e["uid"]] = e["t_ros"]
        elif e["status"] in ("SUCCESS", "FAILURE"):
            s = open_.pop(e["uid"], e["t_ros"] if e["prev"] == "IDLE" else None)
            if s is not None:
                out.append((e["id"], s, e["t_ros"]))
    return out


def goal_parts(R, t0, t1):
    arm = P.goal_windows(R, "/arm_commander/move_arm")
    mg = P.goal_windows(R, "/move_action")
    jtc = P.goal_windows(R, "/arm_controller/follow_joint_trajectory")
    rows = []
    for gid, (a0, a1, _s) in sorted(arm.items(), key=lambda kv: kv[1][0]):
        if not (t0 <= a0 <= t1):
            continue
        plan = sum(min(m1, a1) - m0 for m0, m1, _ in mg.values() if a0 <= m0 <= a1)
        exe = sum(min(j1, a1) - j0 for j0, j1, _ in jtc.values() if a0 <= j0 <= a1)
        first_motion = min([m0 for m0, _, _ in mg.values() if a0 <= m0 <= a1] + [j0 for j0, _, _ in jtc.values() if a0 <= j0 <= a1] + [a1])
        rows.append(dict(goal=gid, total=a1 - a0, before_first_plan_or_exec=first_motion - a0, plan=plan, exec=exe,
                         other=(a1 - a0) - plan - exe))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    R = P.load_run(a.run_dir)
    windows = P.cutleaf_windows(R)
    per_step = {s: [] for s in STEPS}
    goals_all = []
    leaves = []
    for w in windows:
        iv = intervals(R, set(STEPS), w["t0"], w["t1"])
        d = {}
        for nid, s, e in iv:
            d[nid] = d.get(nid, 0.0) + (e - s)
        for k, v in d.items():
            per_step[k].append(v)
        g = goal_parts(R, w["t0"], w["t1"])
        goals_all += g
        leaves.append(dict(dur=w["dur_s"], steps={k: round(v, 3) for k, v in d.items()}, n_goals=len(g),
                           gate_like=round(sum(x["before_first_plan_or_exec"] for x in g), 3), plan=round(sum(x["plan"] for x in g), 3),
                           exec=round(sum(x["exec"] for x in g), 3), other=round(sum(x["other"] for x in g), 3)))
    med = lambda xs: round(st.median(xs), 3) if xs else None   # noqa: E731
    out = dict(run=R["name"], cutleaf_windows=len(windows), cutleaf_median_s=med([w["dur_s"] for w in windows]),
               step_median_s={k: med(v) for k, v in per_step.items() if v},
               per_cut_median_s=dict(moveArm_goals=med([l["n_goals"] for l in leaves]),
                                     before_first_plan_or_exec=med([l["gate_like"] for l in leaves]), planning=med([l["plan"] for l in leaves]),
                                     execution=med([l["exec"] for l in leaves]), other_in_goals=med([l["other"] for l in leaves])),
               leaves=leaves)
    print(json.dumps({k: v for k, v in out.items() if k != "leaves"}, indent=1))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
