#!/usr/bin/env python3
"""Existing MoveIt planning times (baseline for the octomap campaign): reads ros2_ws/sim_results/stage_b/b2_plan.json and
ros2_ws/sim_results/comparison/compare.json and prints median / 95th percentile / max of `plan_time` (planner only, as MoveIt reports it)
and `wall` (the whole service call seen by the client).  Scene in b2_plan.json = 74 boxes/cylinders (beds, stems, leaf boxes), MoveIt 2.5.9
on the same machine class.  Run: python3 planning_times.py"""
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.abspath(os.path.join(HERE, "..", "..", "..", "..", "..", "ros2_ws", "sim_results"))


def stats(xs):
    xs = np.array([x for x in xs if x is not None], float)
    return None if not len(xs) else dict(n=len(xs), median_ms=round(1e3 * float(np.median(xs)), 1), p95_ms=round(1e3 * float(np.percentile(xs, 95)), 1), max_ms=round(1e3 * float(xs.max()), 1))


def main():
    b2 = json.load(open(os.path.join(RES, "stage_b", "b2_plan.json")))
    out = dict(scene_objects=len(b2["scene"]), targets=len(b2["targets"]), rows={})
    for name, rows in b2["B2"].items():
        out["rows"]["B2 " + name] = dict(ok=sum(1 for r in rows if r.get("ok")), n=len(rows),
                                         plan_time=stats([r.get("plan_time") for r in rows if r.get("ok")]), wall=stats([r.get("wall") for r in rows if r.get("ok")]))
    for kin, rows in b2["LIN"].items():
        out["rows"]["Pilz LIN 30 mm (%s)" % kin] = dict(ok=sum(1 for r in rows if r.get("ok")), n=len(rows),
                                                       plan_time=stats([r.get("plan_time") for r in rows if r.get("ok")]), wall=stats([r.get("wall") for r in rows if r.get("ok")]))
    cmp_ = json.load(open(os.path.join(RES, "comparison", "compare.json")))
    for s in ("S1", "S2"):
        mv = [r["move"] for r in cmp_["M3d-cal"][s] if isinstance(r, dict) and "move" in r]
        out["rows"]["M3d-cal " + s + " move (OMPL+CHOMP)"] = dict(n=len(mv), found=sum(1 for m in mv if m.get("found")),
                                                                   plan_time=stats([m["traj"].get("plan_time") for m in mv if m.get("found")]),
                                                                   wall=stats([m["traj"].get("wall") for m in mv if m.get("found")]))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
