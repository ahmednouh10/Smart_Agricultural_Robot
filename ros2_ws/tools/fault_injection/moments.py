#!/usr/bin/env python3
"""What the robot was doing when each fault came, and when the base last moved afterwards (reported, no pass rule). usage: moments.py <results.json> <out.json> [runs dir]"""
import json, os, sys
import numpy as np
from concurrent.futures import ProcessPoolExecutor

LIM = np.array([.005, .02, .02, .02]); R = sys.argv[3] if len(sys.argv) > 3 else os.path.expanduser("~/.ros/a5_runs")


def one(r):
    d = os.path.join(R, r["run"]); t0 = json.load(open(os.path.join(d, "inject.json")))["t_ros"]; arm = []; base = []; run = {}; cut = []; t_c = None
    for l in open(os.path.join(d, "events.jsonl")):
        if l.startswith('{"src":"js"'): e = json.loads(l); arm.append((e["t_sim"] - t0, (np.abs(e["qd"][:4]) > LIM).any()))
        elif l.startswith('{"src":"gt"'): e = json.loads(l); base.append((e["t_sim"] - t0, abs(e["v"]) > 0.01))
    for l in open(os.path.join(d, "bt_events.jsonl")):
        e = json.loads(l)
        if e["t_ros"] >= t0: break
        if e["name"] == "ActuateShear":
            if e["status"] == "RUNNING": t_c = e["t_ros"]
            elif t_c is not None: cut.append(round(e["t_ros"] - t_c, 3)); t_c = None
        if e["status"] == "RUNNING": run[e["name"]] = True
        else: run.pop(e["name"], None)
    near = lambda a: any(m for t, m in a if -0.25 <= t <= 0.1); drv = near(base); mv = near(arm); lb = [t for t, m in base if t >= 0 and m]
    return dict(run=r["run"], fault=r["fault"], doing="driving to the next stop" if drv else "arm moving" if mv else "arm at rest", shear_closing="ActuateShear" in run, shear_s=cut, last_base_motion_after_fault_s=round(max(lb), 2) if drv and lb else None)


if __name__ == "__main__":
    rows = [r for r in json.load(open(sys.argv[1]))["runs"] if r["valid"]]
    with ProcessPoolExecutor(2) as p: out = list(p.map(one, rows))
    json.dump(dict(generator="tools/fault_injection/moments.py", runs=out), open(sys.argv[2], "w"), indent=1)
    from collections import Counter
    print(Counter(o["doing"] for o in out), "shear closing", sum(o["shear_closing"] for o in out)); [print(o) for o in out if o["last_base_motion_after_fault_s"] is not None or o["shear_closing"]]
