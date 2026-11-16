#!/usr/bin/env python3
"""S3 of the method comparison: execute the S1 trajectories of M1, M2, M3 for targets 1-10 in Gazebo (effort mode).
Metrics: final TCP / pitch error from Gazebo ground truth, peak motor load (Stage A rules), peak tracking error."""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(TOOLS, "stage_b")); sys.path.insert(0, os.path.join(TOOLS, "stage_a")); sys.path.insert(0, TOOLS)
import common as C
import run_stage_a as S
import validate as V
from b3_exec import traj_points, execute

OUT = os.path.join(C.WS, "sim_results", "comparison"); IDX = range(1, 11)


def main():
    R = json.load(open(os.path.join(OUT, "compare.json"))); TG = R["targets"]
    methods = sys.argv[1:] or ["M1", "M2", "M3"]; path = os.path.join(OUT, "exec.json")
    old = json.load(open(path)) if os.path.exists(path) else []
    out = [e for e in old if e["method"] not in methods]                         # keep the saved runs of the other methods
    p = V.start_sim(0.0, 0.5, extra=[f"world:={S.bench_world()}"])
    try:
        P = V.Probe(); truth = S.Truth(P); P.spin(2.0)
        for i in IDX:
            t = TG[i]
            for m in methods:
                r = R[m]["S1"][i]; mv, ap = r["move"], r.get("approach", {})
                if not (mv.get("found") and ap.get("found")): out.append(dict(i=i, method=m, skipped=True)); continue
                S.move(P, C.HOME, settle=2.0)
                pm = traj_points(mv["traj"]); pa = traj_points(ap["traj"])
                l1 = execute(P, pm, extra=1.0); l2 = execute(P, pa, extra=3.0)
                p_tcp, pitch, _ = truth.tcp_in_base_link()
                e = 1e3 * float(np.linalg.norm(p_tcp + C.BF_BL - np.array(t["cut"]))); ep = float(math.degrees(abs(pitch - t["pitch"])))
                load = max(v["pct"] for v in {**l1, **l2}.values())
                ok_m = all(v["ok"] for v in l1.values()) and all(v["ok"] for v in l2.values())
                d = dict(i=i, method=m, tcp_err_mm=e, pitch_err_deg=ep, max_load_pct=load, motors_ok=bool(ok_m),
                         R4=bool(e <= 2.0 and ep <= 1.0), duration=float(mv["duration"] + ap["duration"]), loads=dict(move=l1, approach=l2))
                out.append(d)
                print(f"S3 {m} target {i}: tcp {e:.2f} mm, pitch {ep:.2f} deg, load {load:.0f} %, R4 {d['R4']}, motors {ok_m}", flush=True)
        P.close()
    finally:
        V.stop_sim(p)
    json.dump(C.jsonable(out), open(path, "w"), indent=1); print("saved exec.json")


if __name__ == "__main__":
    main()
