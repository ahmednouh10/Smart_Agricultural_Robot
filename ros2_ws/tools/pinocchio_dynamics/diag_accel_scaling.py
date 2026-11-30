#!/usr/bin/env python3
"""DIAGNOSTIC (not a pass rule): how much of the transit time of results.json is the tracker's acceleration scaling?

dls_track.track lowers the Cartesian acceleration by max(ra, f^2) when it lowers the speed by f (uniform time scaling). When only the
VELOCITY limit binds (f large, ra about 1), a is cut by f^2 for nothing. This script re-tracks the straight tool line of every move of
results.json twice with the same DLS settings: the committed tracker, and the same tracker with the single line
`a_next = a_s * MARGIN / max(ra_c, f ** 2)` replaced by `a_next = a_s * MARGIN / ra_c` (the alternative is still checked against the
joint limits by track itself). Both are compared with the joint-limit floor (cycle_check.t_floor). Nothing in dls_track.py is changed.
Output: sim_results/cut_cycle/diag_accel_scaling.json  (the pre-A7 evidence quoted in RULES A7; produced with dls_track.py of commit 9fea742)

After A7 dls_track.py contains the fix, so that line no longer exists. Run with `--v1` to compare the v1 tracker (dls_track.py of commit
9fea742, read with git show) against the fixed one on the same lines: output diag_accel_scaling_v1_vs_fixed.json."""
import json
import os
import types

import numpy as np

import cycle_check as CC
import dls_track as D

OLD = "a_next = a_s * MARGIN / max(ra_c, f ** 2)"
NEW = "a_next = a_s * MARGIN / ra_c"


V1_COMMIT = "9fea742"


def alt_module(v1=False):
    if v1:   # the committed (pre-A7) tracker, as the "committed" side; the fixed tracker D is the "alt" side
        import subprocess
        rel = os.path.relpath(D.__file__, subprocess.run(["git", "rev-parse", "--show-toplevel"], capture_output=True, text=True, cwd=os.path.dirname(D.__file__)).stdout.strip())
        src = subprocess.run(["git", "show", f"{V1_COMMIT}:{rel}"], capture_output=True, text=True, cwd=os.path.dirname(D.__file__), check=True).stdout
        m = types.ModuleType("dls_v1"); exec(compile(src, "dls_v1", "exec"), m.__dict__); return m
    src = open(D.__file__).read(); assert OLD in src
    m = types.ModuleType("dls_alt"); exec(compile(src.replace(OLD, NEW), "dls_alt", "exec"), m.__dict__)
    return m


def main(v1=False):
    ck = CC.Checker(); alt = alt_module(v1)
    J = json.load(open(os.path.join(CC.OUT, "results_v1.json" if v1 else "results.json"))); out = {}
    prm = D.DLSParams(ck.prm_transit.eps, ck.prm_transit.lmax, ck.prm_transit.K, blend=0.0)
    for sname, S in J["sets"].items():
        rows = [r for sp in S["spots"] for r in sp["rows"]]; res = []
        prev = np.array(CC._sb().HOME, float)
        for r in rows:
            if r.get("q_pre") is None:
                continue
            q0, q1 = prev, np.array(r["q_pre"], float); prev = np.array(r["q_cut"], float)
            wp = np.array([D.task(ck.model, ck.data, q0), D.task(ck.model, ck.data, q1)])
            d = dict(id=r["id"], kind=r["kind"], floor=CC.t_floor(q1 - q0, ck.vmax, ck.amax), t_moveit_dls=r["t_transit"])
            for name, mod in ((("committed", alt), ("alt", D)) if v1 else (("committed", D), ("alt", alt))):
                t = mod.track(ck.model, q0, wp, CC.V_T, CC.A_T, prm, ck.vmax, ck.amax)
                d[f"line_{name}"] = float(t.duration) if (t.ok and t.max_dev_mm <= CC.DEV_T_MM) else None
            res.append(d)
        ok = [d for d in res if d["line_committed"] and d["line_alt"]]
        out[sname] = dict(moves=res, n_compared=len(ok), median_ratio_committed_over_alt=float(np.median([d["line_committed"] / d["line_alt"] for d in ok])) if ok else None,
                          max_alt_over_floor=max([d["line_alt"] / d["floor"] for d in ok] or [None]))
    json.dump(out, open(os.path.join(CC.OUT, "diag_accel_scaling_v1_vs_fixed.json" if v1 else "diag_accel_scaling.json"), "w"), indent=1)
    for k, v in out.items():
        print(k, v["n_compared"], v["median_ratio_committed_over_alt"], v["max_alt_over_floor"])


if __name__ == "__main__":
    import sys
    main(v1="--v1" in sys.argv)
