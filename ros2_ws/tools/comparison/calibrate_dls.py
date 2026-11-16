#!/usr/bin/env python3
"""Calibration of the DLS damping (COMPARISON_PLAN.md §10). Independent calibration set of 300 straight approaches, uniform in
reach 0.35-0.553 m (seed 21), kinematics only; grid eps x lambda_max x K; selection rule fixed in the plan.
Output: sim_results/comparison/dls_calibration.json"""
import json, math, os, sys, itertools
import numpy as np, yaml
from multiprocessing import Pool
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.argv = sys.argv[:1]
import run_compare as RC
C = RC.C; IK = C.IK
JL = yaml.safe_load(open(os.path.join(C.WS, "src", "greenhouse_robot_moveit_config", "config", "joint_limits.yaml")))["joint_limits"]
VL = np.array([JL[j]["max_velocity"] for j in C.ARM]); AL = np.array([JL[j]["max_acceleration"] for j in C.ARM])
GRID = dict(eps=[0.09, 0.11, 0.13, 0.15], lmax=[0.05, 0.08, 0.11, 0.15, 0.20], K=[5.0, 10.0])
N, NB, R_LO, R_HI = 300, 10, 0.35, 0.553


def calib_set():
    rng = np.random.default_rng(21); lo, hi = IK.limits[:, 0], IK.limits[:, 1]; per = N // NB
    bins = np.linspace(R_LO, R_HI, NB + 1); cnt = np.zeros(NB, int); out = []
    while len(out) < N:
        q = lo + (hi - lo) * rng.random(4); q[0] = rng.uniform(0.05, 0.37); q[3] = math.radians(rng.choice([-17, 0, 17]))
        p, R = IK.fk(q); r = math.hypot(p[0] - IK.shoulder_xy[0], p[1] - IK.shoulder_xy[1])
        if not (R_LO <= r < R_HI): continue
        b = min(NB - 1, int((r - R_LO) / (R_HI - R_LO) * NB))
        if cnt[b] >= per: continue
        sol = [s for s in IK.solve(p, q[3]) if np.allclose(s["q"], q, atol=1e-9)]
        if not sol: continue
        pre = p - 0.03 * R[:, 2]; sp = IK.best(pre, q[3], seed=q, branch=sol[0]["branch"])
        if sp is None: continue
        cnt[b] += 1; out.append(dict(q_pre=sp["q"].tolist(), pre=(pre + C.BF_BL).tolist(), cut=(p + C.BF_BL).tolist(), pitch=float(q[3]), r=r))
    return out


def evaluate(args):
    prm, apps = args; res = []
    for a in apps:
        tr, info = RC.dls_line(np.array(a["q_pre"]), np.array(a["pre"]), np.array(a["cut"]), a["pitch"], prm)
        m = RC.line_metrics(tr["Q"], np.array(a["pre"]), np.array(a["cut"]), a["pitch"])
        v = float((np.abs(tr["V"]) / VL).max()); acc = float((np.abs(tr["A"]) / AL).max())
        inlim = bool(np.all(tr["Q"] >= IK.limits[:, 0] - 1e-9) and np.all(tr["Q"] <= IK.limits[:, 1] + 1e-9))
        ok = inlim and v <= 1.01 and acc <= 1.01 and m["line_dev_mm"] <= 1.0 and m["end_pos_err_mm"] < 0.05 and m["end_pitch_err_deg"] < 0.01
        res.append(dict(ok=bool(ok), v=v, a=acc, dev=m["line_dev_mm"], end=m["end_pos_err_mm"], dur=float(tr["T"][-1]), r=a["r"]))
    return prm, res


def main():
    apps = calib_set(); settings = [dict(eps=e, lmax=l, K=k) for e, l, k in itertools.product(GRID["eps"], GRID["lmax"], GRID["K"])]
    with Pool(min(10, os.cpu_count())) as pool:
        out = pool.map(evaluate, [(s, apps) for s in settings])
    rows = []
    for prm, res in out:
        rows.append(dict(prm=prm, success=sum(r["ok"] for r in res) / len(res), dur_med=float(np.median([r["dur"] for r in res])),
                         acc_max=max(r["a"] for r in res), dev_max=max(r["dev"] for r in res),
                         fail_r=[round(r["r"], 3) for r in res if not r["ok"]][:20]))
    best = max(r["success"] for r in rows)
    cand = [r for r in rows if r["success"] >= best - 0.01]
    sel = sorted(cand, key=lambda r: (r["dur_med"], r["prm"]["eps"]))[0]
    json.dump(dict(n=len(apps), grid=GRID, rows=rows, selected=sel, apps=apps), open(os.path.join(RC.OUT, "dls_calibration.json"), "w"), indent=1)
    for r in sorted(rows, key=lambda r: -r["success"])[:8]:
        print(f"eps {r['prm']['eps']:.2f} lmax {r['prm']['lmax']:.2f} K {r['prm']['K']:>4.0f}: success {100 * r['success']:.1f} %, "
              f"median dur {r['dur_med']:.2f} s, max acc {r['acc_max']:.2f}x, max dev {r['dev_max']:.2f} mm")
    base = next(r for r in rows if r["prm"] == dict(eps=0.09, lmax=0.05, K=10.0))
    print(f"first M3d setting (0.09/0.05/10): success {100 * base['success']:.1f} %")
    print("SELECTED", json.dumps(sel["prm"]), f"success {100 * sel['success']:.1f} %, median duration {sel['dur_med']:.2f} s")


if __name__ == "__main__":
    main()
