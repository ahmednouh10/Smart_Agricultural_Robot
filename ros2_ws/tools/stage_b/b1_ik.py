#!/usr/bin/env python3
"""B1: MoveIt IK solvers vs the analytic IK (reference). One move_group launch per kinematics variant (mock hardware).
Usage: python3 tools/stage_b/b1_ik.py [variant ...]   (default: all)"""
import json, math, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import common as C

VARIANTS = {"KDL (equal weights)": "kinematics.yaml", "KDL (pitch weight 0)": "kinematics_kdl_pitchlock.yaml",
            "pick_ik (position only)": "kinematics_pick_ik.yaml", "pick_ik (with orientation)": "kinematics_pick_ik_orient.yaml"}
N, SEED = 200, 5


def targets():
    rng = np.random.default_rng(SEED); lo = np.array([0.0, *C.IK.limits[1:3, 0], -1.0]); hi = np.array([0.42, *C.IK.limits[1:3, 1], 1.0])
    out = []
    while len(out) < N:
        q = lo + (hi - lo) * rng.random(4); p, R = C.IK.fk(q)
        s = [x for x in C.IK.solve(p, q[3]) if np.allclose(x["q"], q, atol=1e-9)]
        if s and abs(s[0]["sin_phi"]) >= 0.2: out.append((p, R, q))
    return out


def analytic(tg):
    rows = []
    for p, R, q in tg:
        seed = C.HOME.copy(); seed[3] = q[3]
        t0 = time.perf_counter(); s = C.IK.best(p, q[3], seed=seed); dt = time.perf_counter() - t0
        rows.append(row(p, q, s["q"] if s else None, dt))
    return rows


def row(p, q_true, q, dt):
    if q is None: return dict(ok=False, t=dt)
    pp, _ = C.IK.fk(q)
    seed_branch = [x for x in C.IK.solve(p, q_true[3], check_limits=False)]
    return dict(ok=True, t=dt, pos_err=float(np.linalg.norm(pp - p)), pitch_err_deg=float(math.degrees(abs(q[3] - q_true[3]))),
                q=q.tolist())


def main():
    names = sys.argv[1:] or list(VARIANTS); path = os.path.join(C.OUT, "b1_ik.json")
    res = json.load(open(path)) if os.path.exists(path) else {}
    tg = targets(); res["analytic (reference)"] = analytic(tg); json.dump(C.jsonable(res), open(path, "w"))
    for name in names:
        try:
            p, log = C.start_moveit(VARIANTS[name], "ompl", tag="b1_" + VARIANTS[name].split(".")[0])
        except RuntimeError as e:
            res[name] = dict(error=str(e)); print(name, "NOT AVAILABLE:", e, flush=True); json.dump(C.jsonable(res), open(path, "w")); continue
        try:
            cl = C.Clients(); rows = []
            for pt, R, q in tg:
                seed = C.HOME.copy(); seed[3] = q[3]
                qs, dt = cl.compute_ik(pt, R, seed); rows.append(row(pt, q, qs, dt))
            res[name] = rows; cl.close()
            ok = [r for r in rows if r["ok"]]
            print(f"{name}: success {len(ok)}/{N}, max pos err {max([r['pos_err'] for r in ok] or [float('nan')]) * 1e3:.3f} mm, "
                  f"pitch err >1deg: {sum(r['pitch_err_deg'] > 1 for r in ok)}, median t {1e3 * np.median([r['t'] for r in rows]):.1f} ms", flush=True)
        finally:
            C.stop(p)
        json.dump(C.jsonable(res), open(path, "w"))
    print("saved", path)


if __name__ == "__main__":
    main()
