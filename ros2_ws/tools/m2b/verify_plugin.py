#!/usr/bin/env python3
"""V1-V3 verification of an exact 4-DOF IK plugin inside MoveIt (M2B_PLAN.md §4).
Usage: python3 tools/m2b/verify_plugin.py <kinematics yaml> <tag>     e.g. kinematics_analytic_plugin.yaml M2b.2
  V1  exactness: 20 000 random joint vectors (seed 1, as A0) -> FK -> /compute_ik seeded with each analytic branch;
      pass: TCP <= 1e-6 m, pitch <= 0.01 deg, the seeded branch returned for >= 99.9 % (where |sin phi| >= 1e-3).
  V2  /compute_ik with collision checking, 200 Stage-B1 targets, goal = position + pitch with a GUESSED heading;
      pass: success >= 95 %, position <= 1 mm, pitch <= 1 deg for >= 95 %.
  V3  Pilz LIN pose goals for the 30 Stage-B approaches; pass: success >= 80 %, deviation <= 1 mm, pitch drift <= 1 deg."""
import json, math, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
for p in (TOOLS, os.path.join(TOOLS, "stage_b"), os.path.join(TOOLS, "comparison")): sys.path.insert(0, p)
import common as C
import run_compare as RC
from b1_ik import targets as b1_targets

OUT = os.path.join(C.WS, "sim_results", "m2b"); os.makedirs(OUT, exist_ok=True)


def pitch_of(R): a = R[:, 2]; return math.atan2(-a[2], math.hypot(a[0], a[1]))


def v1(cl, n=20000):
    rng = np.random.default_rng(1); lo, hi = C.IK.limits[:, 0], C.IK.limits[:, 1]
    pe, te, calls, ok_branch, tested, skipped, fails, t, jd = [], [], 0, 0, 0, 0, 0, [], []
    for q in lo + (hi - lo) * rng.random((n, 4)):
        p, R = C.IK.fk(q); sols = [s for s in C.IK.solve(p, q[3]) if abs(s["sin_phi"]) >= 1e-3]
        if not sols: skipped += 1; continue
        for s in sols:
            t0 = time.perf_counter(); qr, _ = RC.compute_ik_c(cl, p, R, s["q"], avoid=False); t.append(time.perf_counter() - t0); calls += 1
            tested += 1
            if qr is None: fails += 1; continue
            pr, Rr = C.IK.fk(qr); pe.append(float(np.linalg.norm(pr - p))); te.append(abs(math.degrees(pitch_of(Rr) - pitch_of(R))))
            dq = float(np.abs(qr - s["q"]).max()); jd.append(dq); ok_branch += int(dq < 1e-2)        # plan §10
    r = dict(poses=n, skipped_near_singular=skipped, requests=tested, failed=fails, pos_err_max_m=max(pe) if pe else None, pitch_err_max_deg=max(te) if te else None,
             branch_returned=ok_branch, branch_rate=ok_branch / tested, joint_diff_max_rad=max(jd) if jd else None, call_time_median_ms=1e3 * float(np.median(t)))
    r["PASS"] = bool(pe and r["pos_err_max_m"] <= 1e-6 and r["pitch_err_max_deg"] <= 0.01 and r["branch_rate"] >= 0.999 and fails == 0)
    return r


def v2(cl):
    rows = []
    for p, R, q in b1_targets():
        feasible = any(cl.valid(s["q"]) for s in C.IK.solve(p, q[3]))                       # plan §10
        psi0 = math.atan2(p[1] - C.IK.shoulder_xy[1], p[0] - C.IK.shoulder_xy[0])   # guessed heading (ignored by an exact plugin)
        seed = C.HOME.copy(); t0 = time.perf_counter()
        qr, code = RC.compute_ik_c(cl, p, RC.goal_R(psi0, q[3]), seed, avoid=True); dt = time.perf_counter() - t0
        if qr is None: rows.append(dict(ok=False, code=code, t=dt, feasible=feasible)); continue
        pr, Rr = C.IK.fk(qr)
        rows.append(dict(ok=True, t=dt, feasible=feasible, colliding=not cl.valid(qr), pos_err_mm=1e3 * float(np.linalg.norm(pr - p)), pitch_err_deg=abs(math.degrees(pitch_of(Rr) - q[3]))))
    ok = [r for r in rows if r["ok"]]; n = len(rows); nf = sum(r["feasible"] for r in rows)
    r = dict(n=n, feasible=nf, success=len(ok), success_feasible=sum(x["ok"] for x in rows if x["feasible"]),
             false_rejections=sum(x["feasible"] and not x["ok"] for x in rows), returned_colliding=sum(x.get("colliding", False) for x in ok),
             pos_err_max_mm=max([x["pos_err_mm"] for x in ok] or [float("nan")]), pitch_ok=sum(x["pitch_err_deg"] <= 1 for x in ok),
             time_median_ms=1e3 * float(np.median([x["t"] for x in rows])), fail_codes=sorted(set(str(x.get("code")) for x in rows if not x["ok"])))
    r["PASS"] = bool(ok and r["success_feasible"] >= 0.95 * nf and r["returned_colliding"] == 0 and r["pos_err_max_mm"] <= 1.0
                     and r["pitch_ok"] >= 0.95 * len(ok))
    return r


def v3(cl):
    rows = []
    for t in RC.TG:
        p, c = np.array(t["pre"]), np.array(t["cut"])
        psi0 = math.atan2(p[1] - C.BF_BL[1] - C.IK.shoulder_xy[1], p[0] - C.BF_BL[0] - C.IK.shoulder_xy[0])
        qp, _ = RC.compute_ik_c(cl, p - C.BF_BL, RC.goal_R(psi0, t["pitch"]), C.HOME, avoid=True)
        qc, _ = RC.compute_ik_c(cl, c - C.BF_BL, RC.goal_R(psi0, t["pitch"]), qp if qp is not None else C.HOME, avoid=False)
        if qp is None or qc is None: rows.append(dict(ok=False, reason="goal IK")); continue
        _, Rc = RC.mi_fk(cl, qc)
        ln, code = RC.pose_goal_plan(cl, qp, c - C.BF_BL, "pilz_industrial_motion_planner", "LIN", R_bl=Rc)
        if ln is None: rows.append(dict(ok=False, code=code)); continue
        m = RC.line_metrics(ln["Q"], p, c, t["pitch"]); rows.append(dict(ok=True, **m))
    ok = [r for r in rows if r["ok"]]; n = len(rows)
    r = dict(n=n, success=len(ok), dev_max_mm=max([x["line_dev_mm"] for x in ok] or [float("nan")]),
             pitch_drift_max_deg=max([x["end_pitch_err_deg"] for x in ok] or [float("nan")]),
             yaw_change_max_deg=max([x["yaw_change_deg"] for x in ok] or [float("nan")]))
    r["PASS"] = bool(len(ok) >= 0.8 * n and r["dev_max_mm"] <= 1.0 and r["pitch_drift_max_deg"] <= 1.0)
    return r


def main():
    kin, tag = sys.argv[1], sys.argv[2]; path = os.path.join(OUT, "verify.json")
    res = json.load(open(path)) if os.path.exists(path) else {}
    p, _ = C.start_moveit(kin, "ompl,pilz_industrial_motion_planner", tag=f"verify_{tag}")
    try:
        cl = C.Clients()
        r1 = v1(cl); print(tag, "V1", json.dumps(r1), flush=True)
        cl.apply_scene(RC.SCENE)
        r2 = v2(cl); print(tag, "V2", json.dumps(r2), flush=True)
        r3 = v3(cl); print(tag, "V3", json.dumps(r3), flush=True)
        res[tag] = dict(kinematics=kin, V1=r1, V2=r2, V3=r3); cl.close()
    finally:
        C.stop(p)
    json.dump(C.jsonable(res), open(path, "w"), indent=1); print("saved", path)


if __name__ == "__main__":
    main()
