#!/usr/bin/env python3
"""A0 - analytic IK vs the independent KDL forward kinematics (arm_model.fk_tcp, built from the same URDF by PyKDL).
Pass rules (fixed in STAGE_A_PLAN.md before running): round-trip position error <= 1e-9 m, recovered joints <= 1e-9,
100 % recovery for |sin phi| >= 1e-3."""
import json, math, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import arm_model as A
from arm_ik import ArmIK
OUT = os.path.join(A.WS, "sim_results", "stage_a"); os.makedirs(OUT, exist_ok=True)
ik = ArmIK(); rng = np.random.default_rng(1); N = 20000
lo, hi = ik.limits[:, 0], ik.limits[:, 1]
Q = lo + (hi - lo) * rng.random((N, 4))
e_pos, e_q, e_fk, e_rot, sing, miss, t_ik = [], [], [], [], 0, 0, []
for q in Q:
    f = A.fk_tcp(q); p = np.array([f.p[i] for i in range(3)]); Rk = np.array([[f.M[i, j] for j in range(3)] for i in range(3)])
    p_own, R_own = ik.fk(q); e_fk.append(np.linalg.norm(p_own - p)); e_rot.append(np.abs(R_own - Rk).max())
    t0 = time.perf_counter(); sols = ik.solve(p, q[3], check_limits=False); t_ik.append(time.perf_counter() - t0)
    best = min(sols, key=lambda s: np.abs(s["q"] - q).max())
    if abs(best["sin_phi"]) < 1e-3: sing += 1; continue
    eq = np.abs(best["q"] - q).max(); e_q.append(eq)
    if eq > 1e-9: miss += 1
    for s in sols:
        f2 = A.fk_tcp(s["q"]); e_pos.append(np.linalg.norm(np.array([f2.p[i] for i in range(3)]) - p))
# singular configuration in joint terms: phi = q2 + beta - alpha = 0
beta0 = math.atan2(*ik._v(0.0)[[1, 0]])
res = dict(N=N, skipped_near_singular=sing, roundtrip_pos_max_m=float(max(e_pos)), joint_recovery_max=float(max(e_q)),
           not_recovered=miss, own_fk_vs_kdl_pos_max_m=float(max(e_fk)), own_fk_vs_kdl_rot_max=float(max(e_rot)),
           solve_time_mean_us=1e6 * float(np.mean(t_ik)), singular_elbow_q2_at_pitch0=float(-beta0 + ik.alpha),
           pass_rules=dict(pos=1e-9, q=1e-9))
res["PASS"] = bool(res["roundtrip_pos_max_m"] <= 1e-9 and res["joint_recovery_max"] <= 1e-9 and miss == 0)
json.dump(res, open(os.path.join(OUT, "a0_ik.json"), "w"), indent=1); print(json.dumps(res, indent=1))
