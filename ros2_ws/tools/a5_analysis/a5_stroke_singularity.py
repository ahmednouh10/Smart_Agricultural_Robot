#!/usr/bin/env python3
"""A5 analysis 3: the final 30 mm stroke near the stretched elbow, and what MoveIt Servo's singularity scaling does at the pre-cut pose.

Uses the committed analytic IK model (tools/arm_ik.py, geometry parsed from the xacro) and the committed joint limits. Pure numpy.
Questions answered:
  (1) Where does a 30 mm Pilz LIN at the default Cartesian limits (0.1 m/s, 0.2 m/s^2, pilz_cartesian_limits.yaml) stop being feasible inside the approved joint limits?
      -> the definition of "near the stretched elbow" for the fallback to the M3d-cal joint-space stroke.  Cross-checked against the 30 targets of
      sim_results/singularity/results.json (same formulas as tools/singularity/manip.py).
  (2) How long does the M3d-cal stroke take (tools/mujoco_mission/mission.py line(): same duration formula) as a function of the distance to the singularity?
  (3) Condition number of the 6 x 4 Jacobian that Servo uses (lower_singularity_threshold 17, hard_stop_singularity_threshold 30 by default): at which sin(phi) /
      reach are the thresholds crossed, and does a LATERAL command (tcp x, tcp y) point toward the weak direction?
Writes docs/rnd/2026-12-05/drafts/servo/analysis/stroke_singularity.json."""
import math
import os

import numpy as np

from _common import ARM, WS, joint_limits_moveit, load_arm_ik, load_json, load_yaml, write_json, CFG_MOVEIT

PILZ = load_yaml(os.path.join(CFG_MOVEIT, "pilz_cartesian_limits.yaml"))["cartesian_limits"]
STANDOFF = 0.030
SERVO_COND = (17.0, 30.0)          # moveit_servo defaults (share/moveit_servo/config/panda_simulated_config.yaml)


def task_pose(ik, q):
    p, R = ik.fk(q); a = R[:, 2]; return p, R, math.atan2(-a[2], math.hypot(a[0], a[1]))


def jac6(ik, q, h=1e-6):
    """6 x 4 geometric Jacobian of the tcp frame in base_link (linear rows, angular rows) by central differences of the exact FK."""
    J = np.zeros((6, 4))
    for k in range(4):
        e = np.zeros(4); e[k] = h; pp, Rp = ik.fk(q + e); pm, Rm = ik.fk(q - e); dR = (Rp - Rm) / (2 * h) @ ik.fk(q)[1].T
        J[:3, k] = (pp - pm) / (2 * h); J[3:, k] = [dR[2, 1], dR[0, 2], dR[1, 0]]
    return J


def stroke(ik, q_cut, branch, lim, v_c, a_c):
    """30 mm straight stroke ending at the cut pose q_cut (approach = tcp z axis): joint demand and M3d-cal duration. None when the line leaves the IK domain."""
    p, R = ik.fk(q_cut); a = R[:, 2]; pitch = float(q_cut[3]); pre = p - STANDOFF * a; n = 16; Q = []
    for k in range(n + 1):
        s = ik.best(pre + (p - pre) * k / n, pitch, seed=Q[-1] if Q else q_cut, branch=branch, min_sin_phi=0.02)
        if s is None: return None
        Q.append(s["q"])
    Q = np.array(Q); dqds = np.abs(np.diff(Q, axis=0)).max(axis=0) * n / STANDOFF * STANDOFF            # max |dq/ds| per joint with s in [0, 1] (per whole stroke)
    dqdl = dqds / STANDOFF                                                                                # per metre of path
    vmax = np.array([lim[j][0] for j in ARM]); amax = np.array([lim[j][1] for j in ARM])
    T = max(float(np.max(1.875 * dqds / vmax)), float(np.max(np.sqrt(5.7735 * dqds / amax))), 0.3); T = math.ceil(T / 0.02) * 0.02      # mission.line() formula
    return dict(speed_ratio=float(np.max(dqdl * v_c / vmax)), acc_ratio=float(np.max(dqdl * a_c / amax)), acc_ratio_if_scaling_0p5=float(0.5 * np.max(dqdl * a_c / amax)), acc_ratio_per_joint=[float(x) for x in dqdl * a_c / amax], limiting_joint=ARM[int(np.argmax(dqdl * a_c / amax))], T_m3d_s=T, pre=pre.tolist())


def sweep(ik, pitch, lim):
    sx, sy = ik.shoulder_xy; z = float(ik.fk(np.array([0.2, 0.0, 0.0, 0.0]))[0][2]); b = float(np.hypot(*ik._v(pitch)[:2])); r_out = ik.a + b; rows = []
    for r in np.arange(0.30, r_out - 0.0005, 0.01):
        best = None
        for eta in np.linspace(-0.9, 0.9, 19):
            for s in ik.solve(np.array([sx + r * math.cos(eta), sy + r * math.sin(eta), z]), pitch):
                best = s if best is None or abs(s["sin_phi"]) > abs(best["sin_phi"]) else best
            if best is not None: break
        if best is None: continue
        st = stroke(ik, best["q"], best["branch"], lim, PILZ["max_trans_vel"], PILZ["max_trans_acc"])
        if st is None: rows.append(dict(r=float(r), sin_phi=float(best["sin_phi"]), stroke=None)); continue
        J = jac6(ik, best["q"]); sv = np.linalg.svd(J, compute_uv=True); S = sv[1]; U = sv[0]
        # pre-cut pose (where Servo runs)
        qp = ik.best(np.array(st["pre"]), pitch, seed=best["q"], branch=best["branch"], min_sin_phi=0.0)
        Jp = jac6(ik, qp["q"]) if qp is not None else J; Sp = np.linalg.svd(Jp, compute_uv=False); Up = np.linalg.svd(Jp)[0]
        _, Rp = ik.fk(qp["q"] if qp is not None else best["q"]); lat = [Rp[:, 0], Rp[:, 1], Rp[:, 2]]
        w = Up[:3, 3] / max(np.linalg.norm(Up[:3, 3]), 1e-12)                                            # weak direction (linear part) of the 4th singular vector
        rows.append(dict(r=float(r), r_outer=float(r_out), dist_to_outer_mm=float(1e3 * (r_out - r)), sin_phi=float(best["sin_phi"]), stroke=st, cond6_cut=float(S[0] / S[3]), cond6_pre=float(Sp[0] / Sp[3]),
                         weak_dir_cos_tcp_x_y_z=[float(abs(w @ v)) for v in lat]))
    return dict(pitch_rad=pitch, r_outer=float(r_out), a=float(ik.a), b=b, rows=rows)


def _interp(rows):
    """r at which the acc ratio crosses 0.9 by linear interpolation between the last row below and the first row above (rows with a valid stroke)."""
    rs = sorted(rows, key=lambda r: r["r"])
    for a, b in zip(rs[:-1], rs[1:]):
        if a["stroke"]["acc_ratio"] < 0.9 <= b["stroke"]["acc_ratio"]:
            f = (0.9 - a["stroke"]["acc_ratio"]) / (b["stroke"]["acc_ratio"] - a["stroke"]["acc_ratio"]); return float(a["r"] + f * (b["r"] - a["r"]))
    return None


def crosses(rows, key, thr, sub=None):
    """Largest r (smallest distance to the singularity) at which `key` is still below thr."""
    ok = [r for r in rows if (r.get(key) if sub is None else (r.get(sub) or {}).get(key)) is not None and (r[key] if sub is None else r[sub][key]) < thr]
    return None if not ok else max(ok, key=lambda r: r["r"])


def main():
    ik = load_arm_ik(); lim = joint_limits_moveit(); res = dict(pilz=dict(PILZ), servo_cond_defaults=SERVO_COND, sweeps={})
    for pitch in (0.0, math.radians(60.0)):
        sw = sweep(ik, pitch, lim); res["sweeps"]["pitch_%.0f_deg" % math.degrees(pitch)] = sw
        rows = [r for r in sw["rows"] if r.get("stroke")]
        res["sweeps"]["pitch_%.0f_deg" % math.degrees(pitch)]["summary"] = dict(
            last_r_pilz_acc_below_0p9=(lambda x: None if x is None else dict(r=x["r"], sin_phi=x["sin_phi"], dist_to_outer_mm=x["dist_to_outer_mm"]))(
                max([r for r in rows if r["stroke"]["acc_ratio"] < 0.9], key=lambda r: r["r"], default=None)),
            first_r_pilz_acc_above_1=(lambda x: None if x is None else dict(r=x["r"], sin_phi=x["sin_phi"], dist_to_outer_mm=x["dist_to_outer_mm"]))(
                min([r for r in rows if r["stroke"]["acc_ratio"] > 1.0], key=lambda r: r["r"], default=None)),
            cond17=(lambda x: None if x is None else dict(r=x["r"], sin_phi=x["sin_phi"]))(max([r for r in rows if r["cond6_pre"] < SERVO_COND[0]], key=lambda r: r["r"], default=None)),
            cond30=(lambda x: None if x is None else dict(r=x["r"], sin_phi=x["sin_phi"]))(max([r for r in rows if r["cond6_pre"] < SERVO_COND[1]], key=lambda r: r["r"], default=None)),
            min_acc_ratio=min(r['stroke']['acc_ratio'] for r in rows), max_acc_ratio=max(r['stroke']['acc_ratio'] for r in rows), max_acc_ratio_scaling_0p5=max(r['stroke']['acc_ratio_if_scaling_0p5'] for r in rows),
            interp_r_acc_0p9=_interp(rows),
            max_cond_pre=max(r["cond6_pre"] for r in rows), T_m3d_min=min(r["stroke"]["T_m3d_s"] for r in rows), T_m3d_max=max(r["stroke"]["T_m3d_s"] for r in rows))
    # cross-check against the 30 recorded targets (same formulas as manip.py): the recorded acc_ratio reproduced from my sweep at the same sin(phi)?
    ref = load_json(os.path.join(WS, "sim_results", "singularity", "results.json"))["targets"]
    sw0 = res["sweeps"]["pitch_0_deg"]["rows"]
    chk = []
    for t in ref:
        if t["r_from_shoulder"] > 0.45:
            cand = min([r for r in sw0 if r.get("stroke")], key=lambda r: abs(r["r"] - t["r_from_shoulder"]))
            chk.append(dict(i=t["i"], r=t["r_from_shoulder"], row_r=cand["r"], recorded_acc_ratio=t["acc_ratio"], mine_acc_ratio=cand["stroke"]["acc_ratio"], recorded_lin_ok=t["lin_ok"]["M3"]))
    res["cross_check_vs_results_json"] = chk
    res["recorded_threshold"] = dict(first_failed_r=min(t["r_from_shoulder"] for t in ref if not t["lin_ok"]["M3"]), n_targets=len(ref), n_lin_fail_M3=sum(1 for t in ref if not t["lin_ok"]["M3"]),
                                     fails=[dict(i=t["i"], r=t["r_from_shoulder"], sin_phi=t["sin_phi_cut"], acc_ratio=t["acc_ratio"]) for t in ref if not t["lin_ok"]["M3"]])
    # manifest aisle targets: where are they?
    man = load_json(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "tomato_aisle_manifest.json")); aisle = []
    for ar in man["areas"]:
        for side in ("left", "right"):
            for t in ar["sides"][side]:
                aisle.append(dict(id=t["id"], sin_phi=t["ik_at_stop"]["sin_phi"], sin_phi_precut=t["ik_at_stop"]["sin_phi_precut"]))
    res["aisle_targets"] = aisle; res["aisle_min_abs_sin_phi"] = min(abs(a["sin_phi"]) for a in aisle); res["aisle_min_abs_sin_phi_precut"] = min(abs(a["sin_phi_precut"]) for a in aisle)
    write_json(res, "stroke_singularity.json"); return res


if __name__ == "__main__":
    r = main()
    for k, sw in r["sweeps"].items():
        print(k, "r_outer %.4f" % sw["r_outer"], sw["summary"])
    print("recorded:", r["recorded_threshold"]); print("aisle min |sin phi|", r["aisle_min_abs_sin_phi"], r["aisle_min_abs_sin_phi_precut"])
    for c in r["cross_check_vs_results_json"]: print(c)
