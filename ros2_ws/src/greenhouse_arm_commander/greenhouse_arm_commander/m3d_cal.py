"""Port of the M3d-cal timing pieces of ros2_ws/tools/comparison/run_compare.py (no ROS, no MoveIt, pure numpy).

  dls_line        <- run_compare.dls_line (closed-loop variable-damping least squares along the straight line, Pilz profile)
  line_metrics    <- run_compare.line_metrics
  line_ok         <- calibrate_dls.evaluate (the acceptance rule of the calibration)
  DLS defaults    <- run_compare.DLS ; calibrated eps / lmax / K <- sim_results/comparison/dls_calibration.json "selected"
The arithmetic is kept identical so the parity test (test_parity_m3d_cal.py) can demand an exact match.
"""
import json
import math

import numpy as np

from .kinematics import ARM

DLS = dict(dt=0.01, K=10.0, eps=0.09, lmax=0.05, settle=1.0, tol_pos=5e-5, tol_pitch_deg=0.01)   # run_compare.DLS


def as_traj(T, Q, V, A):
    return dict(T=np.asarray(T), Q=np.asarray(Q), V=np.asarray(V), A=np.asarray(A))


def load_calibration(path):
    """Selected DLS parameters (eps, lmax, K) of the calibration (plan COMPARISON_PLAN.md section 10)."""
    return json.load(open(path))["selected"]["prm"]


def dls_line(kin, cart, q0, p_bf, c_bf, theta, prm=None):
    """Closed-loop IK with variable-damping least squares along the straight line p -> c (Pilz profile), pitch held.
    kin: ArmKinematics, cart: cartesian_limits dict (max_trans_vel, max_trans_acc), p_bf / c_bf in base_footprint.
    Returns (trajectory dict T,Q,V,A ; info dict)."""
    P = dict(DLS, **(prm or {}))
    Lt = float(np.linalg.norm(kin.p_t))
    p, c = np.asarray(p_bf) - kin.bf_bl, np.asarray(c_bf) - kin.bf_bl
    L = float(np.linalg.norm(c - p))
    u = (c - p) / L
    v, a = cart["max_trans_vel"], cart["max_trans_acc"]
    ta = v / a
    if a * ta * ta > L:
        ta = math.sqrt(L / a)
        v = a * ta
        tc = 0.0
    else:
        tc = (L - a * ta * ta) / v
    T = 2 * ta + tc

    def ref(t):
        t = min(t, T)
        if t < ta:
            s, sd = 0.5 * a * t * t, a * t
        elif t < ta + tc:
            s, sd = 0.5 * a * ta * ta + v * (t - ta), v
        else:
            w = T - t
            s, sd = L - 0.5 * a * w * w, a * w
        return p + u * s, u * sd

    q = np.asarray(q0, float).copy()
    ts, Q, V, lam_used = [0.0], [q.copy()], [np.zeros(4)], [0.0]
    t = 0.0
    while True:
        t += P["dt"]
        xd, vd = ref(t)
        if t > T:
            vd = np.zeros(3)
        x = kin.task(q)
        e = np.array([*(xd - x[:3]), Lt * (theta - x[3])])
        J = kin.J4(q)
        J[3, :] *= Lt
        s_min = np.linalg.svd(J[:2, 1:3], compute_uv=False)[1]
        lam2 = (1 - (s_min / P["eps"]) ** 2) * P["lmax"] ** 2 if s_min < P["eps"] else 0.0
        qd = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(4), np.array([*vd, 0.0]) + P["K"] * e)
        q = q + qd * P["dt"]
        ts.append(t)
        Q.append(q.copy())
        V.append(qd)
        lam_used.append(math.sqrt(lam2))
        if t >= T and np.linalg.norm(e[:3]) < P["tol_pos"] and abs(math.degrees(e[3] / Lt)) < P["tol_pitch_deg"]:
            break
        if t > T + P["settle"]:
            break
    V[-1] = np.zeros(4)
    ts = np.array(ts)
    V = np.array(V)
    return as_traj(ts, np.array(Q), V, np.gradient(V, ts, axis=0)), dict(lambda_max_used=float(max(lam_used)), duration_nominal=T)


def line_metrics(kin, Q, p_bf, c_bf, pitch):
    """Port of run_compare.line_metrics (deviation from the line, end errors)."""
    p_bf, c_bf = np.asarray(p_bf), np.asarray(c_bf)
    u = (c_bf - p_bf) / np.linalg.norm(c_bf - p_bf)
    P = np.array([kin.tcp_bf(q)[0] for q in Q])
    dev = max(float(np.linalg.norm((x - p_bf) - ((x - p_bf) @ u) * u)) for x in P)
    yaw = [kin.tool_yaw(q) for q in Q]
    return dict(line_dev_mm=1e3 * dev, yaw_change_deg=float(np.degrees(max(yaw) - min(yaw))),
                end_pos_err_mm=1e3 * float(np.linalg.norm(P[-1] - c_bf)), end_pitch_err_deg=float(np.degrees(abs(Q[-1][3] - pitch))))


def traj_ratios(tr, vmax, amax):
    """Largest |velocity| / limit and |acceleration| / limit of a trajectory (calibrate_dls.evaluate)."""
    return float((np.abs(tr["V"]) / vmax).max()), float((np.abs(tr["A"]) / amax).max())


def line_ok(kin, tr, p_bf, c_bf, pitch, vmax, amax, crit=None):
    """Acceptance rule of calibrate_dls.evaluate: inside joint limits, v and a <= 1.01 x limit, line deviation <= 1 mm,
    end error < 0.05 mm and < 0.01 deg. Returns (ok, details dict, list of failed criteria)."""
    crit = dict(dict(ratio=1.01, dev_mm=1.0, end_mm=0.05, end_deg=0.01), **(crit or {}))
    m = line_metrics(kin, tr["Q"], p_bf, c_bf, pitch)
    v, acc = traj_ratios(tr, vmax, amax)
    inlim = bool(np.all(tr["Q"] >= kin.limits[:, 0] - 1e-9) and np.all(tr["Q"] <= kin.limits[:, 1] + 1e-9))
    failed = []
    if not inlim:
        failed.append("joint limits")
    if v > crit["ratio"]:
        failed.append(f"speed ratio {v:.2f}")
    if acc > crit["ratio"]:
        failed.append(f"acceleration ratio {acc:.2f}")
    if m["line_dev_mm"] > crit["dev_mm"]:
        failed.append(f"line deviation {m['line_dev_mm']:.2f} mm")
    if not m["end_pos_err_mm"] < crit["end_mm"]:
        failed.append(f"end position error {m['end_pos_err_mm']:.3f} mm")
    if not m["end_pitch_err_deg"] < crit["end_deg"]:
        failed.append(f"end pitch error {m['end_pitch_err_deg']:.3f} deg")
    return (not failed), dict(m, v_ratio=v, a_ratio=acc, in_limits=inlim), failed


def dls_line_checked(kin, cart, q0, p_bf, c_bf, theta, prm, time_fn, vmax, amax, speeds=(1.0, 0.7, 0.5, 0.35)):
    """dls_line at the calibrated speed and, only when line_ok rejects it, slower: near the edge of the reach the damping bends the line, and the bend
    shrinks with the Cartesian speed (live run cam_smoke6: 1.14 mm at full speed, 0.88 mm at half). Damping and acceptance limits do not change.
    time_fn(tr) -> (tr, scale). Returns (tr, scale, speed, ok, failed of the last try)."""
    for f in speeds:
        tr, _ = dls_line(kin, dict(cart, max_trans_vel=cart["max_trans_vel"] * f, max_trans_acc=cart["max_trans_acc"] * f), q0, p_bf, c_bf, theta, prm)
        tr, scale = time_fn(tr)
        ok, _, failed = line_ok(kin, tr, p_bf, c_bf, theta, vmax, amax)
        if ok:
            break
    return tr, scale, f, ok, failed


# ------------------------------------------------------------------ Pilz LIN versus M3d-cal line
def pilz_accel_ratio(kin, cart, amax, q_start, q_end, u):
    """Largest joint acceleration the straight line needs at the Pilz Cartesian acceleration, divided by the joint limit
    (A5_REFINEMENT_DESIGN.md section 4.1; formula of tools/singularity/manip.py results: qdd = J^-1 [a u, 0], pitch fixed).
    Evaluated at both ends of the line. Returns (ratio, limiting joint name)."""
    best = (0.0, ARM[0])
    for q in (q_start, q_end):
        J = kin.J4(np.asarray(q, float))
        try:
            qdd = np.linalg.solve(J, np.array([*(cart["max_trans_acc"] * np.asarray(u)), 0.0]))
        except np.linalg.LinAlgError:
            return float("inf"), "singular"
        r = np.abs(qdd) / np.asarray(amax)
        k = int(np.argmax(r))
        if r[k] > best[0]:
            best = (float(r[k]), ARM[k])
    return best


def select_line_method(ratio, limiting_joint, max_ratio=0.9):
    """'pilz_lin' when the acceleration ratio is <= max_ratio and the line is not lift-limited, else 'm3d_line'."""
    if not math.isfinite(ratio):
        return "m3d_line", "singular Jacobian"
    if limiting_joint == ARM[0]:
        return "m3d_line", f"lift-limited (ratio {ratio:.2f})"
    if ratio > max_ratio:
        return "m3d_line", f"acceleration ratio {ratio:.2f} > {max_ratio}"
    return "pilz_lin", f"acceleration ratio {ratio:.2f} on {limiting_joint}"


# ------------------------------------------------------------------ retime of a MoveIt transit trajectory
def retime_to_limits(tr, vmax, amax, tol=1.0):
    """Stretch the time axis uniformly if a limit is exceeded (v/vmax or a/amax > tol); the path is unchanged.
    q(t) -> q(t/s): V/s, A/s^2. Returns (trajectory, scale s >= 1)."""
    v, a = traj_ratios(tr, np.asarray(vmax), np.asarray(amax))
    s = max(1.0, v / tol, math.sqrt(a / tol))
    if s <= 1.0 + 1e-12:
        return tr, 1.0
    return as_traj(tr["T"] * s, tr["Q"], tr["V"] / s, tr["A"] / (s * s)), s
