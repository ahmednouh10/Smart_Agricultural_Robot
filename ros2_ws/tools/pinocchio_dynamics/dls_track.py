"""Jacobian / damped-least-squares (DLS) tool-path tracker with joint-limit time scaling (cut-cycle check, Task 2).

Task vector (x, y, z, Lt * theta): the TCP position in the MJCF model's base_footprint frame and the tool pitch
theta = atan2(-a_z, hypot(a_x, a_y)), a = the TCP frame's z axis (approach direction) in base_footprint axes (nose down
positive), scaled by Lt = |TCP offset from the wrist-pitch joint| so all four rows are in metres. The control law is the
one of tools/comparison/run_compare.dls_line, generalised to a polyline of task waypoints:

    qd = J^T (J J^T + lam2 I)^-1 (xd_dot + K e),    lam2 = (1 - (smin/eps)^2) lmax^2   if smin < eps, else 0
    smin = smallest singular value of J[:2, 1:3] (the planar shoulder-elbow block), explicit Euler q += qd dt.

The reference moves along the polyline on a trapezoid of its arc length (v, a). If the joint speed or acceleration
exceeds the limits the path is re-run with a lower speed (RULES A7: the acceleration is lowered only when the acceleration limit binds):
  only the velocity over its limit: v scaled by 1/ratio_v, a unchanged;
  only the acceleration over its limit: a scaled by its ratio, and v by the corner rule (exponent measured between the last two runs);
  both over: v by the larger of the two factors, a by the acceleration factor.
(v1 divided a by max(ratio_a, ratio_v^2) in every case, which made lift ramps far too slow; the v1 results are kept as *_v1.)
"""
import math
from dataclasses import dataclass, field

import numpy as np
import pinocchio as pin

MAX_SCALE_ITERS = 8
MIN_SCALE = 0.05
LIMIT_TOL = 1e-9
MARGIN = 0.99               # aim 1 % under the limit so the re-run (slightly nonlinear: Euler, damping) lands inside it


@dataclass
class DLSParams:
    eps: float
    lmax: float
    K: float
    dt: float = 0.01
    settle: float = 1.0
    tol_pos: float = 5e-5
    tol_pitch_deg: float = 0.01
    blend: float = 0.03          # m, max corner-rounding distance (0 = sharp corners); see _blend


@dataclass
class TrackResult:
    t: np.ndarray
    Q: np.ndarray
    V: np.ndarray
    A: np.ndarray
    duration: float
    max_dev_mm: float
    end_err_mm: float
    end_pitch_err_deg: float
    scale: float                 # final v / nominal v
    limit_bound: bool            # True when the joint limits (not the Cartesian v, a) set the speed
    ok: bool
    reason: str
    iterations: int = 1


# ---------------------------------------------------------------------------------------------------- kinematics
def tcp_offset(model):
    """Lt: length of the TCP offset from the wrist-pitch joint frame (m), taken from the model."""
    f = model.frames[model.getFrameId("tcp")]
    return float(np.linalg.norm(f.placement.translation))


def shoulder_xy(model, data, q=None):
    """Shoulder joint axis position (x, y) in base_footprint (it does not depend on the lift)."""
    q = pin.neutral(model) if q is None else q
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    bf = data.oMf[model.getFrameId("base_footprint")]
    return (bf.inverse() * data.oMi[model.getJointId("shoulder_joint")]).translation[:2].copy()


def _pitch(a):
    return math.atan2(-a[2], math.hypot(a[0], a[1]))


def task(model, data, q):
    """(x, y, z in base_footprint, theta)."""
    pin.framesForwardKinematics(model, data, q)
    bf = data.oMf[model.getFrameId("base_footprint")]
    T = bf.inverse() * data.oMf[model.getFrameId("tcp")]
    return np.array([*T.translation, _pitch(T.rotation[:, 2])])


def task_jacobian(model, data, q):
    """4x4 Jacobian of (x, y, z, Lt * theta) with respect to q (lift, shoulder, elbow, pitch)."""
    fid = model.getFrameId("tcp")
    pin.computeJointJacobians(model, data, q)
    pin.framesForwardKinematics(model, data, q)
    J6 = pin.getFrameJacobian(model, data, fid, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    Rb = data.oMf[model.getFrameId("base_footprint")].rotation
    Jv, Jw = Rb.T @ J6[:3], Rb.T @ J6[3:]
    a = Rb.T @ data.oMf[fid].rotation[:, 2]
    da = np.cross(Jw.T, a).T                            # da/dq_j = omega_j x a
    h = math.hypot(a[0], a[1])
    dh = (a[0] * da[0] + a[1] * da[1]) / h
    dtheta = (h * (-da[2]) + a[2] * dh) / (h * h + a[2] * a[2])
    J = np.zeros((4, 4))
    J[:3], J[3] = Jv, tcp_offset(model) * dtheta
    return J


def joint_path_to_task(model, data, Q_waypoints):
    """Map joint-space waypoints (m x 4) through FK to task waypoints (m x 4)."""
    return np.array([task(model, data, np.asarray(q, float)) for q in np.atleast_2d(Q_waypoints)])


# ---------------------------------------------------------------------------------------------------- path helpers
def _polyline(wp, Lt):
    """Drop zero-length segments; return (points 4-D with pitch*Lt, cumulative arc length)."""
    P = np.asarray(wp, float).reshape(-1, 4).copy()
    P[:, 3] *= Lt
    keep = [0]
    for i in range(1, len(P)):
        if np.linalg.norm(P[i] - P[keep[-1]]) > 1e-12:
            keep.append(i)
    P = P[keep]
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    return P, np.concatenate([[0.0], np.cumsum(seg)])


def _blend(P, d, n=24):
    """Round every interior corner of the 4-D polyline P with a quadratic Bezier that starts/ends min(d, half the adjacent
    segments) before/after the corner (tangent continuous). A sharp corner is an instantaneous jump of the reference
    velocity, i.e. a one-step joint velocity jump of J^+ dv that no acceleration limit can accommodate at a useful speed;
    the rounded corner turns the same direction change into a centripetal acceleration that time scaling can meet. The
    deviation of the rounded path from the corner is d |u_in - u_out| / 4 (about 4 mm for d = 30 mm and a 30 degree turn)."""
    if d <= 0 or len(P) < 3:
        return P
    out = [P[0]]
    for i in range(1, len(P) - 1):
        l1, l2 = np.linalg.norm(P[i] - P[i - 1]), np.linalg.norm(P[i + 1] - P[i])
        u1, u2 = (P[i] - P[i - 1]) / l1, (P[i + 1] - P[i]) / l2
        di = min(d, 0.5 * l1, 0.5 * l2)
        if np.linalg.norm(u1 - u2) < 1e-9 or di <= 1e-12:
            out.append(P[i]); continue
        A, B = P[i] - di * u1, P[i] + di * u2
        for tt in np.linspace(0.0, 1.0, n):
            out.append((1 - tt) ** 2 * A + 2 * tt * (1 - tt) * P[i] + tt ** 2 * B)
    out.append(P[-1])
    return np.array(out)


def _profile(L, v, a):
    ta = v / a
    if a * ta * ta > L:
        ta = math.sqrt(L / a); v = a * ta; tc = 0.0
    else:
        tc = (L - a * ta * ta) / v
    return ta, tc, v, 2 * ta + tc


def _ref_s(t, L, a, ta, tc, v, T):
    t = min(t, T)
    if t < ta:
        return 0.5 * a * t * t, a * t
    if t < ta + tc:
        return 0.5 * a * ta * ta + v * (t - ta), v
    w = T - t
    return L - 0.5 * a * w * w, a * w


def _deviation_mm(X, P3):
    """Max over samples X (n x 3) of the distance to the nearest point of the 3-D polyline P3 (segments), in mm."""
    best = np.full(len(X), np.inf)
    for i in range(len(P3) - 1):
        a, b = P3[i], P3[i + 1]
        ab = b - a; den = float(ab @ ab)
        s = np.zeros(len(X)) if den < 1e-24 else np.clip((X - a) @ ab / den, 0.0, 1.0)
        best = np.minimum(best, np.linalg.norm(X - (a + np.outer(s, ab)), axis=1))
    if len(P3) == 1:
        best = np.linalg.norm(X - P3[0], axis=1)
    return 1e3 * float(best.max())


# ---------------------------------------------------------------------------------------------------- one DLS run
def _accel(V, t):
    """Joint acceleration on the Euler grid: per sample the larger (by magnitude) of the backward and forward difference
    of V, so a one-step velocity jump (path corner, start) is measured in full instead of halved by a central difference."""
    d = np.diff(V, axis=0) / np.diff(t)[:, None]
    fwd = np.vstack([d, d[-1:]]); bwd = np.vstack([d[:1], d])
    return np.where(np.abs(fwd) >= np.abs(bwd), fwd, bwd)


def _run(model, data, q0, P, cum, v, a, prm, Lt):
    L = float(cum[-1])
    ta, tc, v, T = _profile(L, v, a)
    x_end = P[-1]
    q = np.asarray(q0, float).copy()
    ts, Q, V = [0.0], [q.copy()], [np.zeros(4)]
    t = 0.0
    while True:
        t += prm.dt
        s, sd = _ref_s(t, L, a, ta, tc, v, T)
        i = min(int(np.searchsorted(cum, s, side="right")) - 1, len(P) - 2)
        seg = P[i + 1] - P[i]; ln = cum[i + 1] - cum[i]
        u = seg / ln
        xd = P[i] + u * (s - cum[i])
        vd = u * sd if t <= T else np.zeros(4)
        x = task(model, data, q); x[3] *= Lt
        e = xd - x
        J = task_jacobian(model, data, q)
        s_min = np.linalg.svd(J[:2, 1:3], compute_uv=False)[1]
        lam2 = (1 - (s_min / prm.eps) ** 2) * prm.lmax ** 2 if s_min < prm.eps else 0.0
        qd = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(4), vd + prm.K * e)
        q = q + qd * prm.dt
        ts.append(t); Q.append(q.copy()); V.append(qd)
        if t >= T and np.linalg.norm(e[:3]) < prm.tol_pos and abs(math.degrees(e[3] / Lt)) < prm.tol_pitch_deg:
            break
        if t > T + prm.settle:
            break
    ts = np.array(ts); V = np.array(V)                  # V[-1] is the real last qd (not forced to zero)
    return ts, np.array(Q), V, _accel(V, ts)


def track(model, q0, waypoints_task, v, a, prm, vmax, amax):
    """Track the polyline of task waypoints (m x 4: x, y, z, theta) from joint configuration q0 with DLS."""
    data = model.createData()
    Lt = tcp_offset(model)
    q0 = np.asarray(q0, float)
    wp = np.asarray(waypoints_task, float).reshape(-1, 4)
    P, cum = _polyline(wp, Lt)
    zero_len = cum[-1] <= 1e-12
    if not zero_len and prm.blend > 0 and len(P) > 2:
        P = _blend(P, prm.blend); P, cum = _polyline(P * np.array([1, 1, 1, 1 / Lt]), Lt)   # re-dedupe the dense path
    if cum[-1] <= 1e-12:
        z = np.zeros((1, 4))
        return TrackResult(np.zeros(1), q0[None, :].copy(), z, z.copy(), 0.0, 0.0, 0.0, 0.0, 1.0, False, True, "ok (zero-length path)", 0)
    vmax = np.asarray(vmax, float); amax = np.asarray(amax, float)
    v_nom, v_s, a_s = float(v), float(v), float(a)
    it = 0; prev = None
    while True:
        it += 1
        t, Q, V, A = _run(model, data, q0, P, cum, v_s, a_s, prm, Lt)
        rv = float(np.max(np.abs(V) / vmax)); ra = float(np.max(np.abs(A) / amax))
        if rv <= 1.0 + LIMIT_TOL and ra <= 1.0 + LIMIT_TOL:
            within = True; break
        within = False
        if it >= MAX_SCALE_ITERS:
            break
        rv_c, ra_c = max(rv, 1.0), max(ra, 1.0)          # never speed up because only the other quantity is over
        if ra <= 1.0 + LIMIT_TOL:
            # Only the velocity limit binds (RULES A7): scale v only. The acceleration of the ramps is not what is over the limit,
            # and a lower v lowers the curvature / corner part of it, so a stays as it is (v1 also divided a by f^2 here).
            v_next, a_next = v_s * MARGIN / rv_c, a_s
        else:
            # Acceleration over the limit: lower v as well as a (a corner velocity jump does not depend on a at all). The
            # exponent p of ra ~ v^p is 2 for a pure ramp+path-curvature model and 1 for a corner; start with sqrt(ra) and
            # then use the exponent measured between the last two runs (secant in log space), clamped to [0.5, 2].
            p = 2.0
            if prev is not None and abs(math.log(v_s / prev[0])) > 1e-9 and prev[1] > 1.0:
                p = min(2.0, max(0.5, math.log(ra / prev[1]) / math.log(v_s / prev[0])))
            prev = (v_s, ra)
            f_a = ra_c ** (1.0 / p)                      # factor by which the acceleration problem asks v to come down
            v_next = v_s * MARGIN / max(rv_c, f_a)       # both over: v by the larger factor ...
            a_next = a_s * MARGIN / max(ra_c, f_a ** 2)  # ... a by the acceleration factor only
        if v_next < MIN_SCALE * v_nom:
            break
        v_s, a_s = v_next, a_next
    scale = v_s / v_nom
    end = task(model, data, Q[-1])
    end_err = 1e3 * float(np.linalg.norm(end[:3] - wp[-1, :3]))
    end_pitch = abs(math.degrees(end[3] - wp[-1, 3]))
    X = np.array([task(model, data, q)[:3] for q in Q])
    dev = _deviation_mm(X, np.asarray(wp, float)[:, :3][np.r_[True, np.linalg.norm(np.diff(wp[:, :3], axis=0), axis=1) > 1e-12]])
    reasons = []
    if end_err > prm.tol_pos * 1e3 or end_pitch > prm.tol_pitch_deg:
        reasons.append(f"end point not reached (position error {end_err:.3f} mm, pitch error {end_pitch:.3f} deg)")
    if np.any(Q < model.lowerPositionLimit - 1e-9) or np.any(Q > model.upperPositionLimit + 1e-9):
        reasons.append("joint position limit exceeded")
    if not within:
        reasons.append(f"joint velocity/acceleration limits still exceeded at scale {scale:.3f} (ratio_v {rv:.2f}, ratio_a {ra:.2f})")
    return TrackResult(t, Q, V, A, float(t[-1]), dev, end_err, end_pitch, scale, bool(scale < 1.0 - 1e-9 or not within),
                       not reasons, "; ".join(reasons) if reasons else "ok", it)
