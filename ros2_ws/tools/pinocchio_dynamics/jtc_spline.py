"""Resample a planned trajectory the way joint_trajectory_controller (spline interpolation) executes it.

Per segment [t_k, t_k+1] the JTC uses the highest-order polynomial both waypoints support:
quintic Hermite (positions + velocities + accelerations), cubic Hermite (positions + velocities) or linear (positions).
Output columns follow common.ARM; extra joints (e.g. the blades) are ignored.
"""
import numpy as np

import common as C


def _coeffs(p0, v0, a0, p1, v1, a1, T, level):
    """Polynomial coefficients (ascending powers, shape (6, n_joints)) of one segment of duration T."""
    c = np.zeros((6, len(p0)))
    c[0] = p0
    if level == 0:                                                     # linear
        c[1] = (p1 - p0) / T
    elif level == 1:                                                   # cubic Hermite
        c[1] = v0
        c[2] = (3 * (p1 - p0) - (2 * v0 + v1) * T) / T**2
        c[3] = (2 * (p0 - p1) + (v0 + v1) * T) / T**3
    else:                                                              # quintic Hermite
        c[1], c[2] = v0, a0 / 2
        c[3] = (20 * (p1 - p0) - (8 * v1 + 12 * v0) * T - (3 * a0 - a1) * T**2) / (2 * T**3)
        c[4] = (30 * (p0 - p1) + (14 * v1 + 16 * v0) * T + (3 * a0 - 2 * a1) * T**2) / (2 * T**4)
        c[5] = (12 * (p1 - p0) - 6 * (v1 + v0) * T - (a0 - a1) * T**2) / (2 * T**5)
    return c


def _arm(names, values):
    idx = {n: i for i, n in enumerate(names)}
    return np.array([values[idx[n]] for n in C.ARM], dtype=float)


def resample(joint_names, points, dt=1e-3):
    """(t, q, qd, qdd) in common.ARM order, every dt including both ends. Raises ValueError for a missing arm joint or < 2 points."""
    missing = [n for n in C.ARM if n not in joint_names]
    if missing:
        raise ValueError(f"trajectory lacks arm joints {missing}")
    if len(points) < 2:
        raise ValueError("trajectory needs at least 2 points")
    ts = np.array([float(p["t"]) for p in points])
    if np.any(np.diff(ts) <= 0):                                       # a zero-length segment would divide by zero (NaN samples)
        raise ValueError("trajectory times must strictly increase")
    P = np.array([_arm(joint_names, p["positions"]) for p in points])
    has_v = all(len(p["velocities"]) == len(joint_names) for p in points)
    has_a = has_v and all(len(p["accelerations"]) == len(joint_names) for p in points)
    V = np.array([_arm(joint_names, p["velocities"]) for p in points]) if has_v else np.zeros_like(P)
    A = np.array([_arm(joint_names, p["accelerations"]) for p in points]) if has_a else np.zeros_like(P)
    level = 2 if has_a else 1 if has_v else 0
    n = int(np.floor((ts[-1] - ts[0]) / dt + 1e-9))
    t = ts[0] + dt * np.arange(n)
    if t.size == 0 or t[-1] < ts[-1] - 1e-12:
        t = np.append(t, ts[-1])
    q, qd, qdd = (np.zeros((len(t), 4)) for _ in range(3))
    seg = np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 2)
    for k in np.unique(seg):
        T = ts[k + 1] - ts[k]
        c = _coeffs(P[k], V[k], A[k], P[k + 1], V[k + 1], A[k + 1], T, level)
        m = seg == k; s = (t[m] - ts[k])[:, None]
        q[m] = sum(c[i] * s**i for i in range(6))
        qd[m] = sum(i * c[i] * s**(i - 1) for i in range(1, 6))
        qdd[m] = sum(i * (i - 1) * c[i] * s**(i - 2) for i in range(2, 6))
    return t, q, qd, qdd


def points_from_msg(jt, t0=0.0):
    """trajectory_msgs/JointTrajectory -> list of point dicts for resample(), times shifted by t0."""
    return [dict(t=t0 + p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec, positions=list(p.positions),
                 velocities=list(p.velocities), accelerations=list(p.accelerations)) for p in jt.points]
