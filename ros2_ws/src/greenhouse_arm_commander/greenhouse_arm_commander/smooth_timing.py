"""Smooth re-timing of a joint trajectory (roadmap step 5, docs/rnd/2026-12-16/STEP5_MOTION_DESIGN.md). numpy only.

The planner's waypoints give the PATH; its timing is thrown away, because it switches the acceleration between waypoints that are 0.1 s
apart and the controller's spline then overshoots the limits. Here:
  1. path: C2 cubic spline q(s) through the waypoints (s = chord length in units of the acceleration limits);
  2. fastest s(t) inside the joint speed and acceleration limits (backward pass = controllable set, forward pass = greedy; the method of
     TOPP-RA, Pham & Pham 2018);
  3. moving average of width `window` over time. An average never exceeds the limits of what it averages, the end points stay exact, the
     jerk is at most 2 a_max / window, and a vibration of frequency k / window is not excited. It costs `window` seconds.
Speed and acceleration of the result are exact differences, not numerical derivatives."""
import numpy as np


def _spline(x, Y):
    """second derivatives M of the C2 spline through (x, Y), zero curvature at both ends (natural)"""
    n = len(x); M = np.zeros_like(Y)
    if n < 3: return M
    h = np.diff(x); d = np.diff(Y, axis=0) / h[:, None]; A = np.zeros((n - 2, n - 2)); i = np.arange(n - 2)
    A[i, i] = 2 * (h[:-1] + h[1:]); A[i[:-1], i[:-1] + 1] = h[1:-1]; A[i[:-1] + 1, i[:-1]] = h[1:-1]
    M[1:-1] = np.linalg.solve(A, 6 * np.diff(d, axis=0)); return M


def _eval(x, Y, M, s):
    k = np.clip(np.searchsorted(x, s, side="right") - 1, 0, len(x) - 2); h = (x[k + 1] - x[k])[:, None]
    a, b = (x[k + 1] - s)[:, None] / h, (s - x[k])[:, None] / h
    q = a * Y[k] + b * Y[k + 1] + ((a**3 - a) * M[k] + (b**3 - b) * M[k + 1]) * h * h / 6
    dq = (Y[k + 1] - Y[k]) / h + (-(3 * a * a - 1) * M[k] + (3 * b * b - 1) * M[k + 1]) * h / 6
    return q, dq, a * M[k] + b * M[k + 1]


def fastest(x, Y, vmax, amax, n_grid=400):
    """(s grid, sdot^2 on the grid) of the time-optimal motion along the spline, at rest at both ends"""
    M = _spline(x, Y); g = np.linspace(0.0, x[-1], n_grid + 1); d = g[1]
    _, q1, q2 = _eval(x, Y, M, g); eps = 1e-9; a1 = np.where(np.abs(q1) < eps, eps, np.abs(q1))
    with np.errstate(divide="ignore"):
        xv = np.min(np.where(np.abs(q1) < eps, np.inf, (vmax / a1) ** 2), axis=1)
        xc = np.min(np.where((np.abs(q1) < eps) & (np.abs(q2) > eps), amax / np.maximum(np.abs(q2), eps), np.inf), axis=1)
    c = -q2 * np.sign(q1) / a1; c = np.where(np.abs(q1) < eps, 0.0, c); r = np.where(np.abs(q1) < eps, 1e12, amax / a1)   # sddot in [c x - r, c x + r]
    dc = c[:, :, None] - c[:, None, :]; rr = r[:, :, None] + r[:, None, :]
    xp = np.min(np.where(dc > 1e-12, rr / np.maximum(dc, 1e-12), np.inf), axis=(1, 2)); cap = np.minimum(np.minimum(xv, xc), xp)
    b = np.zeros(n_grid + 1); k = 1.0 / (2 * d); cl, rl = c.tolist(), r.tolist()
    for i in range(n_grid - 1, -1, -1):
        m = cap[i]
        for ci, ri in zip(cl[i], rl[i]):
            if ci + k > 1e-12: m = min(m, (b[i + 1] * k + ri) / (ci + k))
            if ci + k < -1e-12: m = min(m, -ri / (ci + k))
        b[i] = max(m, 0.0)
    z = np.zeros(n_grid + 1)
    for i in range(n_grid):
        u = min(ci * z[i] + ri for ci, ri in zip(cl[i], rl[i])); z[i + 1] = max(0.0, min(b[i + 1], z[i] + 2 * d * u))
    return M, g, z


def thin(Q, scale, n_max=25):
    """indices of at most n_max waypoints, evenly spread along the path, ends kept: closely spaced waypoints carry small wiggles that a
    spline turns into acceleration. A planner path with fewer waypoints is left alone."""
    if len(Q) <= n_max: return np.arange(len(Q))
    x = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0) / scale, axis=1))]
    return np.unique(np.r_[0, np.searchsorted(x, np.linspace(0, x[-1], n_max)[1:-1]), len(Q) - 1])


MAX_START_SHIFT = np.array([0.002, 0.01, 0.01, 0.03])      # m / rad: command and measurement further apart than this are not "the same place"


def start_at(tr, q_ref):
    """The path moved so that it starts at the controller's last reference instead of the measured pose; the shift fades out linearly along
    the path, the end stays. A controller that jumps from one to the other (one encoder step, the servo error) makes the ESP32 fall behind
    at the start of a move that has no spare acceleration to catch up. Unchanged when the two are too far apart."""
    Q = np.asarray(tr["Q"], float); d = np.asarray(q_ref, float) - Q[0]
    if len(Q) < 2 or not np.all(np.isfinite(d)) or np.any(np.abs(d) > MAX_START_SHIFT[:len(d)]): return tr
    x = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    return tr if x[-1] <= 0 else dict(tr, Q=Q + d * (1.0 - x / x[-1])[:, None])


def retime(tr, vmax, amax, window=0.10, dt=0.02, fine=0.001):
    """tr: dict T, Q, V, A (numpy). Returns a new dict at rest at both ends, sampled every dt. The last step stretches the time axis (>= 1)
    so that speed and acceleration are inside the limits on the 1 ms grid and the duration is a whole number of dt."""
    Q = np.asarray(tr["Q"], float); vmax, amax = np.asarray(vmax, float), np.asarray(amax, float)
    keep = [0]
    for i in range(1, len(Q)):
        if np.abs((Q[i] - Q[keep[-1]]) / amax).max() > 1e-5: keep.append(i)
    if len(keep) < 2: return dict(T=np.array([0.0]), Q=Q[:1], V=0 * Q[:1], A=0 * Q[:1])
    Y = Q[keep]; Y[-1] = Q[-1]; Y = Y[thin(Y, amax)]; x = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Y, axis=0) / amax, axis=1))]
    M, g, z = fastest(x, Y, vmax, amax); w = np.sqrt(z); d = g[1]
    tg = np.r_[0.0, np.cumsum(2 * d / np.maximum(w[:-1] + w[1:], 1e-9))]; T0 = tg[-1]; n = int(np.ceil(T0 / fine)); m = max(1, int(round(window / fine)))
    t = np.arange(n + 1) * fine; i = np.clip(np.searchsorted(tg, t, side="right") - 1, 0, len(g) - 2); u = (z[i + 1] - z[i]) / (2 * d); e = np.clip(t - tg[i], 0, None)
    s = np.clip(g[i] + w[i] * e + 0.5 * u * e * e, 0, x[-1]); sd = np.maximum(w[i] + u * e, 0.0); s[t >= T0] = x[-1]; sd[t >= T0] = 0.0
    q, dq, _ = _eval(x, Y, M, s); v = dq * sd[:, None]; v[0] = 0.0; v[-1] = 0.0; q[-1] = Y[-1]
    q = np.r_[np.repeat(q[:1], m, 0), q, np.repeat(q[-1:], m, 0)]; v = np.r_[0 * v[:1].repeat(m, 0), v, 0 * v[:1].repeat(m, 0)]        # rest before and after
    C = np.r_[np.zeros((1, q.shape[1])), np.cumsum(0.5 * (q[1:] + q[:-1]), 0)]; qs = (C[m:] - C[:-m]) / m; vs = (q[m:] - q[:-m]) / (m * fine); as_ = (v[m:] - v[:-m]) / (m * fine)
    g_ = max(1.0, (np.abs(vs) / vmax).max(), np.sqrt((np.abs(as_) / amax).max())); Tn = (len(qs) - 1) * fine; N = max(1, int(np.ceil(Tn * g_ / dt - 1e-9))); g_ = N * dt / Tn
    tf, to = np.arange(len(qs)) * fine * g_, np.arange(N + 1) * dt; at = lambda y: np.stack([np.interp(to, tf, y[:, j]) for j in range(y.shape[1])], 1)
    out = dict(T=to, Q=at(qs), V=at(vs) / g_, A=at(as_) / g_**2); out["Q"][0], out["Q"][-1] = Q[0], Q[-1]; out["V"][[0, -1]] = 0.0; out["A"][[0, -1]] = 0.0
    return out
