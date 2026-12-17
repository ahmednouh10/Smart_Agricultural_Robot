"""Re-measure a petiole that the close-up already measured (axis, thickness) in a fresh depth frame: the alignment check (step 6, 2026-12-16).
One robust cylinder fit over all points at once, with the thickness held near the known one: a leaflet that touches the stalk cannot make the cylinder
grow over it. Then a second fit on the points near the found surface only. It refuses when much around the stalk is not explained by it.
Against the slice-wise circle fit used before: true error 0.29 -> 0.09 mm (median, simulated depth). The limits are CANDIDATE until the real D405 is
tested."""
import numpy as np
from scipy.optimize import least_squares

TUBE = 0.006          # m, points farther than this from the known axis are not looked at
D_R = 0.0003          # m, allowed change of the radius against the close-up
MAX_UNEXPLAINED = 0.20


def _fit(W, d0, u, v, rb, stages):
    med = np.median(W, axis=0)
    best = None

    def res_mm(x):
        s = W @ d0
        return (np.hypot(W @ u - x[0] - x[2] * s, W @ v - x[1] - x[3] * s) - x[4]) * 1e3
    for w in np.radians([0, 90, 180, 270]):              # one side of the stalk is visible: which side the axis lies on is not known
        x = np.array([med @ u + 0.002 * np.cos(w), med @ v + 0.002 * np.sin(w), 0, 0, 0.5 * (rb[0] + rb[1])])
        x[:2] = np.clip(x[:2], -0.019, 0.019)
        for loss, scale in stages:
            z = least_squares(res_mm, x, loss=loss, f_scale=scale, x_scale=[1e-3, 1e-3, 0.02, 0.02, 1e-3], max_nfev=60,
                              bounds=([-0.02, -0.02, -0.5, -0.5, rb[0]], [0.02, 0.02, 0.5, 0.5, rb[1]]))
            x = z.x
        if best is None or z.cost < best[0] - 1e-9:
            best = z.cost, x
    return best[1]


def refit_known(cloud, p0, d0, r0, lo=0.012, hi=0.075, min_pts=60, span=0.025, n_max=600):
    """p0 on the axis at the stem, d0 away from the stem, r0 the radius, all from the close-up.
    Returns dict(p0, d, r, n, rms, unexplained) or None when this frame does not show the stalk clearly."""
    P, p0, d0 = np.asarray(cloud, float), np.asarray(p0, float), np.asarray(d0, float) / np.linalg.norm(d0)
    if len(P) < min_pts:
        return None
    rel = P - p0
    t = rel @ d0
    Q = P[(t >= lo) & (t <= hi) & (np.linalg.norm(rel - np.outer(t, d0), axis=1) <= TUBE)]
    if len(Q) < min_pts:
        return None
    u = np.cross(d0, [0, 0, 1.0] if abs(d0[2]) < 0.9 else [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(d0, u)
    o, rb = p0 + 0.5 * (lo + hi) * d0, (max(0.0012, r0 - D_R), max(0.0012, r0 - D_R) + 2 * D_R)

    def thin(S):
        return (S if len(S) <= n_max else S[np.linspace(0, len(S) - 1, n_max).astype(int)]) - o

    def axis(x):
        d = d0 + x[2] * u + x[3] * v
        return o + x[0] * u + x[1] * v, d / np.linalg.norm(d)

    def height(x):                                       # distance of every point from the cylinder axis
        p, d = axis(x)
        w = Q - p
        return np.linalg.norm(w - np.outer(w @ d, d), axis=1)
    x = _fit(thin(Q), d0, u, v, rb, (("soft_l1", 0.25), ("cauchy", 0.15)))
    near = np.abs(height(x) - x[4]) <= 0.0012
    if near.sum() < min_pts:
        return None
    x = _fit(thin(Q[near]), d0, u, v, rb, (("soft_l1", 0.2),))
    h = height(x)
    on = np.abs(h - x[4]) < 0.0007
    unexplained = float(np.mean(~on[h < TUBE])) if (h < TUBE).any() else 1.0
    p, d = axis(x)
    if on.sum() < min_pts or np.ptp(((Q - p) @ d)[on]) < span or unexplained > MAX_UNEXPLAINED:
        return None
    return dict(p0=p, d=d, r=float(x[4]), n=int(on.sum()), rms=float(np.sqrt(np.mean((h[on] - x[4]) ** 2))), unexplained=unexplained)
