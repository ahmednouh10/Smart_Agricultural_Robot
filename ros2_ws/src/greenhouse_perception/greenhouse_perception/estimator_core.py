"""From leaflet-base points to the petiole cut point of a whole leaf (design note section 7). Pure numpy, no ROS.

All points are in base_footprint (x, y horizontal, z up). A compound tomato leaf: its leaflets sit on the rachis, which runs from
the main stem (a near-vertical cylinder, here assumed exactly vertical) outwards and droops. The cut point is on the petiole,
CUT_DIST from the stem axis (the generator's manifest convention, config cut_distance 0.06 m).
"""
from dataclasses import dataclass, field

import numpy as np

CUT_DIST = 0.06            # m from the stem axis along the petiole
LINK_DIST = 0.06           # m: leaflet bases closer than this belong to the same leaf (single linkage)
STEM_R_PRIOR = 0.005       # m, stem radius prior (design: 3.5-6.5 mm) for the visible-surface -> axis correction
MIN_LEAFLETS = 2           # Q1: at least this many detected leaflets
HEALTHY = "Healthy"


# ------------------------------------------------------------------------------------------------------ grouping
def group_leaflets(points, link=LINK_DIST):
    """Single-linkage clusters of the leaflet-base points: lists of indices. Two points are linked if closer than `link`."""
    P = np.asarray(points, float).reshape(-1, 3); n = len(P); lab = -np.ones(n, int); k = 0
    D = np.linalg.norm(P[:, None] - P[None], axis=-1)
    for i in range(n):
        if lab[i] >= 0: continue
        stack = [i]; lab[i] = k
        while stack:
            a = stack.pop()
            for b in np.nonzero((D[a] <= link) & (lab < 0))[0]:
                lab[b] = k; stack.append(b)
        k += 1
    return [list(np.nonzero(lab == c)[0]) for c in range(k)]


# ------------------------------------------------------------------------------------------------------ decision (Q1)
def leaf_decision(class_names, scores, conf=0.25, min_leaflets=MIN_LEAFLETS, healthy=HEALTHY):
    """Rule Q1 (student, 2026-12-04): a leaf is NOT HEALTHY if at least `min_leaflets` leaflets are detected and MORE THAN HALF of the
    detected leaflets have a disease class (anything but Healthy) with score >= conf. Returns (not_healthy, n_detected, n_diseased)."""
    det = [(c, s) for c, s in zip(class_names, scores) if s >= conf]
    n = len(det); nd = sum(1 for c, _ in det if c != healthy)
    return (n >= min_leaflets and 2 * nd > n), n, nd


# ------------------------------------------------------------------------------------------------------ main stem
def find_stems(cloud, max_stems=4, r_in=0.012, min_span=0.06, min_points=25, iters=400, seed=0):
    """Near-vertical thin cylinders (the main stem) in a point cloud (N, 3). A stem collapses to a small blob when the points are
    projected on the horizontal plane while spanning a large height; leaf points spread out. Deterministic RANSAC over the horizontal
    centre. Returns [dict(xy (visible-surface centre), n, z_lo, z_hi)] best first."""
    P = np.asarray(cloud, float).reshape(-1, 3); rng = np.random.default_rng(seed); out = []; alive = np.ones(len(P), bool)
    for _ in range(max_stems):
        idx = np.nonzero(alive)[0]
        if len(idx) < min_points: break
        best = None
        for i in rng.choice(idx, size=min(iters, len(idx)), replace=False):
            d = np.linalg.norm(P[idx, :2] - P[i, :2], axis=1); inl = idx[d <= r_in]
            if len(inl) < min_points: continue
            span = np.ptp(np.percentile(P[inl, 2], [5, 95]))
            if span < min_span: continue
            if best is None or len(inl) > len(best): best = inl
        if best is None: break
        for _ in range(2):                                                 # refine the centre
            c = P[best, :2].mean(0); d = np.linalg.norm(P[idx, :2] - c, axis=1); best = idx[d <= r_in]
        c = P[best, :2].mean(0)
        out.append(dict(xy=c, n=int(len(best)), z_lo=float(P[best, 2].min()), z_hi=float(P[best, 2].max())))
        alive[idx[np.linalg.norm(P[idx, :2] - c, axis=1) <= 2 * r_in]] = False
    return out


def stem_axis(stem_xy, camera_xy, r=STEM_R_PRIOR):
    """The visible front arc of a cylinder has its mean 2/pi * r in front of the axis (towards the camera): move the centre back."""
    v = np.asarray(stem_xy, float) - np.asarray(camera_xy, float); n = np.linalg.norm(v)
    return np.asarray(stem_xy, float) + (v / n if n > 0 else 0) * (2 / np.pi) * r


# ------------------------------------------------------------------------------------------------------ rachis and cut point
def fit_rachis(points, stem_xy):
    """Rachis of one leaf from its leaflet bases (n >= 2) and the stem axis (x, y). Parameter s = horizontal distance along the leaf's
    azimuth, pointing away from the stem. z(s): line (n < 4) or quadratic (n >= 4). Returns dict or None."""
    P = np.asarray(points, float).reshape(-1, 3); n = len(P)
    if n < 2: return None
    c = P[:, :2].mean(0); U, S, Vt = np.linalg.svd(P[:, :2] - c, full_matrices=False); d = Vt[0]
    if S[0] < 1e-4: return None                                            # all bases above each other: no azimuth
    stem = np.asarray(stem_xy, float)
    if (stem - c) @ d > 0: d = -d                                          # the stem lies behind the leaflets
    s = (P[:, :2] - stem) @ d                                              # distance along the azimuth measured from the stem axis
    off = float(np.linalg.norm((P[:, :2] - stem) - np.outer(s, d), axis=1).max())    # leaflets' offset from the line through the stem
    deg = 2 if n >= 4 else 1
    coef = np.polyfit(s, P[:, 2], deg)                                     # z(s), highest power first
    resid = float(np.sqrt(np.mean((np.polyval(coef, s) - P[:, 2]) ** 2)))
    return dict(d=d, stem=stem, s=s, coef=coef, deg=deg, offset=off, resid=resid, s_min=float(s.min()), s_max=float(s.max()))


def cut_point(fit, cut_dist=CUT_DIST, step=0.0005):
    """Point on the petiole `cut_dist` from the stem axis, measured along the fitted curve (3-D arc length), and the unit tangent there.
    The curve starts at the stem axis (s = 0, z = z(0)) and runs along the leaf azimuth."""
    d, stem, coef = fit["d"], fit["stem"], fit["coef"]; dcoef = np.polyder(coef)
    s, L, z0 = 0.0, 0.0, float(np.polyval(coef, 0.0))
    while L < cut_dist and s < 1.0:
        dz = float(np.polyval(dcoef, s + step / 2)); L += step * np.sqrt(1 + dz * dz); s += step
    z = float(np.polyval(coef, s)); dz = float(np.polyval(dcoef, s)); t = np.array([d[0], d[1], dz]); t /= np.linalg.norm(t)
    return np.array([stem[0] + s * d[0], stem[1] + s * d[1], z]), t, np.array([stem[0], stem[1], z0])


@dataclass
class LeafEstimate:
    leaflet_idx: list
    not_healthy: bool
    n_detected: int
    n_diseased: int
    cut: np.ndarray = None           # cut point (base_footprint)
    tangent: np.ndarray = None       # unit petiole direction at the cut point
    junction: np.ndarray = None      # where the rachis meets the stem axis
    stem_xy: np.ndarray = None
    stem_points: int = 0
    reason: str = ""                 # why there is no cut point / what was found
    confidence: float = 0.0
    reachable: bool = None
    rachis_resid: float = float("nan")
    extra: dict = field(default_factory=dict)


def choose_stem(points, stems, camera_xy, max_gap=0.20, min_gap=0.015, max_offset=0.03):
    """Pick the stem candidate that sits behind the cluster along its azimuth: small offset from the rachis line, and 1.5-20 cm
    horizontally from the nearest leaflet base. Returns (axis xy, fit, stem dict) or None."""
    best = None
    for st in stems:
        axis = stem_axis(st["xy"], camera_xy); fit = fit_rachis(points, axis)
        if fit is None or fit["offset"] > max_offset: continue
        gap = fit["s_min"]                                                  # horizontal distance stem -> nearest leaflet base
        if not (min_gap <= gap <= max_gap): continue
        score = fit["offset"] + 0.1 * gap - 1e-4 * st["n"]
        if best is None or score < best[0]: best = (score, axis, fit, st)
    return None if best is None else best[1:]


def estimate_leaf(points, class_names, scores, stems, camera_xy, conf=0.25, cut_dist=CUT_DIST, reach=None, to_base_link=None):
    """Whole pipeline for ONE grouped leaf. points (n,3) base_footprint; class_names/scores per leaflet; stems from find_stems.
    reach: object with reachable(p_base_link); to_base_link: function base_footprint point -> base_link point."""
    nh, n, nd = leaf_decision(class_names, scores, conf)
    est = LeafEstimate(list(range(len(points))), nh, n, nd)
    if n < MIN_LEAFLETS: est.reason = "not enough evidence (1 leaflet)"; return est
    if not nh: est.reason = "healthy by rule Q1"; return est
    ch = choose_stem(points, stems, camera_xy)
    if ch is None: est.reason = "main stem not found"; return est
    axis, fit, st = ch
    cut, t, junction = cut_point(fit, cut_dist)
    est.cut, est.tangent, est.junction, est.stem_xy, est.stem_points = cut, t, junction, axis, st["n"]
    est.rachis_resid = fit["resid"]
    extrap = fit["s_min"] - 0.0                                            # extrapolation from the nearest leaflet base to the stem
    est.confidence = float(np.mean([s for s, c in zip(scores, class_names) if c != HEALTHY] or [0.0]) * min(1.0, st["n"] / 60.0)
                           * (1.0 if extrap <= 0.08 else 0.7))
    est.extra = dict(rachis_degree=fit["deg"], stem_offset=fit["offset"], extrapolation=extrap)
    if reach is not None:
        p = to_base_link(cut) if to_base_link is not None else cut
        est.reachable = bool(reach.reachable(p))
        if not est.reachable: est.reason = "cut point unreachable"
    return est
