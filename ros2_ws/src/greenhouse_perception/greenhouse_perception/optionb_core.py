"""Option B (design note section 15): the model decides WHICH leaf, depth geometry decides WHERE. Pure numpy/scipy, no ROS.

  leaf_candidates()   disease detections lifted to 3-D (robust box depth), grouped by 3-D proximity, rule Q4
  fit_stem()          near-vertical cylinder (stem) in a depth cloud: RANSAC strip + geometric circle fit in the horizontal plane
  fit_petiole()       thin cylinder (petiole) from the stem towards the candidate: RANSAC line + circle fit perpendicular to the axis
  cut_from_axes()     cut point = 6 cm from the stem axis along the petiole axis
  closeup_candidates() camera poses (position + view direction) 0.10-0.15 m from the coarse cut point, roughly perpendicular to the petiole
All coordinates in one right-handed frame with z up (world or base_footprint)."""
import numpy as np
from scipy.optimize import least_squares

from .estimator_core import group_leaflets

CUT_DIST = 0.06
Q4_CONF = 0.25
STEM_D = (0.006, 0.014)       # accepted stem diameter [m] (design 7-13 mm, brief 8-13 mm; taper and node bulges)
PETIOLE_D = (0.003, 0.007)    # accepted petiole diameter [m]
HEALTHY = "Healthy"


# ------------------------------------------------------------------------------------------------ leaf candidates (Q4)
def box_depth(depth, box, centre_frac=0.6, near_pct=30, band=(0.02, 0.08)):
    """Robust depth [m] of the LEAF pixels of a box: central part of the box, valid pixels; the nearest surface (30th percentile) and everything
    within [-2 cm, +8 cm] of it is 'leaf', its median is returned (background and far foliage are ignored). None if no valid depth."""
    h, w = depth.shape; x1, y1, x2, y2 = box; cx, cy = (x1 + x2) / 2, (y1 + y2) / 2; hw, hh = (x2 - x1) * centre_frac / 2, (y2 - y1) * centre_frac / 2
    d = depth[max(int(cy - hh), 0):int(cy + hh) + 1, max(int(cx - hw), 0):int(cx + hw) + 1]; v = d[np.isfinite(d)]
    if v.size < 5: return None
    z0 = np.percentile(v, near_pct); leaf = v[(v >= z0 - band[0]) & (v <= z0 + band[1])]
    return float(np.median(leaf)) if leaf.size else None


def leaf_candidates(dets, depth, intr, T_cam, link=0.06, conf=Q4_CONF):
    """dets: objects with .cls_name .score .box. Lifts every detection (centre of the box, robust depth) into the frame of T_cam (4x4 optical -> frame),
    groups them by 3-D proximity (single linkage, `link`) and applies rule Q4: a candidate is NOT HEALTHY if at least one detection of the group is a
    disease class with score >= conf AND the score-weighted majority of the group's detections are disease classes. Returns list of dicts."""
    items = []
    for d in dets:
        if d.score < conf: continue
        z = box_depth(depth, d.box)
        if z is None: continue
        u, v = (d.box[0] + d.box[2]) / 2, (d.box[1] + d.box[3]) / 2
        items.append((d, T_cam[:3, :3] @ intr.unproject(u, v, z) + T_cam[:3, 3], z))
    if not items: return []
    P = np.array([p for _, p, _ in items]); out = []
    for idx in group_leaflets(P, link):
        g = [items[i] for i in idx]; dis = sum(d.score for d, _, _ in g if d.cls_name != HEALTHY); hea = sum(d.score for d, _, _ in g if d.cls_name == HEALTHY)
        w = np.array([d.score for d, _, _ in g]); c = (np.array([p for _, p, _ in g]) * w[:, None]).sum(0) / w.sum()
        out.append(dict(idx=idx, centre=c, not_healthy=bool(dis > 0 and dis > hea), disease_score=float(dis), healthy_score=float(hea),
                        classes=[d.cls_name for d, _, _ in g], scores=[float(d.score) for d, _, _ in g], boxes=[list(d.box) for d, _, _ in g]))
    return out


# ------------------------------------------------------------------------------------------------ cylinders
def fit_circle(xy, r_prior=None, w_prior=0.2):
    """Geometric circle fit (centre, radius) of 2-D points (may be a half arc); weak radius prior stabilises half arcs."""
    xy = np.asarray(xy, float); a = np.c_[2 * xy, np.ones(len(xy))]; b = (xy ** 2).sum(1)
    sol = np.linalg.lstsq(a, b, rcond=None)[0]; c0 = sol[:2]; r0 = float(np.sqrt(max(sol[2] + c0 @ c0, 1e-12)))
    if r_prior is not None: r0 = float(np.clip(r0, 0.4 * r_prior, 2.5 * r_prior))

    def res(p):
        r = np.hypot(*(xy - p[:2]).T) - p[2]
        return np.append(r, w_prior * (p[2] - r_prior) * 1.0) if r_prior is not None else r
    s = least_squares(res, np.r_[c0, r0]); return s.x[:2], float(s.x[2])


def _basis(d):
    d = d / np.linalg.norm(d); a = np.array([0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([1.0, 0, 0]); u = np.cross(d, a); u /= np.linalg.norm(u); return u, np.cross(d, u)


def ransac_circle(xy, r_range, tol=0.0008, iters=300, seed=0):
    """Circle through 3 random points with radius in r_range, most inliers (|dist - r| <= tol). Returns boolean inlier mask or None."""
    rng = np.random.default_rng(seed); n = len(xy); best = None
    if n < 8: return None
    for _ in range(iters):
        i = rng.choice(n, 3, replace=False); A = np.c_[2 * xy[i], np.ones(3)]; bb = (xy[i] ** 2).sum(1)
        try: sol = np.linalg.solve(A, bb)
        except np.linalg.LinAlgError: continue
        c = sol[:2]; r2 = sol[2] + c @ c
        if r2 <= 0: continue
        r = np.sqrt(r2)
        if not (r_range[0] <= r <= r_range[1]): continue
        inl = np.abs(np.hypot(*(xy - c).T) - r) <= tol
        if best is None or inl.sum() > best.sum(): best = inl
    return best


def fit_cylinder(P, d0, r_prior, iters=3, slab=0.01):
    """Cylinder (axis point, unit direction, radius, rms) from surface points P (may contain outliers), initial direction d0: project on the plane
    perpendicular to the axis, RANSAC circle + geometric refit on the inliers, direction from the line through slab circle centres, repeated."""
    P = np.asarray(P, float); d = np.asarray(d0, float) / np.linalg.norm(d0); c = P.mean(0); rr = (0.5 * r_prior, 2.2 * r_prior)
    for _ in range(iters):
        u, v = _basis(d); t = (P - c) @ d; xy = np.c_[(P - c) @ u, (P - c) @ v]
        inl = ransac_circle(xy, rr)
        if inl is None or inl.sum() < 8: inl = np.ones(len(xy), bool)
        cen, r = fit_circle(xy[inl], r_prior); inl = np.abs(np.hypot(*(xy - cen).T) - r) <= max(0.0008, 0.2 * r)
        ts = np.arange(t[inl].min(), t[inl].max() + slab, slab); cs = []
        for t0 in ts:
            m = inl & (t >= t0) & (t < t0 + slab)
            if m.sum() >= 12: cs.append((t0 + slab / 2, *fit_circle(xy[m], r)[0]))
        if len(cs) >= 3:
            cs = np.array(cs); A = np.c_[cs[:, 0], np.ones(len(cs))]
            su = np.linalg.lstsq(A, cs[:, 1], rcond=None)[0]; sv = np.linalg.lstsq(A, cs[:, 2], rcond=None)[0]
            d = d + su[0] * u + sv[0] * v; d /= np.linalg.norm(d)
    u, v = _basis(d); xy = np.c_[(P - c) @ u, (P - c) @ v]; inl = ransac_circle(xy, rr)
    if inl is None or inl.sum() < 8: inl = np.ones(len(xy), bool)
    cen, r = fit_circle(xy[inl], r_prior); inl = np.abs(np.hypot(*(xy - cen).T) - r) <= max(0.0008, 0.2 * r)
    cen, r = fit_circle(xy[inl], r_prior)
    p0 = c + cen[0] * u + cen[1] * v
    rms = float(np.sqrt(np.mean((np.hypot(*(xy[inl] - cen).T) - r) ** 2)))
    return p0, d, float(r), rms


def fit_stem(cloud, hint_xy, z_range, radius=0.0055, search=0.05, r_in=0.012, min_points=60):
    """Stem near hint_xy: vertical strip RANSAC-free grid search (densest xy cell within `search` of the hint with a tall z span), then a cylinder fit
    of the strip points inside z_range. Returns dict(xy, r, d, n, diameter_ok) or None. Axis returned as the point at the mean height and the direction."""
    P = np.asarray(cloud, float); z0, z1 = z_range
    m = (np.hypot(P[:, 0] - hint_xy[0], P[:, 1] - hint_xy[1]) <= search) & (P[:, 2] >= z0) & (P[:, 2] <= z1); Q = P[m]
    if len(Q) < min_points: return None
    best = None; rng = np.random.default_rng(0)
    for i in rng.choice(len(Q), size=min(400, len(Q)), replace=False):            # strip = points within r_in (horizontal) of a candidate centre
        inl = np.hypot(*(Q[:, :2] - Q[i, :2]).T) <= r_in
        if inl.sum() >= min_points and np.ptp(Q[inl, 2]) >= 0.4 * (z1 - z0) and (best is None or inl.sum() > best.sum()): best = inl
    if best is None: return None
    S = Q[np.hypot(*(Q[:, :2] - Q[best, :2].mean(0)).T) <= r_in * 1.3]
    p0, d, r, rms = fit_cylinder(S, np.array([0, 0, 1.0]), radius)
    if d[2] < 0: d = -d
    return dict(p0=p0, d=d, r=r, n=int(len(S)), rms=rms, diameter_ok=bool(STEM_D[0] <= 2 * r <= STEM_D[1]), xy_at=lambda z: p0[:2] + d[:2] * ((z - p0[2]) / d[2]))


def fit_petiole(cloud, stem, centre, z_hint=None, region=0.025, max_len=0.10, inlier=0.0035, seed=0, r_prior=0.0025):
    """Thin cylinder from the stem surface towards the candidate centre. Region: points within `region` (3-D distance, but along the horizontal
    direction stem->candidate between the stem surface and max_len) of the horizontal stem->candidate line, in front of / near the stem height.
    RANSAC over lines through point pairs (inlier distance <= `inlier`, extent >= 3.5 cm, elevation < 45 deg, heading within 45 deg of the hint)
    then cylinder fit. Returns dict(p0, d (pointing away from the stem), r, n, rms, diameter_ok) or None."""
    P = np.asarray(cloud, float); sxy = stem["xy_at"](z_hint if z_hint is not None else centre[2]); h = np.asarray(centre[:2]) - sxy; hl = np.linalg.norm(h)
    if hl < 0.02: return None
    h = h / hl; rel = P[:, :2] - sxy; s = rel @ h; lat = np.abs(rel @ np.array([-h[1], h[0]]))
    zc = z_hint if z_hint is not None else centre[2]
    m = (s >= stem["r"] + 0.002) & (s <= max_len) & (lat <= region) & (np.abs(P[:, 2] - zc) <= 0.06)
    Q = P[m]
    if len(Q) < 40: return None
    rng = np.random.default_rng(seed); best = None; n = len(Q)
    for _ in range(600):
        i, j = rng.choice(n, 2, replace=False); d = Q[j] - Q[i]; L = np.linalg.norm(d)
        if L < 0.02: continue
        d /= L; dh = d[:2] @ h
        if dh < 0:                                                      # orient away from the stem
            d = -d; dh = -dh
        if abs(d[2]) > np.sin(np.radians(45)): continue
        if np.degrees(np.arccos(np.clip(d[:2] @ h / max(np.linalg.norm(d[:2]), 1e-9), -1, 1))) > 45: continue
        dist = np.linalg.norm(np.cross(Q - Q[i], d), axis=1); inl = dist <= inlier
        if inl.sum() < 25: continue
        t = (Q[inl] - Q[i]) @ d
        if np.ptp(t) < 0.035: continue
        if best is None or inl.sum() > best[0].sum(): best = (inl, d)
    if best is None: return None
    inl, d = best
    for _ in range(2):                                                 # grow the inlier set around the refined cylinder, then refit
        p0, d, r, rms = fit_cylinder(Q[inl], d, r_prior)
        dist = np.linalg.norm(np.cross(Q - p0, d), axis=1); inl = np.abs(dist - r) <= max(0.0015, 0.5 * r)
        if inl.sum() < 25: return None
    p0, d, r, rms = fit_cylinder(Q[inl], d, r_prior)
    if np.degrees(np.arccos(np.clip(d[:2] @ h / max(np.linalg.norm(d[:2]), 1e-9), -1, 1))) > 60: return None
    return dict(p0=p0, d=d, r=r, n=int(inl.sum()), rms=rms, diameter_ok=bool(PETIOLE_D[0] <= 2 * r <= PETIOLE_D[1]))


def refit_local(cloud, p0, d0, r_prior=0.0025, lo=0.012, hi=0.075, tube=0.006, min_pts=60):
    """Local re-fit of a petiole whose axis (point p0 on the axis near the junction, direction d0 away from the stem) is already known: only the
    points inside a `tube` around that axis between `lo` and `hi` metres along it are used (no neighbouring leaflets or stems can be picked up).
    Returns dict(p0, d, r, n, rms) or None."""
    P = np.asarray(cloud, float); d0 = np.asarray(d0, float) / np.linalg.norm(d0); rel = P - np.asarray(p0, float); t = rel @ d0; rad = np.linalg.norm(rel - np.outer(t, d0), axis=1)
    Q = P[(t >= lo) & (t <= hi) & (rad <= tube)]
    if len(Q) < min_pts: return None
    p, d, r, rms = fit_cylinder(Q, d0, r_prior)
    rel = P - p; tt = rel @ d; rad = np.linalg.norm(rel - np.outer(tt, d), axis=1); t = (P - np.asarray(p0, float)) @ d                 # t along the new axis from the junction point
    inl = (t >= lo) & (t <= hi) & (np.abs(rad - r) <= max(0.0015, 0.5 * r))
    if inl.sum() < min_pts: return None
    if np.ptp(t[inl]) < 0.025: return None
    return dict(p0=p, d=d, r=r, n=int(inl.sum()), rms=rms)


def cut_from_axes(stem, pet, dist=CUT_DIST):
    """Junction = point of the petiole axis whose horizontal distance to the stem axis is smallest; cut = junction + dist * d (d away from the stem).
    Returns (cut, junction, d)."""
    z = pet["p0"][2]; sxy = stem["xy_at"](z); d = pet["d"]; dxy = d[:2]
    t = ((sxy - pet["p0"][:2]) @ dxy) / max(dxy @ dxy, 1e-12); J = pet["p0"] + t * d
    return J + dist * d, J, d


# ------------------------------------------------------------------------------------------------ close-up planning (geometry only)
def closeup_candidates(cut, d_pet, standoffs=(0.12, 0.10, 0.15), azimuth_offsets_deg=(90, -90, 120, -120, 60, -60), elevations_deg=(20, 40)):
    """Camera positions and view directions around the coarse cut point, ROUGHLY PERPENDICULAR to the petiole axis (horizontal azimuth = petiole
    azimuth +- offset, looking slightly down). Planned from the coarse estimate only (no ground truth). Yields dict(pos, view_dir, standoff, offset_deg, elev_deg)."""
    az0 = np.arctan2(d_pet[1], d_pet[0])
    for so in standoffs:
        for off in azimuth_offsets_deg:
            for el in elevations_deg:
                a = az0 + np.radians(off); e = np.radians(el)
                v = np.array([np.cos(a) * np.cos(e), np.sin(a) * np.cos(e), -np.sin(e)])
                yield dict(pos=np.asarray(cut) - so * v, view_dir=v, standoff=so, offset_deg=off, elev_deg=el, perp_deg=float(np.degrees(np.arccos(abs(v @ d_pet)))))


# ------------------------------------------------------------------------------------------------ cut point rule (A4.3)
CLEARANCE_B8 = 0.026       # m, horizontal cut-to-stem-axis distance the jaws need (RULES.md B8 note, tools/perception_eval/jaw_stem_clearance.py)
CUT_WINDOW = (0.04, 0.05)  # m along the petiole from the junction. Design A4.3 says 3-5 cm; the lower bound is 4 cm because the physical petiole capsule
                           # (the only part the shear touches) starts 3.8 cm from the stem axis (physics unchanged)


def choose_cut_distance(cloud, stem, pet, cam_pos, window=CUT_WINDOW, clearance=CLEARANCE_B8, half=0.005, occ=0.002):
    """Clearest visible point of the petiole in `window` (m from the junction along the axis), horizontal distance to the stem axis >= clearance:
    most petiole-fit inlier depth points in a +-`half` window, and no occluder (cloud point off the cylinder lying within `occ` of the sight line and
    nearer to the camera). Returns dict(d, cut, junction, inliers, candidates) or None."""
    P = np.asarray(cloud, float); p0, d = pet["p0"], pet["d"]; cut0, J, _ = cut_from_axes(stem, pet, 0.0)
    rel = P - J; t = rel @ d; rad = np.linalg.norm(rel - np.outer(t, d), axis=1); on = rad <= pet["r"] + 0.0015
    horiz = max(np.hypot(*d[:2]), 1e-6); dmin = max(window[0], clearance / horiz)
    cam = np.asarray(cam_pos, float); best = None; cands = []
    for dd in np.arange(dmin, window[1] + 1e-9, 0.001):
        n = int(np.sum(on & (np.abs(t - dd) <= half))); c = J + dd * d
        v = c - cam; L = np.linalg.norm(v); u = v / L
        r2 = P - cam; s = r2 @ u; perp = np.linalg.norm(r2 - np.outer(s, u), axis=1)
        occluded = bool(np.any(~on & (perp <= occ) & (s < L - 0.003) & (s > 0.03)))
        cands.append((round(dd, 4), n, occluded))
        if occluded: continue
        if best is None or n > best[1] or (n == best[1] and abs(dd - 0.045) < abs(best[0] - 0.045)): best = (dd, n)
    if best is None: return None
    return dict(d=float(best[0]), cut=(J + best[0] * d), junction=J, inliers=int(best[1]), candidates=cands)
