"""Petiole finder of the camera mission (step 6, 2026-12-16). Replaces "the line with the most points", which picked leaf blades: a petiole is
THIN (3-7 mm), ISOLATED (little around it within 9 mm), STRAIGHT (cylinder residual <= 0.35 mm) and STARTS AT THE STEM.
Input is only the depth cloud and a stem position measured from depth. The limits come from simulated depth: CANDIDATE until the real D405 is tested."""
import numpy as np

from .optionb_core import PETIOLE_D, fit_cylinder, fit_stem


def steady_stem(P, xy, z, r_ok=(0.003, 0.008), max_shift=0.010, half=0.08):
    """Stem axis near a stem position already measured from the wide views; the vertical line there when the fit of this view is not believable."""
    xy = np.asarray(xy, float)[:2]
    s = fit_stem(P, xy, (z - half, z + half), search=0.02)
    if s is not None and r_ok[0] <= s["r"] <= r_ok[1] and np.hypot(*(s["xy_at"](z) - xy)) <= max_shift and abs(s["d"][2]) > 0.95:
        return dict(s, fitted=True)
    return dict(p0=np.array([xy[0], xy[1], z]), d=np.array([0, 0, 1.0]), r=0.0055, n=0, rms=float("nan"), diameter_ok=False, fitted=False, xy_at=lambda q: xy)


def tall_stem(P, xy, z, reach=0.035, half=0.06, min_h=0.064, max_n=5000, r_ok=(0.0038, 0.0085), min_on=180, voxel=None):
    """The main stem in a close-up cloud, near the place the scan gave but at this height: the thick, nearly vertical cylinder that fills the most height.
    None when less than min_h of it is seen (short pieces gave errors of 8 to 11 mm). Same dict as steady_stem. Leaf stalks are thinner than r_ok;
    4.5 mm as the lower limit threw the right stem away at 4.4 mm (mission real_c14). min_on: wrong stems rested on 60 to 180 points, right ones on about 200 to 1000
    (22 close-ups of real_c13 and c14, 4 noise draws each, simulation).
    voxel (m): keep one point per cube near the stem instead of max_n random ones of the whole cloud. Then min_on counts visible stem surface; with the random thinning a
    close camera (120 000 points, mostly leaves) left 70 points on a stem that was fitted to 0.3 mm, and it was thrown away (real_c11, real_c13)."""
    P = np.asarray(P, float)
    P = P[np.abs(P[:, 2] - z) <= half]
    if voxel:
        P = P[np.hypot(*(P[:, :2] - np.asarray(xy, float)[:2]).T) <= reach + 0.025]
        P = P[np.unique(np.floor(P / voxel).astype(np.int64), axis=0, return_index=True)[1]]
    elif len(P) > max_n:
        P = P[np.random.default_rng(0).permutation(len(P))[:max_n]]
    best = None
    for dx in (-0.025, -0.0125, 0.0, 0.0125, 0.025):                     # along the row: that is where a lean goes unnoticed
        f = fit_stem(P, np.asarray(xy, float)[:2] + (dx, 0.0), (z - half, z + half), search=0.012) if len(P) else None
        if f is None or not r_ok[0] <= f["r"] <= r_ok[1] or abs(f["d"][2]) < 0.9 or np.hypot(*(np.asarray(f["xy_at"](z)) - np.asarray(xy, float)[:2])) > reach:
            continue
        e = np.abs(np.linalg.norm(np.cross(P - f["p0"], f["d"]), axis=1) - f["r"])
        on = e < 0.0015
        h = 0.004 * len(np.unique((P[on, 2] * 250).astype(int)))
        score = (round(h / 0.012), int((e < 0.0007).sum()))             # the tallest; of equally tall ones the one that fits more points closely
        if h >= min_h and on.sum() >= min_on and (best is None or score > best[0]):
            best = (score, dict(f, fitted=True, height=h))
    return None if best is None else best[1]


def find_petioles(P, stem, zr, n_pairs=6000, seed=0, lo=0.012, hi=0.065, tube=0.0035, shell=0.009, keep=8, gap=0.010, rms_max=0.00035, min_n=25,
                  min_fill=0.5, d_ok=PETIOLE_D, tries=1):
    """Petioles that leave the stem at a height inside zr, best first: dict(p0 (on the axis at the stem), d (away from the stem), r, n, rms, fill, iso, score).
    score = part of the first 12-65 mm that has points (fill) x share of the points around the line that lie on it (iso).
    tries: repeat with a new random sample while nothing is found (a miss is random, a find was always the right petiole: 48 of 48 in the study)."""
    for k in range(max(1, tries)):
        out = _find(P, stem, zr, n_pairs, seed + k, lo, hi, tube, shell, keep, gap, rms_max, min_n, min_fill, d_ok)
        if out:
            return out
    return []


def _find(P, stem, zr, n_pairs, seed, lo, hi, tube, shell, keep, gap, rms_max, min_n, min_fill, d_ok):
    P = np.asarray(P, float)
    sp, sd = stem["p0"], stem["d"]
    h = np.hypot(*(P[:, :2] - stem["xy_at"](0.5 * (zr[0] + zr[1]))).T)
    Q = P[(h > 0.010) & (h < 0.085) & (P[:, 2] > zr[0] - 0.05) & (P[:, 2] < zr[1] + 0.05)]
    n = len(Q)
    if n < min_n:
        return []
    rng = np.random.default_rng(seed)
    # 1. lines through two nearby points that pass the stem axis within `gap`
    i, j = rng.integers(0, n, n_pairs * 12), rng.integers(0, n, n_pairs * 12)
    d = Q[j] - Q[i]
    ln = np.linalg.norm(d, axis=1)
    ok = (ln > 0.012) & (ln < 0.055)
    i, d = i[ok], d[ok] / ln[ok][:, None]
    c = np.cross(d, sd)
    w = Q[i] - sp
    dist = np.abs(np.einsum("ij,ij->i", w, c)) / (np.linalg.norm(c, axis=1) + 1e-9)
    b = d @ sd
    t = -(np.einsum("ij,ij->i", w, d) - (w @ sd) * b) / np.maximum(1 - b * b, 1e-6)
    J = Q[i] + t[:, None] * d                                                          # point of the line nearest to the stem axis
    s = np.sign(np.einsum("ij,ij->i", Q[i] - J, d))
    s[s == 0] = 1
    d = d * s[:, None]
    ok = (dist < gap) & (np.abs(d[:, 2]) < np.sin(np.radians(45))) & (J[:, 2] > zr[0]) & (J[:, 2] < zr[1])
    J, d = J[ok][:n_pairs], d[ok][:n_pairs]
    if not len(d):
        return []
    # 2. score them: all on a few points, the best of them on more
    perm = rng.permutation(n)
    keep1 = np.argsort(-_score(Q[perm[:600]], J, d, lo, hi, tube, shell, 1)[:, 0], kind="stable")[:1200]
    J, d = J[keep1], d[keep1]
    o = _score(Q[perm[:3000]], J, d, lo, hi, tube, shell, 1 if n < 2500 else 2)
    res = []
    for k in np.argsort(-o[:, 0])[:800]:
        if o[k, 1] < min_fill or any(_angle(d[k], x["d0"]) < 12 and np.linalg.norm(J[k] - x["J0"]) < 0.012 for x in res):
            continue
        res.append(dict(d0=d[k], J0=J[k], fill=float(o[k, 1]), iso=float(o[k, 2]), score=float(o[k, 0])))
        if len(res) >= 2 * keep:
            break
    # 3. cylinder fit with all points; only believable petioles stay
    fin = []
    for x in res:
        dd, pp, r = x["d0"], x["J0"], None
        for it in range(4):
            rel = Q - pp
            tt = rel @ dd
            m = (tt >= lo) & (tt <= hi) & (np.linalg.norm(rel - np.outer(tt, dd), axis=1) <= (0.0045 if it < 2 else 0.0035))
            if m.sum() < min_n:
                r = None
                break
            if it < 2:                                                                 # cheap line fit first
                p2 = Q[m].mean(0)
                d2, r = np.linalg.svd(Q[m] - p2, full_matrices=False)[2][0], 0.0
            elif it == 2 and not _petiole_like(Q[m], dd, pp, rng):                     # most candidates are junk: no careful fit for them
                r = None
                break
            else:                                                                      # first careful pass on at most 250 points, the last on all
                S = Q[m]
                p2, d2, r, rms = fit_cylinder(S if it > 2 or len(S) <= 250 else S[rng.choice(len(S), 250, replace=False)], dd, 0.0025)
                if it == 2 and rms > 1.5 * rms_max:
                    r = None
                    break
            d2 = d2 * np.sign(d2 @ dd)
            pp, dd = p2 + ((x["J0"] - p2) @ d2) * d2, d2
        if r is None or not d_ok[0] <= 2 * r <= d_ok[1] or rms > rms_max:
            continue
        if any(_angle(dd, y["d"]) < 8 and np.linalg.norm(np.cross(pp + 0.045 * dd - y["p0"], y["d"])) < 0.004 for y in fin):
            continue
        x.update(p0=pp, d=dd, r=float(r), rms=float(rms), n=int(m.sum()), diameter_ok=True)
        fin.append(x)
    return fin[:keep]


def _petiole_like(S, d, p, rng, r_ok=(0.0008, 0.0050), rms_ok=0.0006, n_max=400, iters=12):
    """Fast screen: robust least-squares cylinder (axis shift, axis tilt, radius); False when the points are clearly not a thin cylinder."""
    if len(S) > n_max:
        S = S[rng.choice(len(S), n_max, replace=False)]
    u = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(d, u)
    rel = S - p
    t, x, y = rel @ d, rel @ u, rel @ v
    tm = t.mean()
    t = t - tm
    best = np.inf, 0.0
    for a0 in np.linspace(0, 2 * np.pi, 4, endpoint=False):                             # the axis lies behind the visible half: try four sides
        q = np.array([x.mean() + 0.0016 * np.cos(a0), y.mean() + 0.0016 * np.sin(a0), 0.0, 0.0, 0.0025])
        for _ in range(iters):
            dx, dy = x - q[0] - q[2] * t, y - q[1] - q[3] * t
            rr = np.hypot(dx, dy) + 1e-9
            e = rr - q[4]
            w = 1.0 / np.maximum(1.0, np.abs(e) / 0.0004)
            A = np.column_stack([-dx / rr, -dy / rr, -dx / rr * t, -dy / rr * t, -np.ones_like(t)])
            H = (A * w[:, None]).T @ A + np.diag([1e-3, 1e-3, 1e-9, 1e-9, 1e-3])
            q = q - np.linalg.solve(H, (A * w[:, None]).T @ e)
        e = np.abs(np.hypot(x - q[0] - q[2] * t, y - q[1] - q[3] * t) - q[4])
        m = float(np.median(e)) * 1.48
        if m < best[0]:
            best = m, abs(float(q[4]))
    return best[0] <= rms_ok and r_ok[0] <= best[1] <= r_ok[1]


def _score(sub, J, d, lo, hi, tube, shell, need, nb=10):
    """per line: (fill * iso, fill, iso)"""
    o, e = [], np.linspace(lo, hi, nb + 1)
    for a in range(0, len(d), 200):
        rel = sub[None] - J[a:a + 200, None]
        tt = np.einsum("kni,ki->kn", rel, d[a:a + 200])
        rr = np.sqrt(np.maximum(np.einsum("kni,kni->kn", rel, rel) - tt ** 2, 0))
        al = (tt >= lo) & (tt <= hi)
        inn, sh = al & (rr <= tube), al & (rr > tube) & (rr <= shell)
        fill = (np.stack([(inn & (tt >= e[k]) & (tt < e[k + 1])).sum(1) for k in range(nb)], 1) >= need).mean(1)
        iso = inn.sum(1) / np.maximum(inn.sum(1) + sh.sum(1), 1)
        o.append(np.column_stack([fill * iso, fill, iso]))
    return np.vstack(o)


def petiole_of_leaf(centre, petioles, max_angle_deg=28.0, min_along=0.06, max_along=0.28, above=0.02):
    """The petiole a detected leaf hangs on: the leaf centre lies outwards along the petiole and not clearly above its line (leaves droop)."""
    best, ba = None, max_angle_deg
    for x in petioles:
        v = np.asarray(centre, float) - x["p0"]
        u = float(v @ x["d"])
        if not min_along <= u <= max_along or v[2] - u * x["d"][2] > above:
            continue
        a = _angle(v / np.linalg.norm(v), x["d"])
        if a < ba:
            best, ba = x, a
    return best


def same_petiole(track_p0, track_d, petioles, at=0.045, max_dist=0.030, max_angle_deg=40.0):
    """The petiole that continues an earlier estimate (axis point at the stem + direction), or None."""
    d0 = np.asarray(track_d, float) / np.linalg.norm(track_d)
    q0 = np.asarray(track_p0, float) + at * d0
    c = [(float(np.linalg.norm(x["p0"] + at * x["d"] - q0)), x) for x in petioles if _angle(d0, x["d"]) <= max_angle_deg]
    c = [y for y in c if y[0] <= max_dist]
    return min(c, key=lambda y: y[0])[1] if c else None


def _angle(a, b):
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))
