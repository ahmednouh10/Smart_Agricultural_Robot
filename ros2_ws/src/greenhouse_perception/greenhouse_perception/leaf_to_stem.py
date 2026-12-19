"""Cut point by walking from the leaf back to the main stem (design 2026-12-19, docs/superpowers/specs/2026-12-19-trace-from-the-leaf-design.md).

The scan knows the stalk 15 to 45 mm from the stem to 1 to 6 mm, but the joint on a leaning stem only to 15 mm. So the walk starts on that piece and goes inward, with the
strips and runs of stalk_tracer (unchanged). It ends where the thin run meets something wider that continues up and down: the main stem. No stored stem position is used;
without a stem at the end there is no answer. Between the stem and the first side branch lies the cut point, as in stalk_tracer.

Camera frame, metres; K = (fx, fy, cx, cy)."""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from .stalk_tracer import TraceResult, TracerConfig, _branch, _chain, _rows, _Run, _strip


@dataclass
class LeafTraceConfig:
    strip: TracerConfig = field(default_factory=lambda: TracerConfig(back=6.0, half=22.0, start_s=8.0, start_y=10.0, fade=200.0))
    starts: tuple = (0.25, 0.5, 0.8)    # where on the piece (0 = stem end) the walk starts ...
    turns: tuple = (-15.0, 0.0, 15.0)   # ... and how far its direction is turned (deg): 9 walks
    beyond: float = 28.0                # mm the strip goes on past the stem end of the piece
    depth_tol: float = 10.0             # mm: the stalk lies within this of the stored depth ...
    depth_grow: float = 0.5             # ... plus this per mm beyond the piece
    min_side: float = 0.35              # share of the piece seen from the side; less = the camera looks along the stalk
    stem_width: tuple = (7.0, 18.0)     # mm
    stem_ratio: float = 1.3             # the stem is this much wider than the stalk
    reach: float = 6.0                  # mm past the end of the walk in which the stem must begin
    levels: tuple = (8.0, 12.0, 16.0, 20.0, 24.0)      # mm above and below: the stem must be there too ...
    min_levels: int = 4                 # ... at this many of them in all, and on both sides
    share: float = 0.34                 # walks that must agree
    agree_mm: float = 4.0


@dataclass
class StemTrace(TraceResult):
    stem_px: np.ndarray | None = None
    stem_r: float = 0.0
    stem_axis: tuple | None = None      # (point, unit direction) in the camera frame


def _px(K, p):
    return np.array([K[0] * p[0] / p[2] + K[2], K[1] * p[1] / p[2] + K[3]])


def _to3(K, uv, z):
    return np.array([(uv[0] - K[2]) * z / K[0], (uv[1] - K[3]) * z / K[1], z])


def _profile(z, K, o, n, z0, cfg):
    """Runs (mm, along n) of one line of pixels through o."""
    c = replace(cfg.strip, back=0.0, length=1.0, half=20.0)
    Z, s, y, px = _strip(z, K, o, np.array([n[1], -n[0]]), z0, c)
    return _rows(Z[:1], s[:1], y, z0, c)[0], px


def _stem_here(z, K, p, up2, cfg):
    """Is the surface point p (3D) on something stem-like along the picture direction up2? (levels found, radius, axis point, axis direction) or None."""
    n = np.array([-up2[1], up2[0]])
    ppm = K[0] * 1e-3 / p[2]
    o0 = _px(K, p)
    R, hit = [], [0, 0]
    for k, sign in enumerate((1.0, -1.0)):
        shift, z0 = 0.0, 1e3 * p[2]
        for h in cfg.levels:
            runs, px = _profile(z, K, o0 + ppm * (sign * h * up2 + shift * n), n, p[2], cfg)
            ok = [r for r in runs if cfg.stem_width[0] <= r.w <= cfg.stem_width[1] and abs(r.y) <= 6.0 and abs(r.z - z0) <= 6.0]
            if not ok:
                continue
            r = min(ok, key=lambda r: abs(r.y))
            shift, z0 = shift + r.y, r.z
            R.append((sign * h, r.w, _to3(K, px(0.0, r.y), 1e-3 * r.z)))
            hit[k] += 1
    if min(hit) < 1 or sum(hit) < cfg.min_levels:
        return None
    rad = 0.5e-3 * float(np.median([r[1] for r in R]))
    P = np.array([q + rad * q / np.linalg.norm(q) for _, _, q in R])
    c = np.median(P, axis=0) if len(P) < 3 else P.mean(0)
    u = np.linalg.svd(P - P.mean(0))[2][0]
    return sum(hit), rad, c, u


def _find_stem(z, K, p, up_cam, stalk2, cfg):
    if up_cam is not None:
        a = _px(K, p)
        b = _px(K, p + 0.01 * np.asarray(up_cam, float))
        v = b - a
        if np.linalg.norm(v) < 0.2 * K[0] * 0.01 / p[2]:
            return None                                                   # the camera looks along the stem
        base, fan = v / np.linalg.norm(v), (-15.0, 0.0, 15.0)
    else:
        base, fan = np.array([-stalk2[1], stalk2[0]]), (-60.0, -45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0)
    best = None
    for t in fan:
        c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
        f = _stem_here(z, K, p, np.array([c * base[0] - s * base[1], s * base[0] + c * base[1]]), cfg)
        if f is not None and (best is None or (f[0], -f[1]) > (best[0], -best[1])):
            best = f
    return best


def _off_axis(P, c, u):
    v = np.atleast_2d(P) - c
    return np.linalg.norm(v - (v @ u)[:, None] * u, axis=1)


def _walk(z, K, start, d2, left, zline, up_cam, cfg) -> StemTrace:
    """One walk: from pixel start along the unit picture direction d2 (toward the stem); left = mm of the piece still ahead; zline(s) = expected depth (mm) at s mm."""
    c = replace(cfg.strip, length=left + cfg.beyond)
    z0 = 1e-3 * zline(0.0)
    Z, s, y, px = _strip(z, K, start, d2, z0, c)
    rows = _rows(Z, s, y, z0, c)
    near = [[r for r in R if r.w > c.width[1] or abs(r.z - zline(r.s)) <= cfg.depth_tol + cfg.depth_grow * max(0.0, r.s - left)] for R in rows]
    chain, _ = _chain(near, c, z0)
    if len(chain) * c.ds < c.min_len:
        return StemTrace(False, "no stalk at the stored piece")
    path = [(*px(r.s, r.y), r.w, 1e-3 * r.z) for r in chain]
    ws = float(np.median([r.w for r in chain]))
    stem = None
    for end in range(len(chain) - 1, max(-1, len(chain) - 1 - int(8 / c.ds)), -1):          # the walk may run a little into the stem's shade: step back
        e = chain[end]
        for R in rows[e.row + 1:e.row + 1 + int(cfg.reach / c.ds)]:
            wide = [r for r in R if r.w >= cfg.stem_ratio * ws and r.lo - 2 <= e.y <= r.hi + 2 and abs(r.z - e.z) <= 12.0]
            if not wide:
                continue
            r = min(wide, key=lambda r: abs(r.y - e.y))
            q = _to3(K, px(r.s + 3.0, e.y), 1e-3 * r.z)
            stem = _find_stem(z, K, q, up_cam, d2, cfg)
            if stem is not None:
                break
        if stem is not None:
            break
    if stem is None:
        return StemTrace(False, "the walk does not end at a main stem", path=path)
    _, rad, ax, u = stem
    P = np.array([_to3(K, q[:2], q[3]) for q in path])
    P = P + 0.5e-3 * ws * P / np.linalg.norm(P, axis=1)[:, None]                              # on the stalk's axis
    out = np.flatnonzero(_off_axis(P, ax, u) >= rad)
    if not len(out):
        return StemTrace(False, "the walk stays on the main stem", path=path)
    k = int(out[-1])                                                                          # the last point outside the stem = the stem's surface
    keep = chain[:k + 1][::-1]
    n = len(rows)
    flip = lambda r: _Run(n - 1 - r.row, keep[0].s - r.s, r.y, r.w, r.z, r.lo, r.hi, r.g)      # noqa: E731   the same strip, counted from the stem outward
    out_rows, out_chain = [[flip(r) for r in R] for R in near[::-1]], [flip(r) for r in keep]
    w0 = float(np.median([r.w for r in out_chain[:max(1, round(10 / c.ds))]]))
    b = _branch(out_rows, out_chain, w0, c) if len(out_chain) > 1 else None
    E2, E3 = px(keep[0].s, keep[0].y), P[k]
    res = dict(edge_px=E2, edge_3d=E3, path=path[:k + 1][::-1], stem_px=_px(K, ax), stem_r=rad, stem_axis=(ax, u))
    if b is None:
        if out_chain[-1].s < c.clear:
            return StemTrace(False, "no branch found (look again)", **res)
        m = [i for i in range(k + 1) if keep[0].s - chain[i].s <= c.clear]
        d = P[m[0]] - E3
        d /= np.linalg.norm(d)
        return StemTrace(True, "branch not seen", cut_3d=E3 + 1e-3 * c.default_cut * d, direction=d, branch_seen=False, **res)
    sb = keep[0].s - (b[0] - out_chain[0].row) * c.ds
    B2 = px(sb, b[1])
    B3 = _to3(K, B2, 1e-3 * b[2])
    B3 = B3 + 0.5e-3 * ws * B3 / np.linalg.norm(B3)
    gap = float(np.linalg.norm(B3 - E3))
    return StemTrace(True, "", branch_px=B2, branch_3d=B3, cut_3d=0.5 * (E3 + B3), direction=(B3 - E3) / gap, branch_seen=True, **res)


def trace_to_stem(z, K, piece_cam, up_cam=None, cfg: LeafTraceConfig | None = None) -> StemTrace:
    """piece_cam: the stored piece of the stalk (N x 3, camera frame, stem end first). up_cam: direction of the main stem, about; None = searched. Points are on the axes."""
    cfg = cfg or LeafTraceConfig()
    z = np.where(np.isfinite(z), z, 0.0)
    P = np.zeros((0, 3)) if piece_cam is None else np.atleast_2d(np.asarray(piece_cam, float))
    if len(P) < 3:
        return StemTrace(False, "no stored piece of the stalk")
    if P[:, 2].min() < cfg.strip.min_depth:
        return StemTrace(False, "too close for the camera")
    uv = np.array([_px(K, p) for p in P])
    a = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    flat = float(np.linalg.norm(uv[-1] - uv[0])) * float(np.median(P[:, 2])) / K[0]
    if flat < cfg.min_side * np.linalg.norm(P[-1] - P[0]):
        return StemTrace(False, "the camera looks along the stalk")
    d0 = (uv[0] - uv[-1]) / np.linalg.norm(uv[0] - uv[-1])
    R = []
    for f in cfg.starts:
        o = np.array([np.interp(f * a[-1], a, uv[:, i]) for i in range(2)])
        if not (0 <= o[0] < z.shape[1] and 0 <= o[1] < z.shape[0]):
            R += [StemTrace(False, "the stored piece is outside the picture")] * len(cfg.turns)
            continue
        zo = 1e3 * float(np.interp(f * a[-1], a, P[:, 2]))
        mm = lambda q: (q - o) @ d0 / (K[0] / zo)                         # noqa: E731   mm along the strip
        si = np.array([mm(q) for q in uv])
        order = np.argsort(si)
        slope = np.polyfit(si, 1e3 * P[:, 2], 1)[0] if np.ptp(si) > 3 else 0.0
        left = float(max(si.max(), 0.0))

        def zline(s, si=si[order], zz=1e3 * P[order, 2], slope=slope, left=left):
            return float(np.interp(s, si, zz)) + (slope * (s - left) if s > left else 0.0)
        for t in cfg.turns:
            c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
            R.append(_walk(z, K, o, np.array([c * d0[0] - s * d0[1], s * d0[0] + c * d0[1]]), left, zline, up_cam, cfg))
    A = [r for r in R if r.ok]
    if len(A) >= cfg.share * len(R):
        C = np.array([r.cut_3d for r in A])
        near = np.linalg.norm(C[:, None] - C[None], axis=2) <= 1e-3 * cfg.agree_mm
        k = int(np.argmax(near.sum(1)))
        if near[k].sum() >= cfg.share * len(R):
            m = np.median(C[near[k]], axis=0)
            return min((A[j] for j in np.flatnonzero(near[k])), key=lambda r: float(np.linalg.norm(r.cut_3d - m)))
        return StemTrace(False, "answers disagree (look again)", path=A[k].path)
    why = [r.reason for r in R if not r.ok]
    top = max(set(why), key=why.count)
    return next(r for r in R if not r.ok and r.reason == top)
