"""Cut point and blade direction from one depth image, without training (step 6; real_results/stalk_tracer/RULES.md).

The depth image is resampled into a strip that runs from near the joint toward the leaf (rows = distance along the stalk, columns = sideways, both in mm).
In every row the depth splits into runs: neighbouring points without a depth jump. The stalk is the best chain of narrow runs over the whole strip (dynamic
programming), so rows without depth (holes) are skipped instead of ending the trace. Several strip directions around the hint are tried; a chain that continues behind
the joint is the main stem and is dropped; the best remaining chain is kept. On the chain:
  * edge   = where the chain of narrow runs starts (before it the run is the wide main stem);
  * branch = the first place after the edge where the stalk's run widens sharply, or a second narrow run leaves it sideways.
Cut point = middle of edge and branch in 3D; blade normal = unit(branch - edge). When the stalk is followed clearly but no branch is seen, the cut point is
9 mm past the edge, the distance the student marked on real plants.

trace_vote() repeats this from 9 shifted starts and answers only when enough of them agree. Use that one on the robot.

Pure numpy, depth image coordinates. Depth in metres (0 = no value). K = (fx, fy, cx, cy) of the depth image.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class TracerConfig:
    ds: float = 1.0                 # mm between rows of the strip
    dy: float = 0.25                # mm between columns
    length: float = 36.0            # mm along the stalk
    back: float = 14.0              # mm before the seed: a chain that continues behind the joint is the main stem, not the stalk
    stem_s: float = -2.0            # mm: ... starting before this = the main stem
    half: float = 18.0              # mm to each side
    jump: float = 2.0               # mm: a larger depth step between neighbouring columns separates two runs
    speck: float = 1.0              # mm: missing depth up to this wide inside a run is bridged
    width: tuple = (2.5, 12.0)      # mm: plausible stalk widths
    start_s: float = 12.0           # mm: the chain must start before this
    start_y: float = 7.0            # mm: ... and within this of the seed line
    hole: float = 6.0               # mm: longest stretch without stalk runs
    slope: float = 0.6              # largest sideways move per mm along
    zslope: float = 1.0             # largest depth change per mm along
    fade: float = 20.0              # mm: rows further along count less (the cut is made close to the stem)
    fan: tuple = (-30, -20, -10, 0, 10, 20, 30)   # deg: directions tried around the hint
    k_slope: float = 1.5            # cost weights: sideways slope, width change, skipped rows
    k_width: float = 0.5
    k_hole: float = 0.5             # per mm skipped
    covered: float = 0.5            # weight of a row whose run has a nearer surface beside it (a groove, or a stalk half behind a leaf)
    side_mm: float = 1.5            # mm: how far beside the run to look
    min_len: float = 6.0            # mm of stalk needed for an answer
    branch_ratio: float = 1.5       # branch: run wider than this x the stalk width ...
    branch_len: float = 1.5         # ... over this many mm
    touch: float = 2.0              # mm: a second narrow run closer than this = a branch leaving
    touch_z: float = 4.0            # mm: ... at about the same depth
    min_gap: float = 8.0            # mm: a branch closer to the edge is not believed (the cut would be under 4 mm from the stem)
    default_cut: float = 9.0        # mm past the edge when no branch is seen: the middle of the student's own tape marks (recording 112735)
    clear: float = 12.0             # mm: ... allowed only if the stalk was followed this far
    vote_mm: float = 3.0            # vote: starts shifted by this much ...
    vote_deg: float = 12.0          # ... and turned by this much; an answer needs vote_share of them within agree_mm of their middle
    vote_share: float = 0.34
    max_dev: float = 35.0           # deg: an answer pointing further from the hint is refused (it would follow the main stem)
    agree_mm: float = 4.0
    min_depth: float = 0.07         # m: closer than the D405 can measure
    seed_search_px: int = 12


@dataclass
class TraceResult:
    ok: bool
    reason: str = ""
    edge_px: np.ndarray | None = None
    branch_px: np.ndarray | None = None
    edge_3d: np.ndarray | None = None
    branch_3d: np.ndarray | None = None
    cut_3d: np.ndarray | None = None
    direction: np.ndarray | None = None
    branch_seen: bool = False
    path: list = field(default_factory=list)       # (u, v, width_mm, depth_m) per chain row, for pictures and debugging


def lift(z, K, uv, r=3):
    """3D point (camera frame) of pixel uv from the median of the valid depths in a (2r+1)^2 window; None without depth."""
    fx, fy, cx, cy = K; u, v = int(round(uv[0])), int(round(uv[1]))
    if not (r <= u < z.shape[1] - r and r <= v < z.shape[0] - r):
        return None
    w = z[v - r:v + r + 1, u - r:u + r + 1]; w = w[w > 0]
    if not w.size:
        return None
    d = float(np.median(w)); return np.array([(uv[0] - cx) * d / fx, (uv[1] - cy) * d / fy, d])


@dataclass
class _Run:
    row: int; s: float; y: float; w: float; z: float; lo: float; hi: float; g: float = 1.0      # mm; z = median depth; g = weight of the row


def _strip(z, K, o, d, z0, cfg):
    """Depth (mm) on the strip from pixel o along unit direction d; px per mm at depth z0. Returns (strip, s, y, pixel-of(s, y))."""
    ppm = K[0] * 1e-3 / z0; n = np.array([-d[1], d[0]]); s = np.arange(-cfg.back, cfg.length, cfg.ds); y = np.arange(-cfg.half, cfg.half + 1e-6, cfg.dy)
    px = lambda s_, y_: o + ppm * (s_ * d + y_ * n)
    q = o + ppm * (s[:, None, None] * d + y[None, :, None] * n); u, v = np.rint(q[..., 0]).astype(int), np.rint(q[..., 1]).astype(int)
    ok = (u >= 0) & (u < z.shape[1]) & (v >= 0) & (v < z.shape[0]); Z = np.zeros(u.shape); Z[ok] = z[v[ok], u[ok]] * 1e3
    return Z, s, y, px


def _rows(Z, s, y, z0, cfg):
    """Runs of every row: neighbouring valid columns without a depth jump."""
    out = []
    for k in range(len(s)):
        iv = np.flatnonzero(Z[k] > 0); R = []
        if iv.size:
            zz = Z[k][iv]; cut = np.flatnonzero((np.diff(iv) * cfg.dy > cfg.speck) | (np.abs(np.diff(zz)) > cfg.jump)) + 1
            for a in np.split(np.arange(iv.size), cut):
                lo, hi = y[iv[a[0]]], y[iv[a[-1]]]; zm = float(np.median(zz[a])); f = zm / (1e3 * z0)
                m = int(cfg.side_mm / cfg.dy); i0, i1 = iv[a[0]], iv[a[-1]]; b0, b1 = Z[k][max(0, i0 - m):i0], Z[k][i1 + 1:i1 + 1 + m]
                near = any(np.any((b > 0) & (b < q - cfg.jump)) for b, q in ((b0, zz[a[0]]), (b1, zz[a[-1]])))
                R.append(_Run(k, s[k], 0.5 * (lo + hi), (hi - lo + cfg.dy) * f, zm, lo, hi, cfg.covered if near else 1.0))
        out.append(R)
    return out


def _chain(rows, cfg, z0):
    """Best chain of narrow runs (list of runs, score): one point per stalk run, minus costs for sideways slope, width change and skipped rows."""
    nodes = [r for R in rows for r in R if cfg.width[0] <= r.w <= cfg.width[1]]; n = len(nodes)
    if not n:
        return [], -math.inf
    row, ss, y, w, z = (np.array([getattr(r, a) for r in nodes], float) for a in ("row", "s", "y", "w", "z")); lw = np.log(w); hole = int(cfg.hole / cfg.ds)
    gain = np.array([r.g for r in nodes]) * cfg.ds / 0.5 * np.exp(-np.abs(ss) / cfg.fade); start = np.where((ss <= cfg.start_s) & (np.abs(y) <= cfg.start_y), -np.abs(y) / cfg.start_y, -np.inf)
    best = np.full(n, -np.inf); prev = [None] * n; first = np.searchsorted(row, row - hole); last = np.searchsorted(row, row)
    for i in range(n):
        j = slice(first[i], last[i]); score = start[i]
        if last[i] > first[i]:
            ds = (row[i] - row[j]) * cfg.ds; dy = np.abs(y[i] - y[j])
            c = best[j] - cfg.k_slope * (dy / (ds + 0.5)) ** 2 - cfg.k_width * np.abs(lw[i] - lw[j]) - cfg.k_hole * (ds - cfg.ds)
            c = np.where((dy > 0.5 + cfg.slope * ds) | (np.abs(z[i] - z[j]) > 1.0 + cfg.zslope * ds), -np.inf, c); m = int(np.argmax(c))
            if c[m] > score:
                score = c[m]; prev[i] = first[i] + m
        best[i] = score + gain[i]
    top = int(np.argmax(best)) if np.isfinite(best).any() else None
    out = []; score_top = best[top] if top is not None else -math.inf
    while top is not None:
        out.append(nodes[top]); top = prev[top]
    return out[::-1], score_top


def _branch(rows, chain, ws, cfg):
    """First row after the edge where the stalk's run widens or a narrow run leaves it sideways; None if none is seen."""
    S = np.array([r.row for r in chain]); Y = np.array([r.y for r in chain]); Zc = np.array([r.z for r in chain]); hits = 0; s_e = chain[0].s; need = max(2, round(cfg.branch_len / cfg.ds))
    for k in range(chain[0].row, len(rows)):
        if k > S[-1] + 2 * need:
            return None
        if rows[k] and rows[k][0].s - s_e < cfg.min_gap or not rows[k]:
            continue
        yc, zc = np.interp(k, S, Y), np.interp(k, S, Zc); own = [r for r in rows[k] if r.lo - 1 <= yc <= r.hi + 1 and abs(r.z - zc) < cfg.touch_z + 2]
        if not own:
            hits = 0; continue
        o = min(own, key=lambda r: abs(r.y - yc))
        side = any(r is not o and min(abs(r.lo - o.hi), abs(o.lo - r.hi)) <= cfg.touch and abs(r.z - o.z) <= cfg.touch_z and r.w >= 0.3 * ws for r in rows[k])
        hits = hits + 1 if o.w > cfg.branch_ratio * ws or side else 0
        if hits >= need:
            return k - hits + 1, float(np.interp(k - hits + 1, S, Y)), float(np.interp(k - hits + 1, S, Zc))
    return None


def trace(z, K, seed_px, hint, cfg: TracerConfig | None = None) -> TraceResult:
    cfg = cfg or TracerConfig(); z = np.asarray(z, float); o = np.asarray(seed_px, float); d = np.asarray(hint, float); d = d / max(np.linalg.norm(d), 1e-9)
    s0 = next((q for q in (lift(z, K, o, r) for r in range(4, cfg.seed_search_px + 1, 2)) if q is not None), None)
    if s0 is None:
        return TraceResult(False, "no depth at the seed")
    z0 = s0[2]; h0 = d.copy()
    if z0 < cfg.min_depth:
        return TraceResult(False, "too close for the camera")
    chain, score = [], -math.inf; o0 = o; px = None
    for a_ in cfg.fan:                                            # strips fanned around the hint: the one along the stalk gives the best chain
        t = math.radians(a_); dt = np.array([h0[0] * math.cos(t) - h0[1] * math.sin(t), h0[0] * math.sin(t) + h0[1] * math.cos(t)])
        Zt, s_, y_, pxt = _strip(z, K, o0, dt, z0, cfg); rt = _rows(Zt, s_, y_, z0, cfg); ct, sc = _chain(rt, cfg, z0)
        if len(ct) * cfg.ds >= cfg.min_len and ct[0].s >= cfg.stem_s and sc > score:
            chain, score, rows, s, y, px = ct, sc, rt, s_, y_, pxt
    path = [(*px(r.s, r.y), r.w, r.z * 1e-3) for r in chain]
    if len(chain) * cfg.ds < cfg.min_len:
        return TraceResult(False, "lost the stalk", path=path)
    ws = float(np.median([r.w for r in chain[:round(10 / cfg.ds)]])); b = _branch(rows, chain, ws, cfg)
    to3 = lambda uv, zm: np.array([(uv[0] - K[2]) * zm * 1e-3 / K[0], (uv[1] - K[3]) * zm * 1e-3 / K[1], zm * 1e-3])
    e = chain[0]; E2 = px(e.s, e.y); E3 = to3(E2, float(np.median([r.z for r in chain[:3]])))
    if b is None:                                                 # branch hidden: cut at the student's distance if the stalk is clear that far
        if chain[-1].s - e.s < cfg.clear:
            return TraceResult(False, "no branch found (look again)", E2, None, E3, path=path)
        near = [r for r in chain if r.s - e.s <= cfg.clear]; P3 = np.array([to3(px(r.s, r.y), r.z) for r in near]); c = P3.mean(0); u = np.linalg.svd(P3 - c)[2][0]
        u = u if u @ (P3[-1] - P3[0]) > 0 else -u; return TraceResult(True, "branch not seen", E2, None, E3, None, E3 + 1e-3 * cfg.default_cut * u, u, False, path)
    B2 = px(s[b[0]], b[1]); B3 = to3(B2, b[2]); gap = float(np.linalg.norm(B3 - E3))
    return TraceResult(True, "", E2, B2, E3, B3, 0.5 * (E3 + B3), (B3 - E3) / gap, True, path)


def trace_vote(z, K, seed_px, hint, cfg: TracerConfig | None = None) -> TraceResult:
    """trace() from 9 slightly different starts. The answer closest to the middle of the agreeing ones is returned; without agreement: look again."""
    cfg = cfg or TracerConfig(); z = np.asarray(z, float); o = np.asarray(seed_px, float); h = np.asarray(hint, float); h = h / max(np.linalg.norm(h), 1e-9)
    s0 = next((q for q in (lift(z, K, o, r) for r in range(4, cfg.seed_search_px + 1, 2)) if q is not None), None)
    if s0 is None:
        return TraceResult(False, "no depth at the seed")
    n = np.array([-h[1], h[0]]); R = []; ppm = K[0] * 1e-3 / s0[2]
    for i, (a, b) in enumerate((a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)):
        t = math.radians(cfg.vote_deg * ((i * 2) % 3 - 1)); ht = np.array([h[0] * math.cos(t) - h[1] * math.sin(t), h[0] * math.sin(t) + h[1] * math.cos(t)])
        R.append(trace(z, K, o + ppm * cfg.vote_mm * (a * h + b * n), ht, cfg))
    def off_hint(r):
        q = np.array([p[:2] for p in r.path]); m = min(len(q), round(cfg.clear / cfg.ds)); v = q[m - 1] - q[0]; return math.degrees(math.acos(max(-1.0, min(1.0, float(v @ h) / max(float(np.linalg.norm(v)), 1e-9)))))
    R = [TraceResult(False, "points away from the leaf", path=r.path) if r.ok and off_hint(r) > cfg.max_dev else r for r in R]
    A = [r for r in R if r.ok]
    if len(A) >= cfg.vote_share * len(R):
        C = np.array([r.cut_3d for r in A]); D = np.linalg.norm(C[:, None] - C[None], axis=2); near = D <= 1e-3 * cfg.agree_mm; k = int(np.argmax(near.sum(1)))
        if near[k].sum() >= cfg.vote_share * len(R):
            G = [A[j] for j in np.flatnonzero(near[k])]; m = np.median([r.cut_3d for r in G], axis=0); return min(G, key=lambda r: float(np.linalg.norm(r.cut_3d - m)))
        return TraceResult(False, "answers disagree (look again)", path=A[k].path)
    bad = [r for r in R if not r.ok]; why = [r.reason for r in bad]; top = max(set(why), key=why.count); return next(r for r in bad if r.reason == top)
