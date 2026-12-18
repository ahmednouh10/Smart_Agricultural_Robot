"""Cut point and blade direction from one depth image, without training (step 6; real_results/stalk_tracer/RULES.md).

The stalk is followed from near its joint with the main stem toward the leaf: at every step a cross-section perpendicular to the current direction is
sampled in the depth image, and the stalk is the run of pixels around the centre whose depth is close to the stalk's own depth. Along the trace:
  * edge   = where the cross-section stops being the (wide) main stem and becomes the (narrow) stalk;
  * branch = the first place after the edge where the run widens sharply or a second run touches it (a side branch leaves).
Cut point = middle of edge and branch in 3D; blade normal = unit(branch - edge).

Pure numpy / OpenCV, depth image coordinates. Depth in metres (0 = no value). K = (fx, fy, cx, cy) of the depth image.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class TracerConfig:
    step_px: float = 2.0            # step along the stalk
    half_len_px: int = 45           # half length of a cross-section
    depth_tol: float = 0.006        # m: a pixel belongs to the run if its depth is within this of the stalk's depth
    lost_steps: int = 6             # (unused since 2026-12-18 v3: holes are bridged by length, lost_m)
    lost_m: float = 0.015           # m: depth holes up to this long are bridged straight on (black tape, shadows); longer -> lost
    reacquire_tol: float = 0.012    # m: depth tolerance when the stalk is picked up again after a hole
    max_len_m: float = 0.07         # stop after this 3D length
    edge_ratio: float = 1.35        # edge: width falls below edge_ratio x the stalk width
    branch_ratio: float = 1.5       # branch: width above branch_ratio x the stalk width ...
    branch_steps: int = 2           # ... for this many steps (a branch leaving at an angle widens the section only briefly)
    touch_gap_px: int = 4           # a second run closer than this to the stalk run = a branch leaving
    dir_window: int = 8             # steps of centre line used for the direction
    min_gap_m: float = 0.005        # m: the branch search starts this far past the edge (closer is not plausible); shorter gaps are not believed
    straight_m: float = 0.012       # m: follow the hint straight for this long first (past the main stem, which would pull the centre line sideways)
    max_turn_deg: float = 4.0       # largest change of direction per step
    max_dev_deg: float = 45.0       # largest deviation from the hint
    seed_search_px: int = 12        # look this far around the seed for valid depth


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
    path: list = field(default_factory=list)       # (u, v, width_px, depth) per step, for pictures and debugging


def lift(z, K, uv, r=3):
    """3D point (camera frame) of pixel uv from the median of the valid depths in a (2r+1)^2 window; None without depth."""
    fx, fy, cx, cy = K; u, v = int(round(uv[0])), int(round(uv[1]))
    if not (r <= u < z.shape[1] - r and r <= v < z.shape[0] - r):
        return None
    w = z[v - r:v + r + 1, u - r:u + r + 1]; w = w[w > 0]
    if not w.size:
        return None
    d = float(np.median(w)); return np.array([(uv[0] - cx) * d / fx, (uv[1] - cy) * d / fy, d])


def _runs(prof, ok):
    """Contiguous runs of True in ok: list of (start, end) inclusive."""
    out, s = [], None
    for i, b in enumerate(ok):
        if b and s is None:
            s = i
        if not b and s is not None:
            out.append((s, i - 1)); s = None
    if s is not None:
        out.append((s, len(ok) - 1))
    return out


def cross_section(z, p, d, zr, cfg):
    """Runs of pixels at the stalk depth on the line through p perpendicular to d. Returns (runs as (lo, hi) offsets, depths)."""
    n = np.array([-d[1], d[0]]); off = np.arange(-cfg.half_len_px, cfg.half_len_px + 1)
    q = p[None, :] + off[:, None] * n[None, :]; u = np.rint(q[:, 0]).astype(int); v = np.rint(q[:, 1]).astype(int)
    inside = (u >= 0) & (u < z.shape[1]) & (v >= 0) & (v < z.shape[0]); zz = np.zeros(len(off))
    zz[inside] = z[v[inside], u[inside]]
    ok = (zz > 0) & (np.abs(zz - zr) < cfg.depth_tol)
    return [(off[a], off[b]) for a, b in _runs(zz, ok)], zz


def trace(z, K, seed_px, hint, cfg: TracerConfig | None = None) -> TraceResult:
    cfg = cfg or TracerConfig(); z = np.asarray(z, float)
    p = np.asarray(seed_px, float); d = np.asarray(hint, float); d = d / max(np.linalg.norm(d), 1e-9)
    s0 = None
    for rr in range(4, cfg.seed_search_px + 1, 2):
        s0 = lift(z, K, p, rr)
        if s0 is not None:
            break
    if s0 is None:
        return TraceResult(False, "no depth at the seed")
    h0 = d.copy()
    zr = s0[2]; centres, widths, depths, path = [], [], [], []; lost = 0; length = 0.0; prev3 = s0
    while length < cfg.max_len_m:
        runs, zz = cross_section(z, p, d, zr, cfg)
        if not runs and lost > 0:                                # after a hole: pick the stalk up with a wider depth window
            runs, zz = cross_section(z, p, d, zr, TracerConfig(**{**cfg.__dict__, "depth_tol": cfg.reacquire_tol}))
        run = min(runs, key=lambda r: abs(0.5 * (r[0] + r[1]))) if runs else None
        if run is None or (run[0] > 3 or run[1] < -3):           # nothing at the centre: bridge the hole straight on
            lost += 1; gap_m = lost * cfg.step_px * zr / K[0]
            if gap_m > cfg.lost_m:
                break
            length += cfg.step_px * zr / K[0]; p = p + cfg.step_px * d; continue
        lost = 0; w = run[1] - run[0] + 1; c = 0.5 * (run[0] + run[1]) if length >= cfg.straight_m else 0.0   # no sideways pull while crossing the stem
        neighbour = any(r is not run and min(abs(r[0] - run[1]), abs(run[0] - r[1])) <= cfg.touch_gap_px for r in runs)
        n = np.array([-d[1], d[0]]); pc = p + c * n
        dz = zz[cfg.half_len_px + int(round(c))]; zr = 0.7 * zr + 0.3 * dz if dz > 0 else zr
        centres.append(pc.copy()); widths.append(w); depths.append(zr); path.append((float(pc[0]), float(pc[1]), float(w), float(zr), neighbour))
        q3 = lift(z, K, pc, 2)
        if q3 is not None:
            length += float(np.linalg.norm(q3 - prev3)); prev3 = q3
        if length >= cfg.straight_m and len(centres) > cfg.dir_window:   # direction from the recent centre line, turning slowly, near the hint
            a = centres[-1] - centres[-cfg.dir_window]
            if np.linalg.norm(a) > 1e-6:
                a = a / np.linalg.norm(a); ang = math.atan2(d[0] * a[1] - d[1] * a[0], float(d @ a))
                ang = max(-math.radians(cfg.max_turn_deg), min(math.radians(cfg.max_turn_deg), ang)); ca, sa = math.cos(ang), math.sin(ang)
                dn = np.array([ca * d[0] - sa * d[1], sa * d[0] + ca * d[1]])
                if math.degrees(math.acos(max(-1.0, min(1.0, float(dn @ h0))))) <= cfg.max_dev_deg:
                    d = dn
        p = pc + cfg.step_px * d
    if len(widths) < 10:
        return TraceResult(False, "lost the stalk", path=path)
    W = np.array(widths, float)
    # stalk width: median over the middle of the trace (past the stem, before the leaf)
    ws_all = float(np.percentile(W, 40))                           # typical stalk width over the trace (the wide stem is only its start)
    k_e = next((k for k in range(len(W) - 4) if np.all(W[k:k + 4] <= cfg.edge_ratio * ws_all)), None)
    if k_e is None:
        return TraceResult(False, "no stem-to-stalk edge", path=path)
    ws = float(np.median(W[k_e:k_e + 10])); k_b = None
    E3s = lift(z, K, np.array(path[k_e][:2]))
    k0 = k_e + 3
    while E3s is not None and k0 < len(path):                    # a branch closer than min_gap to the edge is not plausible: search beyond it
        q = lift(z, K, np.array(path[k0][:2]))
        if q is not None and np.linalg.norm(q - E3s) >= cfg.min_gap_m:
            break
        k0 += 1
    for k in range(k0, len(W) - cfg.branch_steps):
        widen = all(W[k + j] > cfg.branch_ratio * ws for j in range(cfg.branch_steps))
        touch = all(path[k + j][4] for j in range(cfg.branch_steps))
        if widen or touch:
            k_b = k; break
    if k_b is None:
        return TraceResult(False, "no branch found (look again)", path=path)
    E2, B2 = np.array(path[k_e][:2]), np.array(path[k_b][:2]); E3, B3 = lift(z, K, E2), lift(z, K, B2)
    if E3 is None or B3 is None:
        return TraceResult(False, "no depth at edge or branch", path=path)
    gap = float(np.linalg.norm(B3 - E3))
    if gap < cfg.min_gap_m:
        return TraceResult(False, "gap too short", path=path)
    return TraceResult(True, "", E2, B2, E3, B3, 0.5 * (E3 + B3), (B3 - E3) / gap, path)
