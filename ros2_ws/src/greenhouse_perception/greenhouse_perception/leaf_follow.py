"""From a leaflet that best.pt marked back to the main stem, without training (step 6, RULES a5_camera_real amendment 13).

The depth points seen so far around a stem become a graph of small cubes; neighbours are connected, thin structures (stalks) are cheap to walk, sheets (leaf blades) are
expensive, and short holes in the depth may be jumped at a price. The cheapest way from the leaflet base to the surface of the main stem is the leaf's stalk, however bent it is.
Where it reaches the stem is the joint; its first centimetres give the direction. Only a start for the close-up (stalk_tracer.py finds the cut point): centimetre accuracy.
Pure numpy / scipy. Points in metres, z up."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .petiole_finder import steady_stem


@dataclass
class FollowConfig:
    voxel: float = 0.003            # m
    min_points: int = 2             # points a cube needs (single depth speckles are dropped)
    jump: float = 0.012             # m: widest hole in the depth that may be crossed
    reach: float = 0.22             # m: leaflets further from the stem axis than this are not followed
    sheet: float = 3.0              # extra cost of walking on a flat piece
    hole: float = 4.0               # extra cost of crossing a hole
    start: float = 0.020            # m: the leaflet base must lie this close to a measured point
    shell: float = 0.003            # m: this close to the fitted stem surface = the stem is reached
    max_detour: float = 1.40        # way / straight line: longer = it ran over other leaves, refused
    max_cost: float = 3.2           # cost / way
    dir_to: float = 0.028           # m of the way used for the direction


def _cubes(P, cfg):
    k = np.floor(P / cfg.voxel).astype(np.int64); _, inv, n = np.unique(k, axis=0, return_inverse=True, return_counts=True); inv = inv.ravel()
    V = np.stack([np.bincount(inv, P[:, i]) for i in range(3)], 1) / n[:, None]; return V[n >= cfg.min_points]


def _flatness(V, i, j):
    """0 = the neighbourhood is a line, 1 = a sheet (second / first eigenvalue of the neighbours' spread)"""
    n = len(V); I, J = np.r_[i, j, np.arange(n)], np.r_[j, i, np.arange(n)]; m = np.bincount(I, minlength=n).astype(float)
    mu = np.stack([np.bincount(I, V[J, a], n) for a in range(3)], 1) / m[:, None]; D = V[J] - mu[I]
    S = np.stack([np.bincount(I, D[:, a] * D[:, b], n) for a in range(3) for b in range(3)], 1).reshape(n, 3, 3); w = np.linalg.eigvalsh(S)
    f = w[:, 1] / np.maximum(w[:, 2], 1e-12); f[m < 4] = 1.0; return f


class StemGraph:
    """The graph around one stem; follow() for each leaflet. stem_xy: known position of the stem, z: height of the leaflets of interest."""

    def __init__(self, P, stem_xy, z, cfg: FollowConfig | None = None):
        self.cfg = c = cfg or FollowConfig(); self.ok = False; P = np.asarray(P, float); xy = np.asarray(stem_xy, float)[:2]
        P = P[(np.hypot(*(P[:, :2] - xy).T) <= c.reach + 0.03) & (np.abs(P[:, 2] - z) <= 0.22)] if len(P) else P
        if len(P) < 200:
            return
        V = _cubes(P, c)
        if len(V) < 60:
            return
        self.stem = st = steady_stem(P, xy, float(z)); zz = V[:, 2]; a, b = (np.asarray(st["xy_at"](float(q)), float) for q in (0.0, 1.0)); ax = a + zz[:, None] * (b - a)      # the axis is a line
        self.V, self.tree, self.r = V, cKDTree(V), float(st["r"]); self.on_stem = np.hypot(*(V[:, :2] - ax).T) < self.r + c.shell
        pr = self.tree.query_pairs(c.jump, output_type="ndarray"); L = np.linalg.norm(V[pr[:, 0]] - V[pr[:, 1]], axis=1); near = L <= 0.008
        f = _flatness(V, pr[near, 0], pr[near, 1]); w = L * (1 + 0.5 * c.sheet * (f[pr[:, 0]] + f[pr[:, 1]])); h = L > 1.9 * c.voxel
        w[h] *= 2.0 + c.hole * (L[h] - 1.9 * c.voxel) / c.jump; keep = ~(self.on_stem[pr[:, 0]] & self.on_stem[pr[:, 1]])              # never along the stem
        self.G = coo_matrix((w[keep], (pr[keep, 0], pr[keep, 1])), shape=(len(V), len(V))).tocsr(); self.ok = True

    def axis(self, z):
        return np.asarray(self.stem["xy_at"](float(z)), float)

    def follow(self, base):
        """base: leaflet base (3D). dict(junction, dir, path (stem -> leaflet), length, cost) or (None, reason)"""
        c = self.cfg; base = np.asarray(base, float)
        if not self.ok:
            return None, "too few depth points around the stem"
        d0, i0 = self.tree.query(base)
        if d0 > c.start:
            return None, "no depth at the leaflet base"
        D, pre = dijkstra(self.G, directed=False, indices=int(i0), return_predecessors=True, limit=1.2); S = np.flatnonzero(self.on_stem & np.isfinite(D))
        if not len(S):
            return None, "no way to the stem"
        path = [int(S[np.argmin(D[S])])]; cost = float(D[path[0]])
        while path[-1] != i0 and pre[path[-1]] >= 0:
            path.append(int(pre[path[-1]]))
        Q = self.V[path]; s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]; way = float(s[-1]); m = (s > 0.002) & (s < c.dir_to)
        if way < 0.012 or m.sum() < 2:
            return None, "the leaflet is at the stem"
        if way > c.max_detour * np.linalg.norm(Q[-1] - Q[0]) + 0.01 or cost > c.max_cost * way:
            return None, "the way runs over other leaves"
        X = Q[m]; J = np.r_[self.axis(Q[0][2]), Q[0][2]]; d = X.mean(0) - J; d /= np.linalg.norm(d)
        if m.sum() >= 4:                                         # the first piece as a line, extended back to the stem's axis (the surface point alone lies too high on a rising stalk)
            u = np.linalg.svd(X - X.mean(0), full_matrices=False)[2][0]; u = u if u @ d > 0 else -u
            if u @ d > 0.7 and np.hypot(u[0], u[1]) > 0.3:
                t = (self.axis(Q[0][2]) - X.mean(0)[:2]) @ u[:2] / (u[:2] @ u[:2]); z = float(X.mean(0)[2] + t * u[2])
                if abs(z - Q[0][2]) < 0.025:
                    J = np.r_[self.axis(z), z]; d = X.mean(0) - J; d /= np.linalg.norm(d)
        return dict(junction=J, dir=d, path=Q, length=way, cost=cost), ""
