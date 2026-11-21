#!/usr/bin/env python3
"""Planar kinematics of the CAD steering linkage (config/steering_linkage.yaml): nut position s (pin N, y in base_link)
-> bell-crank angle -> knuckle steer angles delta_left(s), delta_right(s). Used by generate_mjcf.py (assembled pose
of the linkage bodies), by the analysis (tools/steering_linkage/analyse_linkage.py) and to build the nut-position
lookup table of the steering controller. Pure numpy (Python 3.10 and 3.12)."""
import math, numpy as np, yaml


def _circ(c0, r0, c1, r1, near):
    """Intersection of two circles (2D) nearest to 'near'; None if they do not intersect."""
    d = np.linalg.norm(c1 - c0)
    if d > r0 + r1 or d < abs(r0 - r1) or d == 0: return None
    a = (r0 ** 2 - r1 ** 2 + d ** 2) / (2 * d); h = math.sqrt(max(r0 ** 2 - a ** 2, 0.0))
    m = c0 + a * (c1 - c0) / d; perp = np.array([-(c1 - c0)[1], (c1 - c0)[0]]) / d
    s1, s2 = m + h * perp, m - h * perp
    return s1 if np.linalg.norm(s1 - near) <= np.linalg.norm(s2 - near) else s2


def _ang(v): return math.atan2(v[1], v[0])


def _wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi


class Linkage:
    def __init__(self, path):
        y = yaml.safe_load(open(path)); p = {k: np.array(v, float) for k, v in y["pins_export_pose"].items()}; Lg = y["lengths"]
        self.y = y; self.xN = y["screw"]["x"]; self.P = p["P_crank_pivot"]; self.KP = {"left": p["kingpin_left"], "right": p["kingpin_right"]}
        self.a, self.c, self.b = Lg["crank_PA"], Lg["coupler_NA"], Lg["crank_PC"]
        self.t = {"left": Lg["tie_rod_left"], "right": Lg["tie_rod_right"]}; self.k = {"left": Lg["knuckle_arm_left"], "right": Lg["knuckle_arm_right"]}
        self.exp = dict(s=float(p["N_nut_pin"][1]), A=p["A_crank_coupler"], C=p["C_crank_tip"], K={"left": p["KL_knuckle"], "right": p["KR_knuckle"]})
        self.delta_exp = y["steer_export_rad"]
        self._last = None

    def pose(self, s, near=None):
        """All pin positions for nut position s; near = previous pose (branch continuity), default the export pose."""
        nr = near or self.exp; N = np.array([self.xN, s])
        A = _circ(self.P, self.a, N, self.c, nr["A"])
        if A is None: return None
        C = self.P - self.b / self.a * (A - self.P)                    # straight bar A-P-C
        K, d = {}, {}
        for sd in ("left", "right"):
            K[sd] = _circ(C, self.t[sd], self.KP[sd], self.k[sd], nr["K"][sd])
            if K[sd] is None: return None
            d[sd] = _wrap(_ang(K[sd] - self.KP[sd]) - _ang(self.exp["K"][sd] - self.KP[sd]) + self.delta_exp[sd])
        # transmission angles (90 deg ideal, 0/180 = dead point): coupler-crank at A, tie rod-knuckle arm at K
        mu = {"A": math.degrees(abs(_wrap(_ang(A - N) - _ang(A - self.P)))),
              **{f"K_{sd}": math.degrees(abs(_wrap(_ang(K[sd] - C) - _ang(K[sd] - self.KP[sd])))) for sd in ("left", "right")}}
        return dict(s=s, N=N, A=A, C=C, K=K, delta=d, phi=_ang(A - self.P), mu=mu)

    def sweep(self, s_from, s_to, n=4001):
        """Continuous sweep from the export pose to s_from and s_to (branch tracking); stops at a dead point."""
        out = []
        for target in (s_from, s_to):
            prev, seg = self.exp, []
            for s in np.linspace(self.exp["s"], target, n):
                q = self.pose(s, prev)
                if q is None: break
                seg.append(q); prev = q
            out.append(seg)
        return out[0][::-1] + out[1][1:]

    def straight(self, prev=None):
        """Nut position with delta_left = -delta_right (symmetric straight-ahead), bisection."""
        f = lambda s: (lambda q: q["delta"]["left"] + q["delta"]["right"])(self.pose(s, prev))
        lo, hi = self.exp["s"] - 0.08, self.exp["s"]
        grid = [q for q in self.sweep(lo, hi, 2001)]
        for q0, q1 in zip(grid, grid[1:]):
            if (q0["delta"]["left"] + q0["delta"]["right"]) * (q1["delta"]["left"] + q1["delta"]["right"]) <= 0:
                a, b, pa = q0["s"], q1["s"], q0
                for _ in range(60):
                    m = 0.5 * (a + b); qm = self.pose(m, pa)
                    if (pa["delta"]["left"] + pa["delta"]["right"]) * (qm["delta"]["left"] + qm["delta"]["right"]) <= 0: b = m
                    else: a, pa = m, qm
                return self.pose(0.5 * (a + b), pa)
        raise RuntimeError("no straight-ahead nut position found")


def bicycle(dl, dr, L, w):
    """Equivalent single-track angle of a (left, right) steer pair: cot = mean of the two cot (Ackermann centre)."""
    if abs(dl) < 1e-9 and abs(dr) < 1e-9: return 0.0
    cl = math.cos(dl) / math.sin(dl) if abs(dl) > 1e-12 else 1e12; cr = math.cos(dr) / math.sin(dr) if abs(dr) > 1e-12 else 1e12
    return math.atan(1.0 / (0.5 * (cl + cr)))
