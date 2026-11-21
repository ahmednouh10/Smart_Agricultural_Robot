#!/usr/bin/env python3
"""Planar kinematics of the CAD steering linkage (config/steering_linkage.yaml): nut position s (pin N, y in base_link)
-> bell-crank angle -> knuckle steer angles delta_left(s), delta_right(s). Used by generate_mjcf.py (assembled pose
of the linkage bodies, nut stroke, controller table), by the analysis (tools/steering_linkage/analyse_linkage.py) and
the checks. Pure numpy (Python 3.10 and 3.12)."""
import math, numpy as np, yaml


def _circ(c0, r0, c1, r1, near):
    """Intersection of two circles (2D) nearest to 'near'; None if they do not intersect."""
    dx, dy = c1[0] - c0[0], c1[1] - c0[1]; d = math.hypot(dx, dy)
    if d > r0 + r1 or d < abs(r0 - r1) or d == 0: return None
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d); h = math.sqrt(max(r0 * r0 - a * a, 0.0))
    mx, my = c0[0] + a * dx / d, c0[1] + a * dy / d; px, py = -dy / d, dx / d
    s1, s2 = np.array([mx + h * px, my + h * py]), np.array([mx - h * px, my - h * py])
    return s1 if math.hypot(*(s1 - near)) <= math.hypot(*(s2 - near)) else s2


def ang(v): return math.atan2(v[1], v[0])


def _wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi


def bicycle(dl, dr):
    """Single-track angle of a (left, right) steer pair = Ackermann centre: tan d = 2 tan dL tan dR / (tan dL + tan dR)
    (same formula as DifferentialEffortController, steering_mode nut)."""
    tl, tr = math.tan(dl), math.tan(dr)
    return math.atan(2 * tl * tr / (tl + tr)) if abs(tl + tr) > 1e-9 and tl * tr > 0 else 0.5 * (dl + dr)


def kingpin_limit(joints):
    """Symmetric kingpin joint limit [rad] from URDF <joint> elements (the expanded URDF): min of upper and -lower over
    the steering joints."""
    return min(sg * float(j.find("limit").get(b)) for j in joints if j.get("name", "").endswith("_steering_joint")
               for b, sg in (("upper", 1), ("lower", -1)))


def transmission_angles(q, KP):
    """Transmission angles [deg] of a pose (90 = ideal, 0/180 = dead point): coupler-crank at A, tie rod-knuckle arm at K."""
    return {"A": math.degrees(abs(_wrap(ang(q["A"] - q["N"]) - ang(q["A"] - q["P"])))),
            **{f"K_{sd}": math.degrees(abs(_wrap(ang(q["K"][sd] - q["C"]) - ang(q["K"][sd] - KP[sd])))) for sd in ("left", "right")}}


def nut_transmission(steer):
    """Motor rad per metre of nut travel (belt + lead screw), from the motors.yaml 'steering' block."""
    return 2 * math.pi * steer["belt_ratio"] / steer["screw_lead"]


class Linkage:
    def __init__(self, path):
        y = yaml.safe_load(open(path)); p = {k: np.array(v, float) for k, v in y["pins_export_pose"].items()}; Lg = y["lengths"]
        self.y = y; self.xN = y["screw"]["x"]; self.P = p["P_crank_pivot"]; self.KP = {"left": p["kingpin_left"], "right": p["kingpin_right"]}
        self.a, self.c, self.b = Lg["crank_PA"], Lg["coupler_NA"], Lg["crank_PC"]
        self.t = {"left": Lg["tie_rod_left"], "right": Lg["tie_rod_right"]}; self.k = {"left": Lg["knuckle_arm_left"], "right": Lg["knuckle_arm_right"]}
        self.exp = dict(s=float(p["N_nut_pin"][1]), A=p["A_crank_coupler"], C=p["C_crank_tip"], K={"left": p["KL_knuckle"], "right": p["KR_knuckle"]},
                        phi=ang(p["A_crank_coupler"] - self.P))
        self.delta_exp = y["steer_export_rad"]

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
            d[sd] = _wrap(ang(K[sd] - self.KP[sd]) - ang(self.exp["K"][sd] - self.KP[sd]) + self.delta_exp[sd])
        return dict(s=s, N=N, A=A, C=C, K=K, P=self.P, delta=d, phi=ang(A - self.P))

    def _leg(self, target, n):
        """Branch-tracking sweep from the export pose to 'target'; stops at a dead point."""
        prev, seg = self.exp, []
        for s in np.linspace(self.exp["s"], target, n):
            q = self.pose(s, prev)
            if q is None: break
            seg.append(q); prev = q
        return seg

    def sweep(self, s_from, s_to, n=4001):
        """Continuous sweep s_from -> s_to through the export pose (branch tracking); ends early at a dead point."""
        return self._leg(s_from, n)[::-1] + self._leg(s_to, n)[1:]

    def straight(self, n=2001):
        """Nut position with delta_left = -delta_right (symmetric straight-ahead): sign change on a sweep towards the
        right-turn side (the export pose is a left turn), then bisection."""
        g = lambda q: q["delta"]["left"] + q["delta"]["right"]
        grid = self._leg(self.exp["s"] - 0.08, n)
        for q0, q1 in zip(grid, grid[1:]):
            if g(q0) * g(q1) <= 0:
                a, b, pa = q0["s"], q1["s"], q0
                for _ in range(60):
                    qm = self.pose(0.5 * (a + b), pa)
                    if g(pa) * g(qm) <= 0: b = qm["s"]
                    else: a, pa = qm["s"], qm
                return self.pose(0.5 * (a + b), pa)
        raise RuntimeError("no straight-ahead nut position found")

    def _bisect(self, good, bad, ok, it=50):
        """Last nut position with ok(pose) between a good pose and a bad nut position (branch-tracked)."""
        for _ in range(it):
            q = self.pose(0.5 * (good["s"] + bad), good)
            if q is not None and ok(q): good = q
            else: bad = 0.5 * (good["s"] + bad)
        return good

    def stroke(self, kingpin_limit, dead_margin, n=2001):
        """Nut stroke relative to straight ahead from ONE coarse sweep with both ends bisected: right-turn end =
        coupler-crank dead point + margin, left-turn end = kingpin joint limit. Returns (q0, dead_rel, lo, hi, sweep),
        the sweep trimmed to [lo, hi] (absolute nut positions in the poses)."""
        q0 = self.straight(); s0 = q0["s"]
        inside = lambda q: max(abs(q["delta"]["left"]), abs(q["delta"]["right"])) <= kingpin_limit
        sw = self.sweep(s0 - 0.05, s0 + 0.08, n)
        dead = self._bisect(sw[0], sw[0]["s"] - (sw[1]["s"] - sw[0]["s"]), lambda q: True)["s"] - s0
        i = next(k for k, q in enumerate(sw) if q["s"] > s0 and not inside(q))
        hi = self._bisect(sw[i - 1], sw[i]["s"], inside)["s"] - s0
        lo = dead + dead_margin
        return q0, dead, lo, hi, [q for q in sw if lo <= q["s"] - s0 <= hi]
