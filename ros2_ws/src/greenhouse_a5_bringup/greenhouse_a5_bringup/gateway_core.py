"""GROUND TRUTH STAND-IN (A5-P3 (ii)): pure logic of gt_perception_gateway (no ROS imports, unit-testable).

What it reproduces from tools/mujoco_mission/mission.py (manifest mode), nothing else is invented:
  * targets   = the aisle manifest (<model>.aisle.json) of the generated MuJoCo model, per area, per side;
  * the plan  = Mission.plan_target(): cut point of the manifest in base_link from the MEASURED base pose (/ground_truth), the closed-form IK
                at the manifest wrist pitch (+60 deg, nose down, + = nose down in ArmKinematics), IK solutions with |sin phi| >= 0.1, the one
                closest to the manifest reference joints ik_at_stop.cut, approach axis = TCP z at that solution, pre-cut = cut - 0.03 m * approach;
  * windows   = mission.yaml levels (z_start, z_step, z_max) and window_half: a target belongs to the FIRST (lowest) window whose
                |lift_cut - level| <= window_half; targets outside every window or without IK are SKIPPED (never offered, reported);
  * order     = the manifest suggested_order of the area (top-down inside a window).
The perception services of greenhouse_interfaces are answered from this. Nothing here is perception evidence.

Conventions that differ from the real perception stack (reported in PHASE3_INTEGRATION.md):
  * the orientation of every PoseStamped cut point has its z axis = the TCP APPROACH axis, because greenhouse_bt/cut_plan.hpp computes
    the pre-cut point as cut - 0.03 * (third column of the quaternion). The real perception (cut_targets_msg) puts the petiole direction on x
    and a horizontal vector on z; with that convention the BT would compute a wrong pre-cut point. Here x = the petiole direction projected
    onto the plane normal to the approach axis, y = z cross x.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np

LABEL = "GROUND TRUTH STAND-IN"


# ---------------------------------------------------------------------------------------------------------------------------- math
def quat_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """Rotation matrix -> (x, y, z, w), Shepperd's method."""
    R = np.asarray(R, float)
    t = float(np.trace(R))
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def pose_frame(approach, petiole_dir):
    """Rotation whose z axis = approach (what greenhouse_bt/cut_plan.hpp reads), x = petiole direction made orthogonal to z."""
    z = np.asarray(approach, float)
    z = z / np.linalg.norm(z)
    x = np.asarray(petiole_dir, float)
    x = x - float(x @ z) * z
    if np.linalg.norm(x) < 1e-9:
        x = np.cross([0.0, 0.0, 1.0], z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack([x, y, z], axis=1)


# ---------------------------------------------------------------------------------------------------------------------------- config
@dataclass
class GatewayConfig:
    """mission.yaml numbers (parity test: test_gateway_core.py::test_config_equals_mission_yaml) + stand-in choices."""
    z_start: float = 0.065
    z_step: float = 0.05
    z_max: float = 0.415
    window_half: float = 0.025
    standoff: float = 0.03                 # mission.yaml cut.standoff
    min_sin_phi_cut: float = 0.1           # Mission.plan_target
    inspect_dwell_s: float = 0.2           # mission.yaml inspect_dwell
    look_pullback_m: tuple = (0.10, 0.07, 0.04)    # A5_REFINEMENT_DESIGN.md section 5 (0.10 m horizontal, ASSUMED); fall back if the IK fails
    backup_extra_m: float = 0.05           # BACKUP view: this much farther back than the primary look (ASSUMED, stand-in rule)
    fall_m: float = 0.10                   # mission.py: z_before - z_after >= 0.10 = the leaf is cut
    area_tolerance_m: float = 0.5          # base x farther than this from every stop pose = "not at a station"

    def levels(self):
        return [round(self.z_start + k * self.z_step, 6) for k in range(100) if self.z_start + k * self.z_step <= self.z_max + 1e-9]


# ---------------------------------------------------------------------------------------------------------------------------- manifest
@dataclass
class Leaf:
    id: str
    area: int
    side: str
    leaf_body: str
    cut_world: np.ndarray
    pitch: float
    ref_q: np.ndarray
    petiole_dir_world: np.ndarray
    stem_xy: np.ndarray
    photo_class: str
    order: int = 99


@dataclass
class Area:
    index: int
    stop_pose: dict
    leaves: list = field(default_factory=list)


def load_manifest(path):
    m = json.load(open(path))
    return parse_manifest(m)


def parse_manifest(m):
    areas = []
    for a in sorted(m["areas"], key=lambda a: a["index"]):
        order = {tid: n for n, tid in enumerate(a.get("suggested_order", []))}
        ar = Area(a["index"], dict(a["stop_pose"]))
        for side in ("left", "right"):
            for t in a["sides"][side]:
                ar.leaves.append(Leaf(
                    id=t["id"], area=a["index"], side=side, leaf_body=t["leaf_body"], cut_world=np.array(t["cut_point_world"], float),
                    pitch=float(t["wrist_pitch_rad"]), ref_q=np.array(t["ik_at_stop"]["cut"], float),
                    petiole_dir_world=np.array(t["petiole_dir_world"], float), stem_xy=np.array(t["stem_xy_world"], float),
                    photo_class=str(t.get("photo_class", "")), order=order.get(t["id"], 99)))
        areas.append(ar)
    return areas


# ---------------------------------------------------------------------------------------------------------------------------- planning
@dataclass
class Plan:
    leaf: Leaf
    cut_bl: np.ndarray
    pre_bl: np.ndarray
    pitch: float
    branch: int
    q_cut: np.ndarray
    q_pre: np.ndarray
    approach: np.ndarray       # unit TCP z axis at the cut (base_link = base_footprint orientation)
    level: int | None          # window index (None = outside every window)

    @property
    def lift(self):
        return float(self.q_cut[0])


class Planner:
    """Mission.plan_target() on greenhouse_arm_commander.kinematics.ArmKinematics (the closed form the arm commander also uses)."""

    def __init__(self, kin, cfg: GatewayConfig):
        self.kin, self.cfg = kin, cfg
        self.levels = cfg.levels()

    def level_of(self, lift):
        for k, L in enumerate(self.levels):
            if abs(lift - L) <= self.cfg.window_half + 1e-9:
                return k
        return None

    def to_base(self, p_world, base):
        R = quat_R(*base["quat"])
        return R.T @ (np.asarray(p_world, float) - np.asarray(base["p"], float))

    def plan(self, leaf: Leaf, base):
        """(Plan | None, reason). reason is "" on success."""
        cut = self.to_base(leaf.cut_world, base)
        sols = [s for s in self.kin.solve(cut, leaf.pitch) if abs(s["sin_phi"]) >= self.cfg.min_sin_phi_cut]
        if not sols:
            return None, "no IK solution within limits for the cut point (|sin phi| >= 0.1) from the measured stop pose"
        sol = min(sols, key=lambda s: float(np.abs(s["q"] - leaf.ref_q).sum()))
        _, Rt = self.kin.fk(sol["q"])
        a = np.asarray(Rt[:, 2], float)
        pre = cut - self.cfg.standoff * a
        sp = self.kin.best(pre, leaf.pitch, branch=sol["branch"], seed=sol["q"], min_sin_phi=self.cfg.min_sin_phi_cut)
        if sp is None:
            return None, "no IK solution for the pre-cut point (same branch)"
        return Plan(leaf, cut, pre, leaf.pitch, sol["branch"], sol["q"], sp["q"], a, self.level_of(float(sol["q"][0]))), ""

    def plans(self, area: Area, base):
        """(plans {leaf_id: Plan}, skipped [dict(id, reason)]) for one area, as Mission.process_row."""
        out, skipped = {}, []
        for lf in area.leaves:
            pl, why = self.plan(lf, base)
            if pl is None:
                skipped.append(dict(id=lf.id, side=lf.side, area=lf.area, reason=why))
            elif pl.level is None:
                skipped.append(dict(id=lf.id, side=lf.side, area=lf.area, reason="IK lift outside every inspection window"))
            else:
                out[lf.id] = pl
        return out, skipped

    def look_pose(self, plan: Plan, backup=False):
        """Tilted low look pose: the pre-cut TCP pulled back horizontally against the approach axis, the same wrist pitch (60 deg nose
        down), same IK branch. Returns (q, tcp_bl, pullback_m) or None. DOCUMENTED RULE (A5_REFINEMENT_DESIGN.md section 5): 0.10 m
        horizontal pull-back; the first feasible of cfg.look_pullback_m; BACKUP adds cfg.backup_extra_m."""
        a = plan.approach
        h = np.array([a[0], a[1], 0.0])
        n = float(np.linalg.norm(h))
        h = h / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])
        for d in self.cfg.look_pullback_m:
            d = d + (self.cfg.backup_extra_m if backup else 0.0)
            tcp = plan.pre_bl - d * h
            sol = self.kin.best(tcp, plan.pitch, branch=plan.branch, seed=plan.q_pre, min_sin_phi=self.cfg.min_sin_phi_cut)
            if sol is not None:
                return sol["q"], tcp, d
        return None


# ---------------------------------------------------------------------------------------------------------------------------- state
class GatewayState:
    """Blacklist / requeue / done bookkeeping per area (the blacklist is per station, as the service text says)."""

    def __init__(self):
        self.blacklisted = {}      # area -> {leaf_id: reason}
        self.requeued = {}         # area -> set(leaf_id)  (offered again by the retry mode)
        self.retried = {}          # area -> set(leaf_id)  (already requeued once: never again)
        self.cut = set()           # leaf ids verified detached
        self.active = None         # leaf id whose ground-truth petiole target is streamed

    def blacklist(self, area, leaf_id, reason):
        self.blacklisted.setdefault(area, {})[leaf_id] = reason
        self.requeued.get(area, set()).discard(leaf_id)
        if self.active == leaf_id:
            self.active = None

    def requeue(self, area, side_filter, leaf_sides):
        """Put this area's blacklisted leaves back once. leaf_sides: id -> side. Returns the number requeued."""
        bl = self.blacklisted.setdefault(area, {})
        ret = self.retried.setdefault(area, set())
        rq = self.requeued.setdefault(area, set())
        n = 0
        for lid in list(bl):
            if lid in ret or lid in self.cut:
                continue
            if side_filter and leaf_sides.get(lid) != side_filter:
                continue
            del bl[lid]
            ret.add(lid)
            rq.add(lid)
            n += 1
        return n

    def is_blacklisted(self, area, lid):
        return lid in self.blacklisted.get(area, {})


def select_next(plans, leaves, state: GatewayState, area, side, level, detached, late=False):
    """The next actionable leaf. level >= 0: that window and side, normal mode (requeued leaves excluded). level < 0 (HasRetryLeaf): any
    side, only leaves requeued by RequeueBlacklisted. plans: {id: Plan}; detached: set of ids that are already detached/cut.
    Order = manifest suggested_order (top-down). Returns Leaf | None.
    late=True (camera mode): also leaves of the bands above, which the top-down pass has left already (first seen from a lower view)."""
    rq = state.requeued.get(area, set())
    cand = []
    for lf in leaves:
        pl = plans.get(lf.id)
        if pl is None or lf.id in detached or lf.id in state.cut or state.is_blacklisted(area, lf.id):
            continue
        if level < 0:
            if lf.id not in rq or (side and lf.side != side):
                continue
        else:
            if lf.side != side or lf.id in rq or (pl.level < level if late else pl.level != level):
                continue
        cand.append(lf)
    return min(cand, key=lambda l: l.order) if cand else None


def nearest_area(areas, base, tol):
    """The area whose stop pose is nearest to the measured base position (x, y), or None when farther than tol."""
    best, bd = None, 1e9
    for a in areas:
        d = math.hypot(base["p"][0] - a.stop_pose["x"], base["p"][1] - a.stop_pose.get("y", 0.0))
        if d < bd:
            best, bd = a, d
    return best if best is not None and bd <= tol else None


def petiole_target(plan: Plan, base, sigma, rng):
    """Ground-truth cut point in base_link + Gaussian noise (sigma per axis, metres)."""
    p = np.asarray(plan.cut_bl, float).copy()
    if sigma > 0:
        p = p + rng.normal(0.0, sigma, 3)
    return p
