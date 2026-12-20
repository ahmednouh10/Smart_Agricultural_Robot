"""Camera perception gateway core (roadmap step 6, perception half; design docs/rnd/2026-12-14/CAMERA_MISSION_DESIGN.md). No ROS.

Option B ("the model decides WHICH leaf, depth geometry decides WHERE", PERCEPTION_DESIGN.md 15 + A4) on live frames:
  camera_in_wrist / make_camera_fk   camera optical frame from the URDF only (no MuJoCo mirror, no plant geometry)
  scan_targets / scan_views          ScanSide views (design D1) from the robot and the row geometry only (stem-line distance, band lifts)
  analyse_scan                       YOLO detections + depth -> not-healthy leaf candidates -> stem / petiole fit -> coarse cut (odom frame)
  LeafTracker                        incremental fusion with STABLE ids; candidates -> gateway_core.Leaf records (odom = "world" of Planner)
  refine_cut                         one close-up frame -> local re-fit -> cut point 4-5 cm from the stem axis with the B8 clearance
  refine_cut_trace                   fused close-up depth -> cut point between the stem and the first side branch (default)
  petiole_points_beyond              VERIFY_DETACHED evidence: petiole points on the leaf side of the cut
Nothing here reads the aisle manifest, /ground_truth or /leaf_states (RULES a5_camera K1). Coordinates: odom frame, z up, metres."""
from __future__ import annotations

import math
import warnings
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

from greenhouse_arm_commander.kinematics import ArmKinematics, rpy_matrix
from greenhouse_perception.estimator_core import find_stems
from greenhouse_perception.leaf_follow import FollowConfig, StemGraph
from greenhouse_perception.optionb_core import (CLEARANCE_B8, CUT_WINDOW, PETIOLE_D, choose_cut_distance, cut_from_axes, fit_petiole, fit_stem,
                                                leaf_candidates)
from greenhouse_perception.stalk_tracer import TracerConfig, trace, trace_vote
from greenhouse_perception.stalk_tracker import refit_known
from greenhouse_perception.leaf_to_stem import trace_to_stem
from greenhouse_perception.petiole_finder import find_petioles, petiole_of_leaf, same_petiole, steady_stem, tall_stem
from greenhouse_perception.viewsearch import ArmCameraFK, VoxelOccupancy, solve_views, solve_views_seeded, visibility

from .gateway_core import Leaf

OPTICAL_FRAME = "camera_color_optical_frame"
COARSE_CUT_DIST = 0.045          # m along the petiole from the junction: middle of the 4-5 cm cut window (student decision 2026-12-04)


@dataclass
class CamConfig:
    cut_pitch: float = 1.0471976             # rad, 60 deg nose down: the cut-pitch design rule (the manifest has this one value for every leaf)
    line_search: float = 0.08                # m: how far the measured row line may lie beside the expected one
    stem_min_height: float = 0.15            # m of height a strip must fill to be a main stem: leaf stalks fill less (real_c8, c11 to c13: 25 false stems without it, 1 with it)
    stem_line_tol: float = 0.03              # m beside the row line; stems lean by up to 4 cm
    stem_again: bool = True                  # measure the main stem again in each close-up, at the leaf's height (a leaning stem was 14 mm beside the scan's value, mission real_c13)
    turn_deg: tuple = (0.0, 25.0, -25.0)     # directions of the stalk tried, turned in the picture from the scan's direction
    max_room: float = 0.0225                 # m from the stem's axis: half of the longest gap in the field photos (31 mm) plus the stem radius; farther out the trace has missed the first branch
    plant_jitter: float = 0.08               # m: how far a plant may stand from its place in the row (a stalk 13 cm away was taken for the hidden stem, real_c14)
    work_ahead: tuple = (0.0, 0.40)          # m along the row, from the base: where the parked arm works on a plant
    plant_spacing: float = 0.45              # m between plants in a row (the grower's planting distance): only says where to look for a stem that no wide view showed
    stem_line_y: float = 0.50                # m, |y| of the plant stems from the aisle centre line (row layout, not a leaf position)
    scan_y_inset: float = 0.0                # m, scan targets this far in front of the stem line (towards the aisle, where leaves hang)
    scan_x: tuple = (0.10, 0.35)             # m, base_link x of the scan targets (in front of the shoulder, covering the arm's reach)
    scan_lifts: tuple = (0.10, 0.24, 0.38)   # m, lift values whose cut height is scanned (inside z_start..z_max)
    scan_standoff: tuple = (0.30, 0.26, 0.34)
    scan_pitches_deg: tuple = (-20.0, 0.0, 20.0, 40.0)
    steep_look: tuple = (40.0, 0.30)         # deg, m: second aimed view of a stem the arm can cut at, () = off. Chosen offline on areas 1 and 2
    #                                          (best.pt saw a leaf in 25 instead of 17 of the leaf x band cases); CANDIDATE
    fuse_dist: float = 0.03                  # m, coarse cuts closer than this are one leaf (A3 fuse)
    centre_fuse: float = 0.08                # m, candidate centres without a cut
    cloud_stride: int = 1                    # every pixel: a 5 mm petiole has too few points with every second one
    max_range: float = 0.50                  # m, depth beyond this is not used (D405 model range)
    min_reach_margin: float = 0.0
    cut_method: str = "trace"                # "trace": between the stem and the first side branch (student 2026-12-17, stalk_tracer.py, graded on real photos);
    #                                          "axis": 4-5 cm out on a straight stalk (rule of 2026-12-04, clean scene only)
    near_joint: float = 0.06                 # m: only depth within this of the joint is traced
    max_start: float = 0.025                 # m: the traced stalk must start this close to the joint (stem radius + error of the coarse estimate)
    near_stem_max: int = 2                   # a leaf is skipped once this many pictures put its cut too near the main stem, whatever another angle says
    wrist_max: float = 1.50                  # rad: no viewing angle closer than 4 deg to the wrist's end stop
    stem_r_min: float = 0.005                # m: a thinner fitted main stem is not believed when the room beside it is checked
    min_stem_gap: float = 0.004              # m: the cut is at least this far from the stem axis plus its radius (the final gripper's blades are thin)
    look_pitches_deg: tuple = (-20.0, 0.0, 20.0, 40.0, 60.0)    # close-up views tried around the joint
    look_standoff: tuple = (0.13, 0.16, 0.20)                   # m, the D405 measures from 0.07 m; nearer = more pixels on the stalk
    look_samples: int = 20000                # random arm poses from which more close-up views are made (0 = only the fixed pitch / azimuth grid)
    scan_method: str = "follow"              # leaf seen -> joint: "follow" = along the depth points back to the stem (leaf_follow.py, bent stalks, amendment 13);
    #                                          "tube" = straight piece 12-65 mm out (clean scene only)
    coarse_out: float = 0.009                # m from the stem surface: coarse cut point of "follow" (the close-up measures the real one)
    confirm_views: int = 2                   # a leaf is cut when best.pt marked it as sick from this many camera places. Student 2026-12-19: about 70 % right is good
    #                                          (real_c5 to real_c8: 1 place 36 % right, 2 places 76 %, 3 places 90 % but fewer sick leaves)
    strong_score: float = 0.47               # OFF (amendment 21): ... and at least strong_marks of the marks have this score
    strong_marks: int = 0
    from_leaf: bool = False                  # walk from the known piece of the stalk to the stem first; the present tracer second (design 2026-12-19). OFF: failed trial limits T2 and T5
    stem_thin: bool = False                  # option D (2026-12-19): look for the main stem in the close-up with 1 mm thinning instead of random thinning (tall_stem voxel=, min_on=700)
    piece_start: bool = False                # option D: the tracer starts where the known piece of the stalk (15-45 mm out) points back to the main stem, in that direction
    max_out: float = 0.0                     # m from the stem's surface, along the stalk: the cut is never farther out (0 = off). Option D uses 7 mm, the middle of the typical gap in the field
    #                                          photos (median 14.2 mm of recording 112103); all 35 measured gaps are longer (8.4 to 65 mm). 9 mm was past the branch of 8 mm gaps
    max_out_room: float = 0.0                # m: ... unless the stem's axis is measured nearer than this there: a steep stalk runs along the stem, so the cut moves on until it has
    #                                          this room, never past the tracer's own cut. Option D: 12 mm = the 9 mm limit + 3 mm (the room was measured up to 2.9 mm too large on real_c11/c13)
    start_gap: float = 0.0                   # m: the trace must begin this close to the main stem's surface, otherwise the first part of the stalk is hidden: next angle (0 = off).
    #                                          real_c13: joint right within 2 mm, but the trace began 12 to 20 mm out and the cut lay past the first side branch
    unseen_agree: float = 0.006              # m: two cut points measured without seeing the main stem count as the same
    check_views: int = 1                     # (amendment 25; was off since 21) extra pictures of a leaf that was marked from one place too few
    confirm_apart: float = 0.03              # m between two camera places that count as different
    eye_base: float = 0.018                  # m: the D405 measures depth with two eyes; a close-up must be free for both
    look_min_free: float = 0.4               # a close-up with less of the stalk visible is not worth a look
    seed_starts: int = 5                     # close-up: the tracer starts from this many places across the stalk ...
    seed_step: float = 0.004                 # m between them
    seed_out: float = 0.006                  # m from the stem's axis towards the leaf (its surface): from above, the axis is hidden by the stem itself
    seed_agree: float = 0.004                # m: ... and answers only when seed_min of them lead to the same cut point
    seed_min: int = 2
    route_cost_max: float = float("inf")     # trial G (2026-12-20): a record whose best route from the marked leaflet to the stem (scan, leaf_follow) costs more than this is not
    #                                          cut. inf = off. On greenhouses 2, 3, 5 to 7 all three wrong cut points and all records stuck to a healthy leaf had a route above 0.30
    look_split: float = 1.0                  # weight of seeing the stalk beside the main stem, not in front of it (mission real_c4)
    look_apart: float = 0.04                 # m: another close-up of the same leaf must be at least this far from the ones tried
    look_min_side: float = 0.5               # sine of the angle between line of sight and stalk: below this the camera looks along the stalk
    fuse_frames: int = 5                     # close-up depth frames fused before the trace (the camera stands still)


# ------------------------------------------------------------------------------------------------ camera kinematics (URDF only)
def camera_in_wrist(urdf_xml, frame=OPTICAL_FRAME):
    """(R, p) of `frame` in the wrist_link frame, composed along its chain of fixed joints."""
    root = ET.fromstring(urdf_xml)
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain, link = [], frame
    while link != "wrist_link":
        j = by_child.get(link)
        if j is None:
            raise ValueError(f"{frame}: no fixed chain to wrist_link (stopped at {link})")
        if j.get("type") != "fixed":
            raise ValueError(f"{j.get('name')}: not a fixed joint")
        chain.append(j)
        link = j.find("parent").get("link")
    R, p = np.eye(3), np.zeros(3)
    for j in reversed(chain):
        o = j.find("origin")
        xyz = np.array([float(v) for v in (o.get("xyz") or "0 0 0").split()])
        rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()]
        p = p + R @ xyz
        R = R @ rpy_matrix(*rpy)
    return R, p


def make_camera_fk(urdf_xml):
    kin = ArmKinematics(urdf_xml)
    R_c, p_c = camera_in_wrist(urdf_xml)
    return kin, ArmCameraFK(kin, R_c, p_c)


# ------------------------------------------------------------------------------------------------ scan views (design D1)
def side_sign(side):
    return 1.0 if str(side).lower() == "left" else -1.0


def scan_targets(kin, side, cfg: CamConfig):
    """Scan target points (base_link) on the stem line of `side`: x in cfg.scan_x, z = the cut height of each lift in cfg.scan_lifts at the
    cut pitch (TCP z does not depend on the yaw joints). Robot + row geometry only."""
    sg = side_sign(side)
    y = sg * (cfg.stem_line_y - cfg.scan_y_inset) - kin.bf_bl[1]
    out = []
    for lift in cfg.scan_lifts:
        z = float(kin.fk(np.array([lift, 0.0, 0.0, cfg.cut_pitch]))[0][2])
        for x in cfg.scan_x:
            out.append(np.array([x, y, z]))
    return out


def _ranked(sol, ok, cost, n_max=10, differ=0.15):
    """The usable camera poses, best first, as [dict(q, cam_pos, standoff, pitch)]; near copies of a better pose (all joints within `differ`)
    are skipped, so the next one is a real alternative when MoveIt refuses the best (right side of the row: camera bracket against the lift)."""
    out = []
    for j in np.argsort(cost, kind="stable"):
        i = np.nonzero(ok)[0][int(j)]
        if any(np.abs(sol["q"][i] - o["q"]).max() < differ for o in out):
            continue
        out.append(dict(q=sol["q"][i].copy(), cam_pos=sol["pos"][i].copy(), standoff=float(sol["standoff"][i]), pitch=float(sol["pitch"][i])))
        if len(out) >= n_max:
            break
    return out


def scan_views(kin, fk, side, cfg: CamConfig, rng_seed=0):
    """One camera view per scan target that has the target on its optical axis at one of the standoffs, looking towards the row from the
    aisle side. Returns [dict(q, target, cam_pos, standoff, pitch)] ordered top-down then front-to-back (the arm sweeps once)."""
    sg = side_sign(side)
    views = []
    for tgt in scan_targets(kin, side, cfg):
        sol = solve_views(fk, tgt, np.radians(cfg.scan_pitches_deg), cfg.scan_standoff, [sg * math.pi / 2], seeds=8, iters=40,
                          rng=np.random.default_rng(rng_seed))
        if len(sol["q"]) == 0:
            continue
        # camera on the aisle side of the target (|y| smaller than the target's) and as level as possible
        ok = (sg * sol["pos"][:, 1] < sg * tgt[1] - 0.10)
        if not ok.any():
            continue
        cost = sol["residual"][ok] * 1e3 + np.abs(sol["pitch"][ok]) * 0.2 + np.abs(sol["standoff"][ok] - cfg.scan_standoff[0])
        poses = _ranked(sol, ok, cost)
        views.append(dict(poses[0], target=tgt, others=poses[1:]))
    views.sort(key=lambda v: (-v["target"][2], v["target"][0]))
    return views


# ------------------------------------------------------------------------------------------------ two-stage scan: wide views -> stems -> aimed views
WIDE = dict(scan_pitches_deg=(0.0,), scan_lifts=(0.24,), scan_x=(-0.10, 0.15, 0.40), scan_standoff=(0.34, 0.30))


def wide_views(kin, fk, side, cfg: CamConfig):
    """Stage 1: level views along the stem line (they show the stems; the leaves are found by the aimed views of stage 2)."""
    wc = CamConfig(**{**cfg.__dict__, **WIDE, "scan_y_inset": 0.0})
    return scan_views(kin, fk, side, wc)


def find_row_stems(cloud, side, cfg: CamConfig, line_tol=None, min_n=300, sep=0.10, dy=0.0, with_line=False):
    """Stage 1 result: plant stems of `side` from the fused depth cloud (odom): find_stems' vertical strips that lie on the stem line and are farther than `sep`
    apart. Returns [np.array([x, y])] sorted by x; with_line: also the measured sideways shift of the row line (None = no stem found).

    The row line is measured, not assumed: wheel odometry turns by about 1 deg in 5 m, which moves the row 5 cm sideways in odom (mission real_c7 threw clear stems
    away). Every strip proposes a line and a first plant; the proposal with the tallest strips on plants one planting distance apart wins. dy = shift found before
    (other side, last stop); proposals far from it count less."""
    line_tol = cfg.stem_line_tol if line_tol is None else line_tol
    sg = side_sign(side)
    P = np.asarray(cloud, float)
    y0 = sg * cfg.stem_line_y + dy
    band = P[(np.abs(P[:, 1] - y0) < 0.10) & (P[:, 2] > 0.25)] if len(P) else P
    strips = []                                          # (place, weight): a stem is tall, so height counts, not the number of points (a near leaf has many)
    for s in (find_stems(band, max_stems=12) if len(band) > 100 else []):
        h = 0.01 * len(np.unique((band[np.hypot(*(band[:, :2] - s["xy"]).T) <= 0.012, 2] * 100).astype(int)))
        if h >= cfg.stem_min_height and s["n"] >= min_n:
            strips.append((np.asarray(s["xy"], float), h * h))
    best = (0.0, None, None)
    for c, _ in strips:
        off = c[1] - y0
        if abs(off) > cfg.line_search:
            continue
        on = [(q, n) for q, n in strips if abs(q[1] - c[1]) <= 0.015 and abs((q[0] - c[0] + cfg.plant_spacing / 2) % cfg.plant_spacing - cfg.plant_spacing / 2) <= 0.04]
        score = sum(n for _, n in on) * (1.0 - abs(off) / (2 * cfg.line_search))
        if score > best[0]:
            best = (score, float(np.average([q[1] for q, _ in on], weights=[n for _, n in on])), c[0])
    out = []
    for xy, n in strips:
        if best[1] is None or abs(xy[1] - best[1]) > line_tol or any(abs(xy[0] - o[0]) < sep for o in out):
            continue
        out.append(xy)
    out.sort(key=lambda p: p[0])
    return (out, None if not out else best[1] - sg * cfg.stem_line_y) if with_line else out


def expected_stems(found, base_x, side, cfg: CamConfig, reach=0.40, dy=0.0):
    """Where a plant should stand within `reach` along the row of the base, from the stems that were found and the planting distance. Used only to aim the camera
    when leaves hid every stem in reach from the wide views (missions real_c5 and real_c6 skipped such a side without a word); never as a measured stem."""
    d, y = cfg.plant_spacing, side_sign(side) * cfg.stem_line_y + dy
    xs = [s[0] + k * d for s in found for k in range(-3, 4) if abs(s[0] + k * d - base_x) <= reach]
    if not found:
        xs = [base_x, base_x + d / 2]                    # the arm stands at the front of the base: it reaches further forward than back
    out = []
    for x in sorted(xs, key=lambda x: abs(x - base_x)):
        if all(abs(x - o[0]) > d / 3 for o in out):
            out.append(np.array([x, y]))
    return sorted(out, key=lambda p: p[0])


def missing_plants(expected, found, base_x, cfg: CamConfig):
    """Expected plants in front of the arm where no stem was found: gaps in the row."""
    return [g for g in expected if cfg.work_ahead[0] <= g[0] - base_x <= cfg.work_ahead[1] and all(abs(g[0] - s[0]) > cfg.plant_spacing / 3 for s in found)]


def stem_views(kin, fk, stems_odom, base, side, cfg: CamConfig, inset=0.10, below=0.04):
    """Stage 2: per found stem (odom) and per scanned height, a view of the point `inset` in front of the stem towards the aisle and `below`
    the height (where the petioles leave the stem), camera on the aisle side looking slightly down. Only stems the camera can reach."""
    sg = side_sign(side)
    R = _quat_R(base["quat"])
    views = []
    for s in stems_odom:
        for lift in cfg.scan_lifts:
            z = float(kin.fk(np.array([lift, 0.0, 0.0, cfg.cut_pitch]))[0][2])
            p_odom = np.array([s[0], s[1] - sg * inset, 0.0])
            tgt = R.T @ (p_odom - np.asarray(base["p"], float))        # base = base_LINK pose in odom (same convention as gateway_core.Planner)
            tgt[2] = z - below
            sol = solve_views(fk, tgt, np.radians(cfg.scan_pitches_deg), cfg.scan_standoff, [sg * math.pi / 2], seeds=8, iters=40,
                              rng=np.random.default_rng(0))
            if len(sol["q"]) == 0:
                continue
            ok = (sg * sol["pos"][:, 1] < sg * tgt[1] - 0.05)
            if not ok.any():
                continue
            cost = sol["residual"][ok] * 1e3 + np.abs(sol["pitch"][ok] - math.radians(20.0)) * 0.3
            poses = _ranked(sol, ok, cost)
            views.append(dict(poses[0], target=tgt, others=poses[1:], stem=np.asarray(s, float), steep=False))
            if cfg.steep_look and can_cut_at(kin, p_odom, base, sg, z, cfg):
                pd, so = cfg.steep_look
                st = ok & (np.abs(sol["pitch"] - math.radians(pd)) < 0.01) & (sol["standoff"] <= so + 1e-6)
                if st.any():
                    poses = _ranked(sol, st, sol["residual"][st] * 1e3 + np.abs(sol["standoff"][st] - so) * 10.0)
                    views.append(dict(poses[0], target=tgt, others=poses[1:], stem=np.asarray(s, float), steep=True))
    views.sort(key=lambda v: (v["target"][0], -v["target"][2], v["steep"]))
    return views


def leaf_views(fk, track, base, cfg: CamConfig, apart=0.04):
    """Extra pictures of a leaf that best.pt marked from one place too few: up to check_views camera places around the marked leaflets, far apart from each other
    and from the places used before."""
    R, p0 = _quat_R(base["quat"]), np.asarray(base["p"], float)
    tgt = R.T @ (np.asarray(track.centre, float) - p0)
    az = [side_sign(track.side) * math.pi / 2 + a for a in (-0.9, -0.45, 0.0, 0.45, 0.9)]
    sol = solve_views(fk, tgt, np.radians([0.0, 20.0, 40.0, 55.0]), (0.20, 0.26), az, seeds=4, iters=30, rng=np.random.default_rng(0))
    P, used, out = sol["pos"], [R.T @ (np.asarray(v, float) - p0) for v in track.views], []
    while len(P) and len(out) < cfg.check_views:
        D = np.min(np.linalg.norm(P[:, None] - np.array(used)[None], axis=2), axis=1)
        j = int(D.argmax())
        if D[j] < apart:
            break
        used.append(P[j])
        out.append(dict(q=sol["q"][j], target=tgt, steep=False))
    return out


def drop_repeated(views, same=0.02):
    """Views without those whose arm pose (all joints within `same` rad or m) was already in the list: at low bands the normal view is the steep one."""
    out = []
    for v in views:
        if not any(np.abs(np.asarray(v["q"]) - np.asarray(o["q"])).max() < same for o in out):
            out.append(v)
    return out


def can_cut_at(kin, p_odom, base, sg, z, cfg: CamConfig, from_stem=0.045, inset=0.10, min_sin_phi=0.1):
    """True when the arm reaches a cut point `from_stem` in front of this stem at height z. p_odom: the point `inset` in front of the stem."""
    c = _quat_R(base["quat"]).T @ (np.array([p_odom[0], p_odom[1] + sg * (inset - from_stem), 0.0]) - np.asarray(base["p"], float))
    c[2] = z
    return any(abs(s["sin_phi"]) >= min_sin_phi for s in kin.solve(c, cfg.cut_pitch))


def _quat_R(q_wxyz):
    w, x, y, z = q_wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ------------------------------------------------------------------------------------------------ frames and clouds
def cloud_from_depth(depth_m, intr, T_frame_cam, stride=2, max_range=0.5):
    """Depth image (metres, NaN/0 = invalid) -> points (N, 3) in the frame of T_frame_cam (4x4, optical -> frame)."""
    d = np.asarray(depth_m, float)[::stride, ::stride]
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    u = u * stride
    v = v * stride
    ok = np.isfinite(d) & (d > 0) & (d <= max_range)
    pc = intr.unproject(u[ok].astype(float), v[ok].astype(float), d[ok])
    return pc @ T_frame_cam[:3, :3].T + T_frame_cam[:3, 3]


def stem_and_petiole(cloud, centre, zr=(0.12, 0.12), z_hint=None, stem_hint=None):
    """Stem nearest the candidate (cloud only: find_stems; a stem hint from an earlier fit is tried first), then the petiole towards it.
    Returns (stem, pet, note). Same fits as the offline option B pipeline (optionb_run.stem_and_petiole) without the row-map prior."""
    z0, z1 = centre[2] - zr[0], centre[2] + zr[1]
    stem = None
    if stem_hint is not None:
        stem = fit_stem(cloud, np.asarray(stem_hint, float), (z0, z1), search=0.04)
    if stem is None:
        near = cloud[np.hypot(*(cloud[:, :2] - centre[:2]).T) <= 0.30]
        cands = find_stems(near) if len(near) > 60 else []
        if not cands:
            return None, None, "no stem strip in the cloud"
        c = min(cands, key=lambda s_: float(np.hypot(*(s_["xy"] - centre[:2]))))
        stem = fit_stem(cloud, c["xy"], (z0, z1))
        if stem is None:
            return None, None, "stem cylinder fit failed"
    pet = fit_petiole(cloud, stem, centre, z_hint=z_hint if z_hint is not None else centre[2] + 0.03, region=0.03)
    return stem, pet, ("" if pet is not None else "petiole not found")


class ScanMemory:
    """Depth points near the stems of one side from every scan view (the base is parked meanwhile), and the detections without a petiole so far:
    a petiole hidden in the view that showed the leaf is often visible in another one."""

    def __init__(self, r=0.10, grid=0.0):
        self.r, self.grid, self.P, self.pending = r, grid, np.zeros((0, 3)), []

    def add_points(self, cloud, stems):
        near = np.zeros(len(cloud), bool)
        for s in stems:
            near |= np.hypot(*(cloud[:, :2] - np.asarray(s, float)[:2]).T) <= self.r
        self.P = np.vstack([self.P, cloud[near]])
        if self.grid > 0 and len(self.P):                # one point per small cube: the memory stays small over many views
            self.P = self.P[np.unique(np.floor(self.P / self.grid).astype(np.int64), axis=0, return_index=True)[1]]


def analyse_scan(dets, depth_m, intr, T_odom_cam, cfg: CamConfig, stems=(), memory=None):
    """Leaf candidates (rule Q4) of one frame; for every NOT HEALTHY one the stem + petiole fit and the coarse cut point. Odom frame.
    stems: stem positions measured in stage 1 (find_row_stems); the nearest one seeds the stem fit (as the row map did offline in A3/A4)."""
    cloud = cloud_from_depth(depth_m, intr, T_odom_cam, cfg.cloud_stride, cfg.max_range)
    new = [dict(centre=np.asarray(c["centre"], float), not_healthy=bool(c["not_healthy"]), classes=list(c["classes"]), scores=list(c["scores"]))
           for c in leaf_candidates(dets, depth_m, intr, T_odom_cam)]
    if memory is not None:
        memory.add_points(cloud, stems)
        cloud = memory.P
        new, memory.pending = memory.pending + new, []
    out, found = [], {}
    for ce in new:
        if ce["not_healthy"] and len(cloud):
            hint = min(stems, key=lambda s: float(np.hypot(*(np.asarray(s)[:2] - ce["centre"][:2]))), default=None)
            if hint is not None and float(np.hypot(*(np.asarray(hint)[:2] - ce["centre"][:2]))) > 0.30:
                hint = None
            if hint is not None:                         # stem known from the wide views: the petiole this leaf hangs on
                zc = round(float(ce["centre"][2]) / 0.04) * 0.04          # detections at about the same height share one search
                key = (tuple(np.round(np.asarray(hint, float)[:2], 3)), zc)
                n_near = int(np.sum((np.hypot(*(cloud[:, :2] - np.asarray(hint, float)[:2]).T) <= 0.10) & (np.abs(cloud[:, 2] - zc) <= 0.15)))
                if n_near < 1.15 * ce.get("n_near", 0):                    # tried before and this view added nothing new there
                    memory.pending.append(ce)
                    out.append(ce)
                    continue
                ce["n_near"] = n_near
                if key not in found:
                    stem = steady_stem(cloud, hint, zc)
                    found[key] = stem, find_petioles(cloud, stem, (zc - 0.12, zc + 0.14))
                stem, pets = found[key]
                pet = petiole_of_leaf(ce["centre"], pets)
                note = "" if pet is not None else "petiole not found"
            else:
                stem, pet, note = stem_and_petiole(cloud, ce["centre"])
            ce["note"] = note
            if stem is not None and pet is not None:
                cut, J, d = cut_from_axes(stem, pet, COARSE_CUT_DIST)
                ce.update(coarse_cut=cut, junction=J, petiole_dir=d / np.linalg.norm(d), stem_xy=np.asarray(stem["xy_at"](J[2]), float),
                          stem_r=float(stem["r"]), petiole_r=float(pet["r"]), plausible=bool(stem["diameter_ok"] and pet["diameter_ok"]))
            elif memory is not None and hint is not None:
                memory.pending.append(ce)
        out.append(ce)
    return out, cloud


def leaflet_bases(ce, dets, depth_m, intr, T):
    """3D points (odom) of the leaflet bases best.pt marked for this candidate (surface in front: 30th percentile of the depth around the keypoint)."""
    out, boxes = [], [tuple(b) for b in ce.get("boxes", ())]
    for d in dets:
        if tuple(d.box) not in boxes or d.kpt is None:
            continue
        u, v = (float(x) for x in d.kpt)
        iu, iv = int(round(u)), int(round(v))
        w = depth_m[max(0, iv - 3):iv + 4, max(0, iu - 3):iu + 4]
        if w.size and np.isfinite(w).any():
            z = float(np.nanpercentile(w, 30))
            out.append(T[:3, :3] @ np.array([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z]) + T[:3, 3])
    return out


def stalk_piece(path, lo=0.015, hi=0.045):
    """The part of a leaf's path (stem -> leaf, odom) between lo and hi m from the stem; None when under 10 mm of it is there. The scan knows this piece to 1 to 6 mm,
    the joint on a leaning stem only to 15 mm (real_c13, real_c14)."""
    if path is None or len(path) < 2:
        return None
    path = np.asarray(path, float)
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    p = path[(s >= lo - 1e-9) & (s <= hi + 1e-9)]
    return p if len(p) >= 3 and np.linalg.norm(p[-1] - p[0]) >= 0.010 else None


def analyse_scan_follow(dets, depth_m, intr, T_odom_cam, cfg: CamConfig, stems=(), memory=None):
    """As analyse_scan, but the joint comes from following the leaf back to the stem (leaf_follow.StemGraph). Leaves that cannot be followed yet are tried again when
    another view has added points around their stem."""
    cloud = cloud_from_depth(depth_m, intr, T_odom_cam, cfg.cloud_stride, cfg.max_range)
    memory = ScanMemory() if memory is None else memory
    fc = FollowConfig()
    memory.r, memory.grid = fc.reach + 0.03, 0.0015
    memory.add_points(cloud, stems)
    new = []
    for c in leaf_candidates(dets, depth_m, intr, T_odom_cam):
        new.append(dict(centre=np.asarray(c["centre"], float), not_healthy=bool(c["not_healthy"]), classes=list(c["classes"]), scores=list(c["scores"]),
                        view=np.asarray(T_odom_cam, float)[:3, 3].copy(), bases=leaflet_bases(c, dets, depth_m, intr, T_odom_cam) if c["not_healthy"] else []))
    new, memory.pending = memory.pending + new, []
    out, graphs = [], {}
    for ce in new:
        out.append(ce)
        if not ce["not_healthy"] or not ce["bases"]:
            continue
        n_all, best, note = len(memory.P), None, "far from every known stem"
        if n_all < 1.1 * ce.get("n_seen", 0):                    # tried before, hardly anything new since
            memory.pending.append(ce)
            continue
        ce["n_seen"] = n_all
        for b in ce["bases"]:
            for s in stems:
                if np.hypot(*(np.asarray(s, float)[:2] - b[:2])) > fc.reach:
                    continue
                key = (tuple(np.round(np.asarray(s, float)[:2], 3)), round(float(b[2]) / 0.06))
                if key not in graphs:
                    graphs[key] = StemGraph(memory.P, s, key[1] * 0.06, fc)
                f, why = graphs[key].follow(b)
                note = why or note
                if f and (best is None or f["cost"] < best[0]["cost"]):
                    best = f, graphs[key]
        ce["note"] = "" if best else note
        if best is None:
            memory.pending.append(ce)
            continue
        f, g = best
        J = f["junction"]
        ce.update(coarse_cut=J + (g.r + cfg.coarse_out) * f["dir"], junction=J, petiole_dir=f["dir"], stem_xy=g.axis(J[2]), stem_r=g.r, petiole_r=0.002, plausible=True,
                  piece=stalk_piece(f["path"]), piece_cost=float(f["cost"]))
    return out, memory.P


# ------------------------------------------------------------------------------------------------ fusion with stable ids
@dataclass
class Track:
    id: str
    side: str
    cut: np.ndarray
    junction: np.ndarray
    dir: np.ndarray
    stem_xy: np.ndarray
    n: int = 1
    classes: list = field(default_factory=list)
    scores: list = field(default_factory=list)
    plausible: bool = False
    refined: bool = False
    centre: np.ndarray | None = None               # the marked leaflets themselves (odom), where the extra pictures look
    views: list = field(default_factory=list)      # camera places (odom) from which best.pt marked this leaf
    piece: np.ndarray | None = None                # the stalk 15 to 45 mm from the stem (odom, stem -> leaf), from the path with the lowest cost
    piece_cost: float = float("inf")

    def keep_piece(self, ce):
        """The best path so far; averaging two paths could leave the stalk."""
        if ce.get("piece") is not None and float(ce.get("piece_cost", 0.0)) < self.piece_cost:
            self.piece, self.piece_cost = np.array(ce["piece"], float), float(ce.get("piece_cost", 0.0))

    def seen_from(self, ce, apart=0.03):
        v = ce.get("view")
        if v is not None and all(np.linalg.norm(v - o) > apart for o in self.views):
            self.views.append(np.asarray(v, float))

    def confirmed(self, cfg):
        """Enough different views (candidates of the older straight-piece search carry no camera place and are not gated)."""
        strong = sum(s >= cfg.strong_score and str(c).lower() != "healthy" for c, s in zip(self.classes, self.scores))
        return self.refined or (self.route_trusted(cfg) and (not self.views or (len(self.views) >= cfg.confirm_views and strong >= cfg.strong_marks)))

    def route_trusted(self, cfg):
        """Trial G: the scan's route from the leaflet to the stem was cheap enough (no route at all: not judged here, as before)."""
        return self.refined or self.piece is None or self.piece_cost <= cfg.route_cost_max

    def add(self, ce):
        self.keep_piece(ce)
        w = self.n
        if ce.get("centre") is not None:
            c = np.asarray(ce["centre"], float)
            self.centre = c if self.centre is None else (self.centre * w + c) / (w + 1)
        self.cut = (self.cut * w + ce["coarse_cut"]) / (w + 1)
        self.junction = (self.junction * w + ce["junction"]) / (w + 1)
        d = self.dir * w + ce["petiole_dir"]
        self.dir = d / np.linalg.norm(d)
        self.stem_xy = (self.stem_xy * w + ce["stem_xy"]) / (w + 1)
        self.n += 1
        self.classes += ce["classes"]
        self.scores += ce["scores"]
        self.plausible = self.plausible or ce.get("plausible", False)


class LeafTracker:
    """Not-healthy leaf candidates of one station, fused across scan frames. Ids are stable and unique in the whole run: cam<station>_<side>_<k>
    (cam_smoke7: without the station, a leaf cut at stop 1 hid the leaf with the same id at stops 2 and 3). A refined track keeps its
    refined estimate (later coarse frames do not move it)."""

    def __init__(self, cfg: CamConfig, station=0):
        self.cfg = cfg
        self.station = int(station)
        self.tracks: dict[str, Track] = {}
        self._k = {"left": 0, "right": 0}

    def reset_side(self, side):
        side = side.lower()
        for tid in [t for t, tr in self.tracks.items() if tr.side == side and not tr.refined]:
            del self.tracks[tid]

    def add(self, side, cands):
        side = side.lower()
        n_new = 0
        for ce in cands:
            if not ce.get("not_healthy") or "coarse_cut" not in ce:
                continue
            best, bd = None, self.cfg.fuse_dist
            for tr in self.tracks.values():
                d = float(np.linalg.norm(tr.cut - ce["coarse_cut"]))
                if tr.side == side and d < bd:
                    best, bd = tr, d
            if best is not None:
                best.seen_from(ce, self.cfg.confirm_apart)
                if not best.refined:
                    best.add(ce)
                continue
            tid = f"cam{self.station}_{side}_{self._k[side]}"
            self._k[side] += 1
            self.tracks[tid] = Track(tid, side, np.array(ce["coarse_cut"], float), np.array(ce["junction"], float),
                                     np.array(ce["petiole_dir"], float), np.array(ce["stem_xy"], float), 1, list(ce["classes"]),
                                     list(ce["scores"]), bool(ce.get("plausible", False)),
                                     centre=None if ce.get("centre") is None else np.array(ce["centre"], float))
            self.tracks[tid].seen_from(ce)
            self.tracks[tid].keep_piece(ce)
            n_new += 1
        return n_new

    def leaves(self, cfg: CamConfig, area=0):
        """gateway_core.Leaf records (cut_world = odom), top-down order (upper leaves first, student decision 2026-12-06)."""
        out = []
        for k, tr in enumerate(sorted((t for t in self.tracks.values() if t.confirmed(self.cfg)), key=lambda t: -float(t.cut[2]))):
            out.append(Leaf(id=tr.id, area=area, side=tr.side, leaf_body="", cut_world=tr.cut.copy(), pitch=cfg.cut_pitch,
                            ref_q=np.zeros(4), petiole_dir_world=tr.dir.copy(), stem_xy=tr.stem_xy.copy(),
                            photo_class=majority_class(tr.classes, tr.scores), order=k))
        return out


def majority_class(classes, scores):
    w = {}
    for c, s in zip(classes, scores):
        w[c] = w.get(c, 0.0) + float(s)
    return max(w, key=w.get) if w else ""


# ------------------------------------------------------------------------------------------------ close-up viewpoint
class Seen(VoxelOccupancy):
    """Everything the camera has seen from this stop (5 mm voxels, odom): tells which close-up views are blocked by a leaf. Places never seen count as
    free, so a wrong guess costs one look, and that look adds the blocking leaf."""

    def __init__(self, vs=0.005):
        super().__init__(np.zeros((0, 3)), vs)

    def add(self, cloud):
        if len(cloud):
            self.keys.update(map(tuple, np.unique(np.floor(np.asarray(cloud, float) / self.vs).astype(int), axis=0)))


def to_bl_all(P, base_p, base_R):
    return (np.asarray(P, float) - base_p) @ base_R


# gripper in the tool frame (TCP, z = approach direction), m: boxes of the CAD parts, with 8 / 5 mm of room. CAD test platform: replace with the final design.
GRIPPER_BOXES = ((np.array([-0.091, -0.037, -0.178]), np.array([0.048, 0.049, -0.037])),          # wrist block
                 (np.array([-0.009, -0.012, -0.030]), np.array([0.011, 0.014, 0.018])))           # the two jaws


# the part of the gripper the camera itself sees (measured in 40 pictures of real_c2: x -35..0, y -25..25, z -50..15 mm), 5 mm of room
OWN_GRIPPER = (np.array([-0.040, -0.030, -0.055]), np.array([0.012, 0.030, 0.020]))


def camera_in_tool(kin, fk):
    """(R, p): camera frame -> tool frame (constant: both sit on the wrist link)."""
    q = np.array([0.2, 0.3, 0.6, 0.4])
    p, Rm = kin.fk(q)
    cp, cR = fk.pose(q[None])
    return Rm.T @ cR[0], Rm.T @ (cp[0] - p)


def without_own_gripper(depth, intr, cam_tool):
    """Depth picture without the robot's own gripper (NaN there): it must not be remembered as a leaf that blocks the view."""
    A, b = cam_tool
    v, u = np.indices(depth.shape)
    ray = np.stack([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, np.ones(depth.shape)], -1) @ A.T
    with np.errstate(invalid="ignore"):
        X = depth[..., None] * ray + b
        own = np.all((X >= OWN_GRIPPER[0]) & (X <= OWN_GRIPPER[1]), axis=-1)
    out = np.array(depth, float)
    out[own] = np.nan
    return out


def stalk_beside_stem(view, d):
    """0..1: how far the stalk moves away from the (vertical) main stem in the picture, per unit of its length. 0 = it lies in front of or behind the stem."""
    v, z = np.asarray(view, float) / np.linalg.norm(view), np.array([0.0, 0.0, 1.0])
    d = np.asarray(d, float) / np.linalg.norm(d)
    n = np.cross(v, z)
    if np.linalg.norm(n) < 0.2:                                          # looking along the stem: it is a spot, the whole sideways length counts
        return float(np.linalg.norm(np.cross(v, d)))
    return float(abs(d @ n) / np.linalg.norm(n))


def points_touched(kin, q, pts_bl):
    """How many of these points (base_link) the gripper would push at this arm pose."""
    if not len(pts_bl):
        return 0
    p, Rm = kin.fk(q)
    X = (pts_bl - p) @ Rm
    return int(sum(np.all((X >= lo) & (X <= hi), axis=1) for lo, hi in GRIPPER_BOXES).astype(bool).sum())


def close_up_views(kin, fk, track: Track, base_p, base_R, seen: Seen, cfg: CamConfig, used=(), q_near=None, rng_seed=0):
    """Reachable camera poses that look at the first piece of the stalk from the side, the least blocked first:
    [dict(q, visible 0..1, side, standoff, pitch)]. used: joint vectors already tried (near copies are left out)."""
    d = np.asarray(track.dir, float) / np.linalg.norm(track.dir)
    samples = [track.junction + a * d for a in (0.008, 0.012, 0.016, 0.020, 0.025)]
    to_bl = lambda p: base_R.T @ (np.asarray(p, float) - base_p)
    tgt, d_bl = to_bl(samples[1]), base_R.T @ d
    az = math.atan2(tgt[1], max(tgt[0], 1e-3)) if abs(tgt[1]) < 0.05 else math.copysign(math.pi / 2, tgt[1])
    sol = solve_views(fk, tgt, np.radians(cfg.look_pitches_deg), cfg.look_standoff, [az - 0.8, az, az + 0.8], seeds=4, iters=30, w_az=0.01, rng=np.random.default_rng(rng_seed))
    if cfg.look_samples > 0:                                             # many more poses: every wrist pitch and azimuth the arm can reach
        more = solve_views_seeded(fk, tgt, n_samples=cfg.look_samples, dist=(0.07, 0.25), standoff=(min(cfg.look_standoff) - 0.02, max(cfg.look_standoff)), max_angle_deg=40.0,
                                  max_seeds=400, iters=20, rng=np.random.default_rng(rng_seed))
        sol = {k: np.concatenate([sol[k], more[k]]) for k in ("q", "pos", "standoff", "pitch", "R")}
    tried = [fk.pose(np.asarray(o, float))[0][0] for o in used]
    occ = (np.array(sorted(seen.keys), float).reshape(-1, 3) + 0.5) * seen.vs
    occ = to_bl_all(occ[np.linalg.norm(occ - samples[1], axis=1) < 0.35], base_p, base_R) if len(occ) else occ
    cand = []
    for i in range(len(sol["q"])):
        q = sol["q"][i]
        if any(np.linalg.norm(sol["pos"][i] - o) < cfg.look_apart for o in tried):
            continue
        ray = tgt - sol["pos"][i]
        side = float(np.linalg.norm(np.cross(ray / np.linalg.norm(ray), d_bl)))
        if side < cfg.look_min_side:
            continue
        line = (np.asarray(track.junction, float), d)
        vis = min(visibility(base_R @ (sol["pos"][i] + e * sol["R"][i][:, 0]) + base_p, samples, seen, ignore_line=line, ignore_r=0.008) for e in (0.0, cfg.eye_base))
        push = points_touched(kin, q, occ)
        split = stalk_beside_stem(base_R @ ray, d)
        move = float(np.abs(q[1:3] - np.asarray(q_near, float)[1:3]).max()) if q_near is not None else 0.0
        cand.append(dict(q=q.copy(), visible=vis, side=side, standoff=float(sol["standoff"][i]), pitch=float(sol["pitch"][i]), push=push, split=split, cost=-2.0 * vis - side - cfg.look_split * min(split, 0.7) + 0.15 * move + 2.0 * sol["standoff"][i] + min(2.0, push / 800.0)))      # push: leaf points in the gripper's way, 0..1700 in the dense scene
    out = []
    for v in sorted(cand, key=lambda v: v["cost"]):                      # best first, near copies left out
        if not any(np.abs(v["q"] - o["q"]).max() < 0.15 for o in out):
            out.append(v)
    return out


# ------------------------------------------------------------------------------------------------ close-up refinement
def refine_cut(cloud, track: Track, cam_pos, cfg: CamConfig, crop=0.14):
    """One close-up cloud (odom) -> refined cut point. Local re-fit around the tracked petiole first (no neighbour can be picked up), a full
    stem + petiole fit as fallback; cut = clearest visible point 4-5 cm from the stem axis with the B8 clearance (choose_cut_distance).
    Returns (dict(cut, dir, junction, stem_xy, inliers, clearance, d) | None, reason_name, note)."""
    P = np.asarray(cloud, float)
    if len(P):
        P = P[np.linalg.norm(P - track.cut, axis=1) <= crop]
    if len(P) < 60:
        return None, "BLIND_ZONE_OR_OUT_OF_FOV", f"{len(P)} depth points within {crop} m of the coarse cut point"
    zj = float(track.junction[2])
    stem = steady_stem(P, track.stem_xy, zj)
    pet = same_petiole(track.junction, track.dir, find_petioles(P, stem, (zj - 0.06, zj + 0.06), tries=3))
    if pet is None:
        return None, "PETIOLE_NOT_FOUND", "petiole not found in the close-up"
    ch = choose_cut_distance(P, stem, pet, cam_pos)
    if ch is None:
        return None, "WINDOW_OR_B8_VIOLATION", f"no visible petiole point {CUT_WINDOW[0] * 100:.0f}-{CUT_WINDOW[1] * 100:.0f} cm from the stem with >= {CLEARANCE_B8 * 1e3:.0f} mm clearance"
    d = pet["d"] / np.linalg.norm(pet["d"])
    if d[:2] @ (track.dir[:2]) < 0:
        d = -d
    clearance = float(np.hypot(*(ch["cut"][:2] - np.asarray(stem["xy_at"](ch["cut"][2]), float))))
    return dict(cut=np.asarray(ch["cut"], float), dir=d, junction=np.asarray(ch["junction"], float),
                stem_xy=np.asarray(stem["xy_at"](ch["junction"][2]), float), inliers=int(ch["inliers"]), clearance=clearance,
                d=float(ch["d"]), r=float(pet["r"])), "OK", ""


def fuse_depth(frames):
    """Pixel-wise median of the valid depths of several frames from one camera pose; 0 where no frame has a value."""
    Z = np.stack([np.asarray(f, float) for f in frames])
    if len(Z) == 1:
        return np.nan_to_num(Z[0], nan=0.0)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)                  # pixels without any value
        return np.nan_to_num(np.nanmedian(np.where(Z > 0, Z, np.nan), axis=0), nan=0.0)


def keep_near(depth, intr, T, centre, radius):
    """The depth image with only the points within `radius` of `centre` (odom): leaves hanging in front of the joint are no stalk."""
    d = np.where(np.isfinite(depth), depth, 0.0)
    v, u = np.nonzero(d > 0)
    P = intr.unproject(u.astype(float), v.astype(float), d[v, u])
    far = np.linalg.norm(P - T[:3, :3].T @ (np.asarray(centre, float) - T[:3, 3]), axis=1) > radius
    d = d.copy()
    d[v[far], u[far]] = 0.0
    return d


def _trace_input(intr, T, junction, d):
    """(K, seed pixel, unit hint, share of the stalk seen from the side) of a stalk that starts at `junction` (odom) along d."""
    R, p = T[:3, :3], T[:3, 3]
    a, b = (R.T @ (np.asarray(x, float) - p) for x in (junction, np.asarray(junction, float) + 0.02 * np.asarray(d, float)))
    if a[2] <= 0.01 or b[2] <= 0.01:
        return None
    px = [np.array([intr.fx * q[0] / q[2] + intr.cx, intr.fy * q[1] / q[2] + intr.cy]) for q in (a, b)]
    v = px[1] - px[0]
    side = float(np.linalg.norm(v)) * a[2] / intr.fx / 0.02
    return (intr.fx, intr.fy, intr.cx, intr.cy), px[0], v / max(float(np.linalg.norm(v)), 1e-9), side


def _axis_point(p_cam, radius):
    """The tracer measures the stalk's front surface; the axis is one radius further along the line of sight."""
    return p_cam + radius * p_cam / np.linalg.norm(p_cam)


def _path_points(path, intr, T, radius):
    """The traced centre line (odom), on the stalk's axis."""
    return np.array([T[:3, :3] @ _axis_point(np.array([(u - intr.cx) * z / intr.fx, (v - intr.cy) * z / intr.fy, z]), radius) + T[:3, 3] for u, v, _, z in path])


def along_path(Q, s):
    """(point at the distance s along the polyline Q, direction there = the chord of the 8 mm around it). Q is a little noisy, so it is smoothed first."""
    Q = np.asarray(Q, float)
    S = np.linalg.norm(Q - Q[0], axis=1)                                 # distance from the start: the noise of a fine path would make its summed length too long
    near = np.abs(S - s) <= 0.004
    if near.sum() < 4:
        j = int(np.argmin(np.abs(S - s)))
        d = Q[j] - Q[0]
        return Q[j], d / max(float(np.linalg.norm(d)), 1e-9)
    P = Q[near]
    c = P.mean(0)
    u = np.linalg.svd(P - c)[2][0]
    u = u if u @ (P[-1] - P[0]) > 0 else -u
    return c + u * float((s - S[near].mean())), u


def cloud_near(depth, intr, T, p, cfg, r=0.10):
    P = cloud_from_depth(depth, intr, T, 1, cfg.max_range)
    return P[np.linalg.norm(P - np.asarray(p, float), axis=1) <= r] if len(P) else P


THIN = dict(voxel=0.001, min_on=700)     # 74 close-ups of real_c11 and c13 (simulation): main stem 23 right, 3 wrong; random thinning 20 and 8


def start_from_piece(piece, axis_xy, zj, max_shift=0.03):
    """(joint on the main stem's axis, direction of the stalk there) from the known piece of the stalk (odom, stem -> leaf) and the stem's axis_xy(z).
    The first centimetre of the piece is continued in a straight line to where it passes the axis; its height may differ by max_shift at most from the scan's joint."""
    Q = np.asarray(piece, float)
    near = Q[np.linalg.norm(Q - Q[0], axis=1) <= 0.012]
    t = (near if len(near) >= 3 else Q[:3])
    t = t[-1] - t[0]
    t /= np.linalg.norm(t)
    h = float(t[:2] @ t[:2])
    z = float(Q[0][2])
    for _ in range(3):                                                   # the axis may lean: its place depends on the height
        s = float((Q[0][:2] - axis_xy(z)) @ t[:2]) / h if h > 0.04 else 0.0      # a nearly upright piece says nothing about the height of the joint
        z = min(max(float(Q[0][2] - s * t[2]), zj - max_shift), zj + max_shift)
    J = np.r_[axis_xy(z), z]
    d = Q[0] - J
    return J, d / max(float(np.linalg.norm(d)), 1e-9)


def refine_cut_trace(depth, intr, T, track: Track, cfg: CamConfig, crop=0.14):
    """One (fused) close-up depth image -> cut point between the main stem and the first side branch, on the stalk's axis (odom).
    Same return as refine_cut. The stem is fitted again in the close-up to place the start of the trace on its axis."""
    if cfg.from_leaf and track.piece is not None:
        r, reason, note = _cut_from_leaf(depth, intr, T, track, cfg)
        if r is not None or reason == "WINDOW_OR_B8_VIOLATION":
            return r, reason, note
    P = cloud_from_depth(depth, intr, T, 1, cfg.max_range)
    if len(P):
        P = P[np.linalg.norm(P - track.cut, axis=1) <= crop]
    if len(P) < 60:
        return None, "BLIND_ZONE_OR_OUT_OF_FOV", f"{len(P)} depth points within {crop} m of the coarse cut point"
    zj = float(track.junction[2])
    stem = steady_stem(P, track.stem_xy, zj)
    xy = np.asarray(stem["xy_at"](zj), float)
    if np.hypot(*(xy - track.stem_xy)) > 0.02:                           # the close-up does not show this stem clearly
        xy = np.asarray(track.stem_xy, float)
    again = tall_stem(cloud_near(depth, intr, T, track.junction, cfg), track.stem_xy, zj, **(THIN if cfg.stem_thin else {})) if cfg.stem_again else None
    if again is not None:
        stem, xy = again, np.asarray(again["xy_at"](zj), float)
    J = np.array([xy[0], xy[1], zj])
    d0 = np.asarray(track.dir, float) / np.linalg.norm(track.dir)
    begins = [(J, d0)]                                                   # (joint, direction) the trace starts from; both are tried, the starts that agree decide
    if cfg.piece_start and track.piece is not None:
        begins.insert(0, start_from_piece(track.piece, (lambda z: np.asarray(again["xy_at"](z), float)) if again is not None else (lambda z: xy), zj))
    first = None
    for a in cfg.turn_deg:
        c, sn = math.cos(math.radians(a)), math.sin(math.radians(a))
        tries = []
        for Jb, db in begins:
            side = np.cross(Jb - T[:3, 3], db)                           # sideways in the picture, across the stalk
            side /= max(float(np.linalg.norm(side)), 1e-9)
            ax = np.cross(side, db) / max(float(np.linalg.norm(np.cross(side, db))), 1e-9)
            d, sd = c * db + sn * np.cross(ax, db), c * side + sn * np.cross(ax, side)
            for k in (0, -1, 1, -2, 2)[:max(1, int(cfg.seed_starts))]:
                r, why, note = _one_cut_trace(depth, intr, T, Jb, Jb + cfg.seed_out * d + k * cfg.seed_step * sd, d, stem, cfg)
                tries.append((None if r is None else dict(r, J=Jb), why, note))
        good = [r for r, _, _ in tries if r is not None and r["clearance"] <= cfg.max_room]
        near = [[o for o in good if np.linalg.norm(o["cut"] - r["cut"]) <= cfg.seed_agree] for r in good]
        best = max(range(len(good)), key=lambda k: len(near[k])) if good else None
        if good and len(near[best]) >= min(cfg.seed_min, len(tries)):
            break
        first = first or ((None, "PETIOLE_NOT_FOUND", f"only {len(near[best])} of {len(tries)} starts lead to the same cut point") if good else
                          (None, "PETIOLE_NOT_FOUND", "the traced cut lies too far from the main stem") if any(t[0] is not None for t in tries) else tries[0])
    else:
        return first
    mid = np.median([o["cut"] for o in near[best]], axis=0)
    r = min(near[best], key=lambda o: float(np.linalg.norm(o["cut"] - mid)))
    J = r.pop("J")
    # room to the main stem: the smaller of both estimates. The stem fitted in the close-up can tilt away: mission real_c5 believed 15 mm, the scan's stem said
    # 5.7 mm, the truth was 9.5 mm from the stem's axis (3 mm from its surface), and the blade closed there.
    # A stem seen over 64 mm or more at this height replaces the scan's value (a leaning stem: the scan was 14 mm off and the blade closed on the stem, real_c13).
    room = r["clearance"] if again is not None else min(r["clearance"], float(np.hypot(*(r["cut"][:2] - np.asarray(track.stem_xy, float)))))
    need = max(float(r["stem_r"]), cfg.stem_r_min) + cfg.min_stem_gap
    if room < need:
        return None, "WINDOW_OR_B8_VIOLATION", f"the cut is only {1e3 * room:.1f} mm from the main stem's axis (needs {1e3 * need:.1f})"
    return dict(r, clearance=room, junction=J, stem_xy=xy, method="stem", stem_seen=again is not None, agree=len(near[best]), d=float(np.linalg.norm(r["cut"] - J))), "OK", ""


def _cut_from_leaf(depth, intr, T, track: Track, cfg: CamConfig):
    """The walk from the known piece of the stalk to the main stem, in odom: same return as refine_cut_trace. The stem is the one the walk met, not the scan's."""
    R, p = T[:3, :3], T[:3, 3]
    zj = float(track.junction[2])
    s = tall_stem(cloud_near(depth, intr, T, track.junction, cfg), track.stem_xy, zj, voxel=0.001, min_on=700)     # 74 close-ups of real_c11 and c13: 23 right, 3 wrong (random thinning, 180: 20 and 8)
    if s is not None:
        s = ((np.r_[np.asarray(s["xy_at"](zj), float), zj] - p) @ R, np.asarray(s["d"], float) @ R, float(s["r"]))
    t = trace_to_stem(depth, (intr.fx, intr.fy, intr.cx, intr.cy), (np.asarray(track.piece, float) - p) @ R, R.T @ np.array([0.0, 0.0, 1.0]), stem=s)
    if not t.ok:
        return None, "PETIOLE_NOT_FOUND", f"walk from the leaf: {t.reason}"
    c, u, cut, e = R @ t.stem_axis[0] + p, R @ t.stem_axis[1], R @ t.cut_3d + p, R @ t.edge_3d + p
    if abs(u[2]) < 0.7:
        return None, "PETIOLE_NOT_FOUND", "walk from the leaf: what it met is not upright"

    def axis(z):
        return c + u * (z - c[2]) / u[2]
    J = axis(float(e[2]))
    room = float(np.hypot(*(cut - axis(float(cut[2])))[:2]))
    if room > cfg.max_room:
        return None, "PETIOLE_NOT_FOUND", "walk from the leaf: the cut lies too far from the main stem"
    need = max(t.stem_r, cfg.stem_r_min) + cfg.min_stem_gap
    if room < need:
        return None, "WINDOW_OR_B8_VIOLATION", f"the cut is only {1e3 * room:.1f} mm from the main stem's axis (needs {1e3 * need:.1f})"
    return dict(cut=cut, dir=R @ t.direction, inliers=len(t.path) * 10, clearance=room, r=0.5e-3 * float(np.median([q[2] for q in t.path[:10]])), stem_r=t.stem_r,
                branch_seen=bool(t.branch_seen), junction=J, stem_xy=J[:2], method="leaf", stem_seen=True, agree=0, d=float(np.linalg.norm(cut - J))), "OK", ""


def _one_cut_trace(depth, intr, T, J, start, d0, stem, cfg):
    """The graded stalk tracer (trace_vote) from one start point -> (dict | None, reason, note)."""
    inp = _trace_input(intr, T, start, d0)
    if inp is None or not (0 <= inp[1][0] < depth.shape[1] and 0 <= inp[1][1] < depth.shape[0]):
        return None, "BLIND_ZONE_OR_OUT_OF_FOV", "the joint is outside the picture"
    if inp[3] < 0.35:
        return None, "PETIOLE_NOT_FOUND", "the camera looks along the stalk"
    r = trace_vote(keep_near(depth, intr, T, J, cfg.near_joint), *inp[:3], TracerConfig())
    if not r.ok:
        return None, "PETIOLE_NOT_FOUND", f"stalk trace: {r.reason}"
    e = T[:3, :3] @ r.edge_3d + T[:3, 3]
    if np.linalg.norm(e - J) > cfg.max_start:
        return None, "PETIOLE_NOT_FOUND", f"the traced stalk starts {1e3 * np.linalg.norm(e - J):.0f} mm from the joint"
    rad = 0.5e-3 * float(np.median([q[2] for q in r.path[:10]]))
    Q = _path_points(r.path, intr, T, rad)
    out = np.hypot(*(Q[:, :2] - np.array([stem["xy_at"](q[2]) for q in Q], float)).T) >= float(stem["r"])
    if not out.any():
        return None, "PETIOLE_NOT_FOUND", "the trace stays on the main stem"
    k = int(np.argmax(out))
    e = Q[k]                                                             # a thin stem looks like a stalk to the tracer: start where the trace leaves the fitted stem
    off = max(0.0, float(np.hypot(*(e[:2] - np.asarray(stem["xy_at"](e[2]), float)))) - float(stem["r"]))      # how far from the stem's surface the trace begins
    if cfg.start_gap > 0 and off > cfg.start_gap:
        return None, "PETIOLE_NOT_FOUND", f"the stalk is hidden next to the main stem (the trace begins {1e3 * off:.0f} mm out)"
    if r.branch_seen:
        b = T[:3, :3] @ _axis_point(r.branch_3d, rad) + T[:3, 3]
        cut, d, gap = 0.5 * (e + b), b - e, float(np.linalg.norm(b - e))
        if gap < 1e-3 * TracerConfig().min_gap or d @ (T[:3, :3] @ r.direction) <= 0:
            return None, "PETIOLE_NOT_FOUND", f"the first branch is only {1e3 * gap:.0f} mm from the stem"
    else:
        d = T[:3, :3] @ r.direction
        cut = e + 1e-3 * TracerConfig().default_cut * d / np.linalg.norm(d)
    if cfg.max_out > 0 and off + np.linalg.norm(cut - e) > cfg.max_out:
        far = float(np.linalg.norm(cut - e))
        for s in np.r_[np.arange(max(0.0, cfg.max_out - off), far, 0.0005), far]:
            cut, d = along_path(Q[k:], s)
            if np.hypot(*(cut[:2] - np.asarray(stem["xy_at"](cut[2]), float))) >= cfg.max_out_room:
                break
    clearance = float(np.hypot(*(cut[:2] - np.asarray(stem["xy_at"](cut[2]), float))))
    return dict(cut=cut, dir=d / np.linalg.norm(d), inliers=len(r.path) * 10, clearance=clearance, r=rad, stem_r=float(stem["r"]), branch_seen=bool(r.branch_seen), path=Q[k:]), "OK", ""


def second_view_agrees(earlier, cut, cam, cfg: CamConfig, refined=None):
    """Main stem not visible in the close-up: its place is then only the scan's value, up to 14 mm wrong. One such picture is not enough; a cut point within
    unseen_agree of one measured from another camera place (or of the accepted one) is. The measurement is kept in `earlier` for the next angle."""
    cut, cam = np.asarray(cut, float), np.asarray(cam, float)
    ok = refined is not None and np.linalg.norm(cut - refined) <= cfg.unseen_agree
    ok = ok or any(np.linalg.norm(cut - c) <= cfg.unseen_agree and np.linalg.norm(cam - p) > 0.03 for c, p in earlier)
    earlier.append((cut, cam))
    return bool(ok)


def measure_cut_trace(depth, intr, T, refined, reach=0.008, max_move=0.006):
    """One fresh measurement of an already refined cut point from one depth frame: the traced stalk near that point, or None when this frame does not
    show it. Like measure_cut it never falls back to the old point."""
    inp = _trace_input(intr, T, refined["junction"], refined["dir"])
    if inp is None or inp[3] < 0.35:
        return None
    r = trace(keep_near(depth, intr, T, refined["junction"], 0.06), *inp[:3], TracerConfig(fan=(-12, 0, 12)))
    if len(r.path) < 5:
        return None
    Q = _path_points(r.path, intr, T, refined["r"])
    near = Q[np.linalg.norm(Q - refined["cut"], axis=1) <= reach]
    if len(near) < 5:
        return None
    c = np.median(near, axis=0)
    p = nearest_point_on_axis(c, refined["dir"], refined["cut"])
    return p if np.linalg.norm(p - refined["cut"]) <= max_move else None


def measure_cut(cloud, refined, max_angle_deg=10.0, rms_max=0.00035):
    """One fresh measurement of an already refined cut point (the point of the re-fitted axis nearest to it), or None when this frame does not
    show the petiole clearly. Never falls back to the old point: the alignment check would then compare the estimate with itself."""
    loc = refit_known(cloud, refined["junction"], refined["dir"], refined["r"])
    if loc is None or loc["rms"] > rms_max or not PETIOLE_D[0] <= 2 * loc["r"] <= PETIOLE_D[1]:
        return None
    if abs(float(loc["d"] @ refined["dir"])) < np.cos(np.radians(max_angle_deg)):
        return None
    return nearest_point_on_axis(loc["p0"], loc["d"], refined["cut"])


def leaf_still_there(depth, intr, T, cut, d, lo=0.008, hi=0.035, tol=0.012):
    """(share of the stalk beyond the cut that this picture can judge, share of the judged part where the stalk is still there). A place counts as judged only
    when the camera measured something there: at the stalk's distance (still there) or further away (gone). No depth, a nearer leaf or outside the picture
    = not judged, so an empty picture is never taken for a detached leaf (mission real_c2)."""
    d = np.asarray(d, float) / np.linalg.norm(d)
    n, seen_n, there = 0, 0, 0
    for t in np.arange(lo, hi + 1e-9, 0.002):
        a = T[:3, :3].T @ (np.asarray(cut, float) + t * d - T[:3, 3])
        n += 1
        if a[2] <= 0.02:
            continue
        u, v = int(round(intr.fx * a[0] / a[2] + intr.cx)), int(round(intr.fy * a[1] / a[2] + intr.cy))
        if not (3 <= u < depth.shape[1] - 3 and 3 <= v < depth.shape[0] - 3):
            continue
        w = depth[v - 3:v + 4, u - 3:u + 4]
        w = w[np.isfinite(w) & (w > 0)]
        if len(w) < 10:
            continue
        near = np.abs(w - a[2]) <= tol
        if near.mean() >= 0.2:
            seen_n, there = seen_n + 1, there + 1
        elif np.median(w) > a[2] + tol:
            seen_n += 1
    return seen_n / max(n, 1), there / max(seen_n, 1)


def petiole_points_beyond(cloud, cut, d, r=0.004, lo=0.008, hi=0.035):
    """Points of the petiole on the LEAF side of the cut (between lo and hi metres beyond it along d, within r of the axis). After a cut the
    leaf falls and this count drops (VERIFY_DETACHED evidence; the stub between the stem and the cut stays)."""
    P = np.asarray(cloud, float)
    if not len(P):
        return 0
    d = np.asarray(d, float) / np.linalg.norm(d)
    rel = P - np.asarray(cut, float)
    t = rel @ d
    rad = np.linalg.norm(rel - np.outer(t, d), axis=1)
    return int(np.sum((t >= lo) & (t <= hi) & (rad <= r)))


def nearest_point_on_axis(p0, d, p):
    d = np.asarray(d, float) / np.linalg.norm(d)
    return np.asarray(p0, float) + float((np.asarray(p, float) - p0) @ d) * d
