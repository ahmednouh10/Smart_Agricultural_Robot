"""Unit tests of the camera perception gateway core (step 6, Phase 2). Synthetic data only: no simulator, no model, no ROS."""
import math
import os
import subprocess

import numpy as np
import pytest
from ament_index_python.packages import get_package_prefix

from greenhouse_a5_bringup import cam_gateway_core as C

URDF_CHAIN = """<robot name="t">
  <link name="wrist_link"/><link name="cam"/><link name="cam_color"/><link name="camera_color_optical_frame"/>
  <joint name="j1" type="fixed"><parent link="wrist_link"/><child link="cam"/><origin xyz="0.1 0 0.05" rpy="0 0 0"/></joint>
  <joint name="j2" type="fixed"><parent link="cam"/><child link="cam_color"/><origin xyz="0 0.02 0" rpy="0 0 1.5707963"/></joint>
  <joint name="j3" type="fixed"><parent link="cam_color"/><child link="camera_color_optical_frame"/><origin xyz="0 0 0" rpy="-1.5707963 0 -1.5707963"/></joint>
</robot>"""


def test_camera_chain_composes_fixed_joints():
    R, p = C.camera_in_wrist(URDF_CHAIN)
    assert np.allclose(p, [0.1, 0.02, 0.05], atol=1e-9)          # j2 offset is in the cam frame (no rotation yet)
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)
    assert np.isclose(np.linalg.det(R), 1.0)


def test_camera_chain_positive_control_missing_frame():
    with pytest.raises(ValueError):
        C.camera_in_wrist(URDF_CHAIN, frame="no_such_frame")


def cand(cut, d=(0.0, -1.0, 0.0), cls="Late Blight"):
    cut = np.asarray(cut, float)
    return dict(not_healthy=True, coarse_cut=cut, junction=cut - 0.045 * np.asarray(d), petiole_dir=np.asarray(d, float),
                stem_xy=(cut - 0.045 * np.asarray(d))[:2], classes=[cls], scores=[0.8], plausible=True)


def test_tracker_fuses_close_cuts_and_keeps_ids():
    tr = C.LeafTracker(C.CamConfig())
    assert tr.add("left", [cand([1.0, 0.45, 0.4])]) == 1
    assert tr.add("left", [cand([1.01, 0.45, 0.4]), cand([1.0, 0.45, 0.55])]) == 1     # first fuses, second is new
    ids = sorted(tr.tracks)
    assert ids == ["cam0_left_0", "cam0_left_1"]
    assert tr.tracks["cam0_left_0"].n == 2 and np.allclose(tr.tracks["cam0_left_0"].cut, [1.005, 0.45, 0.4])
    leaves = tr.leaves(C.CamConfig())
    assert [lf.id for lf in leaves] == ["cam0_left_1", "cam0_left_0"]                      # top-down order
    assert all(lf.pitch == pytest.approx(C.CamConfig().cut_pitch) for lf in leaves)


def test_route_check_off_by_default_and_drops_unclear_routes_when_set():
    """Trial G (RULES, 2026-12-20): a record whose best route from the leaflet to the stem is costly is not cut; a record without a route is not affected."""
    piece = np.array([[1.0, 0.45, 0.4], [1.0, 0.43, 0.4], [1.0, 0.41, 0.4]])
    tr = C.LeafTracker(C.CamConfig())
    tr.add("left", [dict(cand([1.0, 0.45, 0.4]), piece=piece, piece_cost=0.45), dict(cand([1.0, 0.45, 0.6]), piece=piece, piece_cost=0.10), cand([1.0, 0.45, 0.8])])
    assert len(tr.leaves(C.CamConfig())) == 3                                            # off: every record is cut, as before
    on = C.CamConfig(route_cost_max=0.30)
    tr.cfg = on
    assert sorted(lf.id for lf in tr.leaves(on)) == ["cam0_left_1", "cam0_left_2"]        # 0.45 dropped, 0.10 kept, no route kept
    assert not tr.tracks["cam0_left_0"].route_trusted(on) and tr.tracks["cam0_left_1"].route_trusted(on) and tr.tracks["cam0_left_2"].route_trusted(on)
    tr.tracks["cam0_left_0"].refined = True                                              # a close-up already measured it: the scan's route no longer matters
    assert len(tr.leaves(on)) == 3
    assert not tr.tracks["cam0_left_1"].route_trusted(C.CamConfig(route_cost_max=0.0))   # positive control: 0 trusts no route of an unmeasured record


def test_tracker_sides_never_mix_and_refined_track_is_frozen():
    tr = C.LeafTracker(C.CamConfig())
    tr.add("left", [cand([1.0, 0.45, 0.4])])
    tr.add("right", [cand([1.0, 0.45, 0.4])])
    assert len(tr.tracks) == 2
    tr.tracks["cam0_left_0"].refined = True
    tr.add("left", [cand([1.02, 0.45, 0.4])])
    assert np.allclose(tr.tracks["cam0_left_0"].cut, [1.0, 0.45, 0.4])
    tr.reset_side("left")
    assert "cam0_left_0" in tr.tracks                                                    # refined tracks survive a reset


def test_healthy_or_cutless_candidates_are_not_tracked():
    tr = C.LeafTracker(C.CamConfig())
    c = cand([1.0, 0.45, 0.4]); c["not_healthy"] = False
    c2 = dict(not_healthy=True, centre=np.zeros(3), classes=[], scores=[])
    assert tr.add("left", [c, c2]) == 0 and not tr.tracks


def marked(scores, classes=None, places=3):
    return C.Track("cam1_left_0", "left", np.zeros(3), np.zeros(3), np.array([0, -1.0, 0]), np.zeros(2), classes=classes or ["Early Blight"] * len(scores),
                   scores=list(scores), views=[np.array([0.05 * k, 0.0, 0.0]) for k in range(places)])


def test_a_leaf_needs_two_places():
    cfg = C.CamConfig()
    assert marked([0.30, 0.45], places=2).confirmed(cfg)                                                          # student 2026-12-19: about 70 % right is good enough
    assert not marked([0.63, 0.50], places=1).confirmed(cfg)
    strict = C.CamConfig(strong_marks=2, confirm_views=3)                                                         # the stricter rule stays available
    assert marked([0.63, 0.37, 0.50]).confirmed(strict) and not marked([0.30, 0.45, 0.61, 0.31], places=4).confirmed(strict)


def cylinder(axis_p0, axis_d, r, length, n=4000, rng=None):
    rng = rng or np.random.default_rng(0)
    d = np.asarray(axis_d, float) / np.linalg.norm(axis_d)
    a = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0]); a /= np.linalg.norm(a)
    b = np.cross(d, a)
    t = rng.uniform(0, length, n); th = rng.uniform(-math.pi / 2, math.pi / 2, n)      # the visible half
    return np.asarray(axis_p0) + np.outer(t, d) + r * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b))


def test_find_row_stems_on_a_synthetic_row():
    cfg = C.CamConfig()
    pts = [cylinder([x, 0.5, 0.25], [0, 0, 1], 0.005, 0.5, 3000, np.random.default_rng(i)) for i, x in enumerate((1.15, 1.60, 2.05))]
    clutter = np.random.default_rng(9).uniform([1.0, 0.42, 0.3], [2.2, 0.58, 0.7], (1500, 3))
    stems = C.find_row_stems(np.vstack(pts + [clutter]), "left", cfg)
    assert len(stems) == 3
    assert np.allclose([s[0] for s in stems], [1.15, 1.60, 2.05], atol=0.01)


def test_expected_stems_fill_the_hidden_plant():
    """real_c6, stop 3 left: only the plant at 5.66 was found, out of reach; the hidden one stands at 5.20."""
    cfg = C.CamConfig(stem_line_y=0.46)
    g = C.expected_stems([np.array([5.657, 0.4495])], 4.98, "left", cfg)
    assert len(g) == 2 and min(abs(p[0] - 5.20) for p in g) < 0.02 and all(p[1] == 0.46 for p in g)
    assert len(C.expected_stems([], 1.0, "right", cfg)) == 2 and C.expected_stems([], 1.0, "right", cfg)[0][1] == -0.46


def test_a_gap_in_front_of_the_arm_is_looked_at_although_another_plant_is_in_reach():
    """real_c14, stop 3 left: the plant at 5.64 was found, the sick one at 5.20 was hidden and nobody looked for it."""
    cfg = C.CamConfig(stem_line_y=0.46)
    miss = lambda f, x: C.missing_plants(C.expected_stems(f, x, "left", cfg), f, x, cfg)      # noqa: E731
    assert [round(float(g[0]), 2) for g in miss([np.array([5.642, 0.457])], 4.97)] == [5.19]
    assert miss([np.array([1.60, 0.46]), np.array([2.04, 0.456])], 1.36) == []                  # nothing missing in front of the arm


@pytest.mark.parametrize("shift", (-0.055, 0.0, 0.05))
def test_find_row_stems_when_the_heading_has_drifted(shift):
    """real_c7, stop 3: odometry had turned 0.9 deg, the row stood 5 cm beside the expected line and clear stems were thrown away."""
    cfg = C.CamConfig()
    stem = lambda x, y, n, i: cylinder([x, y, 0.30], [0, 0, 1], 0.005, 0.4, n, np.random.default_rng(i))      # noqa: E731
    cl = np.vstack([stem(1.15, 0.5 + shift, 900, 1), stem(1.60, 0.5 + shift, 2400, 2), stem(1.72, 0.5 + shift - 0.08, 2700, 3)])      # the third: a leaf edge, not a plant
    st, dy = C.find_row_stems(cl, "left", cfg, with_line=True)
    assert np.allclose([s[0] for s in st], [1.15, 1.60], atol=0.01) and abs(dy - shift) < 0.006


def test_find_row_stems_positive_control_off_line():
    stems = C.find_row_stems(cylinder([1.5, 0.60, 0.25], [0, 0, 1], 0.005, 0.5), "left", C.CamConfig())
    assert stems == []                                                                  # 10 cm behind the stem line: not a row stem


def test_petiole_points_beyond_detects_a_missing_leaf_side():
    cut, d = np.array([1.0, 0.44, 0.40]), np.array([0.0, -1.0, 0.0])
    full = cylinder(cut - 0.05 * d, d, 0.0025, 0.10)
    stub = full[(full - cut) @ d < 0]
    assert C.petiole_points_beyond(full, cut, d) > 200
    assert C.petiole_points_beyond(stub, cut, d) == 0


def test_refine_cut_on_synthetic_stem_and_petiole():
    stem_xy = np.array([1.0, 0.50])
    d = np.array([0.2, -1.0, 0.05]); d /= np.linalg.norm(d)
    J = np.array([stem_xy[0], stem_xy[1], 0.40]) + 0.0055 * np.array([0, -1.0, 0])
    cloud = np.vstack([cylinder([1.0, 0.5, 0.25], [0, 0, 1], 0.0055, 0.4, 6000), cylinder(J, d, 0.0025, 0.10, 4000, np.random.default_rng(3))])
    tr = C.Track("cam0_left_0", "left", J + 0.05 * d, J, d, stem_xy.copy())
    r, reason, note = C.refine_cut(cloud, tr, cam_pos=np.array([1.0, 0.30, 0.45]), cfg=C.CamConfig())
    assert reason == "OK", note
    off_axis = np.linalg.norm(np.cross(r["cut"] - J, d))
    assert off_axis < 0.002 and 0.035 <= r["d"] <= 0.051 and r["clearance"] >= 0.026


def test_refine_cut_reports_blind_zone():
    tr = C.Track("cam0_left_0", "left", np.array([1.0, 0.45, 0.4]), np.array([1.0, 0.49, 0.4]), np.array([0, -1.0, 0]), np.array([1.0, 0.5]))
    r, reason, _ = C.refine_cut(np.zeros((0, 3)), tr, np.zeros(3), C.CamConfig())
    assert r is None and reason == "BLIND_ZONE_OR_OUT_OF_FOV"


def trace_view(leaf=False, n_gap=0.020, front=False):
    """Close-up depth image of a stem with one stalk and its first side branch n_gap from the stem surface, seen from 13 cm. Returns (depth, intr, T, track, true cut, d)."""
    from greenhouse_perception.camera_model import Intrinsics
    intr = Intrinsics.from_fovy()
    d = np.array([0.80, 0.0, -0.60]); J = np.array([1.0, 0.46, 0.40]); rs, rp = 0.005, 0.0025
    edge = J + rs / d[0] * d; B = edge + n_gap * d
    side = np.array([0.35, 0.0, 0.94])
    P = [cylinder([1.0, 0.46, 0.30], [0, 0, 1], rs, 0.20, 250000), cylinder(J, d, rp, 0.07, 90000), cylinder(B, side, 0.002, 0.03, 40000)]
    if front:                                                                 # the half of the stem the camera sees (cylinder() draws the far half of an upright one)
        P[0] = cylinder([1.0, 0.46, 0.50], [0, 0, -1], rs, 0.20, 250000)
    if leaf:
        g = np.random.default_rng(1); P.append(np.c_[g.uniform(1.004, 1.06, 250000), np.full(250000, 0.425), g.uniform(0.34, 0.41, 250000)])
    P = np.vstack(P)
    T = np.eye(4); T[:3, :3] = np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]]); T[:3, 3] = [1.01, 0.33, 0.395]      # looks along +y, image right = +x
    u, v, z = intr.project((P - T[:3, 3]) @ T[:3, :3]); u, v = np.rint(u).astype(int), np.rint(v).astype(int)
    ok = (u >= 0) & (u < intr.width) & (v >= 0) & (v < intr.height) & (z > 0.07); o = np.argsort(-z[ok])
    dep = np.zeros((intr.height, intr.width)); dep[v[ok][o], u[ok][o]] = z[ok][o]
    tr = C.Track("cam0_left_0", "left", J + 0.045 * d, J + np.array([0.0, 0.0, 0.002]), d, J[:2] + np.array([0.002, 0.0]))
    return dep, intr, T, tr, 0.5 * (edge + B), d


def test_refine_cut_trace_cuts_between_stem_and_first_branch():
    dep, intr, T, tr, cut, d = trace_view()
    r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig())
    assert reason == "OK", note
    assert np.linalg.norm(r["cut"] - cut) < 0.004 and r["branch_seen"]
    assert np.degrees(np.arccos(abs(r["dir"] @ d))) < 12
    p = C.measure_cut_trace(dep, intr, T, r)                              # the alignment check sees the same point again
    assert p is not None and np.linalg.norm(p - r["cut"]) < 0.002


def test_refine_cut_trace_refuses_a_stalk_behind_a_leaf():
    dep, intr, T, tr, cut, d = trace_view(leaf=True)
    r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig())
    assert r is None and reason == "PETIOLE_NOT_FOUND", note


def test_refine_cut_trace_refuses_a_cut_beside_the_main_stem():
    """real_c5: the stem fitted in the close-up was believed, the scan's stem was only 5.7 mm from the cut. The smaller of both counts."""
    dep, intr, T, tr, cut, d = trace_view()
    good, _, _ = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig())
    assert good is not None
    tr.stem_xy = good["cut"][:2] - np.array([0.0057, 0.0])
    r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(stem_again=False))      # no long piece of stem in the picture: the scan's value counts too
    assert r is None and reason == "WINDOW_OR_B8_VIOLATION", note


def test_leaning_stem_is_measured_again_at_the_height_of_the_leaf():
    """real_c13: the scan's stem was 14 mm beside the true one at the leaf's height, the blade closed 0.5 mm from the stem's axis."""
    dep, intr, T, tr, cut, d = trace_view()
    J = tr.junction.copy()
    for shift in (-0.014, 0.014):
        tr.stem_xy, tr.junction = J[:2] + np.array([shift, 0.0]), J + np.array([shift, 0.0, 0.0])
        s = C.tall_stem(C.cloud_near(dep, intr, T, tr.junction, C.CamConfig()), tr.stem_xy, 0.40)
        assert s is not None and np.linalg.norm(np.asarray(s["xy_at"](0.40)) - [1.0, 0.46]) < 0.002
        r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig())
        assert reason == "OK" and np.linalg.norm(r["cut"] - cut) < 0.004, note
    assert C.tall_stem(np.zeros((0, 3)), J[:2], 0.40) is None
    stub = cylinder([1.0, 0.46, 0.38], [0, 0, 1], 0.005, 0.04, 4000)                          # 4 cm of stem: too short to trust
    assert C.tall_stem(stub, J[:2], 0.40) is None


def test_the_known_piece_of_the_stalk_is_kept():
    """Design 2026-12-19: the scan's path from the stem to the leaf, 15 to 45 mm out, is where the close-up starts to look."""
    d = np.array([0.6, -0.8, 0.0])
    path = np.array([1.0, 0.46, 0.5]) + np.arange(0.0, 0.0605, 0.0015)[:, None] * d
    p = C.stalk_piece(path)
    r = np.linalg.norm(p - path[0], axis=1)
    assert abs(r[0] - 0.015) < 0.002 and abs(r[-1] - 0.045) < 0.002 and np.all(np.diff(r) > 0)
    assert C.stalk_piece(path[:9]) is None and C.stalk_piece(None) is None                     # 12 mm of path: nothing to start from
    ce = dict(not_healthy=True, coarse_cut=path[10], junction=path[0], petiole_dir=d, stem_xy=path[0][:2], classes=["x"], scores=[0.5], piece=p)
    tk = C.LeafTracker(C.CamConfig(), 1)
    tk.add("left", [dict(ce, piece=None)])
    tr = next(iter(tk.tracks.values()))
    assert tr.piece is None
    tk.add("left", [ce])
    assert np.allclose(tr.piece, p)                                                             # a later picture brings it
    tr.refined = True
    tk.add("left", [dict(ce, piece=p + 1.0)])
    assert np.allclose(tr.piece, p)


def test_with_the_known_piece_a_wrong_stem_position_does_not_move_the_cut():
    """Design 2026-12-19: the close-up starts on the stalk and finds the stem itself."""
    dep, intr, T, tr, cut, d = trace_view(front=True)
    J = tr.junction.copy()
    s = np.arange(0.015, 0.0455, 0.0015)[:, None]
    old = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(from_leaf=True))[0]
    assert old["method"] == "stem"                                                              # no piece: the present method
    tr.piece = J + s * d + np.array([0.0, 0.003, 0.002])
    off = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(from_leaf=False))[0]
    assert off["method"] == "stem" and np.allclose(off["cut"], old["cut"])
    for shift in (-0.014, 0.0, 0.014):
        tr.stem_xy, tr.junction = J[:2] + [shift, 0.0], J + [shift, 0.0, 0.0]
        r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(from_leaf=True))
        assert reason == "OK" and r["method"] == "leaf" and r["stem_seen"], note
        assert np.linalg.norm(r["cut"] - cut) < 0.004 and np.linalg.norm(r["stem_xy"] - [1.0, 0.46]) < 0.003
        assert abs(r["clearance"] - np.hypot(*(cut[:2] - [1.0, 0.46]))) < 0.004 and np.degrees(np.arccos(r["dir"] @ d)) < 12
    p = C.measure_cut_trace(dep, intr, T, r)                                                    # the alignment check sees the same point
    assert p is not None and np.linalg.norm(p - r["cut"]) < 0.002


def test_a_stalk_too_short_for_the_blade_is_refused_by_the_walk():
    dep, intr, T, tr, cut, d = trace_view(front=True)
    tr.piece = tr.junction + np.arange(0.015, 0.0455, 0.0015)[:, None] * d
    r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(from_leaf=True, min_stem_gap=0.02))
    assert r is None and reason == "WINDOW_OR_B8_VIOLATION", note


OPTION_D = dict(stem_thin=True, piece_start=True, max_out=0.007, max_out_room=0.012, start_gap=0.006, seed_min=3)


def test_the_piece_points_back_to_the_joint():
    """Option D (2026-12-19): the straight way back from the known piece meets the stem's axis at the joint, also on a leaning stem."""
    lean = np.array([0.15, 0.0])
    axis = lambda z: np.array([1.0, 0.46]) + lean * (z - 0.40)
    J, d = np.r_[axis(0.40), 0.40], np.array([0.5, -0.8, 0.33])
    d /= np.linalg.norm(d)
    piece = J + np.arange(0.015, 0.0455, 0.0015)[:, None] * d
    j, u = C.start_from_piece(piece, axis, 0.405)
    assert np.linalg.norm(j - J) < 0.001 and np.degrees(np.arccos(min(1.0, u @ d))) < 2
    up = J + np.arange(0.015, 0.0455, 0.0015)[:, None] * np.array([0.05, -0.05, 0.9975])          # nearly upright: it cannot tell the height, so it must not run away
    assert abs(C.start_from_piece(up, axis, 0.405)[0][2] - 0.405) <= 0.0301


def test_a_point_along_a_noisy_path():
    d = np.array([0.6, -0.8, 0.0])
    Q = np.arange(0.0, 0.03, 0.0005)[:, None] * d + np.random.default_rng(0).normal(0, 0.0003, (60, 3))
    p, u = C.along_path(Q, 0.009)
    assert np.linalg.norm(p - 0.009 * d) < 0.0006 and np.degrees(np.arccos(min(1.0, u @ d))) < 6
    p, u = C.along_path(Q[::12], 0.009)                                                          # few points: the nearest one
    assert np.linalg.norm(p - 0.009 * d) < 0.004 and np.isclose(np.linalg.norm(u), 1.0)


def test_option_d_keeps_the_cut_near_the_stem_and_on_the_stalk():
    dep, intr, T, tr, cut, d = trace_view(front=True)
    J = tr.junction.copy()
    tr.piece = J + np.arange(0.015, 0.0455, 0.0015)[:, None] * d
    for shift in (-0.014, 0.0, 0.014):                                                           # the scan's place of a leaning stem is this wrong
        tr.stem_xy, tr.junction = J[:2] + [shift, 0.0], J + [shift, 0.0, 0.0]
        r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(**OPTION_D))
        assert reason == "OK" and r["stem_seen"], note
        assert np.linalg.norm(np.cross(r["cut"] - J, d)) < 0.002                                 # on the stalk
        assert r["clearance"] <= max(0.012, np.hypot(*d[:2]) * (0.007 + r["stem_r"])) + 0.003 and r["clearance"] > 0.009
    room = [C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(**{**OPTION_D, "max_out": 0.005, "max_out_room": m}))[0] for m in (0.0, 0.012)]
    assert room[1] is not None and (room[0] is None or room[0]["clearance"] < room[1]["clearance"])      # too near the stem: the cut moves out along the stalk until it has room
    assert room[1]["clearance"] >= 0.0115 and np.linalg.norm(np.cross(room[1]["cut"] - J, d)) < 0.002


def test_a_cut_without_a_visible_stem_needs_a_second_angle():
    """real_c13 replay: with the stem not recognised one answer of 19 on sick leaves lay on the stem; the error does not repeat from another angle."""
    cfg, cut, cam = C.CamConfig(), np.array([1.0, 0.45, 0.5]), np.array([0.9, 0.3, 0.6])
    seen = []
    assert not C.second_view_agrees(seen, cut, cam, cfg)                                        # the first answer waits
    assert not C.second_view_agrees(seen, cut + 0.001, cam + [0.01, 0, 0], cfg)                 # the same angle again proves nothing
    assert not C.second_view_agrees(seen, cut + [0.012, 0, 0], cam + [0.06, 0, 0], cfg)         # another angle, another answer
    assert C.second_view_agrees(seen, cut + [0.003, 0, 0], cam + [0, 0.05, 0], cfg)             # another angle, the same answer
    assert C.second_view_agrees([], cut, cam, cfg, refined=cut + [0.002, 0, 0])                 # already accepted before


def test_a_cut_beyond_the_first_branch_distance_is_refused():
    """No first branch in the field photos is more than 31 mm from the stem: a cut farther out means the trace ran past it."""
    dep, intr, T, tr, cut, d = trace_view(n_gap=0.020)
    r, reason, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig(max_room=0.008))
    assert r is None and "too far" in note


def test_a_thick_short_leaf_stalk_is_not_a_main_stem():
    """real_c13, stop 3 left: a near leaf stalk with many points moved the row line by 26 mm and hid the working plant."""
    cfg = C.CamConfig(stem_line_y=0.46)
    stem = lambda x, y, h, n, i: cylinder([x, y, 0.40], [0, 0, 1], 0.005, h, n, np.random.default_rng(i))      # noqa: E731
    cl = np.vstack([stem(5.64, 0.457, 0.30, 900, 1), stem(5.327, 0.433, 0.12, 5000, 2)])
    st, dy = C.find_row_stems(cl, "left", cfg, with_line=True)
    assert len(st) == 1 and abs(st[0][0] - 5.64) < 0.01 and abs(dy) < 0.008


def test_unconfirmed_cut_is_looked_at_once_more_from_the_close_up():
    import types
    from greenhouse_a5_bringup.cam_perception_gateway import lid_again
    n = types.SimpleNamespace(look_again={"a", "b"}, look_done=set(), good_view={"a": [0, 0, 0, 0]})
    assert lid_again(n, "a") and n.look_done == {"a"}
    assert not lid_again(n, "a")                                           # once only
    assert not lid_again(n, "b")                                           # no close-up view known


@pytest.fixture(scope="module")
def kin_fk():
    pre = get_package_prefix("greenhouse_robot_description")
    urdf = subprocess.run(["xacro", os.path.join(pre, "share", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"), "sim_mode:=mock"],
                          capture_output=True, text=True, check=True).stdout
    return C.make_camera_fk(urdf)


def test_close_up_views_go_around_a_blocking_leaf(kin_fk):
    kin, fk = kin_fk
    J = np.array([0.22, 0.46 - kin.bf_bl[1], float(kin.fk(np.array([0.24, 0.0, 0.0, C.CamConfig().cut_pitch]))[0][2])]); d = np.array([0.7, -0.5, -0.5]); d /= np.linalg.norm(d)
    tr = C.Track("cam0_left_0", "left", J + 0.045 * d, J, d, J[:2].copy()); seen = C.Seen(); a = C.close_up_views(kin, fk, tr, np.zeros(3), np.eye(3), seen, C.CamConfig())
    assert a and a[0]["visible"] == 1.0 and a[0]["side"] >= 0.5
    cam = fk.pose(a[0]["q"][None])[0][0]                                     # a 5 cm leaf half way between the best camera pose and the stalk
    m = 0.5 * (cam + J + 0.012 * d); n = (J - cam) / np.linalg.norm(J - cam); e1 = np.cross(n, [0, 0, 1.0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
    g = np.random.default_rng(0).uniform(-0.025, 0.025, (4000, 2)); seen.add(m + g[:, :1] * e1 + g[:, 1:] * e2)
    b = C.close_up_views(kin, fk, tr, np.zeros(3), np.eye(3), seen, C.CamConfig(), used=[a[0]["q"]])
    assert b and b[0]["visible"] >= 0.8 and np.abs(b[0]["q"] - a[0]["q"]).max() >= 0.15
    old = [v for v in C.close_up_views(kin, fk, tr, np.zeros(3), np.eye(3), seen, C.CamConfig()) if np.abs(v["q"] - a[0]["q"]).max() < 1e-6]
    assert not old or old[0]["visible"] <= 0.2                               # the blocked view is known to be blocked


def test_fuse_depth_fills_single_frame_holes():
    a = np.full((4, 4), 0.2); b = a.copy(); b[1, 1] = 0.0; c = a.copy(); c[1, 1] = np.nan; c[2, 2] = 0.0; b[2, 2] = 0.0; a[2, 2] = 0.0
    z = C.fuse_depth([a, b, c])
    assert z[1, 1] == 0.2 and z[2, 2] == 0.0 and np.isfinite(z).all()


def test_measure_cut_never_repeats_the_old_point():
    d = np.array([0.2, -1.0, 0.05]); d /= np.linalg.norm(d)
    J = np.array([1.0, 0.5, 0.40]); off = np.array([0, 0, 0.0015])
    pet = cylinder(J, d, 0.0025, 0.10, 3000, np.random.default_rng(3))
    ref = dict(cut=J + 0.045 * d, junction=J, dir=d, r=0.0025)
    m = C.measure_cut(pet + off, ref)
    assert m is not None and abs(np.linalg.norm(m - ref["cut"]) - 0.0015) < 0.0005      # a real measurement follows the petiole
    assert C.measure_cut(np.zeros((0, 3)), ref) is None                                  # nothing seen: no value, not the old one
    blob = np.random.default_rng(1).uniform(-0.005, 0.005, (3000, 3)) + J + 0.045 * d
    assert C.measure_cut(blob, ref) is None                                              # something seen that is not a petiole


# ---- amendment 14 (causes found in mission real_c2)
def _cand(view, cut=(1.6, 0.42, 0.5)):
    c = np.array(cut)
    return dict(not_healthy=True, coarse_cut=c, junction=c + [0, 0.02, 0], petiole_dir=np.array([0, -1.0, 0]), stem_xy=np.array([1.6, 0.46]), classes=["Early Blight"],
                scores=[0.5], plausible=True, view=np.array(view, float))


def test_leaf_needs_two_different_views():
    cfg = C.CamConfig(); t = C.LeafTracker(cfg, 1)
    for v in ([1.5, 0.2, 0.5], [1.5, 0.2, 0.51], [1.5, 0.2, 0.5]):                # three pictures from the same place are one opinion
        t.add("left", [_cand(v)])
    assert len(t.tracks) == 1 and not t.leaves(cfg)
    assert not t.leaves(cfg)
    t.add("left", [_cand([1.5, 0.2, 0.6])]); assert len(t.leaves(cfg)) == 1                        # two places are enough (student 2026-12-19, amendment 21)
    t.add("left", [_cand([1.6, 0.2, 0.6], (1.6, 0.42, 0.7))]); assert len(t.leaves(cfg)) == 1      # another leaf, one view: waits


def _cam_looking(p, at):
    z = np.array(at, float) - p; z /= np.linalg.norm(z); x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x); T = np.eye(4); T[:3, :3] = np.c_[x, np.cross(z, x), z]; T[:3, 3] = p; return T


def test_detached_only_when_seen_to_be_gone():
    intr = C.Intrinsics.from_fovy(848, 480) if hasattr(C, "Intrinsics") else __import__("greenhouse_perception.camera_model", fromlist=["x"]).Intrinsics.from_fovy(848, 480)
    cut, d = np.array([1.0, 0.45, 0.5]), np.array([0, -1.0, 0]); T = _cam_looking(np.array([1.12, 0.43, 0.55]), cut + 0.02 * d); wall = np.full((480, 848), 0.45)
    img = wall.copy(); P = np.vstack([cut + t * d + [0.0015 * a, 0, 0.0015 * b] for t in np.linspace(0, 0.05, 300) for a in np.linspace(-1, 1, 5) for b in np.linspace(-1, 1, 5)])
    q = (P - T[:3, 3]) @ T[:3, :3]; u = np.rint(intr.fx * q[:, 0] / q[:, 2] + intr.cx).astype(int); v = np.rint(intr.fy * q[:, 1] / q[:, 2] + intr.cy).astype(int); img[v, u] = q[:, 2]
    judged, there = C.leaf_still_there(img, intr, T, cut, d); assert judged > 0.8 and there > 0.8         # still attached
    judged, there = C.leaf_still_there(wall, intr, T, cut, d); assert judged > 0.8 and there == 0.0       # gone, background seen
    for empty in (np.full_like(wall, np.nan), np.zeros_like(wall), np.full_like(wall, 0.06)):               # no depth / hidden by a near leaf: not judged
        assert C.leaf_still_there(empty, intr, T, cut, d)[0] == 0.0
    away = _cam_looking(np.array([1.12, 0.43, 0.55]), np.array([1.6, 0.0, 0.9])); assert C.leaf_still_there(wall, intr, away, cut, d)[0] == 0.0


def test_close_up_is_free_for_both_eyes(kin_fk):
    kin, fk = kin_fk
    J = np.array([0.22, 0.46 - kin.bf_bl[1], float(kin.fk(np.array([0.24, 0.0, 0.0, C.CamConfig().cut_pitch]))[0][2])]); d = np.array([0.7, -0.5, -0.5]); d /= np.linalg.norm(d)
    tr = C.Track("cam0_left_0", "left", J + 0.045 * d, J, d, J[:2].copy()); cfg = C.CamConfig(); a = C.close_up_views(kin, fk, tr, np.zeros(3), np.eye(3), C.Seen(), cfg)[0]
    pos, R = fk.pose(a["q"][None]); eye2 = pos[0] + cfg.eye_base * R[0][:, 0]; s = J + 0.012 * d; seen = C.Seen()
    m = eye2 + 0.25 * (s - eye2); g = np.random.default_rng(0).uniform(-0.004, 0.004, (500, 2)); seen.add(m + g[:, :1] * R[0][:, 0] + g[:, 1:] * R[0][:, 1])      # a leaf tip close to the second eye only
    same = [v for v in C.close_up_views(kin, fk, tr, np.zeros(3), np.eye(3), seen, cfg) if np.abs(v["q"] - a["q"]).max() < 1e-6]
    assert not same or same[0]["visible"] < a["visible"]


def test_close_up_keeps_the_gripper_away_from_known_leaves(kin_fk):
    kin, _ = kin_fk
    q = np.array([0.2, 0.9, 0.8, 0.5]); p, R = kin.fk(q); block = p + R @ np.array([-0.03, 0.0, -0.10])
    assert C.points_touched(kin, q, np.array([block, p])) == 2 and C.points_touched(kin, q, np.array([p + R @ np.array([0, 0, 0.10]), p + R @ np.array([0.2, 0, -0.1])])) == 0
    assert C.points_touched(kin, q, np.zeros((0, 3))) == 0


def test_own_gripper_is_not_remembered_as_a_leaf(kin_fk):
    from greenhouse_perception.camera_model import Intrinsics
    kin, fk = kin_fk; intr = Intrinsics.from_fovy(848, 480); ct = C.camera_in_tool(kin, fk); assert np.allclose(ct[1], [-0.0608, 0, -0.1198], atol=2e-3)
    def picture(p_tool):
        c = ct[0].T @ (np.array(p_tool) - ct[1]); D = np.full((480, 848), 0.4); u, v = int(round(intr.fx * c[0] / c[2] + intr.cx)), int(round(intr.fy * c[1] / c[2] + intr.cy)); D[v, u] = c[2]; return D, u, v
    D, u, v = picture([-0.02, 0.01, -0.01]); out = C.without_own_gripper(D, intr, ct); assert np.isnan(out[v, u]) and np.isfinite(out).sum() == out.size - 1      # the jaw goes, the plant stays
    D, u, v = picture([-0.06, 0.0, -0.01]); out = C.without_own_gripper(D, intr, ct); assert np.isfinite(out[v, u])                                            # a stalk 11 cm in front of the lens stays


def test_leaf_views_look_at_the_leaf_from_new_places(kin_fk):
    kin, fk = kin_fk
    cfg = C.CamConfig(check_views=4)
    tr = marked([0.6, 0.5], places=2)
    base = dict(p=np.zeros(3), quat=np.array([1.0, 0, 0, 0]))
    tr.centre = np.array([0.30, 0.36, 0.45])
    tr.views = [np.array([0.30, 0.15, 0.50]), np.array([0.36, 0.15, 0.50])]
    v = C.leaf_views(fk, tr, base, cfg)
    assert 1 <= len(v) <= cfg.check_views
    pos, R = fk.pose(np.array([x["q"] for x in v]))
    for p, r in zip(pos, R):
        d = tr.centre - p
        assert np.degrees(np.arccos(r[:, 2] @ d / np.linalg.norm(d))) < 3                  # the leaf is in the middle of the picture
        assert min(np.linalg.norm(p - o) for o in tr.views) > 0.04
