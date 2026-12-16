"""Unit tests of the camera perception gateway core (step 6, Phase 2). Synthetic data only: no simulator, no model, no ROS."""
import math

import numpy as np
import pytest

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
