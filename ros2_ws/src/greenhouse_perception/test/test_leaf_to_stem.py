"""Positive and negative controls for the walk from the leaf back to the stem (docs/superpowers/specs/2026-12-19-trace-from-the-leaf-design.md): drawn depth pictures."""
import math

import cv2
import numpy as np
import pytest

from greenhouse_perception.leaf_to_stem import trace_to_stem

K = (427.0, 427.0, 424.0, 240.0)
Z0, PPM = 0.10, 4.27                                   # stalk distance (m), pixels per mm there
UP = np.array([0.0, -1.0, 0.0])
A = math.radians(20)
D = np.array([math.cos(A), math.sin(A)])               # the stalk leaves the stem to the right, 20 deg downward
J = np.array([300.0, 200.0])


def to3(uv, z=Z0):
    return np.array([(uv[0] - K[2]) * z / K[0], (uv[1] - K[3]) * z / K[1], z])


def scene(gap=18.0, stem=10.0, lean=0.0):
    """Main stem (mm wide), a 4.2 mm stalk and its first side branch gap mm from the stem surface. Returns depth, true cut point, the stalk piece 15 to 45 mm out."""
    z, m = np.zeros((480, 848)), np.zeros((480, 848), np.uint8)
    t = math.tan(math.radians(lean))
    cv2.line(m, (int(300 - 200 * t), 0), (int(300 + 279 * t), 479), 1, int(stem * PPM))
    e = J + 0.5 * stem / math.cos(A) * PPM * D
    b = e + gap * PPM * D
    cv2.line(m, tuple(int(x) for x in J), tuple(int(x) for x in J + 300 * D), 1, 18)
    cv2.line(m, tuple(int(x) for x in b), tuple(int(x) for x in b + np.array([60.0, -90.0])), 1, 14)
    z[m > 0] = Z0
    return z, 0.5 * (to3(e) + to3(b)), piece()


def piece(side=0.0, deep=0.0):
    """The scan's piece, side mm beside the stalk and deep mm behind it."""
    n = np.array([-D[1], D[0]])
    return np.array([to3(J + PPM * (s * D + side * n), Z0 + 1e-3 * deep) for s in np.arange(15.0, 45.5, 1.5)])


@pytest.mark.parametrize("side", (0.0, 5.0, -5.0, 8.0))
def test_walks_to_the_stem_and_finds_the_cut_point(side):
    z, cut, _ = scene()
    r = trace_to_stem(z, K, piece(side), UP)
    assert r.ok, r.reason
    assert np.linalg.norm(r.cut_3d - cut) < 0.003 and r.branch_seen
    assert math.degrees(math.acos(float(r.direction @ [D[0], D[1], 0.0]))) < 10               # from the stem toward the leaf
    assert abs(r.stem_r - 0.005) < 0.0015


def test_a_leaning_stem_and_an_unknown_up_direction():
    z, cut, p = scene(lean=15.0)
    for up in (UP, None):
        r = trace_to_stem(z, K, p, up)
        assert r.ok and np.linalg.norm(r.cut_3d - cut) < 0.004, r.reason


def test_bridges_a_short_depth_hole():
    z, cut, p = scene()
    z[:, 360:380] = 0.0
    r = trace_to_stem(z, K, p, UP)
    assert r.ok and np.linalg.norm(r.cut_3d - cut) < 0.004, r.reason


def test_without_a_visible_branch_the_marked_distance_counts():
    z, _, p = scene(gap=60.0)
    r = trace_to_stem(z, K, p, UP)
    assert r.ok and not r.branch_seen and abs(1e3 * np.linalg.norm(r.cut_3d - r.edge_3d) - 9.0) < 0.5, r.reason


def test_a_leaf_over_the_piece_gives_no_answer():
    z, _, p = scene()
    cv2.circle(z, (430, 250), 110, 0.08, -1)
    r = trace_to_stem(z, K, p, UP)
    assert not r.ok


def test_a_leaf_over_the_stem_end_gives_no_answer():
    z, _, p = scene()
    z[120:290, 250:345] = 0.085
    assert not trace_to_stem(z, K, p, UP).ok


def test_a_blade_in_place_of_the_stem_gives_no_answer():
    z, _, p = scene()
    z[:, :322] = 0.0
    cv2.circle(z, (230, 190), 100, Z0, -1)
    assert not trace_to_stem(z, K, p, UP).ok


def test_a_nearer_stalk_crossing_the_piece_is_not_followed():
    z, cut, p = scene()
    cv2.line(z, (410, 0), (440, 479), 0.08, 22)                                                # 2 cm in front, crosses the piece
    r = trace_to_stem(z, K, p, UP)
    assert not r.ok or np.linalg.norm(r.cut_3d - cut) < 0.005, r.reason


def test_no_depth_or_outside_the_picture_is_refused():
    z, _, p = scene()
    assert not trace_to_stem(np.zeros_like(z), K, p, UP).ok
    assert not trace_to_stem(z, K, p + [0.5, 0, 0], UP).ok
    assert not trace_to_stem(z, K, None, UP).ok
    along = np.array([[0.0, 0.0, 0.10 + 0.001 * s] for s in range(15, 46)])                    # the stalk points at the camera
    r = trace_to_stem(z, K, along, UP)
    assert not r.ok and "along" in r.reason


def test_a_steep_stalk_ends_at_the_stem_and_does_not_climb_it():
    """Saved close-ups of real_c11 and c13: the stalk runs nearly in line with the stem, and the walk went on along the stem. The stem found as a tall cylinder ends it."""
    z, m = np.zeros((480, 848)), np.zeros((480, 848), np.uint8)
    cv2.line(m, (300, 0), (300, 479), 1, int(9 * PPM))
    d = np.array([math.sin(math.radians(22)), math.cos(math.radians(22))])                     # 22 deg from the stem, downward
    j = np.array([300.0, 150.0])
    e = j + 4.5 / math.sin(math.radians(22)) * PPM * d
    b = e + 16 * PPM * d
    cv2.line(m, tuple(int(x) for x in j), tuple(int(x) for x in j + 330 * d), 1, 18)
    cv2.line(m, tuple(int(x) for x in b), tuple(int(x) for x in b + np.array([100.0, 10.0])), 1, 14)
    z[m > 0] = Z0
    p = np.array([to3(j + PPM * s * d) for s in np.arange(15.0, 45.5, 1.5)])
    stem = (np.array([(300 - K[2]) * Z0 / K[0], 0.0, Z0 + 0.0045]), np.array([0.0, 1.0, 0.0]), 0.0045)
    r = trace_to_stem(z, K, p, UP, stem=stem)
    assert r.ok, r.reason
    assert np.linalg.norm(r.cut_3d - 0.5 * (to3(e) + to3(b))) < 0.006 and abs(r.stem_r - 0.0045) < 1e-9


def test_a_stem_the_walk_does_not_reach_gives_no_answer():
    z, _, p = scene()
    far = (np.array([-0.08, 0.0, Z0]), np.array([0.0, 1.0, 0.0]), 0.005)
    r = trace_to_stem(z, K, p, UP, stem=far)
    assert not r.ok


def test_the_given_stem_leads_to_the_same_cut_point():
    z, cut, p = scene()
    stem = (np.array([(300 - K[2]) * Z0 / K[0], 0.0, Z0 + 0.005]), np.array([0.0, 1.0, 0.0]), 0.005)
    r = trace_to_stem(z, K, p, UP, stem=stem)
    assert r.ok and np.linalg.norm(r.cut_3d - cut) < 0.004, r.reason
