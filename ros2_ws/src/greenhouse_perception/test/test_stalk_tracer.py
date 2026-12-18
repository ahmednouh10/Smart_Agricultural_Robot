"""Positive control for the training-free stalk tracer (real_results/stalk_tracer/RULES.md): a drawn depth image with a known stem, stalk and first branch."""
import math

import cv2
import numpy as np

from greenhouse_perception.stalk_tracer import trace, trace_vote

K = (427.0, 427.0, 424.0, 240.0)


def scene(z0=0.10, gap_px=110, hole=None):
    """Vertical main stem at u = 300 (44 px wide), stalk to the right at 20 deg below horizontal (18 px wide), side branch leaving it gap_px from the stem surface."""
    z = np.zeros((480, 848)); m = np.zeros_like(z, np.uint8)
    cv2.line(m, (300, 0), (300, 479), 1, 44); a = math.radians(20); d = np.array([math.cos(a), math.sin(a)])
    j = np.array([300.0, 200.0]); e = j + 22 * d; b = e + gap_px * d
    cv2.line(m, tuple(int(x) for x in j), tuple(int(x) for x in j + 300 * d), 1, 18)
    cv2.line(m, tuple(int(x) for x in b), tuple(int(x) for x in b + np.array([60.0, -90.0])), 1, 14)
    z[m > 0] = z0
    if hole is not None:
        z[:, hole[0]:hole[1]][m[:, hole[0]:hole[1]] > 0] = 0.0           # no depth here (tape, shadow)
    return z, j, e, b, d


def to3(uv, z0=0.10):
    return np.array([(uv[0] - K[2]) * z0 / K[0], (uv[1] - K[3]) * z0 / K[1], z0])


def test_finds_the_gap_and_the_stalk_direction():
    z, j, e, b, d = scene(); r = trace(z, K, j, d)
    assert r.ok, r.reason
    cut = 0.5 * (to3(e) + to3(b))
    assert np.linalg.norm(r.cut_3d - cut) < 0.003, (r.edge_px, r.branch_px)
    assert math.degrees(math.acos(abs(float(r.direction @ (to3(b) - to3(e)) / np.linalg.norm(to3(b) - to3(e)))))) < 10


def test_bridges_a_short_depth_hole():
    z, j, e, b, d = scene(hole=(360, 380)); r = trace(z, K, j, d)
    assert r.ok, r.reason
    assert np.linalg.norm(r.cut_3d - 0.5 * (to3(e) + to3(b))) < 0.004


def test_cuts_at_the_marked_distance_when_no_branch_is_seen():
    """Changed 2026-12-18 with the hidden-branch rule: a clear stalk without a visible branch is cut 9 mm past the stem surface, and the result says so."""
    z, j, e, b, d = scene(gap_px=600); r = trace(z, K, j, d)
    assert r.ok and not r.branch_seen and r.branch_3d is None
    assert np.linalg.norm(r.cut_3d - (to3(e) + 0.009 * np.array([d[0], d[1], 0.0]))) < 0.003


def test_says_look_again_when_a_leaf_covers_the_stalk():
    z, j, e, b, d = scene()
    z[:, 335:700] = 0.07                                                   # a leaf 3 cm nearer, starting about 3 mm past the stem surface
    for f in (trace, trace_vote):
        assert not f(z, K, j, d).ok


def test_does_not_follow_the_main_stem():
    """No stalk at all: only the stem, which passes through the seed."""
    z = np.zeros((480, 848)); z[:, 285:315] = 0.10
    for h in ((1.0, 0.3), (0.5, 1.0)):
        assert not trace_vote(z, K, np.array([300.0, 200.0]), np.array(h)).ok


def test_vote_gives_the_same_cut_point():
    z, j, e, b, d = scene(); r = trace_vote(z, K, j + np.array([6.0, -8.0]), np.array([math.cos(0.6), math.sin(0.6)]))
    assert r.ok and np.linalg.norm(r.cut_3d - 0.5 * (to3(e) + to3(b))) < 0.004, (r.reason, r.edge_px, r.branch_px)
