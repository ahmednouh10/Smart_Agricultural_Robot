"""Positive control for the training-free stalk tracer (real_results/stalk_tracer/RULES.md): a drawn depth image with a known stem, stalk and first branch."""
import math

import cv2
import numpy as np

from greenhouse_perception.stalk_tracer import trace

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


def test_says_look_again_without_a_branch():
    z, j, e, b, d = scene(gap_px=600); r = trace(z, K, j, d)
    assert not r.ok and "branch" in r.reason or "lost" in r.reason
