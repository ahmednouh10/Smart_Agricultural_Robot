"""A4.5: the drawn petiole (visual rachis of the target leaves) follows the physical petiole capsule axis from the stem to the first leaflet pair."""
import json
import math
import os

import numpy as np
import pytest

import tomato_aisle as ta

MANIFESTS = ["/tmp/p2/a4/robot.aisle.json"]


def gap(L, rise, straight, s_mm):
    """Distance [m] from the drawn rachis point at arc length s to the capsule axis (straight line from the stem axis point, pitch = rise)."""
    rng = np.random.default_rng(1); s, curve, at, lf = ta.compound_leaf(rng, L, rise, math.radians(55), straight=straight)
    p, _ = at(s_mm / 1000.0); e = np.array([math.cos(rise), 0, math.sin(rise)]); v = p - (p @ e) * e
    return float(np.linalg.norm(v))


def leaves():
    for m in MANIFESTS:
        if os.path.exists(m):
            man = json.load(open(m)); return [(t["leaf_length"], math.radians(t["petiole_rise_deg"])) for a in man["areas"] for sd in ("left", "right") for t in a["sides"][sd]]
    return [(L, math.radians(r)) for L in (0.19, 0.205, 0.22) for r in (-4, 4, 12)]


def test_drawn_petiole_follows_capsule_axis_3_to_6_cm():
    for L, rise in leaves():
        for s_mm in (30, 40, 50, 60): assert gap(L, rise, 0.36, s_mm) <= 0.3e-3, (L, rise, s_mm)


def test_old_visual_drooped_below_the_capsule():
    g = [gap(L, rise, 0.0, 60) for L, rise in leaves()]; assert max(g) > 2.5e-3 and min(g) > 1.0e-3                  # today's 3.6-4.8 mm class of gap at 6 cm


def test_leaflets_start_after_the_straight_part():
    rng = np.random.default_rng(1); L = 0.2; s, curve, at, lf = ta.compound_leaf(rng, L, 0.1, 0.9, straight=0.36)
    assert min(sa for sa, _, _ in lf) >= 0.36 * L
