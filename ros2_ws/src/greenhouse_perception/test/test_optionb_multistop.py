"""Design amendment A3: parking positions chosen from reach only, fusion of the per-stop leaf candidates in the world frame."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "tools", "perception_eval"))
ms = pytest.importorskip("optionb_multistop", reason="perception_eval tools / GPU libraries not importable")


def cand(stop, cut, d=(0, -1, 0), nh=True, reach=True, ok=True, centre=None):
    c = dict(not_healthy=nh, centre=list(centre if centre is not None else cut), stop_idx=stop)
    if cut is not None:
        c.update(coarse_cut=list(cut), petiole_dir=list(d), junction=list(np.array(cut) + [0, 0.06, 0]), stem_xy=[cut[0], cut[1] + 0.06], reachable=reach, stem_diameter_ok=ok, petiole_diameter_ok=ok)
    return c


def test_fuse_merges_same_leaf_seen_from_two_stops_and_keeps_others():
    cands = [cand(0, (1.0, 0.45, 0.5)), cand(1, (1.004, 0.447, 0.501), reach=False), cand(2, (1.3, 0.45, 0.5)), cand(1, None, centre=(0.5, 0.4, 0.4))]
    f = ms.MultiRun.fuse(cands); withcut = [x for x in f if "coarse_cut" in x]
    assert len(withcut) == 2 and len(f) == 3
    a = min(withcut, key=lambda x: x["coarse_cut"][0]); assert a["fused_from"] == 2 and np.allclose(a["coarse_cut"], [1.002, 0.4485, 0.5005]) and a["reachable_from_stops"] == [0] and a["stops_seen"] == [0, 1]


def test_fuse_prefers_plausible_diameters_and_normalises_direction():
    f = ms.MultiRun.fuse([cand(0, (1.0, 0.45, 0.5), ok=False), cand(1, (1.01, 0.45, 0.5), d=(0, -2.0, 0), ok=True)])
    assert len(f) == 1 and np.allclose(f[0]["coarse_cut"], [1.01, 0.45, 0.5]) and abs(np.linalg.norm(f[0]["petiole_dir"]) - 1) < 1e-9


def test_stops_chosen_from_reach_only_and_include_the_original_stop():
    r = ms.MultiRun.__new__(ms.MultiRun)
    r.man = dict(layout=dict(plants_left_x=[0, 1, 2], plants_right_x=[0, 1, 2], stem_line_y=0.5))
    area = dict(stop_pose=dict(x=1.0, y=0.0, yaw=0.0), target_plants=dict(left="plant_L01", right="plant_R01"), sides=dict(left=[dict(id="a1_L1"), dict(id="a1_L2")], right=[dict(id="a1_R1"), dict(id="a1_R2")]))
    r.reachable = lambda p, st: abs(p[0] - st["x"]) < 0.5                                    # toy reach: points within 0.5 m along x
    s = r.stops_for(area); assert [x["dx"] for x in s] == [0.0, -0.2, 0.2] and all(x["nominal_points_reachable"] >= 2 for x in s)
    r.reachable = lambda p, st: abs(p[0] - st["x"]) < 0.1 and st["x"] == 1.0                  # only the original stop reaches anything
    s = r.stops_for(area); assert [x["dx"] for x in s] == [0.0]
    r.reachable = lambda p, st: False; assert [x["dx"] for x in r.stops_for(area)] == [0.0]  # the original stop is always kept
    assert all(x["stop"]["y"] == 0.0 and x["stop"]["yaw"] == 0.0 for x in ms.MultiRun.stops_for(r, area))   # same y and yaw: the base only moves along the aisle
