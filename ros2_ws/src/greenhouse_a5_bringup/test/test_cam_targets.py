"""Regressions of live run cam_smoke7 (2 cuts of 12): ids reused at every stop, leaves found after their band was passed, and the view of the
target plant given up because MoveIt refused the one pose that was kept."""
import types

import numpy as np

from greenhouse_a5_bringup import cam_gateway_core as C
from greenhouse_a5_bringup import gateway_core as gc


def _cand(p):
    p = np.asarray(p, float)
    return dict(not_healthy=True, coarse_cut=p, junction=p, petiole_dir=np.array([0, -1.0, 0]), stem_xy=p[:2], classes=["x"], scores=[0.9])


def _leaf(i, side="left", order=0):
    return types.SimpleNamespace(id=i, side=side, order=order)


def test_ids_differ_between_stops():
    a, b = C.LeafTracker(C.CamConfig(), 1), C.LeafTracker(C.CamConfig(), 2)
    a.add("left", [_cand([1.6, 0.45, 0.5])])
    b.add("left", [_cand([3.4, 0.45, 0.5])])
    st = gc.GatewayState()
    st.cut |= set(a.tracks)
    assert not set(a.tracks) & set(b.tracks)
    lid = next(iter(b.tracks))
    assert gc.select_next({lid: types.SimpleNamespace(level=3)}, [_leaf(lid)], st, 2, "left", 3, st.cut) is not None


def test_late_leaf_is_offered_in_camera_mode_only():
    st, plans, leaves = gc.GatewayState(), {"a": types.SimpleNamespace(level=4), "b": types.SimpleNamespace(level=1)}, [_leaf("a"), _leaf("b", order=1)]
    assert gc.select_next(plans, leaves, st, 1, "left", 3, st.cut) is None                     # ground-truth mode: unchanged
    assert gc.select_next(plans, leaves, st, 1, "left", 3, st.cut, late=True).id == "a"        # seen from band 3, belongs to band 4
    assert gc.select_next(plans, [_leaf("b")], st, 1, "left", 3, st.cut, late=True) is None    # below: its band is still to come
    st.blacklist(1, "a", "x")
    assert gc.select_next(plans, [_leaf("a")], st, 1, "left", 3, st.cut, late=True) is None    # a failed leaf is not offered again here


def test_other_poses_are_real_alternatives_in_order():
    q = np.array([[0.1, 0, 0, 0], [0.11, 0, 0, 0], [0.1, 0.5, 0, 0], [0.1, 1.0, 0, 0]])
    sol = dict(q=q, pos=np.zeros((4, 3)), standoff=np.full(4, 0.3), pitch=np.zeros(4))
    out = C._ranked(sol, np.array([True, True, True, False]), np.array([2.0, 1.0, 3.0]))
    assert [o["q"][1] for o in out] == [0.0, 0.5] and out[0]["q"][0] == 0.11                     # best first, copy skipped, unusable left out
