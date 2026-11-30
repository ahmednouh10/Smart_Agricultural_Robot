"""Task 4 (cut-cycle check): leaf ordering and move classification are pure functions (no ROS, no MoveIt)."""
import pytest

import cycle_check as CC


def leaf(i, x, y, z, pitch=1.0):
    return dict(id=i, cut=[x, y, z], pitch=pitch)


def test_order_one_side_then_other_bottom_up():
    leaves = [leaf("r2", 0.2, -0.4, 0.60), leaf("l2", 0.2, 0.4, 0.58), leaf("r1", 0.3, -0.4, 0.43), leaf("l1", 0.1, 0.4, 0.43)]
    out = CC.order_leaves(leaves)
    assert [o["id"] for o in out] == ["l1", "l2", "r1", "r2"]                    # all left (z ascending), then all right
    assert [o["side"] for o in out] == ["left", "left", "right", "right"]
    assert out[0]["kind"] == "unstow"
    assert out[2]["kind"] == "side_change"                                       # the first right leaf
    assert out[1]["kind"] == "band_change" and out[3]["kind"] == "band_change"   # 0.15 / 0.17 m climbs
    assert [o["band"] for o in out] == [0, 1, 0, 1]
    out_r = CC.order_leaves(leaves, side_first="right")
    assert [o["id"] for o in out_r] == ["r1", "r2", "l1", "l2"] and out_r[2]["kind"] == "side_change"
    assert [l["id"] for l in leaves] == ["r2", "l2", "r1", "l1"]                 # input untouched


def test_band_change_classification():
    for dz, kind in ((0.06, "band_change"), (0.04, "cycle")):
        out = CC.order_leaves([leaf("a", 0.1, 0.4, 0.40), leaf("b", 0.1, 0.4, 0.40 + dz)], start_xy=(0.1, 0.4))
        assert [o["kind"] for o in out] == ["unstow", kind], dz
    out = CC.order_leaves([leaf("a", 0.1, 0.4, 0.40), leaf("b", 0.1, 0.4, 0.45)], start_xy=(0.1, 0.4), band_climb=0.05)
    assert out[1]["kind"] == "cycle"                                             # exactly 5 cm is not "more than 5 cm"


def test_nearest_within_band():
    out = CC.order_leaves([leaf("a", 0.10, 0.4, 0.40), leaf("b", 0.30, 0.4, 0.41), leaf("c", 0.12, 0.4, 0.42)], start_xy=(0.10, 0.4))
    assert [o["id"] for o in out] == ["a", "c", "b"]
    assert [o["kind"] for o in out] == ["unstow", "cycle", "cycle"]
    out = CC.order_leaves([leaf("a", 0.10, 0.4, 0.40), leaf("b", 0.30, 0.4, 0.41), leaf("c", 0.12, 0.4, 0.42)])      # default start: lowest x
    assert [o["id"] for o in out] == ["a", "c", "b"]


def test_one_pitch_per_band():
    out = CC.order_leaves([leaf("a", 0.1, 0.4, 0.40, 0.2), leaf("b", 0.2, 0.4, 0.42, 0.9), leaf("c", 0.2, 0.4, 0.60, 0.5)], start_xy=(0.1, 0.4))
    assert [o["pitch"] for o in out] == [0.2, 0.2, 0.5]                          # a band takes the pitch of its lowest leaf
    assert not any(o["pitch_fallback"] for o in out)


def test_pitch_fallback_is_logged():
    ok_at = {"a": {1.0}, "b": {0.8}, "c": set()}
    reach = lambda lf, p: any(abs(p - v) < 1e-9 for v in ok_at[lf["id"]])
    out = {o["id"]: o for o in CC.order_leaves([leaf("a", 0.1, 0.4, 0.40), leaf("b", 0.2, 0.4, 0.42), leaf("c", 0.3, 0.4, 0.43)],
                                                reachable=reach, fallback_offsets=(0.1, 0.2, 0.3), start_xy=(0.1, 0.4))}
    assert out["a"]["pitch"] == 1.0 and out["a"]["pitch_fallback"] is False
    assert out["b"]["pitch"] == pytest.approx(0.8) and out["b"]["pitch_fallback"] is True and out["b"]["band_pitch"] == 1.0
    assert out["c"]["pitch"] is None and out["c"]["pitch_fallback"] is False and out["c"]["unreachable"] is True


def test_empty_and_single_side():
    assert CC.order_leaves([]) == []
    out = CC.order_leaves([leaf("a", 0.1, -0.4, 0.4)])
    assert out[0]["kind"] == "unstow" and out[0]["side"] == "right"
