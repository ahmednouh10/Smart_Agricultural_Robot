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


# ---------------------------------------------------------------- RULES A8: NOT_CLEAN and repeat runs
def mv(i, kind="cycle", t_transit=1.0, fail="", ok_load=True):
    ok = not fail
    return dict(id=i, kind=kind, fail_reason=fail, t_transit=None if not ok else t_transit, t_approach=0.8 if ok else None,
                t_cycle=(t_transit + 0.5 + 0.8 + 0.4) if ok else None, ok_load=ok_load if ok else None)


def chain(*rows):
    out = []
    for r in rows:
        CC.judge_next(out, r); out.append(r)
    return out


def test_move_after_failed_is_not_clean_and_excluded():
    rows = chain(mv("a"), mv("b", fail="transit: MoveIt found no path"), mv("c", t_transit=19.6), mv("d"), mv("e", kind="band_change", t_transit=9.0))
    assert [r["start_assumed"] for r in rows] == [False, False, True, False, False]
    assert [r["status"] for r in rows] == ["OK", "FAILED", "NOT_CLEAN", "OK", "OK"]
    assert rows[2]["status_strict"] == "NOT_CLEAN" and rows[2]["status_would_be"] == "OVER_TIME"      # would-be verdict kept
    assert rows[2]["t_cycle"] == pytest.approx(19.6 + 1.7) and "start assumed" in rows[2]["reason"]
    assert rows[4]["status"] == "OK" and rows[4]["status_strict"] == "OVER_TIME"
    s = CC.summarise(rows)
    assert s["rule"]["OVER_TIME"] == 0 and s["rule"]["OK"] == 2 and s["rule"]["FAILED"] == 1 and s["rule"]["not_clean"] == 1
    assert s["strict"]["OVER_TIME"] == 1 and s["strict"]["OK"] == 2 and s["strict"]["not_clean"] == 1
    assert s["worst_cycle"]["id"] == "e" and s["worst_transit"]["t_transit"] == pytest.approx(9.0)    # r21-like 19.6 s no longer the headline
    nc = s["not_clean"]
    assert len(nc) == 1 and nc[0]["id"] == "c" and nc[0]["t_transit"] == 19.6 and nc[0]["t_cycle"] == pytest.approx(21.3)
    assert nc[0]["status_would_be"] == "OVER_TIME" and nc[0]["status_strict_would_be"] == "OVER_TIME" and nc[0]["after"] == "b"


def test_failed_after_failed_chains():
    rows = chain(mv("a", fail="x"), mv("b", fail="y"), mv("c"))
    assert [r["status"] for r in rows] == ["FAILED", "NOT_CLEAN", "NOT_CLEAN"]


def test_stability_label():
    assert CC.stability_label(["OK", "OK"]) == "stable"
    assert CC.stability_label(["OK", "OVER_TIME", "OK"]) == "flips: OK×2/OVER_TIME×1"
    assert CC.stability_label(["OVER_TIME", "OK"]) == "flips: OK×1/OVER_TIME×1"


def test_median_run_pick_and_stats():
    runs = [mv("r", t_transit=3.0), mv("r", t_transit=1.0), mv("r", t_transit=2.0)]
    for r in runs:
        CC.judge_next([], r)
    i, row = CC.pick_median_run(runs)
    assert i == 2 and row["t_transit"] == 2.0                                      # the middle one of three
    two = [mv("r", t_transit=1.0), mv("r", t_transit=3.0)]
    for r in two:
        CC.judge_next([], r)
    assert CC.pick_median_run(two)[0] == 1                                         # the worse of two
    withfail = [mv("r", fail="boom"), mv("r", t_transit=1.0), mv("r", t_transit=2.0)]
    for r in withfail:
        CC.judge_next([], r)
    assert CC.pick_median_run(withfail)[0] == 2                                    # FAILED sorts last; index n//2 of the sorted clean+failed
    st = CC.move_stats(runs)
    assert st["t_transit"] == dict(min=1.0, median=2.0, max=3.0) and st["n_clean"] == 3
    nc = [mv("r"), mv("r", t_transit=50.0)]
    nc[1]["start_assumed"] = True; CC.Checker._judge(nc[1]); CC.Checker._judge(nc[0])
    assert CC.move_stats(nc)["t_transit"]["max"] == 1.0 and CC.pick_median_run(nc)[0] == 0   # unclean runs do not enter times or the pick


def test_aggregate_set_headline_uses_median_run_and_reports_stability():
    def run(times):
        rows = chain(*[mv(i, t_transit=t) for i, t in times])
        return dict(spots=[dict(name="s", stop_pose=None, rows=rows)], summary=CC.summarise(rows), cpu_peak_c=70.0, wall_s=1.0)
    runs = [run([("a", 1.0), ("b", 1.0)]), run([("a", 1.2), ("b", 3.0)]), run([("a", 1.1), ("b", 1.5)])]    # b: cycle 2.7, 4.7 (OVER_TIME), 3.2
    out = CC.aggregate_set(runs)
    a, b = out["spots"][0]["rows"]
    assert a["runs"]["picked_run"] == 3 and a["runs"]["stability_strict"] == "stable" and a["runs"]["t_transit"]["max"] == 1.2
    assert b["runs"]["status_strict"] == ["OK", "OVER_TIME", "OK"] and b["runs"]["stability_strict"] == "flips: OK×2/OVER_TIME×1"
    assert b["runs"]["picked_run"] == 3 and b["t_transit"] == 1.5                                       # cycle 2.7 (run 1), 3.2 (run 3), 4.7 (run 2): median = run 3
    s = out["summary"]
    assert s["stability"]["strict_flips"] == ["b"] and s["stability"]["rule_flips"] == ["b"] and s["stability"]["strict_stable"] == 1
    assert len(s["per_run"]) == 3 and s["per_run"][1]["rule"]["OVER_TIME"] == 1
