"""Positive controls of camera_report.py: a healthy leaf chosen, a wrong leaf cut, a refined point off the petiole, a cut too near the stem."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera_report as K  # noqa: E402


def run(n=12, **over):
    tg = [dict(id=f"L{i}", cut_point_world=[float(i), .45, .5], petiole_base_world=[float(i), .5, .5], petiole_dir_world=[0., -1., 0.],
               stem_xy_world=[float(i), .5]) for i in range(12)]
    gw, bt, cuts, tcp = [], [], [], []
    for i in range(n):
        t = 10.0 * i
        gw += [dict(src="gateway", t_sim=t, kind="next_target", found=True, leaf=f"c{i}", cut_bl=[i + .010, .45, .5]),
               dict(src="gateway", t_sim=t + 1, kind="refine", ok=True, leaf=f"c{i}", cut_bl=[i + .001 * over.get("off", 1.0), .45, .5])]
        bt.append(dict(src="bt", t_sim=t + 2, t_ros=t + 2, event="look_done", detail=f"c{i}"))
        tcp.append(dict(src="tcp", t_sim=t + 3, p=[float(i), over.get("y", .45), .5]))
        cuts.append(dict(t=t + 3, leaf=f"L{i}"))
    gw += over.get("gw", [])
    cuts += over.get("cuts", [])
    return dict(run_dir="", name="t", by=dict(gateway=gw, bt=bt, tcp=tcp, gt=[dict(t_sim=0.0, x=0.0, y=0.0, z=0.0, q=[1.0, 0.0, 0.0, 0.0])]), tree={}, bt=[], cuts=cuts, log=None, stopped="",
                manifest=dict(areas=[dict(sides=dict(left=tg, right=[]))]))


def v(**k):
    r = K.evaluate(run(**k))
    return [r[x]["verdict"] for x in ("K2", "K3", "K4", "K5")]


def test_good_run_passes():
    assert v() == ["PASS"] * 4


def test_too_few_leaves():
    assert v(n=9) == ["FAIL", "PASS", "FAIL", "FAIL"]


def test_healthy_leaf_selected():
    assert v(gw=[dict(src="gateway", t_sim=500, kind="next_target", found=True, leaf="x", cut_bl=[3.3, .45, .5])])[0] == "FAIL"


def test_refined_point_off_the_petiole():
    assert v(off=3.0)[2] == "FAIL"


def test_collateral_cut_and_cut_near_the_stem():
    assert v(cuts=[dict(t=200.0, leaf="healthy_1")])[3] == "FAIL"
    assert v(y=.48)[3] == "FAIL"


def test_odometry_drift_is_not_a_fit_error():
    """Robot really at x = -0.02 while the points are given relative to it: placed with the true pose they are right."""
    R = run()
    R["by"]["gt"][0]["x"] = -0.02
    for e in R["by"]["gateway"]:
        e["cut_bl"][0] += 0.02
    assert K.evaluate(R)["K4"]["verdict"] == "PASS"


def test_axis_mm_uses_the_curve_when_there_is_one():
    import camera_report as cr
    t = dict(petiole_base_world=[0, 0, 0], petiole_dir_world=[1, 0, 0]); assert abs(cr.axis_mm([0.05, 0.002, 0], t) - 2.0) < 1e-9
    t["petiole_curve_world"] = [[0, 0, 0], [0.04, 0.0, 0.0], [0.06, 0.002, 0.0]]; assert abs(cr.axis_mm([0.05, 0.001, 0], t)) < 1e-9 and cr.axis_mm([0.02, 0, 0.003], t) == 3.0


# ---------------------------------------------------------------------------------------------- "stalk seen, no path" is not a failure (student 2026-12-19)
def one(point, *after, no_path=False):
    """Leaf L0 chosen, its cut point measured at `point` mm beside the true stalk, then these robot events; L0 is not cut."""
    R = run(n=0)
    R["by"]["gateway"] += [dict(src="gateway", t_sim=1.0, kind="next_target", found=True, leaf="c0", cut_bl=[.01, .45, .5]),
                           dict(src="gateway", t_sim=2.0, kind="refine", ok=not no_path, no_path=no_path, leaf="c0", cut_bl=[.001 * point, .45, .5])]
    R["by"]["bt"] += [dict(src="bt", t_sim=3.0 + k, t_ros=3.0 + k, event=e, detail=d) for k, (e, d) in enumerate(after)]
    return K.evaluate(R)["outcomes"]


def test_planner_refusal_after_a_right_cut_point_is_not_counted():
    for d in ("MoveToPreCut: MoveArm error 2: MoveGroup error code -1", "MoveToPreCut: MoveArm error 1: no analytic IK solution", "CartesianApproach: MoveArm error 2: the straight line collides (state validity check)"):
        o = one(1, ("node_failure", d))
        assert o["leaves"]["L0"]["outcome"] == "no path" and o["counted"] == 0 and o["chosen"] == 1 and o["yield_of_counted"] is None
    assert one(1, no_path=True)["leaves"]["L0"]["outcome"] == "no path"


def test_real_failures_stay_failures():
    assert one(8, ("node_failure", "MoveToPreCut: MoveArm error 2: MoveGroup error code -1"))["counted"] == 1                  # the measured point was wrong
    assert one(1, ("node_failure", "MoveToPreCut: MoveArm error 3: arm_controller error -5"))["counted"] == 1                  # the arm did not follow its path
    assert one(1, ("node_failure", "MoveToPreCut: MoveArm error 2: MoveGroup action server not available"))["counted"] == 1    # software, not a path
    assert one(1, ("node_failure", "RefineTargetAtStandoff: reason 1"))["leaves"]["L0"]["outcome"] == "arm not in place"
    assert one(1, ("jaws_through", ""), ("node_failure", "MoveToPreCut: MoveArm error 2: x"))["leaves"]["L0"]["outcome"] == "blade closed, leaf still on"
    assert one(1)["counted"] == 1


def test_cut_leaves_are_cut():
    o = K.evaluate(run())["outcomes"]
    assert o["cut"] == o["counted"] == o["chosen"] == 12 and o["yield_of_counted"] == 1.0


# ---- wrong cuts per right cut (2026-12-22) and the rules W1-W3 of a5_camera_real amendment 30
def close(t, load=None):
    ev = [dict(src="bt", t_sim=t - 1.2, t_ros=t - 1.2, event="shear_close_cmd", detail=""), dict(src="bt", t_sim=t, t_ros=t, event="jaws_through", detail="reached")]
    return ev + ([dict(src="bt", t_sim=t, t_ros=t, event="shear_load", detail=load)] if load else [])


def with_bt(R, *ev):
    R["by"]["bt"] += [e for x in ev for e in x]
    return K.evaluate(R)


def test_a_healthy_stalk_cut_is_one_wrong_cut_not_two():
    R = run(n=4, gw=[dict(src="gateway", t_sim=500, kind="refine", ok=True, leaf="x", cut_bl=[3.3, .45, .5])], cuts=[dict(t=502.0, leaf="healthy_1")])
    q = with_bt(R, close(502.5))["cuts"]
    assert (q["right"], q["wrong"], q["wrong_per_right"]) == (4, 1, 0.25)


def test_a_healthy_leaf_cut_while_the_target_was_right_is_a_wrong_cut_too():
    q = K.evaluate(run(n=4, cuts=[dict(t=33.0, leaf="healthy_1")]))["cuts"]
    assert (q["right"], q["wrong"]) == (4, 1)


def test_no_right_cut_has_no_ratio_and_is_said_in_words():
    R = run(n=0, gw=[dict(src="gateway", t_sim=1, kind="next_target", found=True, leaf="x", cut_bl=[3.3, .45, .5]), dict(src="gateway", t_sim=2, kind="refine", ok=True, leaf="x", cut_bl=[3.3, .45, .5])])
    r = with_bt(R, close(4.0))
    assert r["cuts"]["wrong"] == 1 and r["cuts"]["wrong_per_right"] is None and "1 wrong, 0 right" in K.summary(r, True)


def test_interval_of_4_of_12():
    assert [round(x, 2) for x in K.interval(4, 12)] == [0.10, 0.65] and K.interval(0, 0) is None


def test_w_rules():
    R = run(n=2)
    r = with_bt(R, close(3.2, "cut 1.20 s"), close(13.2, "cut 1.10 s"), close(60.0, "empty 0.12 s"))["W"]
    assert (r["W1"]["verdict"], r["W1"]["wrong"]) == ("PASS", []) and r["W1"]["closes"] == 3
    assert with_bt(run(n=2), close(3.2, "empty 0.40 s"))["W"]["W1"]["verdict"] == "FAIL"                 # a leaf fell although the time said "empty"
    assert with_bt(run(n=2), close(60.0, "cut 1.2 s"))["W"]["W1"]["verdict"] == "FAIL"
    look = lambda t: [dict(src="bt", t_sim=t, t_ros=t, event="verify_start", detail="c0")]
    assert with_bt(run(n=2), close(3.2, "cut 1.2 s"), look(5.0))["W"]["W2"]["verdict"] == "PASS"
    assert with_bt(run(n=2), close(3.2, "cut 1.2 s"), look(5.0), look(7.0))["W"]["W2"]["verdict"] == "FAIL"
    al = lambda t, d, end: [dict(src="bt", t_sim=t, t_ros=t, event="align_start", detail=""), dict(src="bt", t_sim=t + d, t_ros=t + d, event="align_end", detail=end)]
    assert with_bt(run(n=2), al(1.0, 6.5, "unseen"), al(40.0, 15.0, ""))["W"]["W3"]["verdict"] == "PASS"
    assert with_bt(run(n=2), al(1.0, 15.9, "unseen"))["W"]["W3"]["verdict"] == "FAIL"


def test_runs_before_the_closing_time_are_not_graded_on_it():
    assert with_bt(run(n=2), close(3.2))["W"]["W1"]["verdict"] == "NOT EVALUATED"


def test_table_over_missions(tmp_path):
    import json
    for name, k5 in (("real_c2", dict(cut=[], collateral=[], blade_on_other_stalk=[dict(t=1.0, leaf="x")])), ("real_c11", dict(cut=["a", "b"], missed=["c"], collateral=[dict(t=9.0, leaf="h")], blade_on_other_stalk=[dict(t=9.4, leaf="x")]))):
        (tmp_path / name).mkdir(); json.dump(dict(run=name, K5=k5), open(tmp_path / name / "results.json", "w"))
    t = K.table(str(tmp_path))
    rows = [l for l in t.splitlines() if l.startswith("| real") or l.startswith("| all")]
    assert rows[0].startswith("| real_c2 | 0 | 1 |") and rows[1].startswith("| real_c11 | 2 | 1 | 0.5 |") and rows[2].startswith("| all, realistic scene | 2 | 2 | 1.0 |") and len(rows) == 3


def test_a_closing_beside_the_sick_leaf_is_counted_apart():
    """real_c13: the blade closed on a leaning main stem next to a sick leaf: not a right cut and, without this, not visible."""
    R = run(n=2)
    R["cuts"] = R["cuts"][:1]
    q = with_bt(R, close(3.2), close(13.2))["cuts"]
    assert (q["right"], q["wrong"], q["still_on"]) == (1, 0, 1)


# ---- K7: time per cut leaf (a5_camera/RULES.md amendment 5: median <= 30 s, longest <= 60 s)
def win(t0, dur, status="SUCCESS"):
    return dict(t0=t0, t1=t0 + dur, dur_s=dur, status=status)


def cut_time(*w, cut=None):
    """Every window cuts a leaf 1 s after its start unless `cut` says which ones do."""
    return K.P.cut_time(list(w), [x["t0"] + 1 for i, x in enumerate(w) if cut is None or i in cut])


def test_time_at_the_limits_passes():
    r = cut_time(win(0, 30.0), win(100, 60.0), win(200, 20.0))
    assert (r["verdict"], r["median_s"], r["max_s"], r["leaves_cut"]) == ("PASS", 30.0, 60.0, 3)


def test_one_leaf_over_60_s_fails():
    r = cut_time(win(0, 20.0), win(100, 20.0), win(200, 60.1))
    assert (r["verdict"], r["over_max_s"]) == ("FAIL", [60.1])


def test_median_over_30_s_fails():
    assert cut_time(win(0, 31.0), win(100, 31.0), win(200, 10.0))["verdict"] == "FAIL"


def test_a_cut_the_robot_did_not_notice_counts():
    """real_c14 a1_R2: cut, not noticed, 209 s. Counting only the confirmed cuts would hide the slowest leaves."""
    r = cut_time(win(0, 20.0), win(100, 209.0, "FAILURE"))
    assert (r["verdict"], r["not_noticed"], r["max_s"]) == ("FAIL", 1, 209.0)


def test_attempts_without_a_cut_are_reported_not_graded():
    r = cut_time(win(0, 20.0), win(100, 200.0, "FAILURE"), win(400, 80.0, "IDLE"), cut=[0])
    assert (r["verdict"], r["attempts_without_cut"], r["time_without_cut_s"], r["attempt_time_per_cut_leaf_s"]) == ("PASS", 2, 280.0, 300.0)


def test_time_without_any_cut_or_with_an_untimed_cut_is_never_a_pass():
    assert cut_time(win(0, 20.0, "FAILURE"), cut=[])["verdict"] == "NOT EVALUATED"
    r = K.P.cut_time([win(0, 20.0)], [1.0, 500.0])                      # the second cut lies in no attempt
    assert (r["verdict"], r["untimed_cuts"]) == ("NOT EVALUATED", 1)
    assert K.P.cut_time([win(0, 70.0)], [1.0, 500.0])["verdict"] == "FAIL"


def cutleaf(t0, t1, uid, status="SUCCESS"):
    e = dict(id="SubTree", name="CutLeaf", uid=uid)
    return [dict(e, prev="IDLE", status="RUNNING", t_ros=t0), dict(e, prev="RUNNING", status=status, t_ros=t1)]


def test_report_grades_the_time():
    R = run()                                                          # leaf i is cut at 10 i + 3
    R["bt"] = [e for i in range(12) for e in cutleaf(10.0 * i + 2, 10.0 * i + 9, i)]
    r = K.evaluate(R)
    assert (r["K7"]["verdict"], r["K7"]["time"]["median_s"]) == ("PASS", 7.0)
    assert "| K7 time per cut leaf | PASS | median 7 s (limit 30), longest 7 s (limit 60)" in K.summary(r, True)
    R["cuts"] = [dict(c, leaf="healthy_1") for c in R["cuts"]]         # a wrong cut is not a quick leaf
    assert K.evaluate(R)["K7"]["verdict"] == "NOT EVALUATED"
