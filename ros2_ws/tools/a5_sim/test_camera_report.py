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
        bt.append(dict(src="bt", t_sim=t + 2, event="look_done", detail=f"c{i}"))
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
