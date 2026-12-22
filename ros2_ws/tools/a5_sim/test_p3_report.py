"""Unit tests and positive controls for p3_report.py (each control is an input the check MUST flag). Run: python3 -m pytest -q test_p3_report.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p3_report as P  # noqa: E402

NORMAL = ["OperatorAlign", "StartRow", "Preflight", "HomeArm", "HoldChassis", "OrientArmToRow", "MoveToLevel", "SettlePose", "InspectWindow",
          "MoveToPreCut", "RefineTargetAtStandoff", "CartesianApproach", "ActuateShear", "RetractToSafe", "InspectWindow", "TargetedSpray",
          "LogWindowResult", "StepDown", "SettlePose", "InspectWindow", "TargetedSpray", "LogWindowResult", "SideDone", "StowArm",
          "RowEndReached", "ReportRow"]


def seq(names):
    return [(s, float(i)) for i, s in enumerate(names)]


def test_normal_path_conforms():
    vb, eb = P.conformance(seq(NORMAL), P.allowed_v2())
    assert vb == [] and eb == []


def test_positive_control_swapped_states_flagged():
    bad = list(NORMAL)
    i = bad.index("CartesianApproach")
    bad[i], bad[i + 1] = bad[i + 1], bad[i]              # shear closes before the approach
    vb, eb = P.conformance(seq(bad), P.allowed_v2())
    assert eb, "swapped children must produce a bad edge"


def test_positive_control_stepup_renamed():
    vb, _ = P.conformance(seq(NORMAL[:17] + ["StepUp"]), P.allowed_v2())
    assert vb == ["StepUp"], "StepUp is replaced by StepDown (amendment 2)"


def test_cv2_failure_edges_allowed():
    a = P.allowed_v2()
    for s, t in P.CV2_EDGES:
        assert t in a[s]


def test_positive_control_servo_not_paused():
    goals = {"g1": (10.0, 12.0, [1, 4]), "g2": (20.0, 22.0, [1, 4])}
    calls = [dict(t_sim=9.9, service="pause_servo", success=True), dict(t_sim=15.0, service="unpause_servo", success=True)]
    bad = P.servo_paused_before_goals(goals, calls)
    assert [b["goal"] for b in bad] == ["g2"]


def test_servo_paused_ok():
    goals = {"g1": (10.0, 12.0, [1, 4])}
    assert P.servo_paused_before_goals(goals, [dict(t_sim=10.0, service="pause_servo", success=True)]) == []


def test_positive_control_jtc_goal_outside_move_arm():
    arm = {"a": (10.0, 20.0, [])}
    jtc = {"j1": (12.0, 13.0, []), "j2": (25.0, 26.0, [])}
    assert [b["goal"] for b in P.jtc_inside_move_arm(jtc, arm)] == ["j2"]


def test_row_end_then_wait_is_idle():
    vb, eb = P.conformance(seq(NORMAL + ["Idle"]), P.allowed_v2())
    assert vb == [] and eb == []


def test_positive_control_collateral():
    looks = [dict(t_sim=1.0, detail="a1_L2"), dict(t_sim=5.0, detail="a1_L1")]
    cuts = [dict(t=2.0, leaf="a1_L2"), dict(t=6.0, leaf="a1_L2"), dict(t=7.0, leaf="x_not_target")]
    bad = P.collateral(cuts, looks, {"a1_L1", "a1_L2"})
    assert [b["t"] for b in bad] == [6.0, 7.0]


# ---- c2 since 2026-12-22: the 10 s / 15 s limit only with old_rule, otherwise K7 (a5_camera/RULES.md amendment 5)
def timed_run(dur, manifest=True):
    """Two leaves of one height band, the second cut `dur` seconds after the first one."""
    e = dict(id="SubTree", name="CutLeaf")
    bt = [x for i, t in enumerate((0.0, dur)) for x in (dict(e, uid=i, prev="IDLE", status="RUNNING", t_ros=t), dict(e, uid=i, prev="RUNNING", status="SUCCESS", t_ros=t + dur - .1))]
    man = dict(areas=[dict(sides=dict(left=[dict(id="a"), dict(id="b")], right=[]))]) if manifest else None
    return dict(bt=bt, cuts=[dict(t=dur - 1, leaf="a"), dict(t=2 * dur - 1, leaf="b")], manifest=man)


def c2(monkeypatch, dur, manifest=True, motor=3.0, **k):
    row = dict(leaf="b", repositioning=False, T_leaf_s=dur, T_motor_s=motor, jaws="reached")
    monkeypatch.setattr(P, "leaf_times", lambda R: [row])
    return P.check_c2(timed_run(dur, manifest), **k)


def test_a_20_s_leaf_passes_the_new_rule_and_fails_the_old_one(monkeypatch):
    assert c2(monkeypatch, 20.0)["verdict"] == "PASS"
    assert c2(monkeypatch, 20.0, old_rule=True)["verdict"] == "FAIL"


def test_the_4_s_motor_gate_stays(monkeypatch):
    assert c2(monkeypatch, 20.0, motor=4.1)["verdict"] == "FAIL"


def test_a_recording_without_its_scene_file_is_not_graded_on_time(monkeypatch):
    r = c2(monkeypatch, 20.0, manifest=False)
    assert (r["cut_time"]["verdict"], r["verdict"]) == ("NOT EVALUATED", "NOT EVALUATED")
