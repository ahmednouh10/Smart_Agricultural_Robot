"""Task 2: torque / motor-load model shared with the report (results.json numbers, MJCF model)."""
import json
import os

import numpy as np
import pinocchio as pin
import pytest

import analyze as AN
import common as C
from torque_model import ArmTorqueModel

Q = np.array([0.25, 0.4, 1.1, -0.2]); QD = np.array([0.01, 0.3, -0.5, 0.1]); QDD = np.array([0.02, 0.4, -0.6, 0.2])


@pytest.fixture(scope="module")
def tm():
    return ArmTorqueModel()


@pytest.fixture(scope="module")
def arm():
    full, red = C.load_arm()
    return red, red.createData()


def test_motion_only_equals_rnea_plus_damping(tm, arm):
    red, d = arm
    s = tm.sample(Q, QD, QDD, tool_force=0.0)
    expect = pin.rnea(red, d, Q, QD, QDD) + red.damping * QD
    assert np.allclose(s.tau_motion, expect, atol=1e-12)
    assert np.allclose(s.tau_case, np.abs(expect) + tm.coulomb, atol=1e-12)


def test_design_case_matches_analyze(tm, arm):
    red, d = arm
    s = tm.sample(Q, QD, QDD, tool_force=2.0)
    J, _ = AN.tool_terms(red, d, Q[None, :])
    lever = np.abs(J[0]).max(axis=0)
    expect = np.abs(pin.rnea(red, d, Q, QD, QDD) + red.damping * QD) + 2.0 * lever + tm.coulomb
    assert np.allclose(s.tau_case, expect, atol=1e-12)


def test_load_uses_rated_allowance(tm):
    s = tm.sample(Q, QD, QDD, tool_force=2.0)
    expect = tm.act.motor_mag(s.tau_case[None, :], QDD[None, :])[0] / tm.act.rated
    assert np.allclose(s.load, expect, atol=1e-12)
    assert np.allclose(s.motor_torque, expect * tm.act.rated, atol=1e-12)


def test_pullout_load_grows_with_speed(tm):
    slow = tm.sample(Q, np.array([0, 0.1, 0, 0]), np.zeros(4), tool_force=2.0)
    fast = tm.sample(Q, np.array([0, 1.4, 0, 0]), np.zeros(4), tool_force=2.0)
    assert fast.load_pullout.shape == (3,)
    assert fast.load_pullout[1] > slow.load_pullout[1]


def test_verdict_flags_over(tm):
    t, q, qd, qdd = C.quintic(C.HOME, np.array([0.2, 1.0, 1.4, 0.0]), 4.0, dt=0.01)
    v = tm.verdict(t, q, qd, qdd, tool_force=2.0)
    assert "shoulder" in v.over and not v.ok and v.tool_force == 2.0
    assert v.duration == pytest.approx(4.0)
    assert 0.0 < v.speed_pct < 100.0
    calm = tm.verdict(t, q, qd, qdd, tool_force=0.0)
    assert calm.ok and calm.over == []


def test_verdict_matches_results_json_target(tm):
    R = json.load(open(os.path.join(C.OUT, "results.json")))
    tg = R["targets"][11]
    t, q, qd, qdd = C.quintic(C.HOME, np.array(tg["q_cut"]), tg["T"])
    v = tm.verdict(t, q, qd, qdd, tool_force=tm.F_design)
    assert np.allclose(v.peak_load, tg["util_design"], rtol=1e-6)


def test_verdict_non_finite_is_never_ok(tm):                # final review I1: NaN peaks must read OVER, never ALL_OK
    t, q, qd, qdd = C.quintic(C.HOME, np.array([0.2, 0.3, 0.2, 0.0]), 2.0, dt=0.01)
    qdd = qdd.copy(); qdd[5, 1] = np.nan
    v = tm.verdict(t, q, qd, qdd, tool_force=0.0)
    assert not v.ok and "shoulder" in v.over


def test_verdict_records_start_and_goal(tm):                # final review I3: the log must identify the motion
    t, q, qd, qdd = C.quintic(C.HOME, np.array([0.2, 0.3, 0.2, 0.0]), 2.0, dt=0.01)
    v = tm.verdict(t, q, qd, qdd, tool_force=0.0)
    assert np.allclose(v.q_start, C.HOME) and np.allclose(v.q_goal, [0.2, 0.3, 0.2, 0.0])
