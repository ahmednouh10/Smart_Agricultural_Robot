"""Task 2 (cut-cycle check): Jacobian / damped-least-squares tool-path tracker with joint-limit time scaling."""
import math
import os
import sys

import numpy as np
import pinocchio as pin
import pytest

import common as C
import dls_track as D

TOOLS = C.TOOLS


@pytest.fixture(scope="module")
def arm():
    return C.load_arm()[1]


@pytest.fixture(scope="module")
def data(arm):
    return arm.createData()


@pytest.fixture(scope="module")
def lim():
    return C.limits()


def _ik(model, data, p, theta, q0, iters=200):
    """Newton / pseudo-inverse solve of task(q) = (p, theta) from q0 (test helper only)."""
    q = np.array(q0, float); Lt = D.tcp_offset(model)
    for _ in range(iters):
        e = np.array([*(np.asarray(p) - D.task(model, data, q)[:3]), Lt * (theta - D.task(model, data, q)[3])])
        if np.linalg.norm(e) < 1e-10:
            break
        q = q + np.linalg.pinv(D.task_jacobian(model, data, q)) @ e
    assert np.linalg.norm(e) < 1e-8, "test IK did not converge"
    return q


def test_jacobian_matches_finite_difference(arm, data):
    sys.path.insert(0, os.path.join(TOOLS, "singularity"))
    sys.path.insert(0, TOOLS)
    saved = sys.modules.pop("common")            # tools/singularity/manip imports arm_ik, not common, but keep ours safe
    try:
        import manip as MP
    finally:
        sys.modules["common"] = saved
    Lt = D.tcp_offset(arm)
    assert Lt == pytest.approx(0.1568, abs=2e-4)
    rng = np.random.default_rng(3)
    lo, hi = arm.lowerPositionLimit, arm.upperPositionLimit
    h = 1e-6
    for _ in range(20):
        q = lo + (hi - lo) * rng.random(4)
        J = D.task_jacobian(arm, data, q)
        fd = np.zeros((4, 4))
        for k in range(4):
            dq = np.zeros(4); dq[k] = h
            fd[:, k] = (D.task(arm, data, q + dq) - D.task(arm, data, q - dq)) / (2 * h)
        fd[3] *= Lt                                     # task_jacobian row 4 is Lt * dtheta/dq
        np.testing.assert_allclose(J, fd, atol=1e-6)
        J4 = MP.J4(q)                                   # manip.J4 row 4 is dtheta/dq
        Jm = J.copy(); Jm[3] /= Lt
        np.testing.assert_allclose(Jm, J4, atol=1e-5)


def test_straight_line_tracked(arm, data):
    sys.path[:0] = [os.path.join(TOOLS, "comparison"), os.path.join(TOOLS, "stage_b"), os.path.join(TOOLS, "stage_a"), TOOLS]
    saved = sys.modules.pop("common")                   # run_compare imports tools/stage_b/common under the same name
    try:
        import run_compare as RC
    finally:
        sys.modules["common"] = saved
    t = C.load_targets()[2]
    pre, cut, pitch, q_pre = np.array(t["pre"]), np.array(t["cut"]), t["pitch"], np.array(t["q_pre"])
    prm = dict(eps=0.15, lmax=0.05, K=10)
    ref, _ = RC.dls_line(q_pre, pre, cut, pitch, prm=prm)
    wp = np.array([[*pre, pitch], [*cut, pitch]])
    vmax, amax = C.limits()
    r = D.track(arm, q_pre, wp, 0.10, 0.20, D.DLSParams(eps=0.15, lmax=0.05, K=10.0), vmax, amax)
    assert r.ok, r.reason
    assert r.max_dev_mm < 1.0
    assert r.end_err_mm < 0.05
    assert abs(r.duration - float(ref["T"][-1])) < 0.05
    assert r.scale == pytest.approx(1.0)


def _transit(arm, data):
    """A 0.5 m horizontal line inside the joint-position limits (x = 0.55, y -0.25 -> 0.25, z 0.60), pitch 0, lift 0.16."""
    q0 = _ik(arm, data, [0.55, -0.25, 0.60], 0.0, [0.2, -0.5, 1.2, 0.0])
    wp = np.array([[0.55, -0.25, 0.60, 0.0], [0.55, 0.25, 0.60, 0.0]])
    return q0, wp


def test_scaling_respects_limits(arm, data, lim):
    vmax, amax = lim
    q0, wp = _transit(arm, data)
    r = D.track(arm, q0, wp, 0.4, 1.0, D.DLSParams(eps=0.15, lmax=0.05, K=10.0), vmax, amax)
    assert np.max(np.abs(r.V) / vmax) <= 1.0 + 1e-6
    assert np.max(np.abs(r.A) / amax) <= 1.0 + 1e-6
    assert r.scale < 1.0 and r.limit_bound
    assert r.ok, r.reason


def test_scaling_terminates(arm, data, lim):
    vmax, amax = lim
    q0 = np.array([0.05, 0.5, -1.0, 0.0])
    p0 = D.task(arm, data, q0)
    wp = np.array([p0, p0 + np.array([0.0, 0.0, 0.3, 0.0])])
    r = D.track(arm, q0, wp, 0.4, 1.0, D.DLSParams(eps=0.15, lmax=0.05, K=10.0), vmax, amax)
    assert r.iterations <= 8
    assert r.limit_bound or r.scale < 1.0
    assert 0.0 < r.scale < 1.0
    assert np.max(np.abs(r.V[:, 0])) <= vmax[0] * (1.0 + 1e-6)


def test_unreachable_line_reports_failure(arm, data, lim):
    vmax, amax = lim
    q0 = np.array([0.2, 0.0, -1.5, 0.0])
    sh = np.array([*D.shoulder_xy(arm, data)])
    p0 = D.task(arm, data, q0)
    u = (p0[:2] - sh) / np.linalg.norm(p0[:2] - sh)
    far = sh + 0.60 * u * (1.0 + 0.0)                   # 0.60 m from the shoulder axis: beyond the ~0.56 m reach
    wp = np.array([p0, [far[0], far[1], p0[2], 0.0]])
    r = D.track(arm, q0, wp, 0.1, 0.2, D.DLSParams(eps=0.15, lmax=0.05, K=10.0), vmax, amax)
    assert not r.ok
    assert "not reached" in r.reason


def test_degenerate_path(arm, data, lim):
    vmax, amax = lim
    q0 = np.array([0.2, 0.5, -1.0, 0.0])
    p0 = D.task(arm, data, q0)
    prm = D.DLSParams(eps=0.15, lmax=0.05, K=10.0)
    one = D.track(arm, q0, p0[None, :], 0.1, 0.2, prm, vmax, amax)
    assert one.ok and one.duration == 0.0
    dup = D.track(arm, q0, np.array([p0, p0, p0]), 0.1, 0.2, prm, vmax, amax)
    assert dup.ok and dup.duration == 0.0
    wp = np.array([p0, p0, p0 + np.array([0.0, 0.03, 0.0, 0.0]), p0 + np.array([0.0, 0.03, 0.0, 0.0])])
    r = D.track(arm, q0, wp, 0.1, 0.2, prm, vmax, amax)
    assert r.ok, r.reason
    assert r.end_err_mm < 0.05
    q = D.joint_path_to_task(arm, data, np.array([q0, q0 + [0.0, 0.1, 0.0, 0.0]]))
    assert q.shape == (2, 4)


def _target3_line(arm):
    t = C.load_targets()[2]
    wp = np.array([[*t["pre"], t["pitch"]], [*t["cut"], t["pitch"]]])
    return np.array(t["q_pre"]), wp


def test_no_end_of_motion_acceleration_artefact(arm, data, lim):
    """The last velocity sample is the real last qd (not forced to 0): no V[-2]/dt spike, scaling unaffected by it."""
    vmax, amax = lim
    q0, wp = _target3_line(arm)
    r = D.track(arm, q0, wp, 0.10, 0.20, D.DLSParams(eps=0.15, lmax=0.05, K=10.0), vmax, amax)
    assert r.ok, r.reason
    dt = r.t[-1] - r.t[-2]
    np.testing.assert_allclose(r.V[-1] * dt, r.Q[-1] - r.Q[-2], atol=1e-12)   # the last velocity sample is the real last qd
    assert np.max(np.abs(r.V[-1]) / vmax) < 1e-2                       # ends at tolerance: velocity ~ 0
    assert np.all(np.max(np.abs(r.A[-3:]), axis=0) <= np.max(np.abs(r.A[:-3]), axis=0))   # no jump beyond the profile's own level
    np.testing.assert_allclose(r.A[-1], (r.V[-1] - r.V[-2]) / (r.t[-1] - r.t[-2]), atol=1e-12)
    # ending on the settle timeout (no convergence wait) must not shrink a gentle line either
    r0 = D.track(arm, q0, wp, 0.10, 0.20, D.DLSParams(eps=0.15, lmax=0.05, K=10.0, settle=0.0), vmax, amax)
    assert r0.scale == pytest.approx(1.0) and r0.iterations == 1 and not r0.limit_bound


def test_zigzag_polyline_scaled_and_tracked(arm, data, lim):
    """4 waypoints / 3 segments with 90 degree corners at 0.4 / 1.0: corner velocity changes are measured in full (forward/
    backward difference) and scaled away; the corners are rounded (DLSParams.blend) so that this is feasible at all."""
    vmax, amax = lim
    wp = np.array([[0.55, -0.15, 0.60, 0.0], [0.55, 0.10, 0.60, 0.0], [0.50, 0.10, 0.60, 0.0], [0.50, -0.10, 0.60, 0.0]])
    q0 = _ik(arm, data, wp[0, :3], 0.0, [0.2, -0.5, 1.2, 0.0])
    r = D.track(arm, q0, wp, 0.4, 1.0, D.DLSParams(eps=0.15, lmax=0.05, K=10.0), vmax, amax)
    assert r.ok, r.reason
    assert r.max_dev_mm <= 10.0
    assert r.end_err_mm < 0.05
    assert np.max(np.abs(r.V[-1]) / vmax) < 1e-2                         # the reference stopped at the end
    assert np.max(np.abs(r.V) / vmax) <= 1.0 + 1e-6
    assert np.max(np.abs(r.A) / amax) <= 1.0 + 1e-6
    assert r.limit_bound and r.scale < 1.0 and r.iterations <= 8
    # corner jumps are not hidden: A is at least the largest single-step velocity change / dt
    dt = r.t[1] - r.t[0]
    assert np.max(np.abs(r.A) / amax) >= np.max(np.abs(np.diff(r.V, axis=0)) / dt / amax) - 1e-9


def test_sharp_corner_without_blend_reports_failure_not_exception(arm, data, lim):
    """blend = 0 keeps the sharp corners: a one-step joint velocity jump cannot meet amax, so the tracker must say so."""
    vmax, amax = lim
    wp = np.array([[0.55, -0.15, 0.60, 0.0], [0.55, 0.10, 0.60, 0.0], [0.50, 0.10, 0.60, 0.0]])
    q0 = _ik(arm, data, wp[0, :3], 0.0, [0.2, -0.5, 1.2, 0.0])
    r = D.track(arm, q0, wp, 0.4, 1.0, D.DLSParams(eps=0.15, lmax=0.05, K=10.0, blend=0.0), vmax, amax)
    assert r.iterations <= 8 and r.limit_bound
    assert not r.ok and "limits still exceeded" in r.reason


def test_velocity_bound_transit_keeps_acceleration(arm, data, lim):
    """A7: a pure lift climb is velocity-bound (0.04 m/s) and acceleration-feasible. Only v may be scaled: the duration must be
    within 5 % of the joint-limit floor L/v + v/a of the lift (0.2 m: 0.2/0.04 + 0.04/0.1 = 5.4 s), not seconds more
    (v1 scaled a by f^2 as well and took 9.6 s here)."""
    vmax, amax = lim
    q0 = np.array([0.05, 0.5, -1.0, 0.0])
    p0 = D.task(arm, data, q0)
    L = 0.20
    wp = np.array([p0, p0 + np.array([0.0, 0.0, L, 0.0])])
    r = D.track(arm, q0, wp, 0.4, 1.0, D.DLSParams(eps=0.15, lmax=0.05, K=10.0), vmax, amax)
    assert r.ok, r.reason
    floor = L / vmax[0] + vmax[0] / amax[0]
    assert floor * 0.99 <= r.duration <= 1.05 * floor, (r.duration, floor)
    assert np.max(np.abs(r.V / vmax)) <= 1.0 + 1e-6 and np.max(np.abs(r.A / amax)) <= 1.0 + 1e-6
    assert r.limit_bound and r.scale == pytest.approx(vmax[0] / 0.4, rel=0.05)

