"""Task 1: JTC-equivalent resampling of a planned trajectory (quintic / cubic / linear Hermite per segment)."""
import numpy as np
import pytest

import common as C
from jtc_spline import resample

Q0 = np.array([0.20, 0.10, -0.30, 0.05])
Q1 = np.array([0.25, 0.60, 0.40, -0.20])


def pt(t, q, v=None, a=None):
    return dict(t=t, positions=list(q), velocities=[] if v is None else list(v), accelerations=[] if a is None else list(a))


def test_quintic_reproduces_endpoints_and_derivatives():
    v0, a0 = np.array([0.0, 0.1, -0.2, 0.05]), np.array([0.0, 0.3, 0.1, -0.2])
    v1, a1 = np.array([0.01, -0.1, 0.2, 0.0]), np.array([0.0, -0.2, 0.4, 0.1])
    t, q, qd, qdd = resample(C.ARM, [pt(0.0, Q0, v0, a0), pt(1.5, Q1, v1, a1)])
    assert t[0] == 0.0 and t[-1] == pytest.approx(1.5, abs=1e-15)
    for k, (qq, vv, aa) in ((0, (Q0, v0, a0)), (-1, (Q1, v1, a1))):
        assert np.allclose(q[k], qq, atol=1e-12) and np.allclose(qd[k], vv, atol=1e-12) and np.allclose(qdd[k], aa, atol=1e-12)


def test_quintic_matches_common_quintic():
    z = np.zeros(4)
    t, q, qd, qdd = resample(C.ARM, [pt(0.0, Q0, z, z), pt(2.0, Q1, z, z)], dt=1e-3)
    tt, qq, vv, aa = C.quintic(Q0, Q1, 2.0, dt=1e-3)
    assert len(t) == len(tt)
    assert np.allclose(q, qq, atol=1e-12) and np.allclose(qd, vv, atol=1e-12) and np.allclose(qdd, aa, atol=1e-12)


def test_cubic_when_no_accelerations():
    v0, v1 = np.array([0.0, 0.2, 0.0, 0.1]), np.array([0.02, 0.0, -0.1, 0.0])
    t, q, qd, qdd = resample(C.ARM, [pt(0.0, Q0, v0), pt(1.0, Q1, v1)], dt=1e-3)
    assert np.allclose(q[0], Q0) and np.allclose(q[-1], Q1, atol=1e-12)
    assert np.allclose(qd[0], v0) and np.allclose(qd[-1], v1, atol=1e-12)
    jerk = np.diff(qdd, axis=0) / np.diff(t)[:, None]
    assert np.allclose(jerk[1:-1], jerk[1], atol=1e-6)          # cubic: qdd is linear in t (constant third derivative)


def test_linear_when_positions_only():
    t, q, qd, qdd = resample(C.ARM, [pt(0.0, Q0), pt(2.0, Q1)], dt=1e-3)
    assert np.allclose(qd, (Q1 - Q0) / 2.0, atol=1e-12)
    assert np.allclose(qdd, 0.0)
    assert np.allclose(q[-1], Q1, atol=1e-12)


def test_resample_reorders_and_ignores_extra_joints():
    names = ["elbow_joint", "right_blade_joint", "lift_joint", "wrist_pitch_joint", "shoulder_joint"]
    order = [2, 4, 0, 3]                                         # ARM index -> position in `names` (blade at 1 ignored)
    def shuffled(q):
        out = [0.0] * 5; out[1] = 0.123
        for arm_i, pos in enumerate(order):
            out[pos] = q[arm_i]
        return out
    t, q, qd, qdd = resample(names, [dict(t=0.0, positions=shuffled(Q0), velocities=[], accelerations=[]),
                                     dict(t=1.0, positions=shuffled(Q1), velocities=[], accelerations=[])])
    assert q.shape[1] == 4
    assert np.allclose(q[0], Q0) and np.allclose(q[-1], Q1, atol=1e-12)


def test_missing_arm_joint_raises():
    names = ["lift_joint", "shoulder_joint", "elbow_joint"]
    with pytest.raises(ValueError):
        resample(names, [dict(t=0.0, positions=[0, 0, 0], velocities=[], accelerations=[]),
                         dict(t=1.0, positions=[0.1, 0.1, 0.1], velocities=[], accelerations=[])])


def test_fewer_than_two_points_raises():
    with pytest.raises(ValueError):
        resample(C.ARM, [pt(0.0, Q0)])


def test_resample_rejects_non_increasing_times():          # final review I1: a duplicate timestamp must not give NaN samples
    with pytest.raises(ValueError):
        resample(C.ARM, [pt(0.0, Q0), pt(1.0, Q1), pt(1.0, Q1)])
