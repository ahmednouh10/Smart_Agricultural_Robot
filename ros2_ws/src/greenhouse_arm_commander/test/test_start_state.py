"""Phase 3 fix (live run p3a_try9): the stow lift sits ~0.4 mm below its lower limit; CHOMP rejected that start state."""
import numpy as np

from greenhouse_arm_commander.start_state import clamp_start_state

LIM = np.array([[0.0, 0.42], [-1.0, 2.0], [-2.6, 0.0], [-1.6, 1.6]])


def test_inside_limits_is_unchanged():
    q = np.array([0.1, 0.5, -1.0, 0.2])
    out, ex = clamp_start_state(q, LIM, 0.002)
    assert ex == 0.0 and np.array_equal(out, q)


def test_live_stow_sag_is_clamped_onto_the_limit():
    q = np.array([-0.0004007512528705, 1.4681707593344457, -2.4385506062801023, 0.7743797431701159])   # p3a_try9 js record
    out, ex = clamp_start_state(q, LIM, 0.002)
    assert abs(ex - 0.0004007512528705) < 1e-12
    assert out[0] == 0.0 and np.array_equal(out[1:], q[1:])


def test_large_excursion_is_refused_and_not_clamped():
    q = np.array([-0.01, 0.5, -1.0, 0.2])
    out, ex = clamp_start_state(q, LIM, 0.002)
    assert ex > 0.002 and np.array_equal(out, q)


def test_upper_limit_side():
    q = np.array([0.4215, 0.5, -1.0, 0.2])
    out, ex = clamp_start_state(q, LIM, 0.002)
    assert out[0] == 0.42 and abs(ex - 0.0015) < 1e-12
