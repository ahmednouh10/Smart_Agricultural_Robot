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


def test_urdf_limits_and_other_joint_clamp_live_values():
    from greenhouse_arm_commander.start_state import clamped_other_joints, urdf_position_limits
    urdf = """<robot name="r">
      <joint name="lift_joint" type="prismatic"><limit lower="0" upper="0.42" effort="1" velocity="1"/></joint>
      <joint name="right_blade_joint" type="revolute"><limit lower="0" upper="0.1745" effort="1" velocity="1"/></joint>
      <joint name="front_right_steering_joint" type="revolute"><limit lower="-0.7" upper="0.7" effort="1" velocity="1"/></joint>
      <joint name="rear_left_wheel_joint" type="continuous"/>
    </robot>"""
    lim = urdf_position_limits(urdf)
    assert set(lim) == {"lift_joint", "right_blade_joint", "front_right_steering_joint"}
    js = {"lift_joint": -0.000459, "right_blade_joint": -1e-9, "front_right_steering_joint": 0.000049, "rear_left_wheel_joint": 13.3}
    names, pos = clamped_other_joints(js, lim, {"lift_joint"}, 0.002)   # p3a_try10 live values; the arm joint is excluded
    assert names == ["right_blade_joint"] and pos == [0.0]
    names, _ = clamped_other_joints({"right_blade_joint": -0.01}, lim, set(), 0.002)
    assert names == []                                                    # a real excursion is not hidden
