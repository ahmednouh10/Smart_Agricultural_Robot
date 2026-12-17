"""A goal equal to the present pose needs no trajectory; a real motion without points stays an error (live run cam_smoke10)."""
import numpy as np

from greenhouse_arm_commander.move_arm_server import nothing_to_do
from greenhouse_arm_commander.moveit_requests import trajectory_msg


def tr(dq, t=(0.0,)):
    q = np.array([0.1, 0.2, -2.0, 0.7])
    return dict(T=np.array(t), Q=np.linspace(q, q + dq, max(2, len(t)))[:max(1, len(t))] if len(t) > 1 else np.vstack([q + dq]), V=np.zeros((len(t), 4)),
                A=np.zeros((len(t), 4)))


def test_already_there():
    one = tr(0.0)
    assert nothing_to_do(trajectory_msg(one), one)


def test_real_motion_is_sent():
    move = tr(0.3, (0.0, 1.0))
    assert not nothing_to_do(trajectory_msg(move), move)


def test_motion_that_lost_its_points_is_not_called_done():
    broken = tr(0.3, (0.0, 1.0))
    broken["T"] = np.zeros(2)
    assert not trajectory_msg(broken).points and not nothing_to_do(trajectory_msg(broken), broken)
