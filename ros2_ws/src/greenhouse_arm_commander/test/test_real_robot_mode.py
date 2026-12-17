"""move_arm_server with the real-robot parameters of step 5 (smooth_window_s, reference_delay_s) against the mocks of test_server_mocks.py."""
import os
import threading
import time

import numpy as np
import pytest
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.parameter import Parameter

from conftest import BRINGUP_CFG, MOVEIT_CFG
from greenhouse_arm_commander import params as P
from greenhouse_arm_commander.kinematics import ARM
from greenhouse_interfaces.action import MoveArm
from test_server_mocks import Harness

R = MoveArm.Result


@pytest.fixture(scope="module")
def h(urdf_file, kin):
    vmax, _ = P.load_joint_limits(os.path.join(MOVEIT_CFG, "joint_limits.yaml"))
    x = Harness(urdf_file, kin, vmax)
    x.server.set_parameters([Parameter("smooth_window_s", value=0.10), Parameter("reference_delay_s", value=0.035)])
    yield x
    x.shutdown()


class Reference:
    """Publishes what the controller would: the reference (here: the measured pose, plus an offset)."""

    def __init__(self, h, offset):
        self.h, self.offset, self.stop = h, np.asarray(offset, float), False
        self.th = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self.stop:
            m = JointTrajectoryControllerState()
            m.header.stamp = self.h.server.get_clock().now().to_msg()
            m.joint_names = list(ARM)
            m.reference.positions = [float(x) for x in self.h.mocks.q + self.offset]
            self.h.server._on_cs(m)
            time.sleep(0.01)

    def __enter__(self):
        self.th.start()
        return self

    def __exit__(self, *_):
        self.stop = True
        self.th.join()


def line():
    g = MoveArm.Goal()
    g.mode, g.line_length_m, g.timeout_s = MoveArm.Goal.LINE, 0.030, 10.0
    return g


def test_approach_gets_smooth_timing_and_widened_backstop(h):
    h.mocks.reset()
    time.sleep(0.15)
    h.mocks.jtc_duration = 0.2
    _, amax = P.load_joint_limits(os.path.join(MOVEIT_CFG, "joint_limits.yaml"))
    tol, _ = P.load_cut_tolerances(os.path.join(BRINGUP_CFG, "cut_tolerances.yaml"))
    h.mocks.mg_code = -1                    # Pilz refuses: the line comes from the joint-space method
    with Reference(h, [0, 0, 0, 0]):
        res, _, _ = h.send(line())
    assert h.mocks.jtc_goals, res.message
    g = h.mocks.jtc_goals[-1]
    A = np.array([p.accelerations for p in g.trajectory.points])
    V = np.array([p.velocities for p in g.trajectory.points])
    assert (np.abs(A) <= amax * (1 + 1e-9)).all() and not V[-1].any()
    for k, j in enumerate(ARM):
        sent = next(t.position for t in g.path_tolerance if t.name == j)
        assert abs(sent - (float(tol[j]) + np.abs(V[:, k]).max() * 0.035)) < 1e-9
    assert g.goal_tolerance


def test_monitor_cancels_when_the_arm_leaves_the_path(h):
    h.mocks.reset()
    time.sleep(0.15)
    h.mocks.jtc_duration, h.mocks.mg_code = 3.0, -1
    t = time.monotonic()
    with Reference(h, [0, 0.012, 0, 0]):     # 12 mrad off, the tolerance is 8.95
        res, _, _ = h.send(line())
    assert not res.success and res.error_code == R.EXECUTION_FAILED and "off the path" in res.message, res.message
    assert h.mocks.jtc_cancels >= 1 and time.monotonic() - t < 2.0
    assert h.server._monitor is None
