"""row_drive node in-process (rclpy, fake /odom plant): R1 zero on every exit, R2, R3 node level, R4/R5/R6/R7/R8/R9."""
import time

import pytest
from action_msgs.msg import GoalStatus
from conftest import record
from greenhouse_interfaces.action import DriveSegment
from harness import DriveClient, Plant, Recorder, Spinner, overrides, wait_until

from greenhouse_base_executive.row_drive import RowDrive

OK, TIMEOUT, CANCELED, BLOCKED, ODOM_LOST = 0, 1, 2, 3, 4


class Rig:
    def __init__(self, plant_kw=None, **param):
        self.drive = RowDrive(parameter_overrides=overrides(**param)) if param else RowDrive()
        self.plant = Plant(**(plant_kw or {}))
        self.rec = Recorder()
        self.client = DriveClient()
        self.sp = Spinner(self.drive, self.plant, self.rec, self.client)
        assert self.client.ac.wait_for_server(timeout_sec=10.0), "no action server"
        time.sleep(0.3)                # discovery of the /cmd_vel_row and /odom endpoints

    def close(self):
        self.sp.close()

    # evidence helpers
    def assert_zero_exit(self, mark, min_nonzero=5):
        """R1: after the result the last /cmd_vel_row message is zero and no non-zero message follows the first zero after the end."""
        time.sleep(0.3)
        msgs = self.rec.msgs[mark:]
        nz = [m for m in msgs if abs(m[1]) > 0.0 or abs(m[2]) > 0.0]
        assert len(nz) >= min_nonzero, f"void test: only {len(nz)} non-zero commands while driving"
        assert msgs[-1][1] == 0.0 and msgs[-1][2] == 0.0, "last command is not zero"
        last_nz = max(i for i, m in enumerate(msgs) if m[1] != 0.0 or m[2] != 0.0)
        assert last_nz < len(msgs) - 1, "no zero after the last non-zero"
        return len(msgs) - 1 - last_nz            # number of zero messages at the end


@pytest.fixture
def rig_factory():
    rigs = []

    def make(plant_kw=None, **param):
        r = Rig(plant_kw, **param)
        rigs.append(r)
        return r
    yield make
    for r in rigs:
        r.close()


def test_R1_R5_success_zero_feedback_and_node_stop_accuracy(rig_factory):
    r = rig_factory()
    mark = r.rec.mark()
    gh = r.client.send(0.5, 0.3, 20.0)
    assert gh.accepted
    res = r.client.result(gh)
    assert res.status == GoalStatus.STATUS_SUCCEEDED and res.result.success and res.result.error_code == OK
    zeros = r.assert_zero_exit(mark)
    assert zeros >= 3                                          # zero_repeat
    err = res.result.travelled_m - 0.5
    plant_err = r.plant.x - 0.5
    assert abs(plant_err) <= 0.005 and abs(err) <= 0.005
    # R5 feedback
    fb = r.client.feedback
    assert len(fb) >= 5
    for f in fb:
        assert abs(f.travelled_m + f.remaining_m - 0.5) <= 1e-6
        assert 0.0 <= f.speed_mps <= 0.3 + 1e-9
    # R4 at node level: speed cap and straight
    cmds = [m for m in r.rec.msgs[mark:]]
    assert max(abs(m[1]) for m in cmds) <= 0.3 + 1e-9 and all(m[2] == 0.0 for m in cmds)
    record("R3_node_0.5m_0.3mps", dict(plant_error_m=plant_err, reported_error_m=err, zero_messages_at_end=zeros,
                                        feedback_count=len(fb), max_cmd=max(abs(m[1]) for m in cmds)))


def test_R3_node_second_case_and_R7_reverse(rig_factory):
    r = rig_factory()
    mark = r.rec.mark()
    gh = r.client.send(-0.3, 0.2, 20.0)
    res = r.client.result(gh)
    assert res.result.success
    r.assert_zero_exit(mark)
    msgs = r.rec.msgs[mark:]
    assert any(m[1] < 0.0 for m in msgs) and not any(m[1] > 0.0 for m in msgs)
    assert abs(r.plant.x - (-0.3)) <= 0.005
    record("R7_node_reverse_-0.3m", dict(plant_error_m=r.plant.x + 0.3))


def test_R1_cancel_zero(rig_factory):
    r = rig_factory()
    mark = r.rec.mark()
    gh = r.client.send(2.0, 0.2, 30.0)
    assert wait_until(lambda: len(r.client.feedback) >= 8, 6.0) is not None     # driving
    fut = gh.cancel_goal_async()
    assert wait_until(fut.done, 3.0) is not None
    res = r.client.result(gh, 5.0)
    assert res.status == GoalStatus.STATUS_CANCELED and res.result.error_code == CANCELED and not res.result.success
    r.assert_zero_exit(mark)
    assert r.plant.x < 1.9


def test_R1_R9_timeout_zero(rig_factory):
    r = rig_factory(plant_kw=dict(gain=0.1))                  # base moves at 1/10 of the commanded speed
    mark = r.rec.mark()
    t0 = time.monotonic()
    gh = r.client.send(1.0, 0.2, 1.5)
    res = r.client.result(gh, 8.0)
    dt = time.monotonic() - t0
    assert res.result.error_code == TIMEOUT and res.status == GoalStatus.STATUS_ABORTED and not res.result.success
    assert 1.5 <= dt <= 1.5 + 2 * 0.05 + 0.5               # + goal handshake slack
    r.assert_zero_exit(mark)
    record("R9_timeout_result_after_s", dt)


def test_R2b_R1_odom_lost_mid_drive(rig_factory):
    r = rig_factory()
    mark = r.rec.mark()
    gh = r.client.send(3.0, 0.2, 30.0)
    assert wait_until(lambda: r.plant.x > 0.08, 6.0) is not None
    r.plant.frozen = True
    t_freeze = time.monotonic()
    x_at_freeze = r.plant.x
    res = r.client.result(gh, 5.0)
    dt = time.monotonic() - t_freeze
    assert res.result.error_code == ODOM_LOST and not res.result.success and res.status == GoalStatus.STATUS_ABORTED
    assert dt <= 0.5 + 2 * 0.05 + 0.15                         # odom_timeout + 2 periods (+ handler jitter)
    assert abs(res.result.travelled_m - x_at_freeze) <= 0.02   # distance at the last good odom (within the freeze race: <= 20 ms of motion)
    r.assert_zero_exit(mark)
    record("R2b_odom_lost_detect_s", dt)
    record("R2b_travelled_vs_freeze_m", res.result.travelled_m - x_at_freeze)


def test_R2a_R1_odom_never(rig_factory):
    r = rig_factory(plant_kw=dict(frozen=True))                  # no odom at all since the start
    mark = r.rec.mark()
    t0 = time.monotonic()
    gh = r.client.send(1.0, 0.2, 30.0)
    res = r.client.result(gh, 5.0)
    dt = time.monotonic() - t0
    assert res.result.error_code == ODOM_LOST and not res.result.success
    assert dt <= 0.5 + 2 * 0.05 + 0.3
    time.sleep(0.3)
    msgs = r.rec.msgs[mark:]
    assert all(m[1] == 0.0 and m[2] == 0.0 for m in msgs), "a non-zero command was published without odometry"
    assert len(msgs) >= 1 and msgs[-1][1] == 0.0                  # the explicit zero
    record("R2a_odom_never_result_after_s", dt)


def test_R1_R8_blocked_zero(rig_factory):
    r = rig_factory(blocked_time_s=0.8)                         # shorter than the default 3 s to keep the test fast
    r.plant.stuck = True
    mark = r.rec.mark()
    t0 = time.monotonic()
    gh = r.client.send(1.0, 0.2, 30.0)
    res = r.client.result(gh, 6.0)
    dt = time.monotonic() - t0
    assert res.result.error_code == BLOCKED and not res.result.success
    assert 0.8 <= dt <= 0.8 + 2 * 0.05 + 0.5
    r.assert_zero_exit(mark, min_nonzero=5)
    record("R8_node_blocked_after_s", dt)


def test_R1_node_destroy_during_drive_publishes_zero(rig_factory):
    r = rig_factory()
    mark = r.rec.mark()
    gh = r.client.send(3.0, 0.2, 30.0)
    assert wait_until(lambda: r.plant.x > 0.05, 6.0) is not None
    r.sp.ex.remove_node(r.drive)
    r.drive.destroy_node()                                      # shutdown during a drive
    time.sleep(0.4)
    msgs = r.rec.msgs[mark:]
    nz = [m for m in msgs if m[1] != 0.0]
    assert len(nz) >= 5 and msgs[-1][1] == 0.0
    del gh


def test_R6_single_goal_invalid_and_zero_distance(rig_factory):
    r = rig_factory()
    gh1 = r.client.send(0.3, 0.2, 20.0)
    assert gh1.accepted
    gh2 = r.client.send(0.3, 0.2, 20.0)
    assert not gh2.accepted                                     # second goal while active is rejected
    res1 = r.client.result(gh1)
    assert res1.result.success and res1.result.error_code == OK    # the first one was not disturbed
    for bad in (float("nan"), float("inf")):
        assert not r.client.send(bad, 0.2, 20.0).accepted
    assert not r.client.send(0.3, float("nan"), 20.0).accepted
    mark = r.rec.mark()
    gh0 = r.client.send(0.0, 0.2, 20.0)
    assert gh0.accepted
    res0 = r.client.result(gh0, 3.0)
    assert res0.result.success and res0.result.travelled_m == 0.0
    time.sleep(0.2)
    msgs = r.rec.msgs[mark:]
    assert msgs and all(m[1] == 0.0 for m in msgs)
    del res0, res1


def test_R4_node_goal_asks_1mps_is_clamped(rig_factory):
    r = rig_factory()
    mark = r.rec.mark()
    gh = r.client.send(0.4, 1.0, 20.0)
    res = r.client.result(gh)
    assert res.result.success
    assert max(abs(m[1]) for m in r.rec.msgs[mark:]) <= 0.3 + 1e-9


@pytest.mark.parametrize("dist", [0.3, -0.3])
def test_rolling_the_wrong_way_is_not_progress(rig_factory, dist):
    """Review bug 3 (2026-12-22): the path length has no sign, so 0.3 m backwards was reported as 0.3 m done."""
    r = rig_factory(plant_kw=dict(gain=-1.0), blocked_time_s=1.0)      # the base rolls against every command and /odom says so
    res = r.client.result(r.client.send(dist, 0.2, 20.0), 10.0)
    assert r.plant.x * dist < -0.01, "void test: the base did not roll the wrong way"
    assert res.result.error_code == BLOCKED and not res.result.success
    assert res.result.travelled_m == 0.0
