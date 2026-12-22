"""Pass rules N1-N15 of docs/rnd/2026-12-05/PHASE2_TESTS_S.md: the standoff_aligner node in process, against FakeWorld (mock Servo, MoveArm, camera, TF)."""
import math
import threading
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from fakes_s import FakeTcp, FakeWorld, Spinner, make_R, wait_for
from greenhouse_arm_commander.align_core import one_shot_correction, pitch_from_axis
from greenhouse_arm_commander.standoff_aligner import REASON_MOVE_FAILED, StandoffAligner, _Ctx
from greenhouse_interfaces.action import AlignAtStandoff, MoveArm

R_ = AlignAtStandoff.Result
MM = 1e-3
AIM_Y = 0.0006089
P0 = np.array([0.45, 0.10, 0.60])


class Rig:
    def __init__(self, mode, lateral_mm=(3.0, 2.6), world_kw=None, params=None):
        self.R = make_R(60.0, 0.3)
        self.tcp = FakeTcp(lambda: time.time(), P0, self.R)
        a, y, x = self.R[:, 2], self.R[:, 1], self.R[:, 0]
        # world-fixed true cut point: 30 mm ahead on the approach axis, at the capture centre, plus the lateral offset to be corrected
        self.target = P0 + 0.030 * a + AIM_Y * y + lateral_mm[0] * MM * x + lateral_mm[1] * MM * y
        self.world = FakeWorld(self.tcp, self.target, **(world_kw or {}))
        self.tcp._clock = lambda: self.world.now()
        self.tcp._t = [self.world.now()]
        ov = [Parameter("mode", value=mode)] + [Parameter(k, value=v) for k, v in (params or {}).items()]
        self.node = StandoffAligner(tcp_provider=self.tcp, parameter_overrides=ov)
        self.client_node = Node("align_client")
        self.client = ActionClient(self.client_node, AlignAtStandoff, "/standoff_aligner/align")
        self.sp1 = Spinner(self.world, self.node)
        self.sp2 = Spinner(self.client_node, threads=2)
        assert self.client.wait_for_server(timeout_sec=10.0)
        assert wait_for(lambda: self.world.target_pub.get_subscription_count() >= 1 and self.node._twist_pub.get_subscription_count() >= 1, 10.0)
        if world_kw is None or world_kw.get("with_servo", True):
            assert wait_for(lambda: self.node.gate.services_available(0.0), 10.0)
        assert wait_for(lambda: self.node.gate.tracker.joints_at_rest(self.node.gate._now())[0], 10.0)

    def goal(self, **kw):
        g = AlignAtStandoff.Goal()
        g.cut_point = PoseStamped()
        g.cut_point.header.frame_id = "base_footprint"
        p = self.tcp.transform_point(self.target, "base_link", "base_footprint")
        g.cut_point.pose.position.x, g.cut_point.pose.position.y, g.cut_point.pose.position.z = (float(c) for c in p)
        g.cut_point.pose.orientation.w = 1.0
        for k, v in kw.items():
            setattr(g, k, v)
        return g

    def run(self, goal, timeout=20.0, cancel_after=None):
        fb = []
        sg = self.client.send_goal_async(goal, feedback_callback=lambda m: fb.append(m.feedback))
        assert wait_for(sg.done, 5.0)
        gh = sg.result()
        if not gh.accepted:
            return None, None, None, fb, gh
        rf = gh.get_result_async()
        if cancel_after is not None:
            time.sleep(cancel_after)
            gh.cancel_goal_async()
        assert wait_for(rf.done, timeout), "no result within %.1f s" % timeout
        t_rx = self.world.now()
        out = rf.result()
        return out.result, out.status, t_rx, fb, gh

    def close(self):
        self.sp2.stop()
        self.sp1.stop()


@pytest.fixture
def make():
    rigs = []

    def build(*a, **kw):
        r = Rig(*a, **kw)
        rigs.append(r)
        return r

    yield build
    for r in rigs:
        r.close()


def assert_always_paused(rig, res, t_rx, servo_stopped=True):
    """N12: the result is delivered with Servo paused and silent."""
    w = rig.world
    assert res.servo_stopped is servo_stopped
    if servo_stopped:
        assert w.paused is True
        assert w.pause_calls, "pause_servo was never called"
        assert not w.unpause_calls or w.pause_calls[-1] > w.unpause_calls[-1]
        if w.last_traj_time > 0.0:
            assert t_rx - w.last_traj_time >= 0.068


# ---------------------------------------------------------------------------------------------------------------------------- mode A (oneshot)
def test_N1_oneshot_happy_path(make):
    rig = make("oneshot")
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    exp = one_shot_correction(rig.target, P0, rig.R, aim_y=AIM_Y)
    assert len(rig.world.move_goals) == 1
    g = rig.world.move_goals[0]
    assert g.mode == MoveArm.Goal.POSE and g.tcp_position.header.frame_id == "base_link" and g.ik_branch == -1
    assert np.allclose([g.tcp_position.point.x, g.tcp_position.point.y, g.tcp_position.point.z], exp.p_goal, atol=1e-6)
    assert abs(g.pitch - math.radians(60.0)) < 1e-6
    assert rig.world.twists == []                      # mode A sends no Servo commands
    assert res.aligned and res.reason == R_.ALIGNED
    assert res.final_error_m <= 1.2 * MM
    assert_always_paused(rig, res, t_rx)
    assert rig.node.stats["move_goals_sent"] == 1


def test_N1c_oneshot_waits_for_late_tf(make):
    """Live run p3a_try14: frames stamped 'now' are newer than the newest TF. With the wait the verification scores them and aligns."""
    rig = make("oneshot", world_kw=dict(meas_delay_s=0.0))          # gateway stand-in: frames stamped now
    rig.tcp.lag_s = 0.05
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert res.aligned and res.reason == R_.ALIGNED, res.message
    assert res.final_error_m <= 1.2 * MM


def test_N1d_late_tf_without_wait_is_reported_not_hidden(make):
    """Positive control of N1c (tf_wait_s 0 = the old behaviour): no frame is usable; the result says so and does not report the
    pre-correction error as the final error."""
    rig = make("oneshot", world_kw=dict(meas_delay_s=0.0), params={"tf_wait_s": 0.0})
    rig.tcp.lag_s = 0.05
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert not res.aligned and res.reason == R_.TIMEOUT
    assert "unusable" in res.message and "0 in tolerance" in res.message
    assert math.isnan(res.final_error_m)


def test_N1b_oneshot_without_servo_node(make):
    rig = make("oneshot", world_kw=dict(with_servo=False))
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert res.aligned and res.servo_stopped          # nothing to pause: silence + rest checks decide (documented)


def test_N2_move_failed(make):
    rig = make("oneshot", world_kw=dict(move_code=MoveArm.Result.IK_FAILED))
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert not res.aligned and res.reason == REASON_MOVE_FAILED == 8
    assert_always_paused(rig, res, t_rx)


def test_N3_correction_limit_no_move(make):
    rig = make("oneshot", lateral_mm=(8.0, 0.0))
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert not res.aligned and res.reason == R_.CORRECTION_LIMIT
    assert rig.world.move_goals == []
    assert_always_paused(rig, res, t_rx)


@pytest.mark.parametrize("accept, aligned", [(False, False), (True, True)])
def test_N16_stalk_hidden_at_precut(make, accept, aligned):
    """RULES a5_camera_real amendment 16: no fresh frame at all. Default = refused as before; with accept_unseen the arm is held against the refined point."""
    rig = make("oneshot", params={"accept_unseen": accept})
    rig.world.stream_on = False
    res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=1.0))
    assert res.aligned is aligned
    assert res.reason == (R_.ALIGNED if aligned else R_.TARGET_LOST)
    assert res.message.startswith("unseen") is aligned
    if aligned:
        assert res.final_error_m <= 1.2 * MM
    assert_always_paused(rig, res, t_rx)


def test_N16b_fresh_frame_that_disagrees_still_fails(make):
    rig = make("oneshot", params={"accept_unseen": True})
    g = rig.goal(timeout_s=1.0)
    rig.world.target = rig.world.target + 4.0 * MM * rig.R[:, 0]      # the camera sees the stalk 4 mm beside the refined point
    res, status, t_rx, fb, _ = rig.run(g)
    assert not res.aligned and res.reason == R_.TIMEOUT


def test_N16c_arm_beside_the_refined_point_still_fails(make):
    rig = make("oneshot", params={"accept_unseen": True}, world_kw=dict(move_time_s=0.3))
    rig.world.stream_on = False
    g = rig.goal(timeout_s=1.5)
    real = rig.tcp.at
    rig.tcp.at = lambda t=None: (lambda a: None if a is None else (a[0] + (2.0 * MM * rig.R[:, 0] if rig.world.move_goals else 0.0), *a[1:]))(real(t))
    res, status, t_rx, fb, _ = rig.run(g)
    assert len(rig.world.move_goals) == 2 and not res.aligned and res.reason == R_.TARGET_LOST      # one more correction (amendment 20), never a third


def test_N16d_arm_that_slid_away_is_corrected_once_more(make):
    rig = make("oneshot", params={"accept_unseen": True}, world_kw=dict(move_time_s=0.3))
    rig.world.stream_on = False
    g = rig.goal(timeout_s=1.5)
    real = rig.tcp.at
    rig.tcp.at = lambda t=None: (lambda a: None if a is None else (a[0] + (2.7 * MM * rig.R[:, 0] if len(rig.world.move_goals) == 1 else 0.0), *a[1:]))(real(t))
    res, status, t_rx, fb, _ = rig.run(g)
    assert len(rig.world.move_goals) == 2 and res.aligned and res.message.startswith("unseen") and res.final_error_m <= 1.2 * MM
    assert_always_paused(rig, res, t_rx)


def test_N4_arm_busy(make):
    rig = make("oneshot")
    rig.world.set_fjt_busy(True)
    assert wait_for(lambda: rig.node._fjt_active(), 5.0)
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert not res.aligned and res.reason == R_.ARM_BUSY
    assert rig.world.move_goals == [] and rig.world.twists == []
    assert_always_paused(rig, res, t_rx)


def test_N5_cancel_during_move(make):
    rig = make("oneshot", world_kw=dict(move_time_s=3.0))
    res, status, t_rx, fb, _ = rig.run(rig.goal(), cancel_after=0.8)
    assert rig.world.move_cancel_seen
    assert status == 5                                 # action_msgs GoalStatus.STATUS_CANCELED
    assert res.reason == R_.CANCELED and not res.aligned
    assert_always_paused(rig, res, t_rx)


# ---------------------------------------------------------------------------------------------------------------------------- mode B (servo)
@pytest.mark.parametrize("frame", ["base_link", "base_footprint"])
def test_N6_servo_closed_loop(make, frame, numbers):
    rig = make("servo", world_kw=dict(stream_frame=frame, seed=5))
    res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=3.0))
    w = rig.world
    assert res.aligned and res.reason == R_.ALIGNED, (res.reason, res.final_error_m)
    assert w.unpause_calls and w.twists and w.unpause_calls[0] < w.twists[0][0]
    assert w.drift_reqs and w.drift_reqs[0][0] < w.unpause_calls[0]
    d = w.drift_reqs[0][1]
    assert (d.drift_x_rotation, d.drift_z_rotation) == (True, True)
    assert not any([d.drift_x_translation, d.drift_y_translation, d.drift_z_translation, d.drift_y_rotation])
    for _t, m in w.twists:
        assert m.header.frame_id == "tcp"
        assert m.twist.linear.z == 0.0 and m.twist.angular.x == m.twist.angular.y == m.twist.angular.z == 0.0
        assert math.hypot(m.twist.linear.x, m.twist.linear.y) <= 0.010 + 1e-9
    assert np.linalg.norm(rig.tcp.pos_now() - P0) <= 6 * MM
    lat_err = np.linalg.norm(((rig.R.T @ (rig.target - rig.tcp.pos_now()))[:2]) - [0.0, AIM_Y])
    assert lat_err <= 2.39 * MM
    assert fb and fb[-1].elapsed_s > 0
    numbers["N6_servo_%s" % frame] = dict(duration_s=res.duration_s, final_error_mm=1e3 * res.final_error_m, true_lateral_error_mm=1e3 * float(lat_err),
                                          twists_sent=len(w.twists), tcp_displacement_mm=1e3 * float(np.linalg.norm(rig.tcp.pos_now() - P0)))
    assert_always_paused(rig, res, t_rx)


def test_N7_timeout_when_arm_does_not_move(make):
    rig = make("servo", world_kw=dict(frozen=True), lateral_mm=(3.0, 0.0))
    t0 = time.monotonic()
    res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=1.0))
    assert res.reason == R_.TIMEOUT and not res.aligned
    assert time.monotonic() - t0 < 1.0 + 0.5 + 1.5      # timeout + tolerance + discovery/stop overhead
    assert_always_paused(rig, res, t_rx)


def test_N8_target_lost(make):
    rig = make("servo", world_kw=dict(stream_stops_after=0.3, frozen=True), lateral_mm=(3.0, 0.0))
    res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=3.0))
    assert res.reason == R_.TARGET_LOST and not res.aligned
    assert_always_paused(rig, res, t_rx)


@pytest.mark.parametrize("code", [2, 4, 5])
def test_N9_servo_halt_status(make, code):
    rig = make("servo", world_kw=dict(frozen=True), lateral_mm=(3.0, 0.0))
    stop = threading.Event()

    def pub():
        time.sleep(0.4)
        while not stop.is_set():
            rig.world.publish_status(code)
            time.sleep(0.05)
    th = threading.Thread(target=pub)
    th.start()
    try:
        res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=3.0))
    finally:
        stop.set()
        th.join()
    assert res.reason == R_.SERVO_HALT and not res.aligned
    assert_always_paused(rig, res, t_rx)


def test_N9b_status_ok_and_decel_do_not_halt(make):
    rig = make("servo", world_kw=dict(seed=2))
    stop = threading.Event()

    def pub():
        while not stop.is_set():
            rig.world.publish_status(1)                   # 1 = decelerate near singularity: not a halt
            time.sleep(0.05)
    th = threading.Thread(target=pub)
    th.start()
    try:
        res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=3.0))
    finally:
        stop.set()
        th.join()
    assert res.reason != R_.SERVO_HALT


def test_N10_no_servo_in_servo_mode(make):
    rig = make("servo", world_kw=dict(with_servo=False))
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert res.reason == R_.NO_SERVO and not res.aligned
    assert rig.world.twists == []
    assert res.servo_stopped is False                     # no Servo to confirm


def test_N11_initial_error_above_limit(make):
    rig = make("servo", lateral_mm=(8.0, 0.0))
    res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=3.0))
    assert res.reason == R_.CORRECTION_LIMIT and not res.aligned
    assert rig.world.twists == []
    assert_always_paused(rig, res, t_rx)


def test_N13_pause_failure_still_delivers_result(make):
    rig = make("oneshot", world_kw=dict(pause_ok=False))
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert res.servo_stopped is False
    assert res.reason == R_.ALIGNED                       # the alignment outcome is unchanged; the BT sees servo_stopped = false


def test_N14_second_goal_rejected_while_active(make):
    rig = make("oneshot", world_kw=dict(move_time_s=1.5))
    sg1 = rig.client.send_goal_async(rig.goal())
    assert wait_for(sg1.done, 5.0) and sg1.result().accepted
    sg2 = rig.client.send_goal_async(rig.goal())
    assert wait_for(sg2.done, 5.0)
    assert not sg2.result().accepted
    rf = sg1.result().get_result_async()
    assert wait_for(rf.done, 20.0)


def test_N15_goal_defaults(make):
    rig = make("oneshot")
    g = AlignAtStandoff.Goal()
    ctx = _Ctx(g, 0.0, rig.node.defaults)
    assert (ctx.tol, ctx.n, ctx.timeout, ctx.max_total) == pytest.approx((0.0012, 4, 2.0, 0.006))
    z = AlignAtStandoff.Goal()
    z.exit_tolerance_m, z.n_frames, z.timeout_s, z.max_total_correction_m = 0.0, 0, 0.0, 0.0
    ctx = _Ctx(z, 0.0, rig.node.defaults)
    assert (ctx.tol, ctx.n, ctx.timeout, ctx.max_total) == pytest.approx((0.0012, 4, 2.0, 0.006))
    assert rig.node.mode == "oneshot"                      # default mode of the node


def test_N12b_positive_control_rogue_servo_is_reported(make):
    """Positive control for N12: a Servo that keeps publishing must NOT be reported as stopped."""
    rig = make("oneshot", world_kw=dict(rogue=True), params=dict(silence_confirm_timeout_s=0.5))
    res, status, t_rx, fb, _ = rig.run(rig.goal())
    assert res.servo_stopped is False


@pytest.mark.parametrize("accept", [False, True])
def test_N17_stalk_never_seen_ends_early(make, accept):
    """RULES a5_camera_real amendment 30: 24 of 60 alignments waited the full 15 s without one picture of the stalk (387 s in 17 missions)."""
    rig = make("oneshot", params={"accept_unseen": accept, "first_sight_s": 0.6})
    rig.world.stream_on = False
    t0 = time.monotonic()
    res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=8.0))
    assert time.monotonic() - t0 < 5.0
    assert res.aligned is accept and res.reason == (R_.ALIGNED if accept else R_.TARGET_LOST)
    assert_always_paused(rig, res, t_rx)


def test_N17b_a_stalk_that_was_seen_keeps_the_full_time(make):
    """One picture arrives and disagrees, then the stream shows the stalk where it should be after the first-sight limit: still aligned."""
    rig = make("oneshot", params={"first_sight_s": 0.6})
    g = rig.goal(timeout_s=8.0)
    good = rig.world.target.copy()
    rig.world.target = good + 4.0 * MM * rig.R[:, 0]
    threading.Timer(3.0, lambda: setattr(rig.world, "target", good)).start()
    res, status, t_rx, fb, _ = rig.run(g)
    assert res.aligned and res.duration_s > 1.0


def test_N17c_off_by_default(make):
    rig = make("oneshot")
    rig.world.stream_on = False
    t0 = time.monotonic()
    res, status, t_rx, fb, _ = rig.run(rig.goal(timeout_s=2.0))
    assert not res.aligned and time.monotonic() - t0 >= 2.0
