"""safety_supervisor node in-process: S1 mapping through the node, S3 fail closed over time, S4 rate, S5, S6 controllers."""
import math
import time

import pytest
from conftest import record
from harness import (FakeControllerManager, FakeEsp32, Spinner, StatusRecorder, good_flags, make_dynamic_joint_state, overrides,
                     wait_until)

from greenhouse_base_executive.safety_supervisor import SafetySupervisor


class Rig:
    def __init__(self, with_cm=True, esp=True, cm_states=None, **param):
        self.sup = SafetySupervisor(parameter_overrides=overrides(**param)) if param else SafetySupervisor()
        self.rec = StatusRecorder()
        nodes = [self.sup, self.rec]
        self.esp = FakeEsp32()
        self.esp.paused = not esp
        nodes.append(self.esp)
        self.cm = FakeControllerManager(cm_states) if with_cm else None
        if self.cm:
            nodes.append(self.cm)
        self.sp = Spinner(*nodes)
        time.sleep(0.4)

    def close(self):
        self.sp.close()


@pytest.fixture
def make_rig():
    rigs = []

    def make(**kw):
        r = Rig(**kw)
        rigs.append(r)
        return r
    yield make
    for r in rigs:
        r.close()


def test_S3a_no_input_ever_first_message_unhealthy(make_rig):
    r = make_rig(esp=False)
    assert wait_until(lambda: r.rec.msgs, 2.0) is not None
    first = r.rec.msgs[0][1]
    assert not first.healthy and first.reason.startswith("stale")
    assert all(not m.healthy for _, m in r.rec.msgs)
    record("S3a_messages_checked", len(r.rec.msgs))


def test_S3b_S3c_input_stops_then_resumes(make_rig):
    r = make_rig(controllers_poll_hz=5.0)
    assert r.rec.wait_for(lambda m: m.healthy, 5.0) is not None, f"never healthy: {r.rec.last().reason}"
    r.esp.paused = True
    t_stop = time.monotonic()
    dt = r.rec.wait_for(lambda m: not m.healthy, 2.0)
    assert dt is not None
    detect = time.monotonic() - t_stop
    assert detect <= 0.5 + 0.02 + 0.05 + 0.02                  # input_timeout + 1 period (+ one 50 Hz esp period of already-sent data)
    assert r.rec.last().reason.startswith("stale")
    r.esp.paused = False
    t_resume = time.monotonic()
    dt2 = r.rec.wait_for(lambda m: m.healthy, 2.0)
    assert dt2 is not None and time.monotonic() - t_resume <= 0.1
    record("S3b_detect_stale_s", detect)
    record("S3c_recover_s", time.monotonic() - t_resume)


def test_S4_rate_and_header(make_rig):
    r = make_rig()
    n0 = len(r.rec.msgs)
    time.sleep(3.0)
    msgs = r.rec.msgs[n0:]
    rate = (len(msgs) - 1) / (msgs[-1][0] - msgs[0][0])
    stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in msgs]
    assert all(b >= a for a, b in zip(stamps, stamps[1:]))
    assert all(m.header.frame_id == "" for _, m in msgs)
    record("S4_rate_hz_measured", rate)
    record("S4_message_count", len(msgs))
    assert 45.0 <= rate <= 55.0, rate


@pytest.mark.parametrize("name,value,field,expect", [
    ("estop", 1.0, "estop", True), ("watchdog", 1.0, "watchdog", True), ("fault", 1.0, "fault", True),
    ("homing", 1.0, "homing", True), ("link_ok", 0.0, "link_ok", False), ("enabled", 0.0, "enabled", False),
    ("position_valid_arm", 0.0, "position_valid_arm", False), ("position_valid_steer", 0.0, "position_valid_steer", False),
    ("fault_code", 77.0, "fault_code", 77), ("battery_v", 11.5, "battery_v", 11.5)])
def test_S1_mapping_through_the_node(make_rig, name, value, field, expect):
    r = make_rig(check_controllers=False)
    r.esp.flags = good_flags(**{name: value})
    assert r.rec.wait_for(lambda m: getattr(m, field) == pytest.approx(expect), 2.0) is not None
    m = r.rec.last()
    if name in ("estop", "watchdog", "fault", "homing", "link_ok", "enabled", "position_valid_arm", "position_valid_steer"):
        assert not m.healthy and m.reason.startswith(name)
    if name == "battery_v":
        assert m.healthy                                       # reported only, not part of healthy


def test_S5_missing_esp32_joint_or_flag_fails_closed(make_rig):
    r = make_rig(check_controllers=False)
    assert r.rec.wait_for(lambda m: m.healthy, 3.0) is not None
    r.esp.custom = make_dynamic_joint_state(good_flags(), gpio=None)
    assert r.rec.wait_for(lambda m: not m.healthy and m.reason.startswith("missing"), 2.0) is not None
    f = good_flags()
    del f["position_valid_arm"]
    r.esp.custom = make_dynamic_joint_state(f)
    assert r.rec.wait_for(lambda m: not m.healthy and "position_valid_arm" in m.reason, 2.0) is not None
    r.esp.custom = None
    assert r.rec.wait_for(lambda m: m.healthy, 2.0) is not None      # positive control


def test_S6_controllers_ok_active_inactive_and_service_absent(make_rig):
    r = make_rig(controllers_poll_hz=10.0, controllers_timeout_s=1.0)
    assert r.rec.wait_for(lambda m: m.healthy and m.controllers_ok, 5.0) is not None
    r.cm.states["arm_controller"] = "inactive"
    assert r.rec.wait_for(lambda m: not m.controllers_ok, 3.0) is not None
    assert "arm_controller" in r.rec.last().reason and r.rec.last().reason.startswith("controllers_ok")
    r.cm.states["arm_controller"] = "active"
    assert r.rec.wait_for(lambda m: m.controllers_ok, 3.0) is not None
    # service absent: no answer for longer than controllers_timeout -> false
    r.sp.ex.remove_node(r.cm)
    r.cm.destroy_node()
    t0 = time.monotonic()
    assert r.rec.wait_for(lambda m: not m.controllers_ok, 4.0) is not None
    record("S6_service_absent_detect_s", time.monotonic() - t0)
    assert time.monotonic() - t0 <= 1.0 + 0.2 + 0.1 + 0.3          # timeout + a poll period + slack
    r.cm = None


def test_S6_no_controller_manager_ever_is_unhealthy_and_bench_option(make_rig):
    r = make_rig(with_cm=False, controllers_timeout_s=0.5)
    time.sleep(0.6)
    m = r.rec.last()
    assert not m.healthy and not m.controllers_ok and m.reason.startswith("controllers_ok")
    r2 = make_rig(with_cm=False, check_controllers=False)
    assert r2.rec.wait_for(lambda m: m.healthy and m.controllers_ok, 3.0) is not None


def test_S6_clock_ok_through_the_node(make_rig):
    r = make_rig(check_controllers=False)
    for bad in (60000.0, -5.0, float("nan")):
        r.esp.flags = good_flags(link_delay_us=bad)
        assert r.rec.wait_for(lambda m: not m.clock_ok, 2.0) is not None, bad
        assert not r.rec.last().healthy
        r.esp.flags = good_flags()
        assert r.rec.wait_for(lambda m: m.clock_ok and m.healthy, 2.0) is not None
    assert math.isnan(float("nan"))


class SilentClient:
    """list_controllers answers after `lost` requests that never get an answer (controller_manager restarted in between)."""
    def __init__(self, lost):
        self.lost, self.sent, self.removed = lost, 0, 0

    def service_is_ready(self):
        return True

    def call_async(self, _req):
        from controller_manager_msgs.msg import ControllerState
        from controller_manager_msgs.srv import ListControllers
        from rclpy.task import Future
        self.sent += 1
        f = Future()
        if self.sent > self.lost:
            f.set_result(ListControllers.Response(controller=[ControllerState(name="arm_controller", state="active")]))
        return f

    def remove_pending_request(self, _f):
        self.removed += 1


def test_one_lost_list_controllers_answer_does_not_lock_the_supervisor():
    """Review 2026-12-22 (N9): one lost answer kept 'pending' true for ever, so /safety/status stayed unhealthy until a restart."""
    sup = SafetySupervisor(parameter_overrides=overrides(required_controllers=["arm_controller"]))
    try:
        t = [100.0]
        sup._now, sup.cli = lambda: t[0], SilentClient(lost=1)
        for _ in range(8):
            sup._poll_controllers()
            for cb_done in [getattr(sup, "_ctrl_fut", None)]:                      # nobody spins here: run the callback of a finished future
                if cb_done is not None and cb_done.done():
                    sup._on_controllers(cb_done)
            t[0] += 1.0
        assert sup.cli.sent >= 2 and sup._controllers_status() == (True, "")
    finally:
        sup.destroy_node()
