"""Pass rules G1-G5 of docs/rnd/2026-12-05/PHASE2_TESTS_S.md (SilenceTracker + ServoGate against a mocked Servo)."""
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest
import rclpy
from rclpy.node import Node

from fakes_s import FakeTcp, FakeWorld, Spinner, make_R, wait_for
from greenhouse_arm_commander.servo_gate import ARM_JOINTS, ServoGate, SilenceTracker, get_gate, pause_and_confirm_silent, unpause


# ------------------------------------------------------------------------------------------------------------------------------- G1 / G2
def test_G1_silence_window():
    tr = SilenceTracker(t0=10.0)
    assert not tr.silent(10.05)                    # created 50 ms ago, never saw a message
    assert tr.silent(10.068)
    tr.on_trajectory(10.2)
    assert not tr.silent(10.2 + 0.067)
    assert tr.silent(10.2 + 0.068)
    tr.on_trajectory(10.25)                        # a new message restarts the window
    assert not tr.silent(10.2 + 0.068)
    assert tr.silent(10.25 + 0.068)


def _js(tr, t, pos, vel=()):
    tr.on_joint_state(t, list(ARM_JOINTS), list(pos), list(vel))


def test_G2_joint_speed_rules():
    tr = SilenceTracker(t0=0.0)
    # velocity field present: all at rest
    _js(tr, 1.0, [0, 0, 0, 0], [0, 0, 0, 0])
    assert tr.joints_at_rest(1.0) == (True, "")
    # one rotary joint above the limit
    _js(tr, 1.02, [0, 0, 0, 0], [0, 0.003, 0, 0])
    assert tr.joints_at_rest(1.02) == (False, "joints_moving")
    # lift has its own, smaller limit (m/s)
    tr2 = SilenceTracker(t0=0.0)
    _js(tr2, 1.0, [0, 0, 0, 0], [0.0015, 0, 0, 0])
    assert tr2.joints_at_rest(1.0) == (False, "joints_moving")
    # velocity missing: fall back to a position difference over >= 0.1 s
    tr3 = SilenceTracker(t0=0.0)
    for k in range(12):
        _js(tr3, 1.0 + 0.02 * k, [0.0, 0.0, 0.0, 0.0])            # at rest
    assert tr3.joints_at_rest(1.22) == (True, "")
    tr4 = SilenceTracker(t0=0.0)
    for k in range(12):
        _js(tr4, 1.0 + 0.02 * k, [0.0, 0.0, 0.0, 0.02 * k * 0.05])  # wrist moving at 0.05 rad/s
    assert tr4.joints_at_rest(1.22) == (False, "joints_moving")
    # no data yet, and stale data
    assert SilenceTracker(t0=0.0).joints_at_rest(1.0) == (False, "no_joint_states")
    assert tr.joints_at_rest(2.0) == (False, "no_joint_states")


# ------------------------------------------------------------------------------------------------------------------------------- G3 .. G5
@pytest.fixture
def rig():
    made = []

    def build(**world_kw):
        tcp = world_kw.pop("tcp", None) or FakeTcp(lambda: time.time(), [0.4, 0.0, 0.6], make_R())
        world = FakeWorld(tcp, [0.4, 0.0, 0.7], **world_kw)
        tcp._clock = lambda: world.now()
        tcp._t = [world.now()]
        gate_node = Node("gate_node")
        gate = ServoGate(gate_node)
        sp = Spinner(world, gate_node)
        made.append(sp)
        if world_kw.get("with_servo", True):
            assert wait_for(lambda: gate.services_available(0.0), 5.0), "mock servo services not discovered"
        assert wait_for(lambda: gate.tracker.joints_at_rest(gate._now())[0], 5.0), "mock joint states not received"
        return world, gate

    yield build
    for sp in made:
        sp.stop()


def test_G3_success_path(rig):
    world, gate = rig()
    t0 = time.monotonic()
    assert gate.confirm_silent(1.0) == (True, "")
    assert time.monotonic() - t0 < 1.0
    assert len(world.pause_calls) == 1


def test_G3_pause_failure(rig):
    world, gate = rig(pause_ok=False)
    assert gate.confirm_silent(1.0) == (False, "pause_failed")


def test_G3_no_service(rig):
    world, gate = rig(with_servo=False)
    assert gate.confirm_silent(0.5) == (False, "no_servo_service")
    ok, why = gate.confirm_silent(0.5, require_servo=False)      # one-shot mode: silence and rest checks only
    assert ok and why == ""


def test_G3_servo_keeps_publishing(rig):
    world, gate = rig(rogue=True)
    t0 = time.monotonic()
    ok, why = gate.confirm_silent(0.6)
    assert not ok and why in ("not_silent", "timeout")
    assert time.monotonic() - t0 < 0.6 + 0.5


def test_G3_halt_messages_then_silence(rig):
    world, gate = rig(halt_after_pause=2)
    ok, why = gate.confirm_silent(1.5)
    t_ret = gate._now()
    assert (ok, why) == (True, "")
    assert world.last_traj_time > 0.0
    assert t_ret - world.last_traj_time >= 0.068           # the confirmation came at least 68 ms after the last (halt) message


def test_G3_moving_joints_block(rig):
    world, gate = rig()
    world.v = np.array([0.02, 0.0, 0.0])                    # plant moving at 20 mm/s -> /joint_states velocity above the limits
    world.frozen = True
    world.paused = True
    # keep the plant moving for the duration of the call
    import threading
    stop = threading.Event()

    def keep():
        while not stop.is_set():
            world.v = np.array([0.02, 0.0, 0.0])
            time.sleep(0.002)
    th = threading.Thread(target=keep)
    th.start()
    try:
        ok, why = gate.confirm_silent(0.5)
    finally:
        stop.set()
        th.join()
    assert (ok, why) == (False, "joints_moving")


def test_G4_concurrent_callers_and_non_blocking_callbacks(rig):
    world, gate = rig()
    t0 = time.monotonic()
    with ThreadPoolExecutor(4) as pool:
        futs = [pool.submit(gate.confirm_silent, 2.0) for _ in range(4)]
        results = [f.result(timeout=3.0) for f in futs]
    assert all(r == (True, "") for r in results)
    assert time.monotonic() - t0 < 3.0
    # callbacks never wait for the lock holder: time the store-only callbacks while a waiter is busy
    import threading
    waiter = threading.Thread(target=gate.confirm_silent, args=(0.5,))
    waiter.start()
    worst = 0.0
    for _ in range(200):
        t = time.perf_counter()
        gate._on_traj(None)
        worst = max(worst, time.perf_counter() - t)
    waiter.join()
    assert worst < 0.005


def test_G5_unpause(rig):
    world, gate = rig()
    assert gate.unpause(1.0) == (True, "")
    assert world.paused is False
    world2_ok = gate.confirm_silent(1.0)
    assert world2_ok == (True, "") and world.paused is True


def test_G5_unpause_failure(rig):
    world, gate = rig(unpause_ok=False)
    assert gate.unpause(1.0) == (False, "unpause_failed")


def test_G5_unpause_no_service(rig):
    world, gate = rig(with_servo=False)
    assert gate.unpause(0.5) == (False, "no_servo_service")


def test_module_level_helpers_cache_one_gate(rig):
    world, gate = rig()
    node = gate._node
    assert pause_and_confirm_silent(node, 1.0) == (True, "")
    assert unpause(node, 1.0) == (True, "")
    assert get_gate(node) is get_gate(node)


def test_G2b_rest_fn_replaces_the_per_joint_limits_only():
    """RULES A5-P3 amendment 3: a caller-supplied rest test (retract: TCP speed bound) replaces the per-joint limits; stale or missing
    joint states still refuse."""
    tr = SilenceTracker(t0=0.0)
    _js(tr, 1.0, [0, 0, 0, 0], [0, 0, 0, 0.01])                  # wrist 0.01 rad/s: above the 0.002 per-joint limit
    assert tr.joints_at_rest(1.0) == (False, "joints_moving")     # default rule unchanged
    seen = []
    assert tr.joints_at_rest(1.0, lambda sp: seen.append(sp) or True) == (True, "")
    assert seen[0]["wrist_pitch_joint"] == pytest.approx(0.01)   # the rest test gets the speed magnitudes by joint name
    assert tr.joints_at_rest(1.0, lambda sp: False) == (False, "joints_moving")   # positive control: a refusing test refuses
    assert tr.joints_at_rest(2.0, lambda sp: True) == (False, "no_joint_states")  # freshness still applies
    assert SilenceTracker(t0=0.0).joints_at_rest(1.0, lambda sp: True) == (False, "no_joint_states")
