"""Pure logic of row_drive: R3 (9 cases, ideal plant), R3-PC, R3 lag (reported), R4 limits, R7 reverse, ODOM_LOST/TIMEOUT/BLOCKED logic."""
import math

import pytest
from conftest import record

from greenhouse_base_executive import drive_logic as dl

DT = 0.05      # 20 Hz control period


def run_plant(distance, vmax, tau=0.0, params=None, timeout=60.0, speed_scale=1.0, max_t=200.0):
    """Closed loop: logic + synthetic plant, odom fresh at every step. Ideal plant (tau=0): velocity = the command of the
    previous step (one control period of delay). First-order lag plant: dv/dt = (cmd - v)/tau. speed_scale < 1 = a base that is slow.
    Returns (final StepResult, commands, times, position when the plant is at rest)."""
    p = params or dl.DriveParams()
    logic = dl.DriveLogic(p, distance, vmax, timeout, 0.0)
    x, v, t, cmds, times = 0.0, 0.0, 0.0, [], []
    while t < max_t:
        st = logic.step(t, abs(x), 0.0)
        if st.done:
            if tau > 0.0:                      # coasting after the zero command
                for _ in range(2000):
                    v += (0.0 - v) * DT / tau
                    x += v * DT
            return st, cmds, times, x
        cmds.append(st.cmd_mps)
        times.append(t)
        if tau > 0.0:
            v += (st.cmd_mps * speed_scale - v) * DT / tau
        else:
            v = st.cmd_mps * speed_scale
        x += v * DT
        t += DT
    raise AssertionError("did not finish")


CASES = [(d, v) for d in (0.3, 1.0, 2.5) for v in (0.1, 0.2, 0.3)]


def test_R3_ideal_plant_stop_accuracy_9_cases():
    errs = {}
    for d, v in CASES:
        st, cmds, times, x = run_plant(d, v)
        assert st.error_code == dl.OK
        err = abs(x) - d
        errs[f"{d}m_{v}mps"] = err
        assert abs(err) <= 0.005, (d, v, err)
    record("R3_ideal_errors_m", errs)
    record("R3_ideal_max_abs_error_m", max(abs(e) for e in errs.values()))
    record("R3_ideal_case_count", len(errs))


def test_R3_positive_control_impossible_tolerance_fails():
    # the metric must be able to fail: an impossible tolerance (0.01 mm) is exceeded by at least one case
    worst = max(abs(abs(run_plant(d, v)[3]) - d) for d, v in CASES)
    assert worst > 1e-5
    record("R3_PC_worst_error_m", worst)


def test_R3_lag_plant_reported_not_gated():
    out = {}
    for d, v in CASES[::2]:
        st, cmds, times, x = run_plant(d, v, tau=0.15)
        out[f"{d}m_{v}mps"] = abs(x) - d
    record("R3_lag_tau0.15_errors_m", out)       # reported; the coasting after the zero command is a bench item
    assert all(math.isfinite(e) for e in out.values())


@pytest.mark.parametrize("d,v", [(1.0, 0.2), (2.5, 1.0), (0.3, 0.3)])
def test_R4_speed_and_accel_limits(d, v):
    p = dl.DriveParams()
    st, cmds, times, x = run_plant(d, v, params=p)
    cap = min(v, p.speed_limit_mps)
    assert max(abs(c) for c in cmds) <= cap + 1e-9
    prev = 0.0
    worst_up = worst_dn = 0.0
    for c in cmds:
        dv = abs(c) - prev
        worst_up, worst_dn = max(worst_up, dv / DT), max(worst_dn, -dv / DT)
        prev = abs(c)
    assert worst_up <= p.accel_mps2 * 1.01 + 1e-9
    assert worst_dn <= p.decel_mps2 * 1.01 + 1e-9
    record(f"R4_{d}m_{v}mps", dict(max_cmd=max(abs(c) for c in cmds), cap=cap, worst_accel=worst_up, worst_decel=worst_dn))


def test_R4_goal_speed_zero_uses_default_and_clamp_1mps_to_limit():
    p = dl.DriveParams()
    assert dl.DriveLogic(p, 1.0, 0.0, 10.0, 0.0).v_max == p.default_speed_mps
    assert dl.DriveLogic(p, 1.0, 1.0, 10.0, 0.0).v_max == p.speed_limit_mps


def test_R7_reverse_negative_commands_and_accuracy():
    st, cmds, times, x = run_plant(-0.5, 0.2)
    assert st.error_code == dl.OK and all(c <= 0.0 for c in cmds) and any(c < 0.0 for c in cmds)
    assert abs(abs(x) - 0.5) <= 0.005


def test_zero_distance_succeeds_immediately():
    lg = dl.DriveLogic(dl.DriveParams(), 0.0, 0.2, 10.0, 0.0)
    st = lg.step(0.0, 0.0, 0.0)
    assert st.done and st.error_code == dl.OK and st.cmd_mps == 0.0


def test_R2_logic_odom_lost_never_and_stale():
    lg = dl.DriveLogic(dl.DriveParams(), 1.0, 0.2, 10.0, 0.0)
    assert lg.step(0.0, 0.0, None).error_code == dl.ODOM_LOST
    lg = dl.DriveLogic(dl.DriveParams(), 1.0, 0.2, 10.0, 0.0)
    assert lg.step(0.1, 0.0, 0.1).done is False          # positive control: fresh odom does not abort
    st = lg.step(0.7, 0.0, 0.6)
    assert st.done and st.error_code == dl.ODOM_LOST and st.cmd_mps == 0.0
    assert dl.DriveLogic(dl.DriveParams(), 1.0, 0.2, 10.0, 0.0).step(0.0, 0.0, float("nan")).error_code == dl.ODOM_LOST


def test_R9_logic_timeout_and_default_timeout():
    st, cmds, times, x = run_plant(1.0, 0.2, timeout=1.0, speed_scale=0.1)
    assert st.error_code == dl.TIMEOUT and times[-1] <= 1.0 + DT
    assert dl.DriveLogic(dl.DriveParams(), 1.0, 0.2, 0.0, 0.0).timeout == dl.DriveParams().default_timeout_s


def test_R8_logic_blocked():
    p = dl.DriveParams()
    lg = dl.DriveLogic(p, 1.0, 0.2, 60.0, 0.0)
    t, code = 0.0, None
    while t < 10.0 and code is None:
        st = lg.step(t, 0.0, 0.01)                       # odom fresh, but the base does not move
        code = st.error_code
        t += DT
    assert code == dl.BLOCKED and p.blocked_time_s <= t <= p.blocked_time_s + 3 * DT
    record("R8_logic_blocked_after_s", t)


def test_nonfinite_goals_invalid():
    assert not dl.valid_goal(float("nan"), 0.2, 10.0)
    assert not dl.valid_goal(1.0, float("inf"), 10.0)
    assert dl.valid_goal(1.0, 0.0, 0.0)
