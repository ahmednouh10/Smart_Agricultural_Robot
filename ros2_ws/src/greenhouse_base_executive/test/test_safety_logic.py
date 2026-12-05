"""safety_logic: S1 flag mapping, S2 exhaustive truth table, S3/S5 fail closed (logic level), S6 clock_ok."""
import itertools
import math

from conftest import record

from greenhouse_base_executive import safety_logic as sl
from harness import good_flags

# Truth table written here, independent of the code under test: condition -> (flag name, value that makes the condition FAIL)
# The ten conditions in the documented order (PHASE2_TESTS_D.md S2).
ORDER = ["link_ok", "estop", "fault", "watchdog", "enabled", "position_valid_arm", "position_valid_steer", "homing",
         "controllers_ok", "clock_ok"]


def inputs_for(failing: set, age=0.01):
    """Build SafetyInputs where exactly the conditions in `failing` fail."""
    f = good_flags()
    bad = {"link_ok": ("link_ok", 0.0), "estop": ("estop", 1.0), "fault": ("fault", 1.0), "watchdog": ("watchdog", 1.0),
           "enabled": ("enabled", 0.0), "position_valid_arm": ("position_valid_arm", 0.0),
           "position_valid_steer": ("position_valid_steer", 0.0), "homing": ("homing", 1.0)}
    for c in failing:
        if c in bad:
            f[bad[c][0]] = bad[c][1]
    if "clock_ok" in failing:
        f["link_delay_us"] = 60000.0
    return sl.SafetyInputs(f, age, controllers_ok="controllers_ok" not in failing,
                           controllers_detail="arm_controller" if "controllers_ok" in failing else "")


def test_S2_healthy_is_AND_exhaustive_1024():
    n_healthy = 0
    for mask in range(1 << len(ORDER)):
        failing = {c for i, c in enumerate(ORDER) if mask >> i & 1}
        out = sl.evaluate(inputs_for(failing))
        assert out.healthy == (not failing), (failing, out.reason)
        assert (out.reason == "") == out.healthy
        if failing:
            first = next(c for c in ORDER if c in failing)
            assert out.reason.startswith(first + ":"), (failing, out.reason)
        n_healthy += out.healthy
    assert n_healthy == 1
    record("S2_combinations_checked", 1 << len(ORDER))
    record("S2_healthy_combinations", n_healthy)


def test_S2_single_failures_and_all_45_pairs_name_the_earlier_condition():
    pairs = 0
    for a, b in itertools.combinations(ORDER, 2):
        out = sl.evaluate(inputs_for({a, b}))
        assert not out.healthy and out.reason.startswith(a + ":")      # ORDER lists the earlier one first
        pairs += 1
    for c in ORDER:
        assert sl.evaluate(inputs_for({c})).reason.startswith(c + ":")
    assert pairs == 45
    record("S2_pairs_checked", pairs)


def test_S1_flag_mapping_one_flag_at_a_time():
    base = sl.evaluate(sl.SafetyInputs(good_flags(), 0.0, True, "")).fields
    for name in sl.BOOL_FLAGS:
        # flip one flag, everything else stays good; the field of the same name flips, no other raw field changes
        f = good_flags(**{name: 1.0 - good_flags()[name]})
        out = sl.evaluate(sl.SafetyInputs(f, 0.0, True, "")).fields
        assert out[name] == (not base[name]), name
        for other in sl.BOOL_FLAGS:
            if other != name:
                assert out[other] == base[other], (name, other)
    out = sl.evaluate(sl.SafetyInputs(good_flags(fault_code=4242.0), 0.0, True, "")).fields
    assert out["fault_code"] == 4242
    out = sl.evaluate(sl.SafetyInputs(good_flags(battery_v=11.37), 0.0, True, "")).fields
    assert math.isclose(out["battery_v"], 11.37, rel_tol=1e-9)
    f = good_flags()
    del f["battery_v"]
    assert math.isnan(sl.evaluate(sl.SafetyInputs(f, 0.0, True, "")).fields["battery_v"])
    assert math.isnan(sl.evaluate(sl.SafetyInputs(good_flags(battery_v=float("nan")), 0.0, True, "")).fields["battery_v"])
    # an e-stop with a fault code names the code in the reason
    out = sl.evaluate(sl.SafetyInputs(good_flags(fault=1.0, fault_code=7.0), 0.0, True, ""))
    assert "code 7" in out.reason


def test_S3_stale_and_never_fail_closed_logic():
    assert not sl.evaluate(sl.SafetyInputs(None, None)).healthy
    assert sl.evaluate(sl.SafetyInputs(None, None)).reason.startswith("stale")
    out = sl.evaluate(sl.SafetyInputs(good_flags(), 0.6))
    assert not out.healthy and out.reason.startswith("stale") and out.fields["link_ok"] is False
    assert sl.evaluate(sl.SafetyInputs(good_flags(), 0.4)).healthy                    # positive control: fresh input is healthy
    assert not sl.evaluate(sl.SafetyInputs(good_flags(), float("nan"))).healthy


def test_S5_missing_flag_or_gpio_fails_closed():
    for name in (*sl.BOOL_FLAGS, "link_delay_us"):
        f = good_flags()
        del f[name]
        out = sl.evaluate(sl.SafetyInputs(f, 0.0))
        assert not out.healthy and out.reason.startswith("missing") and name in out.reason, (name, out.reason)
        f = good_flags(**{name: float("nan")})
        assert not sl.evaluate(sl.SafetyInputs(f, 0.0)).healthy
    out = sl.evaluate(sl.SafetyInputs({}, 0.0))
    assert not out.healthy and out.reason.startswith("missing") and "esp32" in out.reason


def test_S6_clock_ok_rule():
    assert sl.clock_ok(0.0, 50000.0) and sl.clock_ok(50000.0, 50000.0) and sl.clock_ok(1234.0, 50000.0)
    for bad in (50001.0, -1.0, float("nan"), float("inf"), None):
        assert not sl.clock_ok(bad, 50000.0)


def test_parse_dynamic_joint_state_picks_the_esp32_joint():
    from harness import make_dynamic_joint_state as mk
    m = mk(good_flags(estop=1.0))
    d = sl.parse_dynamic_joint_state(m.joint_names, m.interface_values)
    assert d["estop"] == 1.0 and "position" not in d
    m = mk(good_flags(), gpio=None)
    assert sl.parse_dynamic_joint_state(m.joint_names, m.interface_values) is None
