"""Fault table test B13: the ESP32 stand-in turns each injected fault into the flags the real firmware reports, and safety_logic marks them unhealthy."""
import math

from greenhouse_a5_bringup import hw_core as hc


def _healthy(hw):
    return bool(hc.evaluate(hw, True, "", True)[0])           # (healthy, reason, fields): the real supervisor's decision


def test_each_injection_is_unhealthy_and_clean_state_is_healthy():
    assert _healthy(hc.SimHw())
    for attr in ("link_lost", "watchdog"):
        hw = hc.SimHw(); setattr(hw, attr, True); assert not _healthy(hw), attr
    hw = hc.SimHw(); hw.set_estop(True, 0.0); assert not _healthy(hw)
    hw = hc.SimHw(); hw.inject_fault(1, 0.0); assert not _healthy(hw) and not hw.position_valid_arm


def test_other_fault_codes_keep_the_position_and_battery_is_passed_through():
    hw = hc.SimHw(); hw.inject_fault(7, 0.0); assert hw.position_valid_arm
    for code in (13, 14):                                    # steering encoders (2026-12-18): unhealthy, steering position not trusted, arm kept
        hw = hc.SimHw(); hw.inject_fault(code, 0.0); assert not _healthy(hw) and not hw.position_valid_steer and hw.position_valid_arm
    hw = hc.SimHw(); hw.battery_v = 21.5; assert hw.flags(True)["battery_v"] == 21.5 and math.isnan(hc.SimHw().flags(True)["battery_v"])
