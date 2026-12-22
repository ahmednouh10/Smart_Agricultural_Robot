"""link_keeper (review recommendation 8, 2026-12-22): what is asked of the controller manager when the ESP32 link is lost and comes back."""
from greenhouse_base_executive.link_keeper_logic import LinkKeeper

UP = dict(joint_state_broadcaster="active", arm_controller="active", blade_controller="active", spare="inactive")
DOWN = {k: "inactive" for k in UP}


def lost():
    k = LinkKeeper(retry_s=2.0)
    assert k.step(0.0, UP, "active") is None
    return k


def test_nothing_is_asked_while_all_is_well():
    k = lost()
    assert [k.step(float(t), UP, "active") for t in range(1, 5)] == [None] * 4 and not k.lost


def test_a_failed_start_is_not_repaired():
    k = LinkKeeper()
    assert [k.step(float(t), {}, "unconfigured") for t in range(5)] == [None] * 5 and not k.lost


def test_the_hardware_comes_back_first_then_the_controllers_that_were_running():
    k = lost()
    assert k.step(1.0, DOWN, "unconfigured") == ("hardware", []) and k.lost
    assert k.step(1.5, DOWN, "active") == ("controllers", ["arm_controller", "blade_controller", "joint_state_broadcaster"])
    assert k.step(2.0, UP, "active") is None and not k.lost
    assert k.step(9.0, DOWN, "unconfigured") == ("hardware", [])                       # a second loss is handled as the first


def test_it_tries_again_but_not_all_the_time():
    k = lost()
    got = [(t / 10, k.step(t / 10, DOWN, "unconfigured")) for t in range(10, 80, 5)]
    assert [t for t, a in got if a] == [1.0, 3.0, 5.0, 7.0]


def test_controllers_already_stopped_while_the_hardware_still_looked_fine():
    """The two answers of the controller manager are not from the same moment: a loss in between must not empty the list."""
    k = lost()
    k.step(1.0, DOWN, "active"); k.step(1.5, DOWN, "unconfigured")
    assert k.step(2.0, DOWN, "active")[1] == ["arm_controller", "blade_controller", "joint_state_broadcaster"]


def test_a_controller_a_person_stopped_stays_stopped():
    k = lost()
    now = dict(UP, blade_controller="inactive")
    k.step(1.0, now, "active"); k.step(2.0, now, "active"); k.step(3.0, DOWN, "unconfigured")
    assert k.step(4.0, DOWN, "active")[1] == ["arm_controller", "joint_state_broadcaster"]


def test_hardware_a_person_switched_off_stays_off():
    k = lost()
    assert k.step(1.0, DOWN, "inactive") is None and not k.lost


def test_finalized_is_said_once():
    k = lost()
    assert k.step(1.0, DOWN, "finalized") == ("dead", []) and k.step(5.0, DOWN, "finalized") is None
