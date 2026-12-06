"""ready_gate.restart_controller (live run p3a_try19: arm_controller restart before the BT starts, to clear the wrist integral windup)."""
from greenhouse_a5_bringup.ready_gate import restart_controller


class FakeCM:
    """Controller manager stand-in: accepts or refuses combined / single switch requests; records every request."""

    def __init__(self, combined_ok=True, single_ok=True):
        self.state = "active"
        self.combined_ok, self.single_ok = combined_ok, single_ok
        self.requests = []

    def switch(self, deactivate, activate):
        self.requests.append((tuple(deactivate), tuple(activate)))
        if deactivate and activate:
            return self.combined_ok          # combined restart: state unchanged when refused; active again when accepted
        if not self.single_ok:
            return False
        self.state = "inactive" if deactivate else "active"
        return True

    def state_of(self, name):
        return self.state


def test_R1_single_request_restart():
    cm = FakeCM()
    assert restart_controller("arm_controller", cm.switch, cm.state_of, log=lambda m: None)
    assert cm.requests == [(("arm_controller",), ("arm_controller",))]


def test_R2_fallback_two_steps_when_combined_refused():
    cm = FakeCM(combined_ok=False)
    assert restart_controller("arm_controller", cm.switch, cm.state_of, log=lambda m: None)
    assert cm.requests[1:] == [(("arm_controller",), ()), ((), ("arm_controller",))] and cm.state == "active"


def test_R3_positive_control_refusing_manager_fails_the_gate():
    cm = FakeCM(combined_ok=False, single_ok=False)
    msgs = []
    assert not restart_controller("arm_controller", cm.switch, cm.state_of, log=msgs.append)
    assert "NOT active" in msgs[-1]
