"""Servo gate used by the MoveArm server before ANY goal to arm_controller.

The real gate is S's `servo_gate.ServoGate` (pause_servo + no /arm_controller/joint_trajectory message for >= 68 ms + joint speeds ~ 0):

    confirm_silent(timeout_s) -> (ok: bool, reason: str)     BLOCKING; call it from a worker thread of a MultiThreadedExecutor

Reasons on refusal: no_servo_service, pause_failed, not_silent, joints_moving, timeout. The server maps any refusal to SERVO_NOT_SILENT.
StubServoGate (always OK, logs a warning) exists ONLY for bench use with `servo_gate_enabled:=false`; it is never the default.
"""
from .servo_gate import ServoGate


class StubServoGate:
    is_stub = True

    def __init__(self, node):
        node.get_logger().warn("servo gate DISABLED (servo_gate_enabled:=false): Servo silence is NOT confirmed")

    def confirm_silent(self, timeout_s=1.0, rest_fn=None):
        return True, ""


class RealGate:
    """S's ServoGate with the commander's settings (require_servo -> a missing servo_node refuses the goal)."""
    is_stub = False

    def __init__(self, node, callback_group, require_servo=True):
        self._gate = ServoGate(node, callback_group=callback_group)
        self._require = require_servo

    def confirm_silent(self, timeout_s=1.0, rest_fn=None):
        return self._gate.confirm_silent(timeout_s, require_servo=self._require, rest_fn=rest_fn)


def make_gate(node, enabled=True, callback_group=None, require_servo=True):
    return RealGate(node, callback_group, require_servo) if enabled else StubServoGate(node)
