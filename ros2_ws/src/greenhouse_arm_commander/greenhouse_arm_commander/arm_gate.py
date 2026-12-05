"""Servo gate contract used by the MoveArm server before ANY goal to arm_controller.

S owns the real implementation (servo_gate.py, class ServoGate): pause_servo + confirm that no message was seen on
/arm_controller/joint_trajectory for >= 68 ms + joint speeds ~ 0. Until it exists the server uses StubServoGate (same signature)
and logs that it is a STUB: the stub confirms nothing.

    confirm_silent(timeout_s) -> (ok: bool, reason: str)     BLOCKING; callable from an executor thread
"""
import importlib


class StubServoGate:
    is_stub = True

    def __init__(self, node, **kwargs):
        self._node = node
        self._warned = False

    def confirm_silent(self, timeout_s=1.0):
        if not self._warned:
            self._node.get_logger().warn("servo gate: STUB in use (S's servo_gate not installed); Servo silence is NOT confirmed")
            self._warned = True
        return True, ""


def make_gate(node, enabled=True):
    """Real ServoGate of S if the module exists, otherwise the stub. enabled=False -> always-OK stub (bench use only)."""
    if not enabled:
        return StubServoGate(node)
    try:
        mod = importlib.import_module("greenhouse_arm_commander.servo_gate")
        return mod.ServoGate(node)
    except ImportError:
        return StubServoGate(node)
