"""SIM STAND-IN (A5-P3 (i)): the state machine of sim_hw_status (no ROS imports, unit-testable).

It plays the part of the ESP32 flags the real safety_supervisor reads from the GPIO state interfaces esp32/<flag>. The flags go through the
SAME decision function as the real supervisor (greenhouse_base_executive.safety_logic.evaluate), so `healthy`, `reason` and every field are
produced by the code that runs on the robot; only the flag SOURCE is simulated.

Modes (PROTOCOL.md section 5, value written to esp32/mode_request, sent by the BT on /esp32_mode_controller/commands):
  1 ENABLE         refused during an E-stop or a fault (as the firmware)
  2 HOLD           stops a running homing; `enabled` stays true unless hold_disables (stand-in simplification, logged)
  3 HOME_ARM       refused during an E-stop / fault / not enabled; homing = true for homing_s, then position_valid_arm = true
  4 HOME_STEER     same for the steering
  5 CLEAR_FAULT    clears fault and fault_code (refused during an E-stop)
An injected E-stop (test only) drops `enabled`, invalidates both positions (incremental encoders, student decision 8: re-home after every
E-stop) and stays until the injection is removed AND ENABLE arrives.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

LABEL = "SIM STAND-IN"
ENABLE, HOLD, HOME_ARM, HOME_STEER, CLEAR_FAULT = 1, 2, 3, 4, 5
MODE_NAME = {ENABLE: "ENABLE", HOLD: "HOLD", HOME_ARM: "HOME_ARM", HOME_STEER: "HOME_STEER", CLEAR_FAULT: "CLEAR_FAULT"}


@dataclass
class SimHw:
    homing_s: float = 0.2
    hold_disables: bool = False
    link_delay_us: float = 1000.0         # constant, inside the supervisor's 50 ms window; set to a huge value when the clock is stalled
    enabled: bool = True
    estop: bool = False
    fault: bool = False
    fault_code: int = 0
    position_valid_arm: bool = True       # the arm position is known in simulation (absolute joint states)
    position_valid_steer: bool = True
    homing: bool = False
    link_lost: bool = False               # test only (fault table B13): the ESP32 link is down
    watchdog: bool = False                # test only: firmware watchdog tripped
    battery_v: float = float("nan")      # test only: battery voltage (nan = not measured in simulation)
    _homing_what: str = ""
    _homing_until: float = 0.0
    log: list = field(default_factory=list)

    # ---- E-stop injection (test only)
    def set_estop(self, on: bool, now: float):
        if on and not self.estop:
            self.estop, self.enabled = True, False
            self.position_valid_arm = self.position_valid_steer = False
            self.homing, self._homing_what = False, ""
            self._note(now, "ESTOP injected: enabled=false, positions invalid")
        elif not on and self.estop:
            self.estop = False
            self._note(now, "ESTOP released (enabled stays false until ENABLE)")

    def inject_fault(self, code: int, now: float):
        self.fault, self.fault_code = True, int(code)
        if code == 1:                                   # step loss: the firmware invalidates the arm position (firmware_core.hpp invalidate())
            self.position_valid_arm = False
        elif code in (13, 14):                          # steering encoders disagree (13) or stopped answering (14): the steering position is not trusted
            self.position_valid_steer = False
        self._note(now, f"fault {code} injected")

    # ---- mode commands
    def command(self, mode: int, now: float) -> str:
        """Apply a mode request. Returns "ok" or "refused: <why>" (also logged)."""
        name = MODE_NAME.get(mode)
        if name is None:
            return self._note(now, f"unknown mode {mode}: ignored")
        if mode == ENABLE:
            if self.estop or self.fault:
                return self._note(now, "ENABLE refused: estop/fault active")
            self.enabled = True
            return self._note(now, "ENABLE ok")
        if mode == HOLD:
            self.homing, self._homing_what = False, ""
            if self.hold_disables:
                self.enabled = False
            return self._note(now, "HOLD ok")
        if mode == CLEAR_FAULT:
            if self.estop:
                return self._note(now, "CLEAR_FAULT refused: estop active")
            self.fault, self.fault_code = False, 0
            return self._note(now, "CLEAR_FAULT ok")
        if mode in (HOME_ARM, HOME_STEER):
            if self.estop or self.fault or not self.enabled:
                return self._note(now, f"{name} refused: estop/fault/not enabled")
            self.homing = True
            self._homing_what = "arm" if mode == HOME_ARM else "steer"
            self._homing_until = now + self.homing_s
            return self._note(now, f"{name} started: homing true for {self.homing_s:.2f} s (position already known in sim)")
        return "ok"

    def step(self, now: float):
        """Finish a running homing."""
        if self.homing and now >= self._homing_until:
            if self._homing_what == "arm":
                self.position_valid_arm = True
            elif self._homing_what == "steer":
                self.position_valid_steer = True
            self.homing, self._homing_what = False, ""
            self._note(now, "homing done: position valid")

    def flags(self, clock_ok: bool) -> dict:
        """The esp32 GPIO dict safety_logic.evaluate() expects."""
        return {"link_ok": 0.0 if self.link_lost else 1.0, "enabled": float(self.enabled), "estop": float(self.estop), "watchdog": float(self.watchdog), "fault": float(self.fault),
                "fault_code": float(self.fault_code), "position_valid_arm": float(self.position_valid_arm),
                "position_valid_steer": float(self.position_valid_steer), "homing": float(self.homing),
                "link_delay_us": self.link_delay_us if clock_ok else -1.0, "battery_v": float(self.battery_v)}

    def _note(self, now, text):
        self.log.append((now, text))
        return text


def evaluate(hw: SimHw, controllers_ok: bool, controllers_detail: str, clock_ok: bool, max_link_delay_us: float = 50000.0):
    """Run the real supervisor's decision on the simulated flags. Returns (healthy, reason, fields) with `reason` always starting with the
    stand-in label."""
    from greenhouse_base_executive import safety_logic as sl
    out = sl.evaluate(sl.SafetyInputs(hw.flags(clock_ok), 0.0, controllers_ok, controllers_detail), 0.5, max_link_delay_us)
    reason = f"{LABEL}: {out.reason}" if out.reason else LABEL
    return out.healthy, reason, out.fields


def clock_advancing(last_change_wall: float | None, now_wall: float, stall_s: float) -> bool:
    """/clock counts as advancing when it changed within stall_s of wall time. stall_s <= 0 disables the check (always true)."""
    if stall_s <= 0:
        return True
    return last_change_wall is not None and math.isfinite(now_wall) and (now_wall - last_change_wall) <= stall_s
