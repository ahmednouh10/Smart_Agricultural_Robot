"""Pure logic of /safety/status (no ROS imports, unit-testable).

healthy = AND of ten conditions (polarity-normalised): link_ok, NOT estop, NOT fault, NOT watchdog, enabled, position_valid_arm,
position_valid_steer, NOT homing, controllers_ok, clock_ok. Missing or stale input fails closed.
`reason` = the first failing condition in CONDITIONS order, written as "<name>: <explanation>"; it is "" when healthy.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

# GPIO state interfaces of <gpio name="esp32"> that the supervisor reads (GreenhouseRobotSystem, PROTOCOL.md section 6)
BOOL_FLAGS = ("link_ok", "enabled", "estop", "watchdog", "fault", "position_valid_arm", "position_valid_steer", "homing")
NUM_FLAGS = ("fault_code", "link_delay_us", "battery_v")

# (name, getter of 'good' from the flag dict) in the order that decides `reason`
CONDITIONS = ("link_ok", "estop", "fault", "watchdog", "enabled", "position_valid_arm", "position_valid_steer", "homing",
              "controllers_ok", "clock_ok")
EXPLAIN = {
    "link_ok": "no ESP32 link", "estop": "E-stop pressed", "fault": "firmware fault", "watchdog": "ESP32 command watchdog tripped",
    "enabled": "drivers not enabled", "position_valid_arm": "arm position not valid (homing needed)",
    "position_valid_steer": "steering position not valid (homing needed)", "homing": "homing in progress",
    "controllers_ok": "required controllers not active", "clock_ok": "ESP32 clock link out of range",
}


@dataclass
class SafetyInputs:
    flags: dict | None            # esp32 GPIO values by name; None = no message ever received
    flags_age_s: float | None     # seconds since that message (None = never)
    controllers_ok: bool = True
    controllers_detail: str = ""  # names of the controllers that are not active (for the reason)


@dataclass
class SafetyOutput:
    healthy: bool = False
    reason: str = ""
    fields: dict = field(default_factory=dict)   # SafetyStatus fields except header: bool flags, fault_code, battery_v


def parse_dynamic_joint_state(joint_names, interface_values, gpio_name="esp32") -> dict | None:
    """DynamicJointState arrays -> {interface name: value} of the esp32 gpio; None if the gpio is not in the message."""
    for jn, iv in zip(joint_names, interface_values):
        if jn == gpio_name:
            return {n: float(v) for n, v in zip(iv.interface_names, iv.values)}
    return None


def clock_ok(link_delay_us, max_link_delay_us: float) -> bool:
    return link_delay_us is not None and math.isfinite(link_delay_us) and 0.0 <= link_delay_us <= max_link_delay_us


def _stale_fields() -> dict:
    f = {k: False for k in BOOL_FLAGS}
    f.update(fault_code=0, battery_v=float("nan"))
    return f


def evaluate(inp: SafetyInputs, input_timeout_s: float = 0.5, max_link_delay_us: float = 50000.0) -> SafetyOutput:
    """The whole decision. `fields` always carries all SafetyStatus fields except header, reason, healthy."""
    out = SafetyOutput(fields=_stale_fields())
    out.fields.update(controllers_ok=bool(inp.controllers_ok), clock_ok=False)
    if inp.flags is None or inp.flags_age_s is None:
        out.reason = "stale: no /dynamic_joint_states received yet"
        return out
    if not math.isfinite(inp.flags_age_s) or inp.flags_age_s > input_timeout_s:
        out.reason = f"stale: /dynamic_joint_states older than {input_timeout_s:.2f} s ({inp.flags_age_s:.2f} s)"
        return out
    fl = inp.flags
    if not fl:
        out.reason = "missing: esp32 gpio not in /dynamic_joint_states"
        return out
    missing =[n for n in (*BOOL_FLAGS, "link_delay_us") if n not in fl or math.isnan(fl[n])]
    for n in BOOL_FLAGS:                               # copy what exists (raw, for the operator), even if something is missing
        if n in fl and not math.isnan(fl[n]):
            out.fields[n] = fl[n] >= 0.5
    if "fault_code" in fl and math.isfinite(fl["fault_code"]):
        out.fields["fault_code"] = int(min(max(fl["fault_code"], 0.0), 65535.0))
    if "battery_v" in fl:
        out.fields["battery_v"] = float(fl["battery_v"])      # NaN stays NaN (unknown)
    if missing:
        out.reason = f"missing: flag {missing[0]} not in the esp32 gpio message"
        return out
    out.fields["clock_ok"] = clock_ok(fl["link_delay_us"], max_link_delay_us)
    f = out.fields
    good = {"link_ok": f["link_ok"], "estop": not f["estop"], "fault": not f["fault"], "watchdog": not f["watchdog"],
            "enabled": f["enabled"], "position_valid_arm": f["position_valid_arm"],
            "position_valid_steer": f["position_valid_steer"], "homing": not f["homing"],
            "controllers_ok": f["controllers_ok"], "clock_ok": f["clock_ok"]}
    for name in CONDITIONS:
        if not good[name]:
            extra = ""
            if name == "fault":
                extra = f" (code {f['fault_code']})"
            elif name == "controllers_ok" and inp.controllers_detail:
                extra = f" ({inp.controllers_detail})"
            elif name == "clock_ok":
                extra = f" (link_delay_us {fl['link_delay_us']:.0f})"
            out.reason = f"{name}: {EXPLAIN[name]}{extra}"
            break
    out.healthy = not out.reason
    return out
