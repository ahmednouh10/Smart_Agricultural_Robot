"""Pure logic of one DriveSegment (no ROS imports, unit-testable).

One straight drive of |distance| metres, closed on the odometer: a trapezoid speed profile (accelerate, cruise, brake with a
creep speed near the end), stop when the remaining distance is inside the stop window. All numbers are parameters; the defaults
come from mission.yaml `drive` (see docs/rnd/2026-12-05/PHASE2_TESTS_D.md section 1 for the label of every value).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

# error codes: same values as greenhouse_interfaces/action/DriveSegment.action
OK, TIMEOUT, CANCELED, BLOCKED, ODOM_LOST = 0, 1, 2, 3, 4
CODE_NAMES = {OK: "OK", TIMEOUT: "TIMEOUT", CANCELED: "CANCELED", BLOCKED: "BLOCKED", ODOM_LOST: "ODOM_LOST"}


@dataclass
class DriveParams:
    speed_limit_mps: float = 0.30      # hard cap, whatever the goal asks (greenhouse limit of the brief)
    default_speed_mps: float = 0.20    # used when the goal max_speed_mps <= 0
    v_min_mps: float = 0.02            # creep speed while braking near the stop
    accel_mps2: float = 0.20
    decel_mps2: float = 0.15
    brake_margin: float = 0.9          # the braking profile plans with decel * margin so the real limit is never exceeded
    stop_window_m: float = 0.002       # stop (zero command) when the remaining distance is below this
    odom_timeout_s: float = 0.5        # /odom older than this -> ODOM_LOST
    blocked_time_s: float = 3.0        # no blocked_progress_m of progress for this long while commanding -> BLOCKED
    blocked_progress_m: float = 0.005
    default_timeout_s: float = 30.0    # used when the goal timeout_s <= 0


@dataclass
class StepResult:
    cmd_mps: float                     # signed linear.x to publish (0.0 when done)
    done: bool
    error_code: int | None             # None while running; OK, TIMEOUT, BLOCKED or ODOM_LOST when done
    travelled_m: float
    remaining_m: float


def valid_goal(distance_m: float, max_speed_mps: float, timeout_s: float) -> bool:
    """Finite numbers only. max_speed and timeout <= 0 mean 'use the default'; NaN and inf are rejected."""
    return all(math.isfinite(x) for x in (distance_m, max_speed_mps, timeout_s))


def along(pose0, pose) -> float:
    """Distance from pose0 to pose (x, y, yaw) along the heading of pose0; sideways drift does not count as progress."""
    return (pose[0] - pose0[0]) * math.cos(pose0[2]) + (pose[1] - pose0[1]) * math.sin(pose0[2])


class DriveLogic:
    def __init__(self, p: DriveParams, distance_m: float, max_speed_mps: float, timeout_s: float, t0: float):
        self.p = p
        self.sign = -1.0 if distance_m < 0.0 else 1.0
        self.target = abs(distance_m)
        v = max_speed_mps if max_speed_mps > 0.0 else p.default_speed_mps
        self.v_max = min(v, p.speed_limit_mps)
        self.timeout = timeout_s if timeout_s > 0.0 else p.default_timeout_s
        self.t0 = t0
        self.t_prev = t0
        self.v_prev = 0.0                # magnitude of the previous command
        self.t_mark = t0                 # blocked detection: last time the progress mark moved
        self.d_mark = 0.0

    def step(self, now: float, travelled_m: float, odom_age_s: float | None) -> StepResult:
        """travelled_m: odometer distance since the goal start (>= 0 when moving in the commanded direction).
        odom_age_s: seconds since the last /odom message (None = never received)."""
        p = self.p
        remaining = self.target - travelled_m
        stop = lambda code: StepResult(0.0, True, code, travelled_m, remaining)   # noqa: E731
        if odom_age_s is None or not math.isfinite(odom_age_s) or odom_age_s > p.odom_timeout_s:
            return stop(ODOM_LOST)                                  # fail closed first
        if now - self.t0 >= self.timeout:
            return stop(TIMEOUT)
        if remaining <= p.stop_window_m:
            return stop(OK)
        if travelled_m - self.d_mark >= p.blocked_progress_m:
            self.t_mark, self.d_mark = now, travelled_m
        elif now - self.t_mark > p.blocked_time_s:
            return stop(BLOCKED)
        dt = min(max(now - self.t_prev, 0.0), 0.2)
        self.t_prev = now
        v_brake = max(math.sqrt(2.0 * p.decel_mps2 * p.brake_margin * max(remaining - p.stop_window_m, 0.0)), p.v_min_mps)
        v = min(self.v_max, self.v_prev + p.accel_mps2 * dt, v_brake)
        v = max(v, self.v_prev - p.decel_mps2 * dt)                 # never brake harder than the limit
        v = min(max(v, 0.0), self.v_max)
        self.v_prev = v
        return StepResult(self.sign * v, False, None, travelled_m, remaining)
