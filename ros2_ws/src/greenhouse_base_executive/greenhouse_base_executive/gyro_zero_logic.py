"""Gyro zero-rate correction while the robot stands still (no ROS imports, unit-testable; rules: sim_results/base_ekf/RULES.md).

A cheap gyro reports a small turn rate also at rest (the bias). The robot stands most of the time, so without a correction its heading would drift away while
it is parked. The wheels tell when it stands: then the mean of the gyro IS the bias. While standing the corrected rate is exactly 0 (the heading is frozen);
while moving it is the measured rate minus the last learned bias.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass


@dataclass
class ZeroParams:
    still_speed: float = 0.002        # m/s: wheel speed below this = standing
    settle_s: float = 0.5             # s of standing before samples are used (the body still rocks after a stop)
    min_s: float = 2.0                # s of samples before the first bias is trusted
    window_s: float = 20.0            # s of most recent standing samples averaged
    max_bias: float = 0.09            # rad/s (5 deg/s): a larger "bias" means that the robot is being turned or the sensor is broken
    odom_timeout_s: float = 0.2       # no wheel speed for this long: the robot is not assumed to stand


class GyroZero:
    def __init__(self, p: ZeroParams | None = None):
        self.p = p or ZeroParams()
        self.bias = None
        self.still_since = None
        self.t_odom = None
        self.buf = deque()
        self.total = 0.0

    def wheel(self, t: float, speed: float) -> None:
        self.t_odom = t
        if abs(speed) < self.p.still_speed:
            if self.still_since is None:
                self.still_since = t
                self.buf.clear()                              # the bias walks: every stop is measured afresh, the old value serves until then
                self.total = 0.0
        else:
            self.still_since = None

    def standing(self, t: float) -> bool:
        return self.still_since is not None and self.t_odom is not None and t - self.t_odom <= self.p.odom_timeout_s

    def gyro(self, t: float, rate: float):
        """Corrected rate [rad/s], or None while no bias is known yet (nothing may be published then)."""
        if self.standing(t):
            if t - self.still_since >= self.p.settle_s:
                self.buf.append((t, rate))
                self.total += rate
                while t - self.buf[0][0] > self.p.window_s:
                    self.total -= self.buf.popleft()[1]
                if t - self.buf[0][0] >= self.p.min_s:
                    b = self.total / len(self.buf)
                    if abs(b) <= self.p.max_bias:
                        self.bias = b
            return None if self.bias is None else 0.0
        return None if self.bias is None else rate - self.bias
