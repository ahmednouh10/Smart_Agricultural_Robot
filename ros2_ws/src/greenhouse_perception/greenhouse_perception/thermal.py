"""Laptop thermal guard (project rule P9): pause heavy work at >= 85 C CPU (k10temp), resume at <= 70 C, fail closed when the
temperature cannot be read."""
import glob
import time


def cpu_temp_c(hwmon_glob="/sys/class/hwmon/hwmon*"):
    """k10temp (AMD) package temperature in C, or None if unreadable. (thermal_zone0 is the WiFi chip: not used.)"""
    for d in glob.glob(hwmon_glob):
        try:
            if open(f"{d}/name").read().strip() == "k10temp":
                return int(open(f"{d}/temp1_input").read()) / 1000.0
        except (OSError, ValueError):
            continue
    return None


class ThermalGuard:
    """paused() is True from the moment the CPU reaches pause_c until it is back at resume_c; unreadable -> paused (fail closed)."""

    def __init__(self, pause_c=85.0, resume_c=70.0, reader=cpu_temp_c, min_interval_s=1.0):
        self.pause_c, self.resume_c, self.reader, self.min_interval = pause_c, resume_c, reader, min_interval_s
        self._paused, self._t_last, self.last_temp = False, 0.0, None

    def paused(self, now=None):
        now = time.monotonic() if now is None else now
        if now - self._t_last < self.min_interval and self.last_temp is not None:
            return self._paused
        self._t_last = now; t = self.reader(); self.last_temp = t
        if t is None: self._paused = True                          # fail closed
        elif t >= self.pause_c: self._paused = True
        elif t <= self.resume_c: self._paused = False
        return self._paused
