"""Path check of a controller that executes its reference late ON PURPOSE (roadmap step 5, docs/rnd/2026-12-16/STEP5_MOTION_DESIGN.md).

The real robot runs every setpoint 30 ms after it was sent (jitter buffer) and the measurement comes back about 5 ms later. Comparing the
measurement with the reference of NOW therefore shows joint speed x 35 ms of error on a perfect motion. Here measured(t) is compared with
reference(t - delay), with the original tolerances. No ROS imports; times are the stamps of the two topics (same clock)."""
from collections import deque

import numpy as np


def backstop_tolerance(tol, V, delay):
    """Tolerance for the controller's own (undelayed) check: the tolerance plus what the delay alone explains."""
    return np.asarray(tol, float) + np.abs(np.asarray(V, float)).max(axis=0) * float(delay)


class PathMonitor:
    def __init__(self, tol, delay):
        self.tol, self.delay = np.asarray(tol, float), float(delay)
        self.ref = deque(maxlen=200)
        self.pending = deque()
        self.worst = 0.0                      # largest error / tolerance so far
        self.t_trip = None                    # stamp of the first measurement outside the tolerance
        self.detail = ""

    def add_reference(self, t, q):
        if not np.all(np.isfinite(q)) or (self.ref and t <= self.ref[-1][0]):
            return
        self.ref.append((float(t), np.asarray(q, float)))
        self._evaluate()

    def add_measured(self, t, q):
        self.pending.append((float(t), np.asarray(q, float)))
        self._evaluate()

    def _evaluate(self):
        # a measurement waits until the reference of its (delayed) instant has arrived
        while self.pending and self.ref and self.pending[0][0] - self.delay <= self.ref[-1][0]:
            t, q = self.pending.popleft()
            td = t - self.delay
            if td < self.ref[0][0]:
                continue
            k = len(self.ref) - 1
            while k > 0 and self.ref[k - 1][0] >= td:
                k -= 1
            (t1, q1), (t0, q0) = self.ref[k], self.ref[max(k - 1, 0)]
            r = q1 if t1 <= t0 else q0 + (q1 - q0) * (td - t0) / (t1 - t0)
            ratio = np.abs(q - r) / self.tol
            self.worst = max(self.worst, float(ratio.max()))
            if self.t_trip is None and ratio.max() > 1.0:
                self.t_trip = t
                self.detail = f"joint {int(ratio.argmax())}: {abs(q - r)[ratio.argmax()]:.4f} > {self.tol[ratio.argmax()]:.4f}"

    @property
    def tripped(self):
        return self.t_trip is not None
