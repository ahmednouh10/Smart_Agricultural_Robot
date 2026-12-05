"""Pure (no ROS) logic of the close-range refinement at the pre-cut standoff (A5 Phase 2, agent S).

Everything here is plain numpy / python so that it can be unit-tested without a ROS graph:

* ``pitch_from_axis``       project pitch convention (run_compare.py): pitch = atan2(-a_z, hypot(a_x, a_y)), a = tcp z axis (approach)
* ``lateral_error``         error of a target point in the tcp frame, minus the aim offset (capture centre)
* ``ExitCriterion``         "aligned" = lateral error <= tol for n consecutive fresh frames (distinct stamps, still TCP, small spread)
* ``PLaw``                  P-law with speed cap and slew limit (the aligner's twist generator)
* ``one_shot_correction``   mode A: corrected pre-cut TCP position from a refined cut point (one small move)

Frames: ``tcp`` has z = approach axis (towards the cut point), y = jaw-gap direction (across the jaw plane), x = the other lateral axis.
Units: metres, seconds, radians.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

EPS = 1e-12   # float slack so that the inclusive limits (1.2 mm, 0.6 mm, 1 mm/s) hold for values like 1.1e-3 - 0.5e-3


def pitch_from_axis(axis) -> float:
    """Pitch of an approach axis (positive = nose down), the convention of ``tools/comparison/run_compare.py``."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    return math.atan2(-a[2], math.hypot(a[0], a[1]))


def error_in_tcp(target_xyz, tcp_pos, tcp_R) -> np.ndarray:
    """target - TCP, written in the tcp frame (columns of ``tcp_R`` are the tcp axes in the planning frame)."""
    return np.asarray(tcp_R, dtype=float).T @ (np.asarray(target_xyz, dtype=float) - np.asarray(tcp_pos, dtype=float))


def lateral_error(target_xyz, tcp_pos, tcp_R, aim_y: float = 0.0) -> np.ndarray:
    """Lateral (tcp x, y) error to the *aim point*: the capture centre lies ``aim_y`` along tcp y from the TCP (jaw_capture.json)."""
    e = error_in_tcp(target_xyz, tcp_pos, tcp_R)
    return np.array([e[0], e[1] - aim_y])


@dataclass
class ExitCriterion:
    """Exit rule (student decision 2026-12-05): lateral error norm <= ``tol_m`` for ``n_frames`` CONSECUTIVE fresh frames.

    Fresh = a distinct, newer image stamp, not older than ``min_stamp_s`` (goal start). A frame counts only when the TCP moved slower than
    ``max_speed_m_s`` at the stamp. The ``n_frames`` accepted values must lie within ``spread_m`` of each other (the window slides).
    A frame that is out of tolerance or moving breaks the streak (the window is cleared).
    """

    tol_m: float = 0.0012
    n_frames: int = 4
    spread_m: float = 0.0006
    max_speed_m_s: float = 0.001
    min_stamp_s: float = -math.inf
    last_stamp_s: float = -math.inf
    values: deque = field(default_factory=deque)

    def __post_init__(self):
        self.n_frames = max(1, int(self.n_frames))
        self.values = deque(maxlen=self.n_frames)

    @property
    def frames_in_tolerance(self) -> int:
        return len(self.values)

    @property
    def met(self) -> bool:
        return len(self.values) == self.n_frames and (max(self.values) - min(self.values)) <= self.spread_m + EPS

    def add(self, stamp_s: float, err_norm_m: float, tcp_speed_m_s: float) -> str:
        """Feed one frame. Returns 'old' | 'duplicate' | 'moving' | 'out' | 'in'."""
        if stamp_s < self.min_stamp_s:
            return "old"
        if stamp_s <= self.last_stamp_s:
            return "duplicate"
        self.last_stamp_s = stamp_s
        if not (tcp_speed_m_s <= self.max_speed_m_s + EPS):  # NaN speed also fails
            self.values.clear()
            return "moving"
        if not (err_norm_m <= self.tol_m + EPS):
            self.values.clear()
            return "out"
        self.values.append(float(err_norm_m))
        return "in"


class PLaw:
    """v = K * e (lateral, 2-vector) with a norm cap and a slew limit on the commanded velocity.

    The error is ``target - TCP(now)`` of a world-fixed target, so the arm motion since the image stamp is compensated by construction
    (design note section 2). ``slew_m_s2`` limits |v_k - v_(k-1)| / dt (the ESP32 firmware clamps larger steps, design 2.4).
    ``deadband_m``: the error is shrunk by this amount (zero inside), so measurement noise of a fraction of a millimetre does not keep the arm
    creeping faster than the exit rule's 1 mm/s stillness limit (added in Phase 2: the Phase 1 loop model had no stillness condition).
    """

    def __init__(self, gain_per_s: float = 2.0, speed_cap_m_s: float = 0.010, slew_m_s2: float = 0.100, deadband_m: float = 0.0):
        self.deadband = float(deadband_m)
        self.gain = float(gain_per_s)
        self.cap = float(speed_cap_m_s)
        self.slew = float(slew_m_s2)
        self.v = np.zeros(2)

    def reset(self):
        self.v = np.zeros(2)

    def step(self, e_lat, dt: float) -> np.ndarray:
        e = np.asarray(e_lat, dtype=float)
        ne = float(np.linalg.norm(e))
        if self.deadband > 0.0:   # shrink the error by the dead band (continuous: no chatter at its edge); zero inside it
            e = e * (max(0.0, ne - self.deadband) / ne) if ne > 0.0 else e
        want = self.gain * e
        n = float(np.linalg.norm(want))
        if n > self.cap:
            want = want * (self.cap / n)
        return self._slew_to(want, dt)

    def ramp_down(self, dt: float) -> np.ndarray:
        return self._slew_to(np.zeros(2), dt)

    def _slew_to(self, want, dt: float) -> np.ndarray:
        dv = want - self.v
        n = float(np.linalg.norm(dv))
        lim = self.slew * dt
        if n > lim and n > 0.0:
            dv = dv * (lim / n)
        self.v = self.v + dv
        return self.v.copy()


@dataclass
class Correction:
    p_goal: np.ndarray          # commanded TCP position (planning frame)
    pitch: float                # commanded pitch (rad), = current pitch
    delta_tcp: np.ndarray       # applied move in the tcp frame (x, y, z)
    delta_base: np.ndarray      # same in the planning frame
    lateral_norm_m: float       # norm of the lateral error to the aim point (before the move)
    total_m: float              # norm of the applied move
    needs_move: bool
    within_limit: bool


def one_shot_correction(cut_xyz, tcp_pos, tcp_R, *, standoff_m: float = 0.030, aim_y: float = 0.0, lateral_only: bool = True,
                        max_total_m: float = 0.006, tol_m: float = 0.0012) -> Correction:
    """Mode A: the corrected pre-cut TCP position for a refined cut point (planning frame), pitch held.

    Ideal pre-cut TCP:  cut - standoff * a - aim_y * y_tcp   (a = tcp z axis, so the cut point ends up ``standoff`` ahead along the approach axis,
    ``aim_y`` off the TCP along the jaw gap, i.e. at the centre of the capture interval). With ``lateral_only`` the move keeps the axial component
    of the present pose (the stroke owns the approach direction; this mirrors the Servo mode). The orientation is not changed: the
    commanded pitch is the present one.
    """
    p = np.asarray(tcp_pos, dtype=float)
    R = np.asarray(tcp_R, dtype=float)
    cut = np.asarray(cut_xyz, dtype=float)
    ideal = cut - standoff_m * R[:, 2] - aim_y * R[:, 1]
    d = R.T @ (ideal - p)
    lat = float(np.hypot(d[0], d[1]))
    if lateral_only:
        d = np.array([d[0], d[1], 0.0])
    total = float(np.linalg.norm(d))
    return Correction(p_goal=p + R @ d, pitch=pitch_from_axis(R[:, 2]), delta_tcp=d, delta_base=R @ d, lateral_norm_m=lat,
                      total_m=total, needs_move=lat > tol_m, within_limit=total <= max_total_m + 1e-12)
