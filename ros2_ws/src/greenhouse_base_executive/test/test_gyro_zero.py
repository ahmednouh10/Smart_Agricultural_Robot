import math
import random

from greenhouse_base_executive.drive_logic import along
from greenhouse_base_executive.gyro_zero_logic import GyroZero, ZeroParams


def feed(z, t0, dur, rate, speed, noise=0.0, rng=None):
    out, t = [], t0
    while t < t0 + dur:
        z.wheel(t, speed); out.append(z.gyro(t, rate + (rng.gauss(0, noise) if rng else 0.0))); t += 0.01
    return out, t


def test_silent_until_the_bias_is_known_then_zero_at_rest():
    z = GyroZero(); out, t = feed(z, 0.0, 5.0, 0.0175, 0.0)
    assert out[100] is None and out[-1] == 0.0 and abs(z.bias - 0.0175) < 1e-9


def test_turn_rate_is_kept_while_moving():
    rng = random.Random(1); z = GyroZero(); _, t = feed(z, 0.0, 20.0, 0.0175, 0.0, 0.001, rng); out, t = feed(z, t, 5.0, 0.0175 + 0.2, 0.2, 0.001, rng)
    assert abs(sum(out) / len(out) - 0.2) < 2e-4


def test_bias_is_not_learned_while_moving():
    z = GyroZero(); _, t = feed(z, 0.0, 5.0, 0.01, 0.0); _, t = feed(z, t, 10.0, 0.05, 0.2)
    assert abs(z.bias - 0.01) < 1e-9


def test_heading_stays_in_a_long_park_with_a_walking_bias():
    rng = random.Random(2); z = GyroZero(); b, t, yaw = 0.0175, 0.0, 0.0
    for _ in range(12000):                                                    # 120 s parked
        b += rng.gauss(0, 3.5e-5 * 0.1); z.wheel(t, 0.0); yaw += (z.gyro(t, b + rng.gauss(0, 1e-3)) or 0.0) * 0.01; t += 0.01
    assert yaw == 0.0 and abs(z.bias - b) < 3e-4


def test_no_bias_from_a_silent_wheel_speed_or_a_real_turn():
    z = GyroZero(); z.wheel(0.0, 0.0)
    assert all(z.gyro(0.3 + 0.01 * k, 0.01) is None for k in range(500))       # wheel speed stopped arriving: standing is not assumed
    z = GyroZero(ZeroParams()); feed(z, 0.0, 5.0, 0.5, 0.0)
    assert z.bias is None                                                     # 29 deg/s "at rest" is no bias


def test_along_ignores_sideways_drift():
    a = math.radians(30); p0 = (1.0, 2.0, a); p = (1.0 + 1.8 * math.cos(a) - 0.05 * math.sin(a), 2.0 + 1.8 * math.sin(a) + 0.05 * math.cos(a), a + 0.1)
    assert abs(along(p0, p) - 1.8) < 1e-12
