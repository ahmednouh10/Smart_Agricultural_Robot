"""Petiole finder (step 6): finds the thin stalk next to a leaf blade, and finds nothing where there is none."""
import math

import numpy as np

from greenhouse_perception.petiole_finder import find_petioles, petiole_of_leaf, same_petiole, steady_stem

STEM = np.array([1.0, 0.5])
D = np.array([0.3, -0.95, -0.02]) / np.linalg.norm([0.3, -0.95, -0.02])
J = np.array([1.0, 0.5, 0.45])


def cyl(p0, d, r, length, n, seed):
    rng = np.random.default_rng(seed)
    a = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(d, a)
    t, th = rng.uniform(0, length, n), rng.uniform(-math.pi / 2, math.pi / 2, n)
    return np.asarray(p0) + np.outer(t, d) + r * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b)) + rng.normal(0, 1e-4, (n, 3))


def blade(n=4000):
    """a curved leaf surface hanging close to the stem, with ten times the points of the petiole"""
    rng = np.random.default_rng(5)
    u, v = rng.uniform(0, 0.07, n), rng.uniform(-0.03, 0.03, n)
    return np.array([1.0, 0.5, 0.40]) + np.column_stack([-0.6 * u + v, -0.8 * u, -0.02 + 4.0 * v ** 2 + 0.3 * u])


def stem_cloud():
    return cyl([1.0, 0.5, 0.3], np.array([0, 0, 1.0]), 0.0055, 0.3, 4000, 1)


def err(x):
    q = x["p0"] + 0.045 * x["d"] - J
    return float(np.linalg.norm(q - (q @ D) * D)), float(np.degrees(np.arccos(min(1.0, x["d"] @ D))))


def test_petiole_next_to_a_blade_with_more_points():
    P = np.vstack([stem_cloud(), cyl(J, D, 0.0025, 0.08, 400, 2), blade()])
    c = find_petioles(P, steady_stem(P, STEM, 0.45), (0.39, 0.51))
    assert c
    e, a = err(c[0])
    assert e < 0.001 and a < 2.0


def test_positive_control_blade_and_stem_without_petiole():
    P = np.vstack([stem_cloud(), blade()])
    assert find_petioles(P, steady_stem(P, STEM, 0.45), (0.39, 0.51)) == []


def test_empty_cloud():
    assert find_petioles(np.zeros((0, 3)), steady_stem(np.zeros((0, 3)), STEM, 0.45), (0.39, 0.51)) == []


def test_steady_stem_keeps_the_measured_position_when_the_fit_is_not_believable():
    s = steady_stem(stem_cloud(), STEM, 0.45)
    assert s["fitted"] and np.hypot(*(s["xy_at"](0.45) - STEM)) < 0.001
    s = steady_stem(blade(), STEM, 0.45)
    assert not s["fitted"] and np.allclose(s["xy_at"](0.45), STEM)


def test_leaf_is_linked_to_the_petiole_above_it():
    up, low = dict(p0=J, d=D), dict(p0=J - [0, 0, 0.13], d=D)
    hang = J + 0.15 * D - [0, 0, 0.04]
    assert petiole_of_leaf(hang, [low, up]) is up
    assert petiole_of_leaf(J - 0.15 * D, [up, low]) is None                      # behind the stem


def test_same_petiole_rejects_a_neighbour():
    other = np.array([-0.95, -0.3, 0.0]) / np.linalg.norm([0.95, 0.3])
    assert same_petiole(J, D, [dict(p0=J, d=other)]) is None
    x = dict(p0=J + 0.002, d=D)
    assert same_petiole(J, D, [dict(p0=J, d=other), x]) is x


def test_main_stem_of_a_thin_fit_is_still_found_and_a_stalk_is_not():
    """real_c14: the right stem was thrown away because it was measured 4.4 mm thick (limit 4.5), and the blade closed on it."""
    from greenhouse_perception.petiole_finder import tall_stem
    g = np.random.default_rng(0)
    n = 12000
    z, a = g.uniform(0.28, 0.72, n), g.uniform(-np.pi / 2, np.pi / 2, n)

    def stem(r, m=n):
        return np.c_[1.0 + r * np.sin(a[:m]), 0.5 - r * np.cos(a[:m]), z[:m]]
    s = tall_stem(stem(0.0042), (0.988, 0.5), 0.45)
    assert s is not None and np.hypot(*(np.asarray(s["xy_at"](0.45)) - [1.0, 0.5])) < 0.002
    assert tall_stem(stem(0.0025), (1.0, 0.5), 0.45) is None                                    # a leaf stalk is thinner
    assert tall_stem(stem(0.0050, 300), (1.0, 0.5), 0.45) is None                               # too few points: wrong stems looked like this
