import numpy as np
import pytest

from greenhouse_perception.stalk_tracker import refit_known

D = np.array([0.3, -0.95, -0.05]) / np.linalg.norm([0.3, -0.95, -0.05])
U = np.cross(D, [0, 0, 1.0]) / np.linalg.norm(np.cross(D, [0, 0, 1.0]))
V = np.cross(D, U)


def stalk(rng, view, noise, n=700, r=0.0022):
    t, a = rng.uniform(0.012, 0.075, n), view + rng.uniform(-1.3, 1.3, n)          # the camera sees one side only
    return np.outer(t, D) + r * (np.outer(np.cos(a), U) + np.outer(np.sin(a), V)) + rng.normal(0, noise, (n, 3))


def error(f):
    return float(np.linalg.norm(f["p0"] + ((0.045 * D - f["p0"]) @ f["d"]) * f["d"] - 0.045 * D))


@pytest.mark.parametrize("deg", [0, 100, 200, 300])
def test_accurate_from_one_side_next_to_a_leaflet(deg):
    rng = np.random.default_rng(3)
    leaf = np.outer(rng.uniform(0.05, 0.075, 80), D) + np.outer(rng.uniform(0.003, 0.006, 80), U)
    f = refit_known(np.vstack([stalk(rng, np.radians(deg), 0.0002), leaf]), 0.001 * U, D + 0.03 * V, 0.0021)
    assert f is not None and error(f) < 0.0005 and f["rms"] < 0.00035


def test_refuses_a_stalk_buried_in_leaf_and_an_empty_view():
    rng = np.random.default_rng(4)
    leaf = np.outer(rng.uniform(0.012, 0.075, 600), D) + np.outer(rng.uniform(0.003, 0.006, 600), U) + np.outer(rng.uniform(-0.003, 0.003, 600), V)
    assert refit_known(np.vstack([stalk(rng, 2.0, 0.0002), leaf]), np.zeros(3), D, 0.0022) is None
    assert refit_known(np.zeros((0, 3)), np.zeros(3), D, 0.0022) is None
