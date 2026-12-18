"""Follow a leaf back to the stem on made-up plants (no real data): bent stalk, side branch inside the first 2 cm, a hole in the depth, a leaf blade in the way."""
import numpy as np
import pytest
from greenhouse_perception.leaf_follow import StemGraph


def tube(c, r, rng, n=40):
    c = np.asarray(c, float); t = np.gradient(c, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; a = np.cross(t, [0.3, 0.2, 0.9]); a /= np.linalg.norm(a, axis=1)[:, None]; b = np.cross(t, a)
    f = rng.uniform(0, 2 * np.pi, (len(c), n)); return (c[:, None] + r * (np.cos(f)[..., None] * a[:, None] + np.sin(f)[..., None] * b[:, None])).reshape(-1, 3)


def plant(hole=False, blade=False):
    rng = np.random.default_rng(1); z = np.linspace(0.3, 0.7, 250); stem = tube(np.c_[0 * z + 1.0, 0 * z + 0.46, z], 0.0065, rng); s = np.linspace(0, 0.14, 120)
    stalk = np.c_[1.0 + 0.25 * s, 0.46 - s, 0.50 + 0.9 * s - 5.5 * s ** 2]; P = [stem, tube(stalk[(s < 0.05) | (s > 0.058)] if hole else stalk, 0.002, rng)]      # arches up and over
    k = stalk[18]; q = np.linspace(0, 0.06, 50); P.append(tube(np.c_[k[0] + q, k[1] - 0.3 * q, k[2] + 0.1 * q], 0.0012, rng))                                  # first side branch at 2 cm
    if blade:
        u, v = np.meshgrid(np.linspace(-0.04, 0.04, 80), np.linspace(-0.06, 0.06, 120)); P.append(np.c_[1.02 + u.ravel(), 0.40 + v.ravel(), 0.585 + 0 * u.ravel()])   # a leaf above, touching nothing near the joint
    P = np.vstack(P); return P + rng.normal(0, 2e-4, P.shape), stalk


@pytest.mark.parametrize("hole,blade", [(False, False), (True, False), (False, True)])
def test_joint_and_direction_of_a_bent_stalk(hole, blade):
    P, stalk = plant(hole, blade); g = StemGraph(P, (1.003, 0.457), 0.5); f, why = g.follow(stalk[-1])
    assert f is not None, why
    assert np.linalg.norm(f["junction"] - stalk[0]) < 0.010
    true = stalk[18] - stalk[0]; assert f["dir"] @ (true / np.linalg.norm(true)) > np.cos(np.radians(20))


def test_refuses_without_a_way():
    P, stalk = plant(); g = StemGraph(P, (1.0, 0.46), 0.5)
    assert g.follow(stalk[-1] + [0, 0, 0.06])[0] is None                                  # no depth at the leaflet
    s = np.hypot(P[:, 0] - 1.0, P[:, 1] - 0.46); far = P[(s < 0.008) | (s > 0.06)]         # 5 cm of stalk missing: no guess
    assert StemGraph(far, (1.0, 0.46), 0.5).follow(stalk[-1])[0] is None
    assert StemGraph(np.zeros((0, 3)), (1.0, 0.46), 0.5).follow(stalk[-1])[0] is None
