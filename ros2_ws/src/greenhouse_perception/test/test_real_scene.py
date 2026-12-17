"""RULES a5_camera_real S1-S3 on the generator level: opt-in scene, reproducible, every target reachable, touchable piece close to the bent stalk."""
import numpy as np
import pytest

import tomato_aisle_real as tr


def test_stalk_curve_hits_the_cut_point_and_bends():
    for k in range(40):
        rng = np.random.default_rng(k); rise, bend = rng.uniform(-0.07, 0.3), np.radians(rng.uniform(8, 48)); s, P, sc = tr.stalk_curve(rng, 0.21, rise, 0.06, bend, np.radians(rng.uniform(-22, 22)), 1.0)
        c = np.array([np.interp(sc, s, P[:, i]) for i in range(3)]); assert np.allclose(c, 0.06 * np.array([np.cos(rise), 0, np.sin(rise)]), atol=3e-4)
        assert np.linalg.norm(np.diff(P, axis=0), axis=1).sum() == pytest.approx(0.21, rel=0.01) and tr.bend_deg(s, P) > 0.4 * np.degrees(bend)


def test_stalk_curve_without_bend_is_straight():
    class Quiet:
        uniform = staticmethod(lambda a, b: 0.0 if a == 0 else (a if a > 0.02 and b < 0.2 else 0.0))
    s, P, _ = tr.stalk_curve(Quiet(), 0.10, 0.1, 0.05, 0.0, 0.0, 0.0); d = P[-1] / np.linalg.norm(P[-1]); assert np.linalg.norm(P - np.outer(P @ d, d), axis=1).max() < 1e-9


def test_tube_normals_point_outwards():
    P = np.c_[np.linspace(0, 0.1, 20), np.zeros(20), 0.01 * np.sin(np.linspace(0, 2, 20))]; m = tr.tube(P, np.full(20, 0.003), 12, 0.8, 0.2); V, N = np.array(m.v), np.array(m.n)
    c = np.array([P[np.argmin(np.linalg.norm(P - v, axis=1))] for v in V]); assert np.mean(np.einsum("ij,ij->i", V - c, N) > 0) > 0.97
