"""Option B: cylinder fits on synthetic stem / petiole clouds with noise, coarse and refined cut point vs the known answer, rule Q4, close-up geometry."""
import math

import numpy as np
import pytest

from greenhouse_perception.detector_core import Detection
from greenhouse_perception.camera_model import Intrinsics
from greenhouse_perception.optionb_core import (box_depth, closeup_candidates, cut_from_axes, fit_circle, fit_cylinder, fit_petiole, fit_stem, leaf_candidates)

STEM = np.array([0.60, 0.25]); R_STEM = 0.0055; R_PET = 0.0025
AZ = math.radians(260.0); H = np.array([math.cos(AZ), math.sin(AZ)]); RISE = math.radians(8.0); Z_NODE = 0.50      # petiole starts on the stem axis at the node
D_PET = np.array([math.cos(RISE) * H[0], math.cos(RISE) * H[1], math.sin(RISE)])
CAM = np.array([0.45, -0.10, 0.62])


def cylinder_points(p0, d, r, t0, t1, cam, n=3000, rng=None, noise=0.0002):
    """Visible (camera-facing) surface points of a cylinder."""
    rng = rng or np.random.default_rng(3); d = d / np.linalg.norm(d); u = np.cross(d, [0, 0, 1.0]); u = u / np.linalg.norm(u) if np.linalg.norm(u) > 1e-6 else np.array([1.0, 0, 0]); v = np.cross(d, u)
    t = rng.uniform(t0, t1, n); a = rng.uniform(0, 2 * math.pi, n); nrm = np.cos(a)[:, None] * u + np.sin(a)[:, None] * v; P = p0 + t[:, None] * d + r * nrm
    vis = ((cam - P) * nrm).sum(1) > 0
    return P[vis] + rng.normal(0, noise, (vis.sum(), 3))


def scene(noise=0.0002):
    stem = cylinder_points(np.array([*STEM, 0.3]), np.array([0, 0, 1.0]), R_STEM, 0, 0.45, CAM, 5000, noise=noise)
    pet = cylinder_points(np.array([*STEM, Z_NODE]), D_PET, R_PET, 0.0, 0.075, CAM, 2500, noise=noise)
    rng = np.random.default_rng(5); s = rng.uniform(0.075, 0.2, 3000); lat = rng.uniform(-0.05, 0.05, 3000)                          # leaf blade beyond the first leaflets
    leaf = np.c_[STEM[0] + s * H[0] - lat * H[1], STEM[1] + s * H[1] + lat * H[0], Z_NODE + math.tan(RISE) * s - 1.2 * s * s]
    bg = np.c_[rng.uniform(0.3, 0.9, 3000), rng.uniform(0.4, 0.5, 3000), rng.uniform(0.3, 0.8, 3000)]
    return np.vstack([stem, pet, leaf, bg]), STEM, Z_NODE


def true_cut(dist=0.06): return np.array([*STEM, Z_NODE]) + dist * D_PET


def test_circle_fit_half_arc():
    a = np.linspace(-math.pi / 2, math.pi / 2, 200); xy = np.array([0.1, 0.2]) + 0.005 * np.c_[np.cos(a), np.sin(a)]
    c, r = fit_circle(xy, 0.005); assert np.allclose(c, [0.1, 0.2], atol=2e-4) and abs(r - 0.005) < 2e-4


def test_stem_cylinder_found_with_noise():
    cloud, stem, z = scene(); st = fit_stem(cloud, STEM + [0.01, -0.005], (Z_NODE - 0.08, Z_NODE + 0.08))
    assert st is not None and st["diameter_ok"]
    assert np.linalg.norm(st["xy_at"](Z_NODE) - STEM) < 0.8e-3 and abs(st["r"] - R_STEM) < 0.8e-3


def test_petiole_cylinder_axis_and_cut_point_known_answer():
    cloud, stem, z = scene(); st = fit_stem(cloud, STEM, (Z_NODE - 0.08, Z_NODE + 0.08))
    pet = fit_petiole(cloud, st, np.array([*(STEM + 0.12 * H), Z_NODE - 0.02]), z_hint=Z_NODE)
    assert pet is not None and pet["diameter_ok"]
    ang = math.degrees(math.acos(np.clip(pet["d"] @ D_PET, -1, 1))); assert ang < 3.0, ang
    cut, J, d = cut_from_axes(st, pet)
    assert np.linalg.norm(cut - true_cut()) < 2.0e-3, (cut, true_cut())


def test_petiole_not_found_without_one():
    cloud, stem, z = scene(); st = fit_stem(cloud, STEM, (Z_NODE - 0.08, Z_NODE + 0.08))
    rng = np.random.default_rng(1); bare = np.vstack([cloud[:0], cylinder_points(np.array([*STEM, 0.3]), np.array([0, 0, 1.0]), R_STEM, 0, 0.45, CAM, 5000)])
    assert fit_petiole(bare, st, np.array([*(STEM + 0.12 * H), Z_NODE]), z_hint=Z_NODE) is None


def test_closeup_refit_improves_with_dense_depth():
    """Close-up = dense, low-noise points near the junction: the refined cut point is within the 2.39 mm jaw capture region."""
    rng = np.random.default_rng(11); cam = np.array([*(STEM + 0.12 * H + 0.12 * np.array([-H[1], H[0]])), Z_NODE + 0.06])
    cloud = np.vstack([cylinder_points(np.array([*STEM, 0.3]), np.array([0, 0, 1.0]), R_STEM, 0.1, 0.3, cam, 8000, rng, 0.0001),
                       cylinder_points(np.array([*STEM, Z_NODE]), D_PET, R_PET, 0.0, 0.09, cam, 6000, rng, 0.0001)])
    st = fit_stem(cloud, STEM, (Z_NODE - 0.06, Z_NODE + 0.06)); pet = fit_petiole(cloud, st, np.array([*(STEM + 0.1 * H), Z_NODE]), z_hint=Z_NODE)
    cut, _, _ = cut_from_axes(st, pet); assert np.linalg.norm(cut - true_cut()) < 2.39e-3, np.linalg.norm(cut - true_cut())


# ---------------------------------------------------------------------------------------------------------- rule Q4
def _det(cls, score, box=(100, 100, 200, 200)): return Detection(0, cls, score, box, (150.0, 190.0))


def _cands(dets, z=0.3):
    intr = Intrinsics.from_fovy(640, 360, 58.0); depth = np.full((360, 640), z); return leaf_candidates(dets, depth, intr, np.eye(4))


@pytest.mark.parametrize("dets,expect", [
    ([_det("Late Blight", 0.6)], True),                                              # one whole-leaf detection is enough (Q4)
    ([_det("Healthy", 0.9)], False),
    ([_det("Late Blight", 0.5), _det("Healthy", 0.4)], True),                        # score-weighted majority: 0.5 > 0.4
    ([_det("Late Blight", 0.4), _det("Healthy", 0.7)], False),
    ([_det("Late Blight", 0.2)], False)])                                            # below conf 0.25: not even a candidate
def test_q4_rule(dets, expect):
    c = _cands(dets); assert (len(c) == 1 and c[0]["not_healthy"]) is expect


def test_candidates_grouped_by_3d_proximity():
    far = (500, 100, 600, 200); c = _cands([_det("Late Blight", 0.6), _det("Early Blight", 0.5, (110, 105, 210, 205)), _det("Late Blight", 0.7, far)])
    assert sorted(len(x["idx"]) for x in c) == [1, 2]


def test_box_depth_ignores_background():
    d = np.full((360, 640), 0.9); d[100:200, 100:200] = 0.25; d[140:160, 140:160] = 0.9
    assert box_depth(d, (100, 100, 200, 200)) == pytest.approx(0.25, abs=0.01)


# ---------------------------------------------------------------------------------------------------------- close-up geometry
def test_closeup_candidates_perpendicular_and_distance():
    cut = true_cut(); got = list(closeup_candidates(cut, D_PET))
    assert len(got) == 3 * 6 * 2
    for c in got:
        assert abs(np.linalg.norm(c["pos"] - cut) - c["standoff"]) < 1e-9 and 0.10 <= c["standoff"] <= 0.15
        assert abs(np.linalg.norm(c["view_dir"]) - 1) < 1e-9 and c["view_dir"][2] < 0                          # looks down onto the petiole
        assert c["perp_deg"] >= 25 and (c["offset_deg"] not in (90, -90) or c["perp_deg"] >= 45)                # roughly perpendicular for the 90 deg offsets
