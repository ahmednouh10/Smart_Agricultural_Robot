"""Leaflet grouping, stem / rachis fit and cut point on synthetic points with a known answer, rule Q1, reachability rejection."""
import math

import numpy as np
import pytest

from greenhouse_perception.estimator_core import (CUT_DIST, choose_stem, cut_point, estimate_leaf, find_stems, fit_rachis, group_leaflets,
                                                  leaf_decision, stem_axis)

STEM = np.array([0.60, 0.25]); AZ = math.radians(200.0); D = np.array([math.cos(AZ), math.sin(AZ)])     # leaf runs from the stem towards -x (aisle side)
Z0, B, C2 = 0.55, 0.15, -1.2                                                                          # rachis z(s) = Z0 + B s + C2 s^2


def z_of(s): return Z0 + B * s + C2 * s * s


def leaflet_bases(s_list):
    return np.array([[STEM[0] + s * D[0], STEM[1] + s * D[1], z_of(s)] for s in s_list])


def exact_cut(dist=CUT_DIST):
    """Independent numeric answer: arc length along z(s) from s = 0 (on the stem axis) until `dist`."""
    s = np.linspace(0, 0.2, 200001); dz = B + 2 * C2 * s; ds = s[1] - s[0]
    L = np.concatenate([[0], np.cumsum(np.sqrt(1 + dz[:-1] ** 2) * ds)]); k = int(np.searchsorted(L, dist))
    return np.array([STEM[0] + s[k] * D[0], STEM[1] + s[k] * D[1], z_of(s[k])])


def stem_cloud(camera_xy, n=400, r=0.005, rng=np.random.default_rng(1)):
    """Visible front half of a vertical cylinder (radius r) along the stem axis, z 0.35 .. 0.75."""
    toward = (camera_xy - STEM); toward /= np.linalg.norm(toward); phi = rng.uniform(-math.pi / 2, math.pi / 2, n)
    nx = toward * np.cos(phi)[:, None] + np.array([-toward[1], toward[0]]) * np.sin(phi)[:, None]
    return np.column_stack([STEM + r * nx, rng.uniform(0.35, 0.75, n)])


def leaf_blob(rng=np.random.default_rng(2)):
    """Scattered leaf-surface points around the rachis (must not look like a stem)."""
    s = rng.uniform(0.07, 0.2, 500); lat = rng.uniform(-0.05, 0.05, 500); nrm = np.array([-D[1], D[0]])
    return np.column_stack([STEM[0] + s * D[0] + lat * nrm[0], STEM[1] + s * D[1] + lat * nrm[1], z_of(s) + rng.uniform(-0.02, 0.02, 500)])


# ---------------------------------------------------------------------------------------------------------- grouping
def test_group_leaflets_links_and_splits():
    a = leaflet_bases([0.076, 0.114, 0.152]); b = a + np.array([0.0, 0.5, 0.0])                     # a second leaf 50 cm away
    pts = np.vstack([a, b, [[2.0, 2.0, 0.4]]])
    g = group_leaflets(pts, 0.06)
    assert sorted(map(sorted, g)) == [[0, 1, 2], [3, 4, 5], [6]]
    assert len(group_leaflets(pts, 0.02)) == 7                                                        # no links under 2 cm
    assert group_leaflets(np.zeros((0, 3))) == []


# ---------------------------------------------------------------------------------------------------------- rachis / stem / cut point
@pytest.mark.parametrize("s_list", [[0.076, 0.114, 0.152, 0.19], [0.114, 0.152, 0.19]])
def test_rachis_fit_and_cut_point_known_answer(s_list):
    pts = leaflet_bases(s_list); fit = fit_rachis(pts, STEM)
    assert np.allclose(fit["d"], D, atol=1e-9) and (fit["resid"] < 1e-9 or len(s_list) < 4)
    cut, t, junction = cut_point(fit)
    # 4 points -> quadratic: exact; 3 points -> line: extrapolation error stays small (curvature C2 s^2 over <= 0.1 m: ~9 mm here, a real limit of 3-leaflet leaves)
    tol = 1e-3 if len(s_list) >= 4 else 1.2e-2
    assert np.linalg.norm(cut - exact_cut()) < tol, (cut, exact_cut())
    assert np.allclose(junction[:2], STEM) and abs(junction[2] - Z0) < (1e-6 if len(s_list) >= 4 else 3e-2)
    assert abs(np.linalg.norm(t) - 1) < 1e-9 and t[:2] @ D > 0                                         # points away from the stem


def test_two_leaflets_make_a_line():
    pts = leaflet_bases([0.114, 0.152]); fit = fit_rachis(pts, STEM)
    assert fit["deg"] == 1 and np.allclose(fit["d"], D)
    assert fit_rachis(pts[:1], STEM) is None


def test_stem_found_by_vertical_ransac_and_axis_correction():
    cam = np.array([0.1, 0.20]); cloud = np.vstack([stem_cloud(cam), leaf_blob()])
    stems = find_stems(cloud)
    assert len(stems) >= 1
    st = stems[0]; assert np.linalg.norm(st["xy"] - STEM) < 0.01 and st["z_hi"] - st["z_lo"] > 0.3
    axis = stem_axis(st["xy"], cam)
    assert np.linalg.norm(axis - STEM) < 0.0015                                                        # front-arc mean moved back by 2/pi r


def test_choose_stem_rejects_stem_on_the_wrong_side_or_off_the_line():
    pts = leaflet_bases([0.076, 0.114, 0.152, 0.19]); cam = np.array([0.1, 0.20])
    good = dict(xy=STEM + 0.0, n=300, z_lo=0.35, z_hi=0.75)
    behind = dict(xy=STEM + 0.45 * D, n=300, z_lo=0.35, z_hi=0.75)                                     # beyond the leaf tip: > 20 cm
    sideways = dict(xy=STEM + np.array([-D[1], D[0]]) * 0.08, n=300, z_lo=0.35, z_hi=0.75)           # 8 cm off the rachis line
    assert choose_stem(pts, [behind, sideways], cam) is None
    assert choose_stem(pts, [behind, sideways, good], cam) is not None


def test_estimate_leaf_end_to_end_synthetic():
    cam = np.array([0.1, 0.20]); pts = leaflet_bases([0.076, 0.114, 0.152, 0.19])
    stems = find_stems(np.vstack([stem_cloud(cam), leaf_blob()]))
    est = estimate_leaf(pts, ["Late Blight", "Late Blight", "Healthy", "Septoria Leaf Spot"], [0.6, 0.5, 0.7, 0.4], stems, cam)
    assert est.not_healthy and est.n_detected == 4 and est.n_diseased == 3
    assert np.linalg.norm(est.cut - exact_cut()) < 0.004, (est.cut, exact_cut())
    assert 0 < est.confidence <= 1 and est.reason == ""


# ---------------------------------------------------------------------------------------------------------- Q1 decision rule
@pytest.mark.parametrize("names,scores,expect", [
    (["Late Blight", "Late Blight", "Healthy"], [0.6, 0.5, 0.9], True),                 # 3 detected, 2 diseased > half
    (["Late Blight", "Healthy", "Late Blight", "Healthy"], [0.6] * 4, False),            # exactly half is NOT more than half
    (["Late Blight"], [0.9], False),                                                     # one leaflet: not enough evidence
    (["Late Blight", "Late Blight"], [0.9, 0.2], False),                                 # the 0.2 leaflet is below conf 0.25 -> 1 detected
    (["Powdery Mildew", "Healthy", "Septoria Leaf Spot"], [0.3, 0.3, 0.3], True),
    (["Healthy", "Healthy", "Late Blight"], [0.9, 0.9, 0.9], False),
    ([], [], False)])
def test_q1_decision_rule(names, scores, expect):
    assert leaf_decision(names, scores)[0] is expect


def test_q1_counts():
    nh, n, nd = leaf_decision(["Late Blight", "Late Blight", "Healthy", "Early Blight"], [0.9, 0.3, 0.9, 0.1])
    assert (nh, n, nd) == (True, 3, 2)


# ---------------------------------------------------------------------------------------------------------- reachability
class FakeReach:
    def __init__(self, ok): self.ok = ok; self.asked = []
    def reachable(self, p): self.asked.append(p); return self.ok


def test_unreachable_cut_point_is_flagged():
    cam = np.array([0.1, 0.20]); pts = leaflet_bases([0.076, 0.114, 0.152, 0.19]); stems = find_stems(np.vstack([stem_cloud(cam), leaf_blob()]))
    names, scores = ["Late Blight"] * 4, [0.6] * 4
    far = FakeReach(False); est = estimate_leaf(pts, names, scores, stems, cam, reach=far)
    assert est.cut is not None and est.reachable is False and "unreachable" in est.reason and len(far.asked) == 1
    ok = estimate_leaf(pts, names, scores, stems, cam, reach=FakeReach(True)); assert ok.reachable is True


def test_real_arm_ik_rejects_far_point_and_accepts_forward_kinematics_point():
    pytest.importorskip("scipy")
    from greenhouse_perception.reach import ArmReach
    try: r = ArmReach()
    except Exception as e: pytest.skip(f"arm IK / URDF not available (source the workspace): {e}")
    p, _ = r.ik.fk(np.array([0.2, 0.3, 1.0, r.pitch])); assert r.reachable(p)                           # a pose the arm reaches by construction
    assert not r.reachable(np.array([1.2, 0.0, 0.3])) and not r.reachable(np.array([0.3, 0.0, 2.0]))
    assert not r.reachable(np.array([0.0, 1.1, 0.4]))                                                   # the far plant line (|y| = 1.1 m)
