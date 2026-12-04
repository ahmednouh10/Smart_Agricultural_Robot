"""Leaflet-base finder (3 synthetic photos with known base + the committed library) and the photo leaflet mesh."""
import json
import math
import os

import numpy as np
import pytest

import leaf_photo_lib as lpl
import tomato_aisle as ta

LIB = os.path.join(os.path.dirname(lpl.__file__), "..", "meshes", "leaf_photos")


def synthetic_leaf(base, tip, half_width, stalk_len=24, size=256, stalk_w=7):
    """Ovate blade between base and tip (ellipse-like, widest at 1/3 from the base) with a thin stalk below the base, on black."""
    yy, xx = np.mgrid[0:size, 0:size].astype(float); b = np.array(base, float); t = np.array(tip, float)
    u = (t - b) / np.linalg.norm(t - b); L = np.linalg.norm(t - b); v = np.array([-u[1], u[0]])
    a = ((xx - b[0]) * u[0] + (yy - b[1]) * u[1]) / L; w = ((xx - b[0]) * v[0] + (yy - b[1]) * v[1])
    half = half_width * np.sin(np.pi * np.clip(a, 0, 1) ** 0.8) ** 0.9
    blade = (a >= 0) & (a <= 1) & (np.abs(w) <= half)
    stalk = (a < 0) & (a > -stalk_len / L) & (np.abs(w) <= stalk_w / 2)
    img = np.zeros((size, size, 3), np.uint8); img[blade | stalk] = (60, 140, 50)
    return img


@pytest.mark.parametrize("base,tip", [((128, 205), (140, 40)), ((90, 200), (180, 50)), ((170, 210), (70, 60))])
def test_base_finder_on_three_synthetic_photos(base, tip):
    pytest.importorskip("scipy")
    a = lpl.analyze(synthetic_leaf(base, tip, 55))
    assert a["method"] == "stalk"
    assert np.hypot(*(a["base"] - np.array(base))) < 8.0, (a["base"], base)
    assert np.hypot(*(a["tip"] - np.array(tip))) < 10.0, (a["tip"], tip)
    om = lpl.outline_mask(a); assert om.shape == (128, 128) and om.sum() > 1500


def test_library_files_bases_lie_on_the_outline_and_tips_are_far():
    j = json.load(open(os.path.join(LIB, "leaf_lib.json"))); assert len(j["photos"]) == 44
    assert {p["cls"] for p in j["photos"]} == {"Early_blight", "Late_blight", "Septoria_leaf_spot", "healthy"}
    for p in j["photos"][::5]:                                                     # 10 photos
        m = lpl.unpack_mask(p["mask"]); ys, xs = np.nonzero(m); b = np.array(p["base"]) * 128; t = np.array(p["tip"]) * 128
        assert m.sum() > 1200
        assert np.min(np.hypot(xs - b[0], ys - b[1])) < 6                          # base within 6 cells (3 % of the image) of the outline
        assert np.hypot(*(t - b)) > 0.4 * 128                                      # tip far from the base
        assert os.path.exists(os.path.join(LIB, p["texture"]))


def test_photo_leaflet_mesh_geometry():
    lib = ta.PhotoLibrary(LIB); name = lib.by_class["healthy"][0]; p = np.array([0.1, 0.0, 0.3])
    spec = dict(p=p, phi=0.2, side=1, length=0.06, beta=math.radians(60), droop=math.radians(20), cup=0.1, curl=0.1, twist=0.0)
    m = ta.photo_leaflet(lib, name, 48, spec, 0.8, 1.0); V = np.array(m.v); N = np.array(m.n); nv = len(V) // 2
    assert len(m.t) == len(m.v) and len(m.f) % 2 == 0 and max(max(f) for f in m.f) < len(V)
    # the base point of the photo (a = 0, b = 0) sits on the rachis attachment point: some vertex within one cell of p
    assert np.min(np.linalg.norm(V[:nv] - p, axis=1)) < 0.06 / 48 * 3
    # extent along the leaflet is its length: farthest vertex from p ~ 0.06 (+- the blade width at the tip)
    far = np.max(np.linalg.norm(V[:nv] - p, axis=1)); assert 0.045 < far < 0.08
    # front normals point to the leaf's upper side (nn), the back copy has the opposite normals
    t3 = np.array([math.cos(0.2), 0, math.sin(0.2)]); n_ = np.array([-math.sin(0.2), 0, math.cos(0.2)])
    assert np.mean(N[:nv] @ n_) > 0.5 and np.allclose(N[nv:], -N[:nv])


def test_outline_grids_any_size():
    lib = ta.PhotoLibrary(LIB); name = lib.by_class["Late_blight"][2]
    for g in (12, 24, 48, 64):
        A, B, UV, F = lib.outline(name, g); assert F.max() < len(A) and UV.min() >= 0 and UV.max() <= 1 and len(F) > g
    assert len(lib.outline(name, 64)[3]) > len(lib.outline(name, 24)[3])
