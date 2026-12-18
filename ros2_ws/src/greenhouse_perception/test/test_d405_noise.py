"""RULES a5_camera_real S7: the depth noise does what the model says, and nothing when it is switched off."""
import numpy as np
import pytest

from greenhouse_perception.d405_noise import BASELINE_M, D405Noise

F = 325.0; S = (360, 640)


@pytest.mark.parametrize("z", [0.15, 0.25, 0.40])
def test_noise_level_on_a_flat_wall(z):
    n = D405Noise(1, F, scale_sd=0, patch_share=0, edge_share=0); d = np.stack([n.depth(np.full(S, z)) for _ in range(5)])
    assert (d > 0).all() and d.std() == pytest.approx(z ** 2 * 0.08 / (F * BASELINE_M), rel=0.2) and abs(d.mean() - z) < 0.1 * d.std()


def test_everything_off_changes_nothing():
    z = np.random.default_rng(0).uniform(0.2, 0.21, S).astype(np.float32); n = D405Noise(1, F, disp_px=0, scale_sd=0, patch_share=0, edge_share=0, colour=False)
    out = n.depth(z); m = out > 0; assert np.allclose(out[m], z[m]) and m.mean() > 0.5; im = np.full((*S, 3), 90, np.uint8); assert (n.colour(im) == im).all()
    flat = np.full(S, 0.3, np.float32); assert np.allclose(n.depth(flat), flat)


def test_strip_beside_a_near_object_is_hidden():
    """A 2 cm wide bar at 0.2 m before a wall at 0.4 m: the strip on ONE side is hidden, its width is the disparity difference."""
    z = np.full(S, 0.4, np.float32); z[:, 300:330] = 0.2; n = D405Noise(1, F, disp_px=0, scale_sd=0, patch_share=0, edge_share=0); h = n.hidden_from_second_eye(z)
    want = F * BASELINE_M * (1 / 0.2 - 1 / 0.4); assert h[:, :300].sum(1).mean() == pytest.approx(want, abs=1.0) and not h[:, 300:].any()


def test_holes_share_and_scale():
    n = D405Noise(3, F, disp_px=0, edge_share=0, patch_share=0.05); d = np.stack([n.depth(np.full(S, 0.3)) for _ in range(12)]); m = d > 0
    assert 0.02 < 1 - m.mean() < 0.09 and np.allclose(d[m], 0.3 * n.scale, rtol=1e-5) and 0 < abs(n.scale - 1) <= 0.01


def test_same_seed_same_images():
    z = np.full(S, 0.3, np.float32); im = np.full((*S, 3), 120, np.uint8); a, b, c = D405Noise(5, F), D405Noise(5, F), D405Noise(6, F)
    assert (a.depth(z) == b.depth(z)).all() and (a.colour(im) == b.colour(im)).all() and not (c.depth(z) == D405Noise(5, F).depth(z)).all()


def test_measured_profile_grows_slower_than_z_squared():
    n = D405Noise(1, F, disp_px=0.045, disp_exp=-0.6); assert n.sigma(0.23) / n.sigma(0.115) == pytest.approx(2 ** 1.4, rel=1e-9)


def test_far_fade_keeps_the_given_share():
    z = np.full(S, 1.5, np.float32); n = D405Noise(2, F, disp_px=0, scale_sd=0, patch_share=0, edge_share=0, far=(0.3, 1.0, 0.1)); v = np.mean([(n.depth(z) > 0).mean() for _ in range(6)])
    assert 0.05 < v < 0.17 and (D405Noise(2, F, disp_px=0, scale_sd=0, patch_share=0, edge_share=0, far=(0.3, 1.0, 0.1)).depth(np.full(S, 0.2, np.float32)) > 0).all()


def test_thin_near_object_does_not_hide_everything_beside_it():
    """Real D405 (field recordings 2026-12-17): only what the near object really covers in the second picture has no depth; the strip between keeps depth, a bit less often."""
    z = np.full(S, 0.4, np.float32); z[:, 300:306] = 0.08; n = D405Noise(1, F, disp_px=0, scale_sd=0, patch_share=0, edge_share=0)      # a 6 pixel thin tip close to the lens
    h, o = n.hidden_from_second_eye(z)[50], n.swapped_order(z)[50]; shift = int(round(F * 0.018 * (1 / 0.08 - 1 / 0.4)))
    assert 4 <= h.sum() <= 9 and abs(int(np.flatnonzero(h).mean()) - (303 - shift)) <= 3 and o.sum() >= shift - 15 and not (h & o).any()
    d = n.depth(z); strip = d[:, 303 - shift + 8:296]; assert 0.5 < (strip > 0).mean() < 0.75
