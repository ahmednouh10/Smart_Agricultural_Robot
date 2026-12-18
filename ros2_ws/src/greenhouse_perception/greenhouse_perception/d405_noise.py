"""Imperfections of a real stereo camera (Intel RealSense D405) added to the perfect simulated images. Pure functions, no ROS.

Depth (all numbers ASSUMED until recordings of the real camera replace them):
- noise: disparity error of `disp_px` pixels, smooth over a few pixels -> sigma_z = z^2 * disp_px / (f * B), grows with the square of the distance;
- scale: one constant error of the whole camera (calibration), drawn once per seed;
- holes: what the second eye cannot see (strip beside every near object), steep surfaces, overexposed spots and random patches where matching fails;
- edges: a near object grows by about a pixel, and some pixels lie between near and far ("flying pixels").
Colour: exposure and white balance per seed with a slow drift, light fall-off to the corners, slight blur, shot noise."""
import math

import cv2
import numpy as np

BASELINE_M = 0.018
SWAPPED_LOSS = 0.38            # extra share without depth where the order of near and far swaps between the two pictures: 1 - mean(0.492 / 0.757, 0.496 / 0.834)
# fitted to the student's D405 recordings of 2026-12-17 (real_results/d405_field_2026-12-17, RULES a5_camera_real amendment 3): noise of smooth surfaces
# at 0.085-0.21 m within 7 % (fit recording) and 9 % (check recording); random holes and far-depth fade chosen so that the share of pixels without depth matches
FIELD_2026_12_17 = dict(disp_px=0.045, disp_exp=-0.6, patch_share=0.08, far=(0.3, 1.0, 0.1))


class D405Noise:
    def __init__(self, seed, f_px, disp_px=0.08, scale_sd=0.005, patch_share=0.02, edge_share=0.5, colour=True, disp_exp=0.0, z_ref=0.115, far=None, edge_hole=0.0):
        self.disp_exp, self.z_ref, self.far, self.edge_hole = disp_exp, z_ref, far, edge_hole; self.rng = np.random.default_rng([int(seed), 405]); self.f, self.disp_px, self.patch, self.edge, self.col = float(f_px), disp_px, patch_share, edge_share, colour
        self.scale = 1.0 + float(np.clip(self.rng.normal(0, scale_sd), -2 * scale_sd, 2 * scale_sd)) if scale_sd > 0 else 1.0
        self.gain, self.wb = float(self.rng.uniform(0.8, 1.2)), self.rng.uniform(0.94, 1.06, 3); self.n = 0

    def sigma(self, z):
        z = np.asarray(z, float); return z ** 2 * self.disp_px * (z / self.z_ref) ** self.disp_exp / (self.f * BASELINE_M)

    def _field(self, shape, s):
        """Gaussian random field, standard deviation 1, smooth over about s pixels."""
        g = cv2.GaussianBlur(self.rng.standard_normal(shape, np.float32), (0, 0), s); return g / max(float(g.std()), 1e-9)

    def hidden_from_second_eye(self, z):
        """True where the second imager (baseline to the right) does not see the point: a nearer surface lies in front of it in the second picture."""
        z = np.maximum(np.asarray(z, float), 1e-3); h, w = z.shape; d = self.f * BASELINE_M / z; xr = np.arange(w)[None, :] - d; buf = np.zeros((h, w + 1)); r = np.broadcast_to(np.arange(h)[:, None], z.shape)
        for k in (np.floor(xr).astype(int), np.ceil(xr).astype(int)):
            m = (k >= 0) & (k < w); np.maximum.at(buf, (r[m], k[m]), d[m])
        return (xr >= 0) & (buf[r, np.clip(np.rint(xr).astype(int), 0, w)] > d + 2.0)

    def swapped_order(self, z):
        """True where a nearer surface further right appears LEFT of the point in the second picture without covering it. Both eyes see the point, but the real camera measures it
        less often: field recordings 2026-12-17, share with depth 0.49 / 0.50 here, 0.76 / 0.83 where nothing is near (tools/real_d405/second_eye_check.py)."""
        z = np.maximum(np.asarray(z, float), 1e-3); x = np.arange(z.shape[1])[None, :] - self.f * BASELINE_M / z; near = np.minimum.accumulate(x[:, ::-1], axis=1)[:, ::-1]
        out = np.zeros(z.shape, bool); out[:, :-1] = near[:, 1:] <= x[:, :-1] - 0.5; return out & ~self.hidden_from_second_eye(z)

    def depth(self, z, rgb=None):
        """Depth image in metres (0 = no value) from a perfect one."""
        z = np.asarray(z, np.float32); k = np.ones((3, 3), np.uint8); lo, hi = cv2.erode(z, k), cv2.dilate(z, k); out = z.copy()
        bad = self.hidden_from_second_eye(z) | (self.swapped_order(z) & (self._field(z.shape, 3.0) > math.sqrt(2) * _erfinv(1 - 2 * SWAPPED_LOSS))); jump = hi - lo > 0.01 + 0.03 * z
        if self.edge > 0:
            u = self._field(z.shape, 1.2); grow = jump & (u > 0.0); out[grow] = lo[grow]
            fly = jump & (np.abs(u + 1.0) < 0.35 * self.edge); w = self.rng.random(z.shape, np.float32); out[fly] = (lo + w * (hi - lo))[fly]; bad &= ~grow
        if self.edge_hole > 0:                                     # matching fails at leaf edges: no value in a band around depth steps (measured on the real camera)
            band = cv2.dilate(jump.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool); bad |= band & (self._field(z.shape, 1.5) > math.sqrt(2) * _erfinv(1 - 2 * self.edge_hole))
        if self.disp_px > 0: out = self.f * BASELINE_M / np.maximum(self.f * BASELINE_M / np.maximum(out, 1e-3) + self.disp_px * (np.maximum(out, 1e-3) / self.z_ref) ** self.disp_exp * self._field(z.shape, 1.3), 1e-3)
        steep = (np.abs(cv2.Sobel(z, cv2.CV_32F, 1, 0, ksize=3)) / 8 > 0.012 * np.maximum(z, 0.05) / 0.25) & ~jump
        if self.patch > 0:
            bad |= steep; bad |= self._field(z.shape, 5.0) > math.sqrt(2) * _erfinv(1 - 2 * self.patch)
            if rgb is not None: bad |= cv2.erode((rgb.min(2) > 246).astype(np.uint8), k).astype(bool)
        if self.far is not None:                                   # the real camera rarely measures far: valid share fades from far[0] m to far[2] at far[1] m (blobs)
            a, b, keep = self.far; f = np.clip((z - a) / (b - a), 0, 1); bad |= self._field(z.shape, 6.0) > math.sqrt(2) * _erfinv_np(1 - 2 * np.clip(f * (1 - keep), 1e-6, 1 - 1e-6))
        out = out * self.scale; out[bad] = 0.0; return out

    def colour(self, rgb):
        if not self.col: return rgb
        self.n += 1; h, w = rgb.shape[:2]; g = self.gain * (1 + 0.05 * math.sin(0.07 * self.n))
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32); r2 = ((xx / w - 0.5) ** 2 + (yy / h - 0.5) ** 2) * 2
        im = rgb.astype(np.float32) * (self.wb * g).astype(np.float32) * (1 - 0.22 * r2)[..., None]; im = 255 * (1 - np.exp(-im / 255 * 1.25)) / (1 - math.exp(-1.25))
        im = cv2.GaussianBlur(im, (0, 0), 0.6); im += self.rng.standard_normal(im.shape, np.float32) * np.sqrt(2.0 + 0.10 * np.maximum(im, 0))
        return np.clip(im, 0, 255).astype(np.uint8)


def _erfinv(y):
    a = 0.147; l = math.log(1 - y * y); t = 2 / (math.pi * a) + l / 2; return math.copysign(math.sqrt(math.sqrt(t * t - l / a) - t), y)


def _erfinv_np(y):
    a = 0.147; l = np.log(1 - y * y); t = 2 / (np.pi * a) + l / 2; return np.sign(y) * np.sqrt(np.sqrt(t * t - l / a) - t)
