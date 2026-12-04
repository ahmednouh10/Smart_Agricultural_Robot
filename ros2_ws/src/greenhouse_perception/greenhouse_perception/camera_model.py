"""Pinhole model of the simulated Intel RealSense D405 colour camera (pure numpy, no ROS).

Conventions (REP-103 optical frame): x right, y down, z forward. Pixel coordinates are array indices: the centre of the first
pixel is (0, 0), so the principal point of a W x H image is ((W - 1) / 2, (H - 1) / 2). MuJoCo's camera looks along -z with y
up; the MJCF camera `d405_color` is the optical frame turned 180 deg about x (generate_mjcf.py), so both agree.
"""
import math
from dataclasses import dataclass

import numpy as np

D405_SIZE = (640, 360)            # width, height of the simulated colour stream (amendment A1: 640 x 360, the model resizes to 640 anyway; same 87 x 58 deg FOV)
D405_FOVY_DEG = 58.0              # vertical field of view (87 x 58 deg)
DEPTH_RANGE_M = (0.07, 0.50)      # valid depth of the D405 (outside -> 0 in the 16UC1 image)


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_fovy(cls, width=D405_SIZE[0], height=D405_SIZE[1], fovy_deg=D405_FOVY_DEG):
        f = (height / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)       # square pixels
        return cls(int(width), int(height), f, f, (width - 1) / 2.0, (height - 1) / 2.0)

    @classmethod
    def from_camera_info(cls, msg):
        k = msg.k
        return cls(int(msg.width), int(msg.height), float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    @property
    def matrix(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    def project(self, p_cam):
        """Points (..., 3) in the optical frame -> (u, v, z). z <= 0 (behind the camera) gives nan pixels."""
        p = np.asarray(p_cam, float); z = p[..., 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.where(z > 0, self.fx * p[..., 0] / z + self.cx, np.nan)
            v = np.where(z > 0, self.fy * p[..., 1] / z + self.cy, np.nan)
        return u, v, z

    def unproject(self, u, v, z):
        """Pixels (u, v) with depth z [m] along the optical axis -> points (..., 3) in the optical frame."""
        u, v, z = np.broadcast_arrays(np.asarray(u, float), np.asarray(v, float), np.asarray(z, float))
        return np.stack([(u - self.cx) * z / self.fx, (v - self.cy) * z / self.fy, z], -1)

    def fills_image(self, u, v, margin=0):
        return (u >= margin) & (u <= self.width - 1 - margin) & (v >= margin) & (v <= self.height - 1 - margin)


def depth_to_mm16(depth_m, valid=DEPTH_RANGE_M):
    """float depth [m] (z along the optical axis) -> uint16 millimetres; outside the valid range or non-finite -> 0."""
    d = np.asarray(depth_m, float)
    ok = np.isfinite(d) & (d >= valid[0]) & (d <= valid[1])
    return np.where(ok, np.rint(d * 1000.0), 0).astype(np.uint16)


def depth_from_mm16(img):
    """uint16 mm image -> float metres, 0 = invalid -> nan."""
    d = np.asarray(img, float) / 1000.0
    d[d <= 0] = np.nan
    return d


def transform_points(T, p):
    """T: 4x4 homogeneous, p: (..., 3)."""
    p = np.asarray(p, float)
    return p @ T[:3, :3].T + T[:3, 3]


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    """Rotation matrix -> (x, y, z, w)."""
    t = float(np.trace(R))
    if t > 0:
        s = 2 * math.sqrt(t + 1); return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    if i == 0:
        s = 2 * math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]); return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if i == 1:
        s = 2 * math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]); return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = 2 * math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]); return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


def homogeneous(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t; return T
