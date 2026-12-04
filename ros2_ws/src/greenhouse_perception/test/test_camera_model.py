"""P1 logic: projection / intrinsics against a known point, depth of a known plane (tiny MJCF, Mesa EGL), validity range."""
import math

import mujoco
import numpy as np
import pytest

from greenhouse_perception.camera_model import (D405_FOVY_DEG, D405_SIZE, Intrinsics, R_to_quat, depth_from_mm16, depth_to_mm16, quat_to_R)
from greenhouse_perception.mirror import MirrorModel


def Rz(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


# optical frame of a camera looking along world +x, then turned by 0.2 rad about z and pitched 0.3 rad down (about its own x) (x right, y down, z forward)
R_BASE = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])                  # optical axes expressed in world for a camera looking along +x
R_OPT = Rz(0.2) @ R_BASE @ np.array([[1, 0, 0], [0, math.cos(0.3), math.sin(0.3)], [0, -math.sin(0.3), math.cos(0.3)]])
T_OPT = np.array([0.05, -0.02, 0.10])


def mj_quat(R_opt):
    x, y, z, w = R_to_quat(R_opt @ np.diag([1.0, -1.0, -1.0])); return f"{w} {x} {y} {z}"      # MuJoCo camera = optical turned 180 deg about x


XML = f"""<mujoco><visual><global offwidth="640" offheight="360"/><headlight ambient="1 1 1" diffuse="0 0 0" specular="0 0 0"/></visual>
<worldbody>
  <geom name="plane" type="box" pos="0.401 0 0" size="0.001 2 2" rgba="0.2 0.8 0.2 1"/>
  <geom name="ball" type="sphere" size="0.006" pos="0.30 0.07 0.02" rgba="1 0 0 1"/>
  <camera name="d405_color" pos="{' '.join(map(str, T_OPT))}" quat="{mj_quat(R_OPT)}" fovy="{D405_FOVY_DEG}"/>
</worldbody></mujoco>"""


@pytest.fixture(scope="module")
def mirror():
    m = MirrorModel(model=mujoco.MjModel.from_xml_string(XML)); yield m; m.close()


def test_intrinsics_from_fovy():
    i = Intrinsics.from_fovy()
    assert (i.width, i.height) == D405_SIZE
    assert i.fy == pytest.approx(180 / math.tan(math.radians(29)))
    assert (i.cx, i.cy) == (319.5, 179.5)
    # the top / bottom image rows are exactly +- fovy/2 off the axis
    assert math.degrees(math.atan2(i.cy + 0.5, i.fy)) == pytest.approx(29.0, abs=1e-9)


def test_project_unproject_roundtrip():
    i = Intrinsics.from_fovy(); p = np.array([[0.03, -0.02, 0.30], [-0.1, 0.05, 0.45]])
    u, v, z = i.project(p); assert np.allclose(i.unproject(u, v, z), p)
    assert np.isnan(i.project(np.array([0.0, 0.0, -1.0]))[0])


def test_quat_roundtrip():
    R = Rz(0.7) @ R_BASE
    x, y, z, w = R_to_quat(R); assert np.allclose(quat_to_R(x, y, z, w), R)


def test_known_point_projects_within_2px_of_camera_info(mirror):
    """P1 logic: a known world point (sphere centre) seen in the render lies where camera_info + the camera pose predict."""
    mirror.update(); rgb, _ = mirror.render(); intr = Intrinsics.from_fovy(*mirror.size)
    R, t = mirror.camera_pose(); assert np.allclose(R, R_OPT, atol=1e-6) and np.allclose(t, T_OPT)
    u, v, z = intr.project((np.array([0.30, 0.07, 0.02]) - t) @ R)
    m = (rgb[..., 0].astype(int) - rgb[..., 1].astype(int)) > 100
    assert m.sum() > 20
    vv, uu = np.nonzero(m); cu, cv = uu.mean(), vv.mean()
    assert math.hypot(cu - u, cv - v) <= 2.0, (cu, cv, u, v)
    assert math.hypot(cu - u, cv - v) <= 1.0                                  # in fact sub-pixel


def test_depth_of_known_plane_within_1mm(mirror):
    """P1 logic: the rendered depth (metres along the optical axis) of the plane x = 0.40 (front face of the box) equals the analytic value within 1 mm."""
    mirror.update(); _, depth = mirror.render(); intr = Intrinsics.from_fovy(*mirror.size); R, t = mirror.camera_pose()
    errs = []
    for u in range(40, 600, 40):
        for v in range(30, 330, 35):
            ray = R @ np.array([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, 1.0])
            if ray[0] <= 1e-6: continue
            z = (0.40 - t[0]) / ray[0]                                          # plane x = const, ray parameter = depth along the optical axis
            if 0.07 <= z <= 0.5: errs.append(abs(depth[v, u] - z))
    assert len(errs) > 50 and max(errs) < 1e-3, max(errs)


def test_depth_valid_range_and_units():
    d = np.array([[0.05, 0.07, 0.2504, 0.50, 0.51, np.inf, np.nan]])
    m = depth_to_mm16(d)
    assert m.dtype == np.uint16 and m.tolist() == [[0, 70, 250, 500, 0, 0, 0]]
    f = depth_from_mm16(m); assert np.isnan(f[0, 0]) and f[0, 2] == pytest.approx(0.25)


def test_probe_marker_and_segmentation_and_split_render(mirror):
    """P1 evidence method: a magenta probe sphere drawn at a known point appears at the predicted pixel (< 1 px); depth and segmentation are separate passes."""
    intr = Intrinsics.from_fovy(*mirror.size); R, t = mirror.camera_pose(); p = np.array([0.30, -0.06, 0.02])
    rgb = mirror.render_color(markers=[(p, 0.004)])
    u, v, _ = intr.project((p - t) @ R)
    m = ((rgb[..., 0].astype(int) - rgb[..., 1]) > 100) & ((rgb[..., 2].astype(int) - rgb[..., 1]) > 100); vv, uu = np.nonzero(m)
    k = np.hypot(uu - u, vv - v) < 12; vv, uu = vv[k], uu[k]                     # the red ball of the scene is elsewhere
    assert k.sum() >= 3 and math.hypot(uu.mean() - u, vv.mean() - v) < 1.0
    seg = mirror.render_seg(); assert seg.shape == (360, 640) and set(np.unique(seg)) <= {-1, 0, 1}
    d = mirror.render_depth(); assert d.shape == (360, 640) and np.isfinite(d).all()
