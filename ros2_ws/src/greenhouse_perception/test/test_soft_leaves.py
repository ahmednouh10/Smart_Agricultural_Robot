"""RULES a5_camera_real amendment 1: spring sizes follow the beam, and the camera model moves a soft leaf by joint name."""
import math

import numpy as np
import pytest

import tomato_aisle_real as tr


def test_springs_match_a_cantilever():
    """Uniform round stalk: force at 0.9 L moves that point by F x^3 / (3 E I), shared by the two hinges."""
    a = tr.RealAisle.__new__(tr.RealAisle); a.soft = dict(split=0.45, E_MPa=100.0); L, r = 0.2, 0.0025; s = np.linspace(0, L, 81)
    k = a._springs(dict(s=s, L=L, r=np.full(81, r), flat=1.0)); x = 0.9 * L; EI = 100e6 * math.pi / 4 * r ** 4
    assert x ** 2 / k[0][1] + (x - 0.45 * L) ** 2 / k[1][1] == pytest.approx(x ** 3 / (3 * EI), rel=0.02) and k[0] == k[0][::-1] and k[0][0] > k[1][0] > 0


def test_flat_stalk_bends_easier_up_and_down():
    a = tr.RealAisle.__new__(tr.RealAisle); a.soft = dict(split=0.45, E_MPa=100.0); s = np.linspace(0, 0.2, 81); (up, side), _ = a._springs(dict(s=s, L=0.2, r=np.full(81, 0.0025), flat=0.8))
    assert up / side == pytest.approx(0.64, rel=1e-6)


def test_plate_covers_a_leaflet():
    g = np.array([[x, y, 0.0] for x in np.linspace(0, 0.06, 9) for y in np.linspace(-0.02, 0.02, 7)]); c, R, h = tr.plate(list(g), np.zeros(3))
    assert np.allclose(c, [0.03, 0, 0], atol=1e-9) and h[:2] == pytest.approx([0.027, 0.018]) and abs(abs(R[0, 0]) - 1) < 1e-9 and np.linalg.det(R) == pytest.approx(1)


def test_camera_model_moves_a_leaf_by_joint_name():
    mujoco = pytest.importorskip("mujoco"); from greenhouse_perception.mirror import MirrorModel
    m = mujoco.MjModel.from_xml_string('<mujoco><worldbody><body name="soft_000"><joint name="soft_000_yaw" type="hinge" axis="0 0 1"/><geom size="0.01" pos="0.1 0 0"/></body></worldbody></mujoco>')
    v = MirrorModel.__new__(MirrorModel); v.model, v.data = m, mujoco.MjData(m); v._jadr = {"soft_000_yaw": 0}; v.set_joints(["unknown", "soft_000_yaw"], [9.0, math.pi / 2]); mujoco.mj_kinematics(m, v.data)
    assert np.allclose(v.data.geom_xpos[0], [0, 0.1, 0], atol=1e-9)
