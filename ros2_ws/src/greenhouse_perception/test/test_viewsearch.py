"""A4.1/A4.2: vectorised camera FK vs the MJCF, batched view solver, voxel visibility, obstacle field."""
import math

import numpy as np
import pytest

from greenhouse_perception.viewsearch import ArmCameraFK, ObstacleField, VoxelOccupancy, solve_views, visibility

MJCF = "/tmp/p2/a4/robot.xml"


@pytest.fixture(scope="module")
def stack():
    import os
    if not os.path.exists(MJCF): pytest.skip("generated world not available")
    from greenhouse_perception.mirror import MirrorModel
    from greenhouse_perception.reach import ArmReach
    try: ik = ArmReach().ik
    except Exception as e: pytest.skip(f"arm IK not available: {e}")
    mir = MirrorModel(MJCF); fk = ArmCameraFK.from_mirror(ik, mir); yield ik, mir, fk; mir.close()


def test_fk_matches_the_mjcf_camera(stack):
    ik, mir, fk = stack; rng = np.random.default_rng(0)
    for _ in range(6):
        q = np.array([rng.uniform(0, 0.42), rng.uniform(-1.4, 1.4), rng.uniform(-2.2, 2.2), rng.uniform(-1.4, 1.4)])
        mir.set_base_pose(0, 0, 0); mir.set_joints(("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"), q); mir.update(); R, t = mir.camera_pose()
        pos, Rf = fk.pose(q); assert np.allclose(pos[0] + np.array([0, 0, mir._qpos_home[2]]), t, atol=1e-4) and np.allclose(Rf[0], R, atol=1e-4)


def test_solver_puts_the_target_on_the_optical_axis(stack):
    ik, mir, fk = stack; p0, R0 = fk.pose(np.array([0.2, 0.5, 0.8, 0.5])); target = p0[0] + 0.18 * R0[0][:, 2]
    r = solve_views(fk, target, np.radians([-60, 0, 30, 60, 90]), [0.10, 0.18], np.radians(np.arange(0, 360, 45)), seeds=24, iters=40)
    assert len(r["q"]) > 5
    assert np.allclose(r["pos"] + r["standoff"][:, None] * r["zaxis"], target, atol=2e-3) and np.all(r["q"][:, 0] >= -1e-9) and np.all(r["q"][:, 0] <= 0.42 + 1e-9)
    assert len(set(np.round(np.degrees(r["pitch"]))) ) >= 2                                               # more than one wrist pitch is feasible for the target


def test_voxel_visibility_blocked_by_an_occluder():
    line = np.array([[0.0, 0.0, z] for z in np.linspace(0.03, 0.06, 7)]); cam = np.array([0.0, -0.15, 0.045])
    free = VoxelOccupancy(np.zeros((0, 3))); assert visibility(cam, line, free) == 1.0
    wall = np.array([[x, -0.06, z] for x in np.linspace(-0.01, 0.01, 9) for z in np.linspace(0.02, 0.07, 14)])
    assert visibility(cam, line, VoxelOccupancy(wall)) == 0.0
    assert visibility(cam, line, VoxelOccupancy(wall), ignore_line=None) == 0.0
    # points on the petiole line itself do not occlude when ignore_line is given
    on = np.array([[0.0, 0.0, z] for z in np.linspace(0.02, 0.07, 30)]); assert visibility(cam, line, VoxelOccupancy(on), ignore_line=(np.array([0, 0, 0.03]), np.array([0, 0, 1.0]))) == 1.0


def test_obstacle_field_rigid_and_soft_clearance():
    rp = np.array([[0.0, 0.0, z] for z in np.linspace(0, 0.5, 200)]); of = ObstacleField(rp, np.full(200, 0.005), np.array([[0.2, 0.0, 0.2]]), rigid_margin=0.003, soft_margin=0.002)
    far = np.array([[0.1, 0.0, 0.25]]); assert of.check(far)[0]
    near = np.array([[0.007, 0.0, 0.25]]); ok, rg, sg = of.check(near); assert not ok and abs(rg - 0.002) < 5e-4
    leaf = np.array([[0.2005, 0.0, 0.2]]); assert not of.check(leaf)[0] and of.check(leaf, ignore=(np.array([0.2, 0.0, 0.2]), 0.05))[0]


def test_seeded_solver_is_diverse_in_pitch_and_azimuth(stack):
    from greenhouse_perception.viewsearch import solve_views_seeded
    ik, mir, fk = stack; p0, R0 = fk.pose(np.array([0.2, 0.5, 0.8, 0.5])); target = p0[0] + 0.18 * R0[0][:, 2]
    r = solve_views_seeded(fk, target, n_samples=40000, max_seeds=1500)
    assert len(r["q"]) > 30 and np.allclose(r["pos"] + r["standoff"][:, None] * r["zaxis"], target, atol=2e-3)
    az = np.degrees(np.arctan2(r["zaxis"][:, 1], r["zaxis"][:, 0])); assert np.ptp(np.degrees(r["pitch"])) > 60 and np.ptp(az) > 20
