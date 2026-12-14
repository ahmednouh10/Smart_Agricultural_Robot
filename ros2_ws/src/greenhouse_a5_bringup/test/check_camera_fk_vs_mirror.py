#!/usr/bin/env python3
"""Offline check (not a unit test: needs the yolo venv's MuJoCo and a run's model): the camera pose from the URDF only
(cam_gateway_core.make_camera_fk) equals the D405 camera the simulator renders (MirrorModel.camera_pose), for random arm poses.
  ~/venvs/yolo/bin/python test/check_camera_fk_vs_mirror.py <run_dir>"""
import os
import sys

import numpy as np

run = sys.argv[1]
from greenhouse_a5_bringup.cam_gateway_core import make_camera_fk  # noqa: E402
from greenhouse_perception.mirror import ARM_JOINTS, MirrorModel  # noqa: E402

urdf = open(os.path.join(run, "model", "robot_mission.urdf")).read()
kin, fk = make_camera_fk(urdf)
mir = MirrorModel(os.path.join(run, "model", "robot_mission.xml"), "d405_color")
mir.set_base_pose(0.0, 0.0, 0.0)
rng = np.random.default_rng(1)
dp, da = [], []
for _ in range(20):
    q = np.array([rng.uniform(*kin.limits[k]) for k in range(4)])
    mir.set_joints(ARM_JOINTS, q)
    mir.update()
    Rm, tm = mir.camera_pose()
    p, R = fk.pose(q)
    p, R = p[0], R[0]
    # fk.pose is in base_link; the mirror puts base_link at its base free-joint position (2 mm above the URDF's nominal 0.2231 m)
    p_world = p + mir.data.qpos[:3]
    dp.append(np.linalg.norm(p_world - tm))
    da.append(np.degrees(np.arccos(np.clip((np.trace(R.T @ Rm) - 1) / 2, -1, 1))))
print(f"camera position error: max {1e3 * max(dp):.3f} mm   orientation error: max {max(da):.4f} deg   (20 random poses)")
sys.exit(0 if max(dp) < 1e-3 and max(da) < 0.1 else 1)
