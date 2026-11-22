#!/usr/bin/env python3
"""V1 (RULES.md): MuJoCo's own kinematics vs tools/arm_ik.py forward kinematics, offline, MuJoCo 4.0.1.

  ~/venvs/mujoco4/bin/python tools/mujoco_arm/v1_fk_identity.py

The `tcp` site of the generated arm model (the model the ROS runs used, sim_results/mujoco_arm/logs/model_a1.xml) is
read in the base_link body frame for 2000 random arm joint vectors within the limits and compared with
ArmIK(urdf).fk(q), the FK the analysis uses on the measured joint positions. Pass: position <= 1e-9 m, pitch <= 1e-9 rad.
Writes sim_results/mujoco_arm/raw/v1_fk_identity.json."""
import json, math, os, sys
import numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
sys.path.insert(0, TOOLS)
from arm_ik import ArmIK, ARM

OUT = os.path.join(WS, "sim_results", "mujoco_arm")
xml = os.path.join(OUT, "logs", "model_a1.xml")
urdf = os.path.join(os.path.expanduser("~"), ".ros", "greenhouse_mujoco_arm", "robot_arm.urdf")
m = mujoco.MjModel.from_xml_path(xml); d = mujoco.MjData(m)
ik = ArmIK(urdf); rng = np.random.default_rng(7)
adr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ARM]
bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link"); sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")
ep, eth = [], []
for _ in range(2000):
    q = ik.limits[:, 0] + (ik.limits[:, 1] - ik.limits[:, 0]) * rng.random(4)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    # random base pose too (FK must be relative to base_link)
    d.qpos[0:3] = rng.normal(0, 0.5, 3); qq = rng.normal(size=4); d.qpos[3:7] = qq / np.linalg.norm(qq)
    for a, v in zip(adr, q): d.qpos[a] = v
    mujoco.mj_kinematics(m, d)
    Rb = d.xmat[bid].reshape(3, 3); p_mj = Rb.T @ (d.site_xpos[sid] - d.xpos[bid]); R_mj = Rb.T @ d.site_xmat[sid].reshape(3, 3)
    p_ik, R_ik = ik.fk(q)
    pitch = lambda R: math.atan2(-R[2, 2], math.hypot(R[0, 2], R[1, 2]))      # approach = tool z axis
    ep.append(float(np.linalg.norm(p_mj - p_ik))); eth.append(abs(pitch(R_mj) - pitch(R_ik)))
res = dict(n=2000, mujoco=mujoco.__version__, model=xml, urdf=urdf, pos_err_max_m=max(ep), pitch_err_max_rad=max(eth),
           PASS=bool(max(ep) <= 1e-9 and max(eth) <= 1e-9))
json.dump(res, open(os.path.join(OUT, "raw", "v1_fk_identity.json"), "w"), indent=1); print(res)
