#!/usr/bin/env python3
"""Second-order estimate of each arm joint's PD loop at the T1 step poses (explains the T1 overshoot; supports a gain
PROPOSAL only, nothing is applied). Joint inertia = diagonal of MuJoCo's mass matrix at the pose; gains from
controllers_effort.yaml; damping c = d + URDF joint damping; zeta = c / (2 sqrt(p I)); predicted overshoot of a
second-order system exp(-pi zeta / sqrt(1 - zeta^2)) (integral term and saturation ignored).

  ~/venvs/mujoco4/bin/python tools/mujoco_arm/loop_damping.py     -> sim_results/mujoco_arm/raw/loop_damping.json"""
import json, math, os
import numpy as np, mujoco, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE)); OUT = os.path.join(WS, "sim_results", "mujoco_arm")
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
POSE = {"lift_joint": (0.20, 0, 0, 0), "shoulder_joint": (0.20, 0, 0.2, 0), "elbow_joint": (0.20, 0, 0, 0), "wrist_pitch_joint": (0.20, 0, 0.5, 0)}
gains = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_bringup", "config", "controllers_effort.yaml")))["arm_controller"]["ros__parameters"]["gains"]
m = mujoco.MjModel.from_xml_path(os.path.join(OUT, "logs", "model_steps.xml")); d = mujoco.MjData(m); res = {}
jid = {j: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in ARM}
for j in ARM:
    mujoco.mj_resetDataKeyframe(m, d, 0)
    for jj, v in zip(ARM, POSE[j]): d.qpos[m.jnt_qposadr[jid[jj]]] = v
    mujoco.mj_forward(m, d); M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, d, M)
    I = float(M[m.jnt_dofadr[jid[j]], m.jnt_dofadr[jid[j]]]); p, dd = gains[j]["p"], gains[j]["d"]; c = dd + float(m.dof_damping[m.jnt_dofadr[jid[j]]])
    z = c / (2 * math.sqrt(p * I)); wn = math.sqrt(p / I)
    os_pred = 100 * math.exp(-math.pi * z / math.sqrt(1 - z * z)) if z < 1 else 0.0
    res[j] = dict(pose=POSE[j], inertia=I, p=p, d=dd, joint_damping=c - dd, wn_rad_s=wn, f_n_hz=wn / (2 * math.pi), zeta=z,
                  overshoot_pred_pct=os_pred, d_for_zeta_0p7=1.4 * math.sqrt(p * I) - (c - dd), d_for_zeta_1=2 * math.sqrt(p * I) - (c - dd))
json.dump(res, open(os.path.join(OUT, "raw", "loop_damping.json"), "w"), indent=1)
for j, r in res.items(): print(j, {k: round(v, 4) if isinstance(v, float) else v for k, v in r.items()})
