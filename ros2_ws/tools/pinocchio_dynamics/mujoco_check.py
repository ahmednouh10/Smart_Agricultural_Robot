#!/usr/bin/env python3
"""Independent reference for RULES V1-V3: MuJoCo's own inverse dynamics, inertia matrix and arm-block forward dynamics
on the SAME MJCF file. Runs in the MuJoCo venv (MuJoCo 4.0.1), NOT with Pinocchio:

    env -u PYTHONPATH ~/venvs/mujoco4/bin/python mujoco_check.py <model.xml> <samples.npz> <out.npz>

samples.npz: Q, V, A (n x 4, arm joints in ARM order), TAU (n x 4, applied arm torques for the forward check).
Contacts, equality constraints, joint limits, friction loss, damping and springs are disabled, so MuJoCo computes the
same rigid-body quantities as Pinocchio's RNEA / CRBA / ABA. The base and every other joint stay at qpos0 with zero
velocity and acceleration (= the locked joints of the reduced Pinocchio model).
"""
import sys

import mujoco
import numpy as np

ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]


def main(model_path, samples, out):
    m = mujoco.MjModel.from_xml_path(model_path)
    D = mujoco.mjtDisableBit
    for b in (D.mjDSBL_CONTACT, D.mjDSBL_EQUALITY, D.mjDSBL_LIMIT, D.mjDSBL_FRICTIONLOSS, D.mjDSBL_DAMPER,
              D.mjDSBL_SPRING, D.mjDSBL_CONSTRAINT):
        m.opt.disableflags |= int(b)
    d = mujoco.MjData(m)
    qa = np.array([m.joint(n).qposadr[0] for n in ARM]); va = np.array([m.joint(n).dofadr[0] for n in ARM])
    s = np.load(samples)
    Q, V, A, TAU = s["Q"], s["V"], s["A"], s["TAU"]
    n = len(Q); tau = np.zeros((n, 4)); M = np.zeros((n, 4, 4)); qdd = np.zeros((n, 4)); full = np.zeros((m.nv, m.nv))
    for k in range(n):
        d.qpos[:] = m.qpos0; d.qvel[:] = 0.0; d.qacc[:] = 0.0
        d.qpos[qa] = Q[k]; d.qvel[va] = V[k]; d.qacc[va] = A[k]
        mujoco.mj_inverse(m, d)                                  # qfrc_inverse = M qacc + bias (passive and constraints off)
        tau[k] = d.qfrc_inverse[va]
        mujoco.mj_fullM(m, d, full)                              # MuJoCo 4 signature: (model, data, dst)
        Ma = full[np.ix_(va, va)]; M[k] = Ma
        bias = d.qfrc_bias[va]                                   # Coriolis/centrifugal + gravity at the arm dofs
        qdd[k] = np.linalg.solve(Ma, TAU[k] - bias)              # fixed-base forward dynamics of the arm block
    np.savez(out, tau=tau, M=M, qdd=qdd, mujoco_version=mujoco.__version__, disableflags=int(m.opt.disableflags))
    print(f"mujoco {mujoco.__version__}: {n} samples -> {out}")


if __name__ == "__main__":
    main(*sys.argv[1:4])
