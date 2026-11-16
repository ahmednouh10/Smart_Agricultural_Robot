#!/usr/bin/env python3
"""Cross-check, step 2 (Pinocchio environment): the same quantities with Pinocchio, compared with KDL.
Model: the full URDF, reduced to the 4 arm joints (every other joint locked at 0, the blades closed), fixed base.
Inverse dynamics: pinocchio.rnea. Tool force: tau = J(q)^T F with the TCP frame Jacobian (LOCAL_WORLD_ALIGNED).
Sign: arm_model.py returns the joint effort the force F (applied by the environment ON the tool) produces, +J^T F; the motor
must supply the opposite to hold. Sizing uses |tau|, so the sign does not matter there."""
import json, os, sys
import numpy as np
import pinocchio as pin

d = sys.argv[1]
full = pin.buildModelFromUrdf(os.path.join(d, "robot.urdf"))
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
lock = [full.getJointId(n) for n in full.names[1:] if n not in ARM]
model = pin.buildReducedModel(full, lock, pin.neutral(full)); data = model.createData()
idx = [model.joints[model.getJointId(n)].idx_q for n in ARM]          # map our joint order -> Pinocchio q order
tcp = model.getFrameId("tcp")
S = json.load(open(os.path.join(d, "kdl_samples.json")))
err_dyn, err_F, scale_dyn, scale_F = [], [], [], []
for s in S:
    q = np.zeros(model.nq); v = np.zeros(model.nv); a = np.zeros(model.nv)
    for k, i in enumerate(idx): q[i] = s["q"][k]; v[i] = s["qd"][k]; a[i] = s["qdd"][k]
    model.gravity.linear = np.array(s["g"])
    tau = pin.rnea(model, data, q, v, a); tau = np.array([tau[i] for i in idx])
    pin.forwardKinematics(model, data, q); pin.updateFramePlacements(model, data)
    J = pin.computeFrameJacobian(model, data, q, tcp, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:3, :]
    tF = J.T @ np.array(s["F"]); tF = np.array([tF[i] for i in idx])
    err_dyn.append(np.abs(tau - np.array(s["tau_dyn"]))); scale_dyn.append(np.abs(np.array(s["tau_dyn"])))
    err_F.append(np.abs(tF - np.array(s["tau_F"]))); scale_F.append(np.abs(np.array(s["tau_F"])))
err_dyn, err_F = np.array(err_dyn), np.array(err_F)
names = ["lift [N]", "shoulder [N m]", "elbow [N m]", "pitch [N m]"]
res = dict(pinocchio=pin.__version__, samples=len(S),
           dynamics=dict(max_abs_err=err_dyn.max(0).tolist(), max_value=np.array(scale_dyn).max(0).tolist()),
           tool_force=dict(max_abs_err=err_F.max(0).tolist(), max_value=np.array(scale_F).max(0).tolist()))
json.dump(res, open(os.path.join(d, "crosscheck_result.json"), "w"), indent=1)
print(f"Pinocchio {pin.__version__}, {len(S)} random samples (pose, speed, acceleration, gravity level/slope, tool force)")
print(f"{'joint':16s} {'inverse dynamics: max |KDL - Pinocchio|':>42s} {'(largest value)':>16s} {'tool force J^T F: max diff':>28s} {'(largest)':>10s}")
for k, n in enumerate(names):
    print(f"{n:16s} {err_dyn.max(0)[k]:42.2e} {np.array(scale_dyn).max(0)[k]:16.4f} {err_F.max(0)[k]:28.2e} {np.array(scale_F).max(0)[k]:10.4f}")
