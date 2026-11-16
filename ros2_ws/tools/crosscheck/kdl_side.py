#!/usr/bin/env python3
# Usage: python3 tools/crosscheck/kdl_side.py <dir>  (ROS sourced), then pinocchio_side.py <dir> with Pinocchio on PYTHONPATH.
# Pinocchio: sudo apt install ros-humble-pinocchio, or pip install --target <dir> pin (then PYTHONPATH=<dir>:<dir>/cmeel.prefix/lib/python3.10/site-packages and LD_LIBRARY_PATH=<dir>/cmeel.prefix/lib).
"""Cross-check, step 1 (ROS environment): export the URDF and the KDL (arm_model.py) torques for random samples."""
import json, math, os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import arm_model as A

out = sys.argv[1]; os.makedirs(out, exist_ok=True)
desc = subprocess.run(["ros2", "pkg", "prefix", "greenhouse_robot_description"], capture_output=True, text=True).stdout.strip()
urdf = subprocess.run(["xacro", os.path.join(desc, "share", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"), "sim_mode:=mock"],
                      capture_output=True, text=True, check=True).stdout
open(os.path.join(out, "robot.urdf"), "w").write(urdf)
rng = np.random.default_rng(1)
lo = np.array([A.LIMITS[j][0] for j in ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")])
hi = np.array([A.LIMITS[j][1] for j in ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")])
gv = A.gravity_vectors(); gsel = {"level": gv["level"], "slope0": gv["slope 5° dir 0°"], "slope90": gv["slope 5° dir 90°"]}
samples = []
for k in range(200):
    q = lo + rng.random(4) * (hi - lo); qd = rng.uniform(-1, 1, 4) * [0.04, 1.5, 1.5, 2.0]; qdd = rng.uniform(-1, 1, 4) * [0.1, 2.0, 2.0, 3.0]
    gk = list(gsel)[k % 3]; F = rng.uniform(-5, 5, 3)
    tau_dyn = A.inverse_dynamics(q, qd, qdd, gsel[gk])
    tau_F = A.inverse_dynamics(q, (0, 0, 0, 0), (0, 0, 0, 0), (0, 0, 0), tuple(F))      # effort from the TCP force alone
    p = A.fk_tcp(q).p
    samples.append(dict(q=q.tolist(), qd=qd.tolist(), qdd=qdd.tolist(), g=list(gsel[gk]), F=F.tolist(),
                        tau_dyn=tau_dyn.tolist(), tau_F=tau_F.tolist(), tcp=[p.x(), p.y(), p.z()]))
json.dump(samples, open(os.path.join(out, "kdl_samples.json"), "w"))
print("wrote", len(samples), "samples and robot.urdf to", out)
