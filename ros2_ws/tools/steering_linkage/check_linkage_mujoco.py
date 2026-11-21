#!/usr/bin/env python3
"""Offline check of the MuJoCo steering linkage (generate_mjcf.py --steering linkage), MuJoCo 4.0.1 venv:
  1. mass identity: chassis + 5 linkage bodies at the 'cad_export' keyframe == URDF base_link (mass, COM, inertia, 1e-6)
  2. loop closure at qpos0 and at cad_export (connect violation)
  3. kinematics: chassis welded in the air, nut driven slowly over its stroke by a PD force on the nut motor;
     kingpin angles vs the analytic linkage (steering_linkage.py) at the same nut position.
Usage: ~/venvs/mujoco4/bin/python check_linkage_mujoco.py <robot.xml> <robot.urdf> [out.json]"""
import sys, os, json, math, numpy as np, mujoco, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.join(HERE, "..", "..")
sys.path.insert(0, os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts"))
from steering_linkage import Linkage
from check_mjcf import urdf_inertials, close, composites, composite_at_keyframe
xml_path, urdf_path = sys.argv[1], sys.argv[2]
res = {}
m = mujoco.MjModel.from_xml_path(xml_path); d = mujoco.MjData(m)
# 1. identity: the generator's composite record (base_link + linkage bodies at cad_export) vs the URDF base_link
U = urdf_inertials(urdf_path); key, bodies = composites(m)["base_link"]
Mt, c, I = composite_at_keyframe(m, d, bodies, key); mu, cu, Iu = U["base_link"]
res["identity_base_plus_linkage_vs_urdf_base"] = dict(PASS=close(Mt, mu) and close(c, cu) and close(I, Iu), bodies=bodies, mass=[Mt, mu],
                                                     dcom_m=float(np.abs(c - cu).max()), dI=float(np.abs(I - Iu).max()))
res["total_mass"] = dict(mjcf=float(m.body_subtreemass[m.body("base_link").id]), urdf=float(sum(v[0] for v in U.values())))


# 2. loop closure: distance between the two sites of every connect equality [mm]
def connect_pairs(mm):
    e = [i for i in range(mm.neq) if mm.eq_type[i] == mujoco.mjtEq.mjEQ_CONNECT]
    return [mm.equality(i).name for i in e], mm.eq_obj1id[e], mm.eq_obj2id[e]


def viol(dd, pairs): return 1e3 * np.linalg.norm(dd.site_xpos[pairs[1]] - dd.site_xpos[pairs[2]], axis=1)


pairs = connect_pairs(m); res["connect_violation_mm"] = {}
for key in ("home", "cad_export"):
    mujoco.mj_resetDataKeyframe(m, d, m.keyframe(key).id); mujoco.mj_forward(m, d)
    res["connect_violation_mm"][key] = dict(zip(pairs[0], viol(d, pairs).tolist()))
# 3. kinematics on a welded chassis (in the air)
xml = open(xml_path).read().replace("<equality>", '<equality><weld name="hold_chassis" body1="base_link"/>', 1)
cwd = os.getcwd(); os.chdir(os.path.dirname(os.path.abspath(xml_path)))
m2 = mujoco.MjModel.from_xml_string(xml); os.chdir(cwd); d2 = mujoco.MjData(m2)
mujoco.mj_resetDataKeyframe(m2, d2, m2.keyframe("home").id); d2.qpos[2] += 0.15      # lift the chassis 15 cm
mujoco.mj_forward(m2, d2)
j = m2.joint("steering_nut_joint"); qa, va = j.qposadr[0], j.dofadr[0]; lo, hi = m2.jnt_range[j.id]
kl, kr = m2.joint("front_left_steering_joint").qposadr[0], m2.joint("front_right_steering_joint").qposadr[0]
a = m2.actuator("steering_nut_joint").id; pairs2 = connect_pairs(m2)
g = yaml.safe_load(open(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "steering_controller.yaml")))["nut_pid"]
kp, kd = float(g["p"]), float(g["d"])
lk = Linkage(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "steering_linkage.yaml")); s0 = lk.straight()["s"]
dt = m2.opt.timestep; T = 40.0; rows = []; prev = None
def targets(t):                       # straight (0) -> hi -> lo -> 0, smooth (cosine) segments of T/4, T/2, T/4
    ends = [(0.0, 0.0), (T / 4, hi - 0.0002), (3 * T / 4, lo + 0.0002), (T, 0.0)]
    for (t0, s0_), (t1, s1_) in zip(ends, ends[1:]):
        if t <= t1: return s0_ + (s1_ - s0_) * 0.5 * (1 - math.cos(math.pi * (t - t0) / (t1 - t0)))
    return 0.0
max_viol = 0.0
for k in range(int(T / dt)):
    t = k * dt; st = targets(t); vt = (targets(t + dt) - st) / dt
    d2.ctrl[a] = np.clip(kp * (st - d2.qpos[qa]) + kd * (vt - d2.qvel[va]), *m2.actuator_ctrlrange[a])
    mujoco.mj_step(m2, d2)
    max_viol = max(max_viol, viol(d2, pairs2).max())
    if k % 50 == 0:
        s = d2.qpos[qa]; q = lk.pose(s0 + s, prev)
        if q is not None:
            prev = q; rows.append((s, d2.qpos[kl], d2.qpos[kr], q["delta"]["left"], q["delta"]["right"]))
R = np.array(rows); el = np.degrees(R[:, 1] - R[:, 3]); er = np.degrees(R[:, 2] - R[:, 4])
res["kinematics_vs_analytic"] = dict(samples=len(R), nut_range_mm=[1e3 * R[:, 0].min(), 1e3 * R[:, 0].max()],
                                     steer_range_deg=dict(left=[float(np.degrees(R[:, 1].min())), float(np.degrees(R[:, 1].max()))],
                                                          right=[float(np.degrees(R[:, 2].min())), float(np.degrees(R[:, 2].max()))]),
                                     max_abs_error_deg=dict(left=float(np.abs(el).max()), right=float(np.abs(er).max())),
                                     nan=bool(np.isnan(d2.qpos).any()),
                                     max_abs_error_deg_by_nut_band={f"{1e3*a_:.0f}..{1e3*b_:.0f} mm": [float(np.abs(el[(R[:, 0] >= a_) & (R[:, 0] < b_)]).max(initial=0)),
                                                                     float(np.abs(er[(R[:, 0] >= a_) & (R[:, 0] < b_)]).max(initial=0))]
                                                                    for a_, b_ in [(-0.016, -0.014), (-0.014, -0.010), (-0.010, 0.0), (0.0, 0.020), (0.020, 0.037)]},
                                     max_connect_violation_mm=float(max_viol))
print(json.dumps(res, indent=1, default=float))
if len(sys.argv) > 3: json.dump(res, open(sys.argv[3], "w"), indent=1, default=float)
