#!/usr/bin/env python3
"""RULES a5_camera_real, amendment 1: L2 (bends like the beam), L3 (rests, springs back), L4 (the arm touches and moves leaves), L6 (camera model draws the pushed leaf where the physics has it).
usage: ~/venvs/mujoco4/bin/python soft_leaf_test.py <soft model.xml> <same scene with soft off.xml> <out.json>"""
import json, math, os, sys
import numpy as np, mujoco

WS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."); sys.path.insert(0, os.path.join(WS, "src", "greenhouse_perception"))
mujoco.mj_loadPluginLibrary(os.path.join(WS, "install", "greenhouse_mujoco_plugins", "lib", "greenhouse_mujoco_plugins", "mujoco_plugin", "libgreenhouse_leaf_cut.so"))
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
KP, KD = np.array([4000., 300., 200., 60.]), np.array([400., 20., 12., 3.])          # stiff test servo, NOT the robot's controller


def load(xml):
    m = mujoco.MjModel.from_xml_path(xml); d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, m.key("home").id); mujoco.mj_forward(m, d); return m, d


def world(d, b, loc): return d.xpos[b] + d.xmat[b].reshape(3, 3) @ loc


class Arm:
    """Moves the arm joints along a path with a stiff test servo and gravity compensation; the base is held."""
    def __init__(self, m, d):
        self.m, self.d = m, d; self.q = [m.joint(n).qposadr[0] for n in ARM]; self.v = [m.joint(n).dofadr[0] for n in ARM]; self.a = [m.actuator(n).id for n in ARM]
        self.robot = {i for i in range(m.nbody) if m.body_rootid[i] == m.body("base_link").id}; self.lo, self.hi = np.array([m.jnt_range[m.joint(n).id] for n in ARM]).T
        self.leaf_geom = np.array([(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or "").startswith(("soft_", "leaf_")) for g in range(m.ngeom)])

    def to(self, goal, T, hook=None):
        m, d = self.m, self.d; q0 = d.qpos[self.q].copy(); goal = np.clip(goal, self.lo + 0.01, self.hi - 0.01); n = int(T / m.opt.timestep)
        for i in range(n):
            s = min(1, (i + 1) / (0.8 * n)); s = s * s * (3 - 2 * s); e = q0 + s * (goal - q0) - d.qpos[self.q]; d.ctrl[self.a] = KP * e - KD * d.qvel[self.v] + d.qfrc_bias[self.v]; mujoco.mj_step(m, d)
            if hook: hook()


def main():
    xml, xml_off, out = sys.argv[1:4]; m, d = load(xml); man = json.load(open(os.path.splitext(xml)[0] + ".aisle.json")); S = man["soft_leaves"]; L = S["leaves"]; dt = m.opt.timestep; res = dict(generator="tools/tomato_aisle/soft_leaf_test.py", E_MPa=S["E_MPa"], soft_leaves=len(L))
    tip = [m.body(l["tip_body"]).id for l in L]; loc = [np.array(l["push_point_local"]) for l in L]; pts = lambda d_: np.array([world(d_, b, c) for b, c in zip(tip, loc)])
    p0 = pts(d)
    for _ in range(int(5 / dt)): mujoco.mj_step(m, d)
    rest = np.linalg.norm(pts(d) - p0, axis=1); res["asleep_after_5s"] = f"{m.ntree - d.ntree_awake} of {m.ntree} bodies"; res["rest_max_mm"] = round(1e3 * float(rest.max()), 3)
    # L2: 0.02 N sideways (along the yaw direction of the tip) on every leaf at the same time
    Y = []
    for l, b, c in zip(L, tip, loc):
        ax = d.xaxis[m.joint(l["joints"][3]).id]; r = world(d, b, c) - d.xpos[m.body(l["bodies"][0]).id]; y = np.cross(ax, r); Y.append(y / np.linalg.norm(y))
    Y = np.array(Y); p1 = pts(d); F = 0.02
    for _ in range(int(6 / dt)):
        d.qfrc_applied[:] = 0
        for b, c, y in zip(tip, loc, Y): mujoco.mj_applyFT(m, d, F * y, np.zeros(3), world(d, b, c), b, d.qfrc_applied)
        mujoco.mj_step(m, d)
    got = np.einsum("ij,ij->i", pts(d) - p1, Y); d.qfrc_applied[:] = 0; want = []
    for l in L:
        x, (k1, k2) = 0.9 * l["length"], (l["stiffness_Nm_per_rad"][0][1], l["stiffness_Nm_per_rad"][1][1]); want.append(F * (x ** 2 / k1 + (x - 0.45 * l["length"]) ** 2 / k2))          # = the beam at this point, see _springs
    ratio = got / np.array(want); res["L2"] = dict(beam_median_mm=round(1e3 * float(np.median(want)), 1), measured_median_mm=round(1e3 * float(np.median(got)), 1), ratio_median=round(float(np.median(ratio)), 3), ratio_p10_p90=[round(float(v), 3) for v in np.percentile(ratio, [10, 90])], verdict="PASS" if abs(np.median(ratio) - 1) <= 0.25 else "FAIL")
    # L3: pushed 3 cm, released
    m, d = load(xml); ang = []
    for l, b, c in zip(L, tip, loc):
        s = 0.03 / (0.9 * l["length"]); d.qpos[m.joint(l["joints"][1]).qposadr[0]] = s; d.qpos[m.joint(l["joints"][0]).qposadr[0]] = -s / 2
    mujoco.mj_forward(m, d); pushed = np.linalg.norm(pts(d) - p0, axis=1)
    for _ in range(int(5 / dt)): mujoco.mj_step(m, d)
    back = np.linalg.norm(pts(d) - p0, axis=1); assert m.opt.enableflags & int(mujoco.mjtEnableBit.mjENBL_SLEEP), "sleep must be on as in the mission"; res["L3"] = dict(rest_max_mm=res.pop("rest_max_mm"), pushed_median_mm=round(1e3 * float(np.median(pushed)), 1), after_release_max_mm=round(1e3 * float(back.max()), 2), verdict="PASS" if rest.max() < 1e-3 and back.max() < 2e-3 else "FAIL")
    # L4 + control: arm swings through the plants at the first stop
    def sweep(path):
        m, d = load(path); x = man["areas"][0]["stop_pose"]["x"]; d.qpos[m.joint("base_free").qposadr[0]] += x; mujoco.mj_forward(m, d); A = Arm(m, d); st = dict(steps=0, fmax=0.0, leaves=set(), pen=0.0, blade=0.0, stalk=0.0); f6 = np.zeros(6)
        def hook():
            tot = 0.0
            for i in range(d.ncon):
                c = d.contact[i]; a, b = c.geom[0], c.geom[1]
                g = a if A.leaf_geom[a] else b if A.leaf_geom[b] else -1
                if g < 0 or m.geom_bodyid[a + b - g] not in A.robot: continue
                mujoco.mj_contactForce(m, d, i, f6); tot += abs(f6[0]); st["leaves"].add(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.body_rootid[m.geom_bodyid[g]])); k = "blade" if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_ELLIPSOID else "stalk"; st[k] = max(st[k], abs(f6[0])); st["pen"] = max(st["pen"], -c.dist if k == "stalk" else 0)
            st["steps"] += tot > 0; st["fmax"] = max(st["fmax"], tot)
        ids = [(m.body(l["tip_body"]).id, np.array(l["push_point_local"])) for l in L] if path == xml else []; q0 = np.array([world(d, b, c) for b, c in ids]) if ids else None; big = [0.0, set()]
        def hook2():
            hook()
            if ids and int(d.time / dt) % 20 == 0:
                big[0] = max(big[0], float(np.linalg.norm(np.array([world(d, b, c) for b, c in ids]) - q0, axis=1).max()))
                for l in L:
                    if sum(abs(d.qpos[m.joint(j).qposadr[0]]) for j in l["joints"][1::2]) > math.radians(45) or sum(abs(d.qpos[m.joint(j).qposadr[0]]) for j in l["joints"][::2]) > math.radians(45): big[1].add(l["bodies"][0])
        for goal in ([0.25, 0.9, 0.5, 0.6], [0.25, 1.4, 0.2, 0.6], [0.10, 1.4, 0.2, 0.6], [0.10, 0.4, 1.0, 0.6], [0.25, -0.9, -0.5, 0.6], [0.25, -1.4, -0.2, 0.6], [0.10, -1.4, -0.2, 0.6], [0.25, 0.0, 0.0, 0.3]): A.to(np.array(goal), 3.0, hook2)
        return dict(steps_with_contact=int(st["steps"]), leaves_touched=len(st["leaves"]), largest_total_force_N=round(st["fmax"], 2), largest_single_leaflet_force_N=round(st["blade"], 3), largest_single_stalk_force_N=round(st["stalk"], 2), largest_stalk_penetration_mm=round(1e3 * st["pen"], 1), largest_move_mm=round(1e3 * big[0], 1), leaves_bent_over_45deg=len(big[1])), d, m
    on, ds, ms = sweep(xml); off, _, _ = sweep(xml_off); res["L4"] = dict(soft_on=on, control_soft_off=off, verdict="PASS" if on["steps_with_contact"] > 0 and on["largest_move_mm"] > 10 and off["steps_with_contact"] == 0 else "FAIL")
    # L6: camera model fed with joint values by name, as the ROS camera node does
    os.environ.setdefault("MUJOCO_GL", "egl"); from greenhouse_perception.mirror import load_model
    mm = load_model(xml); dm = mujoco.MjData(mm); mujoco.mj_resetDataKeyframe(mm, dm, mm.key("home").id); l0 = L[int(np.argmax([np.abs([ds.qpos[ms.joint(j).qposadr[0]] for j in l["joints"]]).sum() for l in L]))]
    for l in L:
        for k, j in enumerate(l["joints"]): v = 0.3 * (1 if k % 2 else -1); ds.qpos[ms.joint(j).qposadr[0]] = v; dm.qpos[mm.joint(j).qposadr[0]] = v
    mujoco.mj_kinematics(ms, ds); mujoco.mj_kinematics(mm, dm); e = max(float(np.linalg.norm(world(ds, ms.body(l["tip_body"]).id, np.array(l["push_point_local"])) - world(dm, mm.body(l["tip_body"]).id, np.array(l["push_point_local"])))) for l in L)
    res["L6"] = dict(largest_difference_mm=round(1e3 * e, 4), verdict="PASS" if e < 1e-3 else "FAIL", note="model level; the message path is checked in the mission run"); json.dump(res, open(out, "w"), indent=1); print(json.dumps(res, indent=1))


if __name__ == "__main__": main()
