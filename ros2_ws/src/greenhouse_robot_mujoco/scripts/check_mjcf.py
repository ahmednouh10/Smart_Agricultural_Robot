#!/usr/bin/env python3
"""Identity and sanity check of a generated MJCF against its URDF (MUJOCO_BASE_PLAN.md §4.1).

PASS rule (fixed in the plan): every URDF link with mass maps to an MJCF body whose mass, centre of mass and inertia
tensor (in the link frame) agree to 1e-6 (relative, with an absolute floor of 1e-9). With the CAD steering linkage
(2026-11-21) the linkage parts are moving bodies taken out of the chassis composite: a URDF link split into several
bodies is recorded by the generator (custom text 'composite:<link>') and checked as the composite of those bodies at
the recorded keyframe ('cad_export' = the pose of the mass model), same tolerance. Reported, not gated here: total
mass, robot-robot contacts at rest, a 2 s settle from the 'home' keyframe (base drift, wheel penetration, sum of the
wheel normal forces vs m g cos(theta)), and for Track B the motor stall output vs motors.yaml.

Run with the MuJoCo 4.0.1 environment, after generate_mjcf.py:
  ~/venvs/mujoco4/bin/python check_mjcf.py --mjcf models/robot_B.xml --urdf models/robot_B.urdf"""
import argparse, json, math, sys, xml.etree.ElementTree as ET
import numpy as np, mujoco


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def urdf_inertials(path):
    out = {}
    for l in ET.parse(path).getroot().findall("link"):
        i = l.find("inertial")
        if i is None or float(i.find("mass").get("value")) <= 0: continue
        o = i.find("origin"); xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()])
        R = rpy_R(*[float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]); t = i.find("inertia")
        I = np.array([[float(t.get("ixx")), float(t.get("ixy")), float(t.get("ixz"))], [float(t.get("ixy")), float(t.get("iyy")), float(t.get("iyz"))],
                      [float(t.get("ixz")), float(t.get("iyz")), float(t.get("izz"))]])
        out[l.get("name")] = (float(i.find("mass").get("value")), xyz, R @ I @ R.T)
    return out


def composites(m):
    """Composite records written by generate_mjcf.py: custom text 'composite:<urdf link>' = '<keyframe> <body> <body> ...'
    (the first body carries the link frame). Returns {link: (keyframe, [bodies])}."""
    out = {}
    for i in range(m.ntext):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_TEXT, i) or ""
        if name.startswith("composite:"):
            w = bytes(m.text_data[m.text_adr[i]:m.text_adr[i] + m.text_size[i] - 1]).decode().split()
            out[name.split(":", 1)[1]] = (w[0], w[1:])
    return out


def composite_at_keyframe(m, d, bodies, key):
    """Mass, COM and inertia about the COM of several bodies at a keyframe, in the frame of bodies[0]."""
    mujoco.mj_resetDataKeyframe(m, d, m.keyframe(key).id); mujoco.mj_kinematics(m, d)
    b0 = m.body(bodies[0]).id; Rb = d.xmat[b0].reshape(3, 3); pb = d.xpos[b0]; Mt, c, it = 0.0, np.zeros(3), []
    for n in bodies:
        i = m.body(n).id; Ri = Rb.T @ d.ximat[i].reshape(3, 3); ci = Rb.T @ (d.xipos[i] - pb)
        it.append((m.body_mass[i], ci, Ri @ np.diag(m.body_inertia[i]) @ Ri.T)); Mt += m.body_mass[i]; c += m.body_mass[i] * ci
    c /= Mt
    return Mt, c, sum(Ii + mi * (np.dot(ci - c, ci - c) * np.eye(3) - np.outer(ci - c, ci - c)) for mi, ci, Ii in it)


def close(a, b, rel=1e-6, floor=1e-9):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return bool(np.all(np.abs(a - b) <= np.maximum(rel * np.maximum(np.abs(a), np.abs(b)), floor)))


def main():
    p = argparse.ArgumentParser(); p.add_argument("--mjcf", required=True); p.add_argument("--urdf", required=True)
    p.add_argument("--json"); a = p.parse_args()
    m = mujoco.MjModel.from_xml_path(a.mjcf); d = mujoco.MjData(m)
    res = dict(mujoco=mujoco.__version__, nbody=m.nbody, njnt=m.njnt, nu=m.nu, ntendon=m.ntendon, neq=m.neq)
    # identity: per-link mass, COM, inertia tensor (MuJoCo stores principal moments + frame; rebuild the tensor)
    U = urdf_inertials(a.urdf); fails = {}
    names = [m.body(i).name for i in range(m.nbody)]
    comps = composites(m)
    for name, (mass, com, I) in U.items():
        if name in comps:              # URDF link split into several MJCF bodies (e.g. base_link + the steering linkage)
            key, bodies = comps[name]; Mt, c, Ic = composite_at_keyframe(m, d, bodies, key)
            if not (close(Mt, mass) and close(c, com) and close(Ic, I)):
                fails[name] = dict(composite=bodies, mass=(Mt, mass), com=(c.tolist(), com.tolist()), dI=float(np.abs(Ic - I).max()))
            continue
        b = m.body(name) if name in names else None
        if b is None: fails[name] = "no MJCF body"; continue
        Rq = np.zeros(9); mujoco.mju_quat2Mat(Rq, b.iquat); Rq = Rq.reshape(3, 3)
        Im = Rq @ np.diag(b.inertia) @ Rq.T
        ok = close(b.mass[0], mass) and close(b.ipos, com) and close(Im, I)
        if not ok: fails[name] = dict(mass=(float(b.mass[0]), mass), com=(b.ipos.tolist(), com.tolist()), dI=float(np.abs(Im - I).max()))
    res["identity"] = dict(links_checked=len(U), PASS=not fails, failures=fails, composites={k: v[1] for k, v in comps.items()})
    res["total_mass"] = dict(urdf=sum(v[0] for v in U.values()), mjcf=float(m.body_subtreemass[1]))
    # robot-robot contacts at the home keyframe
    k = m.keyframe("home").id if "home" in [m.key(i).name for i in range(m.nkey)] else None
    mujoco.mj_resetDataKeyframe(m, d, k) if k is not None else mujoco.mj_resetData(m, d)
    mujoco.mj_forward(m, d)
    floor = m.geom("floor").id
    self_c = [(m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name, round(c.dist * 1e3, 2))
              for c in d.contact[:d.ncon] if floor not in (c.geom1, c.geom2)]
    res["self_contacts_at_home"] = self_c
    # settle 2 s
    z0 = d.qpos[2]; warn0 = [int(w.number) for w in d.warning]
    for _ in range(int(2.0 / m.opt.timestep)): mujoco.mj_step(m, d)
    g = np.linalg.norm(m.opt.gravity); cos_t = -m.opt.gravity[2] / g
    Nsum, pen, tyres = 0.0, 0.0, {}
    f6 = np.zeros(6)
    for i, c in enumerate(d.contact[:d.ncon]):
        if floor in (c.geom1, c.geom2):
            mujoco.mj_contactForce(m, d, i, f6); other = c.geom2 if c.geom1 == floor else c.geom1
            bn = m.body(m.geom_bodyid[other]).name; tyres[bn] = tyres.get(bn, 0.0) + f6[0]; Nsum += f6[0]; pen = max(pen, -c.dist)
    res["settle_2s"] = dict(base_dz_mm=1e3 * float(d.qpos[2] - z0), sum_normal_N=Nsum, m_g_cos=float(m.body_subtreemass[1] * g * cos_t),
                            ratio=Nsum / float(m.body_subtreemass[1] * g * cos_t), max_penetration_mm=1e3 * pen,
                            per_body_N={k_: round(v, 2) for k_, v in tyres.items()},
                            base_speed=float(np.linalg.norm(d.qvel[:3])), nan=bool(np.isnan(d.qpos).any()),
                            warnings=[int(w.number) for w in d.warning] != warn0 and [int(w.number) for w in d.warning] or [])
    if "drive_motor" in [m.actuator(i).name for i in range(m.nu)]:
        am = m.actuator("drive_motor"); stall_tendon = am.gear[0] * am.gainprm[0]
        res["track_B_motor"] = dict(stall_wheel_Nm_each=0.5 * stall_tendon, no_load_motor_rad_s=-am.gainprm[0] / am.biasprm[2])
    print(json.dumps(res, indent=1, default=float))
    if a.json: json.dump(res, open(a.json, "w"), indent=1, default=float)
    sys.exit(0 if res["identity"]["PASS"] else 1)


if __name__ == "__main__":
    main()
