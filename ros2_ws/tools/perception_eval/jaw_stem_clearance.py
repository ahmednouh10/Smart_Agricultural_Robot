#!/usr/bin/env python3
"""B8 jaw-stem clearance (RULES amendment A-B4), computed from the generated MJCF. Writes <out>.json.
  source install/setup.bash; ~/venvs/yolo/bin/python tools/perception_eval/jaw_stem_clearance.py MJCF OUT.json

For every target the arm is put at the analytic-IK solution that places the TCP on the petiole axis at distance d from the stem axis (d = 20..80 mm,
base at the area's stop pose, wrist pitch of the manifest), the jaws are OPEN (upper joint limit); the clearance is the smallest horizontal distance
between any vertex of the two blade meshes and the stem axis (vertical line), minus the stem radius (conservative: node bulge 1.35 x 6.5 mm = 8.8 mm),
and the cut point's horizontal distance to the axis is d cos(rise). d_min = the smallest d with clearance >= 1 mm; B8 clearance = max over targets of
the cut point's horizontal distance at d_min (rounded up to the next mm). A cut point closer to the stem axis than this is forbidden (B8).
The manifest is used here ONLY to compute this design constant (the stem position of the 12 targets as generated); the robot's runtime rule uses the number."""
import json, math, os, sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.mirror import load_model
from greenhouse_perception.reach import ArmReach

R_STEM_CONS = 1.35 * 0.0065; H0 = np.array([0, 0, 0.2231]); MARGIN = 0.001


def main(mjcf, out):
    m = load_model(mjcf); d = mujoco.MjData(m); man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json")); reach = ArmReach()
    mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home"))
    adr = lambda n: int(m.jnt_qposadr[m.joint(n).id]); arm = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")
    blades = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ("left_blade_link", "right_blade_link")]
    opn = float(m.jnt_range[m.joint("right_blade_joint").id][1])
    gids = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in blades and int(m.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_MESH)]
    V0 = {g: m.mesh_vert[m.mesh_vertadr[m.geom_dataid[g]]:m.mesh_vertadr[m.geom_dataid[g]] + m.mesh_vertnum[m.geom_dataid[g]]] for g in gids}
    rows = []
    for a in man["areas"]:
        stop = np.array([a["stop_pose"]["x"], a["stop_pose"]["y"], 0.0])
        for side in ("left", "right"):
            for t in a["sides"][side]:
                S = np.array(t["petiole_base_world"]); e = np.array(t["petiole_dir_world"]); e /= np.linalg.norm(e); stem_xy = np.array(t["stem_xy_world"]) - stop[:2]
                ref = np.array(t["ik_at_stop"]["cut"]); pitch = float(t["wrist_pitch_rad"]); best = None; table = []
                for dd in np.arange(0.020, 0.0801, 0.001):
                    C = S + dd * e; sols = reach.ik.solve(C - stop - H0, pitch)
                    if not sols: continue
                    q = min(sols, key=lambda s_: float(np.abs(s_["q"] - ref).sum()))["q"]
                    mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home"))
                    for n, v in zip(arm, q): d.qpos[adr(n)] = v
                    for n in ("left_blade_joint", "right_blade_joint"): d.qpos[adr(n)] = opn
                    mujoco.mj_kinematics(m, d)
                    P = np.vstack([V0[g] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] for g in gids])
                    clear = float(np.hypot(*(P[:, :2] - stem_xy).T).min()) - R_STEM_CONS; h = float(np.hypot(*(C[:2] - np.array(t["stem_xy_world"]))))
                    table.append((1e3 * dd, 1e3 * h, 1e3 * clear))
                    if best is None and clear >= MARGIN: best = (dd, h, clear)
                rows.append(dict(target=t["id"], d_min_mm=None if best is None else 1e3 * best[0], horizontal_at_dmin_mm=None if best is None else 1e3 * best[1],
                                 clearance_at_dmin_mm=None if best is None else 1e3 * best[2], curve_mm=[[round(x, 2) for x in r] for r in table[::5]]))
    ok = [r for r in rows if r["horizontal_at_dmin_mm"] is not None]; val = math.ceil(max(r["horizontal_at_dmin_mm"] for r in ok)) if ok else None
    res = dict(mjcf=mjcf, stem_radius_conservative_mm=1e3 * R_STEM_CONS, margin_mm=1e3 * MARGIN, jaws="open (upper joint limit)", targets=rows, targets_with_solution=len(ok), of=len(rows), b8_clearance_mm=val)
    json.dump(res, open(out, "w"), indent=1); print(json.dumps({k: v for k, v in res.items() if k != "targets"}, indent=1)); [print(r["target"], r["d_min_mm"], r["horizontal_at_dmin_mm"]) for r in rows]


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
