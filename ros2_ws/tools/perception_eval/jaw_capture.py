#!/usr/bin/env python3
"""Jaw capture region of the shear, computed from the generated MJCF (rule P7, amendment A-P7). Writes <out>.json.

  source install/setup.bash; ~/venvs/yolo/bin/python tools/perception_eval/jaw_capture.py MJCF OUT.json

Method: both blade links are put at their upper joint limit (jaws fully OPEN), the blade meshes (CAD visual meshes of the MJCF, --visual) are
cut with the plane through the TCP perpendicular to the wrist-link x axis (the approach / jaw direction); the inner edge of each blade in that
plane is the extreme y (across the jaw plane, wrist-link axes, origin at the TCP) of its cross-section. gap = left inner edge - right inner edge.
A petiole of diameter d (manifest petiole_radius) is captured if both jaws can close on it: its centre must lie in [right_inner + d/2,
left_inner - d/2] (half-width (gap - d)/2). Also reported for the closed pose and intermediate openings (check: the open gap reproduces the
9.8 mm of tomato_aisle.yaml)."""
import json, os, sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.mirror import load_model


def main(mjcf, out):
    m = load_model(mjcf); d = mujoco.MjData(m)
    man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json")); petiole_d = 2 * float(man["areas"][0]["sides"]["left"][0]["petiole_radius"])
    body = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
    wl, tcp = body("wrist_link"), mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")

    def tris(b):
        T = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == b and int(m.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_MESH):
                di = m.geom_dataid[g]; V = m.mesh_vert[m.mesh_vertadr[di]:m.mesh_vertadr[di] + m.mesh_vertnum[di]]
                F = m.mesh_face[m.mesh_faceadr[di]:m.mesh_faceadr[di] + m.mesh_facenum[di]]; T.append((V @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])[F])
        return np.vstack(T)

    def section_y(T):                                                          # y of the triangle edges crossing the plane x = 0
        ys = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            p, q = T[:, a], T[:, b]; c = p[:, 0] * q[:, 0] < 0; t = -p[c, 0] / (q[c, 0] - p[c, 0]); ys.append((p[c] + t[:, None] * (q[c] - p[c]))[:, 1])
        return np.concatenate(ys)
    rng = {n: m.jnt_range[m.joint(n).id] for n in ("left_blade_joint", "right_blade_joint")}; rows = []
    for q in (0.0, 0.05, 0.10, 0.14, float(rng["right_blade_joint"][1])):
        mujoco.mj_resetData(m, d)
        for n in rng: d.qpos[m.jnt_qposadr[m.joint(n).id]] = q
        mujoco.mj_kinematics(m, d); Rw = d.xmat[wl].reshape(3, 3); tc = d.site_xpos[tcp]
        yl, yr = (section_y((tris(body(n)) - tc) @ Rw) for n in ("left_blade_link", "right_blade_link"))
        rows.append(dict(blade_q_rad=q, left_inner_mm=1e3 * float(yl.min()), right_inner_mm=1e3 * float(yr.max()), gap_mm=1e3 * float(yl.min() - yr.max())))
    o = rows[-1]; half = 0.5 * (o["gap_mm"] - 1e3 * petiole_d)
    res = dict(mjcf=mjcf, petiole_diameter_mm=1e3 * petiole_d, open=o, sweep=rows, capture_half_width_mm=half,
               capture_interval_mm_about_tcp=[o["right_inner_mm"] + 0.5e3 * petiole_d, o["left_inner_mm"] - 0.5e3 * petiole_d],
               centre_offset_mm=0.5 * (o["left_inner_mm"] + o["right_inner_mm"]), p7_threshold_mm=min(5.0, half),
               note="lateral (across the jaw plane) capture; the P7 gate uses the 3-D error <= min(5 mm, half-width) (conservative isotropic reading)")
    json.dump(res, open(out, "w"), indent=1); print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
