"""Look pose of the wrist camera: arm joints that put a target point on the optical axis at a given standoff (mirror kinematics)."""
import numpy as np
from scipy.optimize import least_squares

from .mirror import ARM_JOINTS


def solve_look_pose(mirror, base_pose, target_world, standoff=0.30, pitch_pref=0.5, az_pref=None, q0=None, w_lat=0.3, w_pitch=0.02,
                    w_az=0.1, w_reg=0.01):
    """Joint values (lift, shoulder, elbow, wrist pitch) for the base footprint pose (x, y, yaw) such that `target_world` is seen
    `standoff` m in front of the camera (depth exact, lateral offset softly penalised by w_lat). The tool yaw is tied to shoulder + elbow
    (arm_ik.py): the wrist pitch is pulled towards pitch_pref (rad, + = nose down) and the horizontal view azimuth towards az_pref (rad,
    world frame, None = free). Returns (q, residual_m) with residual = norm of the weighted (lateral, lateral, depth - standoff) offsets of the target in the camera frame."""
    m = mirror; lo = np.array([m.model.jnt_range[m.model.joint(j).id] for j in ARM_JOINTS])
    mirror.set_base_pose(*base_pose)
    q0 = np.array([0.2, 0.0, 0.0, pitch_pref]) if q0 is None else np.asarray(q0, float)
    tgt = np.asarray(target_world, float)

    def res(q):
        m.set_joints(ARM_JOINTS, q); m.update(); R, t = m.camera_pose(); pc = R.T @ (tgt - t)
        r = [w_lat * pc[0], w_lat * pc[1], pc[2] - standoff, w_pitch * (q[3] - pitch_pref)]
        if az_pref is not None:
            da = np.arctan2(R[1, 2], R[0, 2]) - az_pref; r.append(w_az * (((da + np.pi) % (2 * np.pi)) - np.pi))
        return np.concatenate([r, w_reg * (q - q0)])

    best = None
    for s1 in (0.0, 1.0, -1.0, 2.0, -2.0):                                      # a few starting shoulder angles (both elbow branches)
        qs = q0.copy(); qs[1] = s1; qs[2] = -s1
        sol = least_squares(res, np.clip(qs, lo[:, 0], lo[:, 1]), bounds=(lo[:, 0], lo[:, 1]))
        r = res(sol.x); err = float(np.linalg.norm(r[:3]))
        if best is None or err < best[1]: best = (sol.x.copy(), err)
        if err < 1e-3: break
    m.set_joints(ARM_JOINTS, best[0]); m.update()
    return best


# ====================================================================================================== view planning (amendment A1)
class ViewPlanner:
    """Close side views of one target leaf from the stop pose (base parked), analytic-IK-like joint solution (solve_look_pose), arm-vs-stem
    clearance, scored by the VISIBLE area of the leaf's true leaflets in a segmentation render.

    Inputs a real robot has: the stop pose, the leaf's approximate position and azimuth (from a coarse scan), its own kinematics, the depth image.
    Inputs only the simulation has (used here ONLY to choose / score the view for the evaluation): the true leaflet geometry (which pixels belong to
    which true leaflet). `fixed_pattern_view` gives the view a real robot would take without that knowledge (first feasible candidate of a fixed list)."""

    STANDOFFS = (0.18, 0.24)                     # m, camera - leaf centre (design: 0.15-0.25)
    OFFSETS_DEG = (90, -90, 60, -60, 120, -120)  # view azimuth relative to the petiole azimuth (side views first)
    FALLBACK_DEG = (150, -150, 180, 45, -45)
    STEM_CLEAR = 0.012                           # m between an arm surface vertex and a stem axis

    def __init__(self, mirror, stem_xy_list, stem_z=(0.15, 1.0)):
        import mujoco
        self.m = mirror; self.mj = mujoco; model = mirror.model
        lift_body = int(model.jnt_bodyid[model.joint("lift_joint").id])
        arm = {lift_body}
        for b in range(model.nbody):                                        # all descendants of the lift link
            p = b
            while p > 0 and p not in arm: p = int(model.body_parentid[p])
            if p in arm: arm.add(b)
        self.arm_geoms = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) in arm and int(model.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_MESH)]
        self.verts = {g: model.mesh_vert[model.mesh_vertadr[model.geom_dataid[g]]:model.mesh_vertadr[model.geom_dataid[g]] + model.mesh_vertnum[model.geom_dataid[g]]][::40]
                      for g in self.arm_geoms}
        self.stems = np.asarray(stem_xy_list, float).reshape(-1, 2); self.stem_z = stem_z

    def arm_clear(self):
        """True if no arm mesh vertex (subsampled) is within STEM_CLEAR of a stem axis (vertical line) in its height range."""
        d = self.m.data; pts = []
        for g, V in self.verts.items(): pts.append(V @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
        P = np.vstack(pts); P = P[(P[:, 2] > self.stem_z[0]) & (P[:, 2] < self.stem_z[1])]
        if len(P) == 0 or len(self.stems) == 0: return True
        dist = np.linalg.norm(P[:, None, :2] - self.stems[None], axis=-1).min()
        return bool(dist > self.STEM_CLEAR)

    def leaflet_geoms(self, tid):
        """{leaflet index: geom id} of the photo leaflets of target `tid` (mesh names leaf_<tid>[_sK]_lf<i>)."""
        import re
        out = {}
        for g in range(self.m.model.ngeom):
            n = self.m.geom_name_of_mesh(g)
            mt = re.fullmatch(rf"leaf_{tid}(?:_s\d)?_lf(\d+)", n or "")
            if mt: out[int(mt.group(1))] = g
        return out

    def projected_area(self, gid, intr):
        """Screen area [px] of geom `gid` (one side of the double-sided mesh), triangles whose centroid is in front of / inside the image."""
        m = self.m.model; d = self.m.data; di = int(m.geom_dataid[gid])
        V = m.mesh_vert[m.mesh_vertadr[di]:m.mesh_vertadr[di] + m.mesh_vertnum[di]]; F = m.mesh_face[m.mesh_faceadr[di]:m.mesh_faceadr[di] + m.mesh_facenum[di]]
        R, t = self.m.camera_pose(); P = (V @ d.geom_xmat[gid].reshape(3, 3).T + d.geom_xpos[gid] - t) @ R
        u, v, z = intr.project(P); T = F; ok = (z[T] > 0.05).all(1)
        a = 0.5 * np.abs((u[T[:, 1]] - u[T[:, 0]]) * (v[T[:, 2]] - v[T[:, 0]]) - (u[T[:, 2]] - u[T[:, 0]]) * (v[T[:, 1]] - v[T[:, 0]]))
        cu, cv = u[T].mean(1), v[T].mean(1); ok &= (cu >= 0) & (cu <= intr.width) & (cv >= 0) & (cv <= intr.height)
        return float(np.nansum(a[ok]) / 2.0)

    def score_view(self, tid, intr):
        """Per leaflet (visible px from a segmentation render, full projected px) -> dict. Call after the arm pose is set and updated."""
        geoms = self.leaflet_geoms(tid); seg = self.m.render_seg(); out = {}
        for i, g in geoms.items():
            full = self.projected_area(g, intr); vis = float((seg == g).sum()); out[i] = dict(visible_px=vis, full_px=full, frac=(vis / full if full > 1 else 0.0))
        return out

    def candidates(self, petiole_az_deg, fallback=False):
        for so in self.STANDOFFS:
            for off in (self.FALLBACK_DEG if fallback else self.OFFSETS_DEG):
                yield so, off

    def solve_candidate(self, stop, centre, petiole_az_deg, standoff, off, pitch=0.5):
        q, err = solve_look_pose(self.m, (stop["x"], stop["y"], stop["yaw"]), centre, standoff=standoff, pitch_pref=pitch,
                                 az_pref=np.radians(petiole_az_deg + off), w_az=0.05)
        R, t = self.m.camera_pose(); dist = float(np.linalg.norm(np.asarray(centre) - t))
        ok = err <= 0.02 and 0.12 <= dist <= 0.28 and self.arm_clear()
        return ok, q, err, dist

    def plan(self, tid, tgt, stop, intr, max_eval=None):
        """Evaluate every feasible candidate; returns (best, fixed, all) where each entry is dict(standoff, offset_deg, q, err, dist, leaflets, score).
        best = maximum visible leaflet area (uses the true leaflet geometry); fixed = first feasible candidate of the fixed list (no ground truth)."""
        centre = np.mean([l["base_design_world"] for l in tgt["leaflets"]], 0); res = []
        for fb in (False, True):
            for so, off in self.candidates(tgt["petiole_azimuth_deg"], fb):
                ok, q, err, dist = self.solve_candidate(stop, centre, tgt["petiole_azimuth_deg"], so, off)
                if not ok: continue
                sc = self.score_view(tid, intr)
                res.append(dict(standoff=so, offset_deg=off, q=[float(v) for v in q], err=float(err), dist=dist, leaflets=sc,
                                score=float(sum(v["visible_px"] for v in sc.values())), n_half=int(sum(v["frac"] >= 0.5 for v in sc.values()))))
            if res: break                                                              # fallback views only if no side view is feasible
        if not res: return None, None, []
        return max(res, key=lambda r: (r["score"], r["n_half"])), res[0], res
