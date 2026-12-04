"""View search for the close-up / next-best-view loop (design amendment A4.1, A4.2). Pure numpy/scipy (+ the mirror model for the collision check).

  ArmCameraFK        vectorised forward kinematics of the wrist camera (lift, shoulder, elbow, wrist pitch) in base_link, from arm_ik.ArmIK + the
                     camera pose in the wrist link frame (read once from the MJCF)
  solve_views()      batched Levenberg-Marquardt: for many (wrist pitch, standoff, azimuth, seed) find (lift, q1, q2) that put the target on the optical
                     axis at the standoff (3 equations, 3 unknowns for a fixed wrist pitch), weak azimuth preference
  visibility()       expected visible fraction of the petiole segment from a camera pose, ray marching through a voxel occupancy of the depth cloud
  ObstacleField      all plant geometry of the world (rigid stems / trusses / fruit as spheres + capsules, leaves as vertex clouds) for the arm collision check
Planned from the robot's own estimates only (no ground truth)."""
import numpy as np
from scipy.spatial import cKDTree

LIFT_RANGE = (0.0, 0.42)


def _rz(a):
    c, s = np.cos(a), np.sin(a); z = np.zeros_like(a); o = np.ones_like(a)
    return np.stack([np.stack([c, -s, z], -1), np.stack([s, c, z], -1), np.stack([z, z, o], -1)], -2)


def _ry(a):
    c, s = np.cos(a), np.sin(a); z = np.zeros_like(a); o = np.ones_like(a)
    return np.stack([np.stack([c, z, s], -1), np.stack([z, o, z], -1), np.stack([-s, z, c], -1)], -2)


class ArmCameraFK:
    """Camera pose in base_link for joint values q (N, 4) = (lift, shoulder, elbow, wrist pitch). R_c, p_c: optical frame pose in the wrist link frame."""

    def __init__(self, ik, R_c, p_c):
        self.ik, self.R_c, self.p_c = ik, np.asarray(R_c, float), np.asarray(p_c, float)

    @classmethod
    def from_mirror(cls, ik, mirror, joints=("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"), q=(0.2, 0.3, 0.6, 0.4)):
        """Read the camera pose in the wrist link frame from the mirror model (any joint state works)."""
        import mujoco
        mirror.set_joints(joints, q); mirror.update(); m, d = mirror.model, mirror.data; b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "wrist_link")
        Wr, Wo = d.xmat[b].reshape(3, 3), d.xpos[b].copy(); R, t = mirror.camera_pose()
        return cls(ik, Wr.T @ R, Wr.T @ (t - Wo))

    def pose(self, q):
        q = np.atleast_2d(np.asarray(q, float)); ik = self.ik; d, q1, q2, q4 = q.T
        R1, R2 = _rz(q1), _rz(q1 + q2); Rw = ik.R_w[None]; W = R2 @ Rw @ _ry(q4)
        o = ik.p_lift[None] + np.stack([np.zeros_like(d), np.zeros_like(d), d], -1) + ik.p_sh[None] + np.einsum("nij,j->ni", R1, ik.p_el) + np.einsum("nij,j->ni", R2, ik.p_w)
        return o + np.einsum("nij,j->ni", W, self.p_c), W @ self.R_c


def _lm(fk, tgt, x, P, S, A, w_az, iters, lo, hi):
    n = len(P)

    def res(x):
        pos, R = fk.pose(np.c_[x, P]); z = R[:, :, 2]; r = tgt[None] - (pos + S[:, None] * z)
        az = np.arctan2(z[:, 1], z[:, 0]); da = np.angle(np.exp(1j * (az - A)))
        return np.c_[r, w_az * da]
    lam = np.full(n, 1e-2)
    for _ in range(iters):
        r0 = res(x); J = np.zeros((n, 4, 3))
        for k in range(3):
            xp = x.copy(); xp[:, k] += 1e-5; J[:, :, k] = (res(xp) - r0) / 1e-5
        JT = np.swapaxes(J, 1, 2); H = JT @ J + lam[:, None, None] * np.eye(3)[None]; g = JT @ r0[:, :, None]
        step = -np.linalg.solve(H, g)[:, :, 0]; xn = np.clip(x + np.clip(step, -0.3, 0.3), lo, hi); rn = res(xn)
        better = (rn ** 2).sum(1) < (r0 ** 2).sum(1); x = np.where(better[:, None], xn, x); lam = np.where(better, lam * 0.5, lam * 4)
    return x, res(x)


def solve_views(fk, target, pitches, standoffs, azimuths, seeds=16, iters=40, tol=1.5e-3, w_az=0.03, limits=None, rng=None):
    """Candidate camera poses (base_link frame) with `target` on the optical axis at each standoff. Variables (lift, q1, q2) per candidate, wrist pitch fixed,
    azimuth (of the optical axis in the horizontal plane) only softly preferred. Returns dict of arrays q, pos, zaxis, standoff, pitch, az_pref, residual."""
    rng = rng or np.random.default_rng(0); ik = fk.ik; lim = ik.limits if limits is None else limits
    P, S, A = np.meshgrid(pitches, standoffs, azimuths, indexing="ij"); P, S, A = (np.repeat(x.ravel(), seeds) for x in (P, S, A)); n = len(P)
    x = np.stack([rng.uniform(lim[0, 0], lim[0, 1], n), rng.uniform(lim[1, 0], lim[1, 1], n), rng.uniform(lim[2, 0], lim[2, 1], n)], 1)
    x, r = _lm(fk, np.asarray(target, float), x, P, S, A, w_az, iters, lim[:3, 0], lim[:3, 1]); ok = np.linalg.norm(r[:, :3], axis=1) < tol; q = np.c_[x, P][ok]; pos, R = fk.pose(q)
    return dict(q=q, pos=pos, zaxis=R[:, :, 2], R=R, standoff=S[ok], pitch=P[ok], az_pref=A[ok], residual=np.linalg.norm(r[ok, :3], axis=1))


def solve_views_seeded(fk, target, n_samples=60000, dist=(0.08, 0.28), standoff=(0.10, 0.25), max_angle_deg=25.0, max_seeds=3000, iters=30, tol=1.5e-3, limits=None, rng=None):
    """Diverse candidate poses: random joint samples whose camera already looks towards the target (within max_angle) at a usable distance are refined
    (wrist pitch kept, the target moved onto the optical axis at the clipped standoff, azimuth free). Covers lift x wrist pitch (-90..+90) x azimuth x standoff."""
    rng = rng or np.random.default_rng(0); ik = fk.ik; lim = ik.limits if limits is None else limits; tgt = np.asarray(target, float)
    q = np.stack([rng.uniform(lim[k, 0], lim[k, 1], n_samples) for k in range(4)], 1); pos, R = fk.pose(q); v = tgt[None] - pos; L = np.linalg.norm(v, axis=1)
    cosang = np.einsum("ni,ni->n", R[:, :, 2], v) / np.maximum(L, 1e-9); keep = (L >= dist[0]) & (L <= dist[1]) & (cosang >= np.cos(np.radians(max_angle_deg)))
    q = q[keep]; L = L[keep]
    if len(q) > max_seeds: sel = rng.choice(len(q), max_seeds, replace=False); q, L = q[sel], L[sel]
    if len(q) == 0: return dict(q=np.zeros((0, 4)), pos=np.zeros((0, 3)), zaxis=np.zeros((0, 3)), R=np.zeros((0, 3, 3)), standoff=np.zeros(0), pitch=np.zeros(0), residual=np.zeros(0))
    S = np.clip(L, standoff[0], standoff[1]); x, r = _lm(fk, tgt, q[:, :3].copy(), q[:, 3], S, np.zeros(len(q)), 0.0, iters, lim[:3, 0], lim[:3, 1])
    ok = np.linalg.norm(r[:, :3], axis=1) < tol; qq = np.c_[x, q[:, 3]][ok]; pos, R = fk.pose(qq)
    return dict(q=qq, pos=pos, zaxis=R[:, :, 2], R=R, standoff=S[ok], pitch=q[ok, 3], residual=np.linalg.norm(r[ok, :3], axis=1))


class VoxelOccupancy:
    """Occupancy of a point cloud on a regular grid (voxel size `vs`)."""

    def __init__(self, pts, vs=0.005):
        self.vs = vs; self.keys = set(map(tuple, np.floor(np.asarray(pts, float) / vs).astype(int)))

    def occupied(self, p):
        return tuple(np.floor(np.asarray(p, float) / self.vs).astype(int)) in self.keys


def visibility(cam_pos, samples, occ, ignore_line=None, ignore_r=0.006, step=0.004, stop_short=0.006):
    """Fraction of the sample points (3-D, on the petiole) visible from cam_pos: the ray camera -> sample is marched in `step` increments and must not
    meet an occupied voxel before `stop_short` of the sample; voxels within `ignore_r` of the line `ignore_line` = (p0, unit d) (the petiole itself) are ignored."""
    vis = 0
    for s in samples:
        v = s - cam_pos; L = np.linalg.norm(v); u = v / L; ok = True
        for t in np.arange(0.02, L - stop_short, step):
            p = cam_pos + t * u
            if occ.occupied(p):
                if ignore_line is not None:
                    p0, d = ignore_line
                    if np.linalg.norm(np.cross(p - p0, d)) <= ignore_r: continue
                ok = False; break
        vis += ok
    return vis / max(len(samples), 1)


class ObstacleField:
    """Static plant geometry for the arm-vs-plant collision check. rigid: points with radii (stem capsules, nodes, trusses, fruit: must keep `rigid_margin`);
    soft: leaf / calyx vertex cloud (must keep `soft_margin` except inside the target-leaf region the camera may approach)."""

    def __init__(self, rigid_pts, rigid_r, soft_pts, rigid_margin=0.003, soft_margin=0.002):
        self.rp, self.rr = np.asarray(rigid_pts, float), np.asarray(rigid_r, float); self.sp = np.asarray(soft_pts, float)
        self.rt = cKDTree(self.rp) if len(self.rp) else None; self.st = cKDTree(self.sp) if len(self.sp) else None
        self.rmax = float(self.rr.max()) if len(self.rr) else 0.0; self.rm, self.sm = rigid_margin, soft_margin

    @classmethod
    def from_mirror(cls, mirror, region=((-1.0, 6.0), (-1.4, 1.4)), soft_stride=6, step=0.003):
        """Collect the plant geoms of the MJCF (bodies plant_*, petiole_body_*, leaf_*): capsules, spheres, ellipsoids -> rigid points; meshes -> soft vertices."""
        import mujoco
        m, d = mirror.model, mirror.data; rp, rr, sp = [], [], []
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g]); name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""; ty = int(m.geom_type[g])
            if not (name.startswith("plant_") or name.startswith("leaf_")): continue
            if int(m.geom_group[g]) == 3 or (int(m.geom_contype[g]) == 2 and ty != int(mujoco.mjtGeom.mjGEOM_MESH)): continue          # hidden collision capsules / landing spheres
            c = d.geom_xpos[g]
            if not (region[0][0] <= c[0] <= region[0][1] and region[1][0] <= c[1] <= region[1][1]): continue
            Rm = d.geom_xmat[g].reshape(3, 3); sz = m.geom_size[g]
            if ty == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
                a = Rm[:, 2] * sz[1]; n = max(int(2 * sz[1] / step), 2); t = np.linspace(-1, 1, n)[:, None]; rp.append(c + t * a); rr.append(np.full(n, sz[0]))
            elif ty in (int(mujoco.mjtGeom.mjGEOM_SPHERE), int(mujoco.mjtGeom.mjGEOM_ELLIPSOID)):
                rp.append(c[None]); rr.append(np.array([float(np.max(sz[:3]))]))
            elif ty == int(mujoco.mjtGeom.mjGEOM_MESH):
                di = int(m.geom_dataid[g]); V = m.mesh_vert[m.mesh_vertadr[di]:m.mesh_vertadr[di] + m.mesh_vertnum[di]][::soft_stride]; sp.append(V @ Rm.T + c)
        return cls(np.vstack(rp) if rp else np.zeros((0, 3)), np.concatenate(rr) if rr else np.zeros(0), np.vstack(sp) if sp else np.zeros((0, 3)))

    def check(self, V, ignore=None):
        """V (M,3) arm surface points (world). ignore = (center, radius): soft points inside are the target leaf region (not counted).
        Returns (ok, rigid_gap, soft_gap) with gap = min distance minus radius (rigid) / min distance (soft)."""
        rg = sg = np.inf
        if self.rt is not None:
            dd, ii = self.rt.query(V, k=min(3, len(self.rp)), distance_upper_bound=self.rmax + 0.06)
            dd = np.atleast_2d(dd.T).T if dd.ndim == 1 else dd; ii = np.atleast_2d(ii.T).T if ii.ndim == 1 else ii
            ok = np.isfinite(dd); rad = np.where(ok, self.rr[np.where(ok, ii, 0)], 0.0); g = np.where(ok, dd - rad, np.inf); rg = float(g.min()) if g.size else np.inf
        if self.st is not None:
            dd, ii = self.st.query(V, k=1, distance_upper_bound=0.05)
            ok = np.isfinite(dd)
            if ignore is not None and ok.any():
                far = np.linalg.norm(self.sp[np.where(ok, ii, 0)] - np.asarray(ignore[0]), axis=1) > ignore[1]; ok &= far
            sg = float(dd[ok].min()) if ok.any() else np.inf
        return (rg >= self.rm and sg >= self.sm), rg, sg
