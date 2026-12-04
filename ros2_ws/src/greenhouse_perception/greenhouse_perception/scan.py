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
