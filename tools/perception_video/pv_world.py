"""GPU rendering of the simulated greenhouse for the video: the SAME generated MJCF as the physics runs (photo-textured leaves), posed kinematically
(base pose + arm joints, no stepping, exactly like the perception mirror model), rendered offscreen with NVIDIA EGL.
Set PERCEPTION_RENDERER=nvidia (or leave it unset) BEFORE importing this module: greenhouse_perception.mirror selects the EGL vendor at import."""
import math
import os

os.environ.setdefault("PERCEPTION_RENDERER", "nvidia")
if os.environ["PERCEPTION_RENDERER"] != "nvidia": raise SystemExit("the video is rendered on the NVIDIA GPU only")

import pv_data as D  # noqa: E402  (puts greenhouse_perception on sys.path)
from greenhouse_perception.mirror import ARM_JOINTS, MirrorModel, load_model  # noqa: E402  (selects NVIDIA EGL BEFORE mujoco is imported)

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from greenhouse_perception.scan import ViewPlanner  # noqa: E402


class World:
    def __init__(self, mjcf=D.MJCF):
        self.m = load_model(mjcf); self.m.vis.global_.offwidth = 1280; self.m.vis.global_.offheight = 720
        self.mir = MirrorModel(model=self.m); self.d = self.mir.data; self.man = D.jl(os.path.splitext(mjcf)[0] + ".aisle.json"); self._r = {}
        self.ext = float(self.m.stat.extent); self.fovy_free = float(self.m.vis.global_.fovy); self.fovy_wrist = float(self.m.cam_fovy[self.mir.cam_id])
        self.q_home = np.array([self.mir._qpos_home[self.mir._jadr[j]] for j in ARM_JOINTS])
        self.cfg = yaml.safe_load(open(D.WT + "/ros2_ws/src/greenhouse_robot_mujoco/config/tomato_aisle.yaml"))
        stems = [self.m.body_pos[b][:2] for b in range(self.m.nbody) if (mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY, b) or "").startswith("plant_")]
        self.vp = ViewPlanner(self.mir, stems)
        self.targets = {x["id"]: (x, a) for a in self.man["areas"] for s in ("left", "right") for x in a["sides"][s]}

    # ---------------------------------------------------------------------------------------------- state
    def pose(self, base_xyw, q):
        self.mir.set_base_pose(*base_xyw); self.mir.set_joints(ARM_JOINTS, q); self.mir.update()

    def renderer(self, w, h):
        if (w, h) not in self._r: self._r[(w, h)] = mujoco.Renderer(self.m, h, w)
        return self._r[(w, h)]

    # ---------------------------------------------------------------------------------------------- rendering
    def wrist(self, w=704, h=396):
        r = self.renderer(w, h); self.m.vis.map.znear = 0.03 / self.ext; self.m.vis.map.zfar = 3.0 / self.ext
        r.update_scene(self.d, camera=self.mir.cam_id); return r.render().copy()

    def free(self, w, h, lookat, dist, az, el, scene_option=None):
        cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE; cam.lookat[:] = lookat; cam.distance = dist; cam.azimuth = az; cam.elevation = el
        self.m.vis.map.znear = 0.02 / self.ext; self.m.vis.map.zfar = 30.0 / self.ext
        r = self.renderer(w, h)
        if scene_option is None: r.update_scene(self.d, camera=cam)
        else: r.update_scene(self.d, camera=cam, scene_option=scene_option)
        return r.render().copy()

    @staticmethod
    def free_cam_geometry(lookat, dist, az, el):
        a, e = math.radians(az), math.radians(el)
        f = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]); right = np.cross(f, [0, 0, 1.0]); right /= np.linalg.norm(right)
        up = np.cross(right, f); return np.asarray(lookat, float) - dist * f, f, right, up

    def project_free(self, P, w, h, lookat, dist, az, el):
        pos, f, right, up = self.free_cam_geometry(lookat, dist, az, el); fy = (h / 2) / math.tan(math.radians(self.fovy_free) / 2)
        q = np.atleast_2d(P) - pos; z = q @ f; return np.stack([w / 2 + fy * (q @ right) / z, h / 2 - fy * (q @ up) / z], 1), z

    def project_wrist(self, P, w, h):
        R, t = self.mir.camera_pose(); fy = (h / 2) / math.tan(math.radians(self.fovy_wrist) / 2); pc = (R.T @ (np.atleast_2d(P) - t).T).T
        return np.stack([w / 2 + fy * pc[:, 0] / pc[:, 2], h / 2 + fy * pc[:, 1] / pc[:, 2]], 1), pc[:, 2]

    # ---------------------------------------------------------------------------------------------- scan views from several stops (amendment A3)
    def nominal(self, area, side, tid):
        L = self.man["layout"]; sg = 1 if side == "left" else -1; pl = int(area["target_plants"][side][-2:])
        xs = L["plants_left_x" if side == "left" else "plants_right_x"][pl]; zc = self.cfg["target"]["cut_heights"][int(tid[-1]) - 1]
        return np.array([xs, sg * (L["stem_line_y"] - 0.10), zc - 0.04]), -90.0 * sg

    def scan_views(self, tid, dxs):
        """The first feasible scan view (same planner as optionb_multistop.scan_stop, no ground truth) of target `tid` from each stop: dict per stop."""
        x, area = self.targets[tid]; nom, az = self.nominal(area, x["side"], tid); sp = area["stop_pose"]; pd = np.array(x["petiole_dir_world"]); pd = pd / np.linalg.norm(pd); out = []
        for dx in dxs:
            st = dict(x=sp["x"] + dx, y=sp["y"], yaw=sp["yaw"]); self.mir.set_base_pose(st["x"], st["y"], st["yaw"]); self.mir.update(); got = None
            for fb in (False, True):
                for so, off in self.vp.candidates(az, fb):
                    ok, q, err, dist = self.vp.solve_candidate(st, nom, az, so, off)
                    if ok: got = (so, off, q, dist); break
                if got: break
            if got is None: out.append(dict(dx=dx, stop=st, ok=False)); continue
            so, off, q, dist = got; self.pose((st["x"], st["y"], st["yaw"]), q); R, t = self.mir.camera_pose()
            out.append(dict(dx=dx, stop=st, ok=True, q=np.array(q), standoff=so, off=off, cam_pos=t.copy(), cam_fwd=R[:, 2].copy(),
                            angle_deg=math.degrees(math.acos(min(1.0, abs(float(R[:, 2] @ pd)))))))
        return out
