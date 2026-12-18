"""Mirror renderer: the SAME generated MJCF as the physics process, posed from ROS state (no stepping), rendered offscreen.

The physics runs in mujoco_ros2_control (real time). Rendering there would cost real time, so this model only mirrors the
state: /joint_states -> hinge / slide qpos, /ground_truth -> the base free joint, /leaf_states -> the target-leaf free joints;
then mj_kinematics + mj_camlight (no dynamics) and the MJCF camera `d405_color` renders colour + depth.
Not mirrored (not published): the compliant petiole slides and the rachis hinges of the target leaves stay at their design
values (the leaf is drawn undeflected). Ground truth for the evaluation is therefore computed from THIS model's state, which
is exactly what the camera sees.

GL: NVIDIA EGL (default) or Mesa llvmpipe, see PERCEPTION_RENDERER below; never the AMD iGPU.
"""
import os
import re

# Renderer switch (amendment A2): PERCEPTION_RENDERER = nvidia (default: NVIDIA EGL, the RTX GPU) | llvmpipe (Mesa software rasteriser on the CPU,
# used by the unit tests for determinism and as the fallback). The AMD iGPU (radeonsi) is never selected: it soft-locked the laptop on 2026-12-04.
# Set BEFORE mujoco is imported.
RENDERER = os.environ.get("PERCEPTION_RENDERER", "nvidia")
os.environ["MUJOCO_GL"] = "egl"
if RENDERER == "nvidia":
    os.environ.update({"__GLX_VENDOR_LIBRARY_NAME": "nvidia", "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
                       "LIBGL_ALWAYS_SOFTWARE": "0", "MUJOCO_EGL_DEVICE_ID": "0"})
    os.environ.pop("GALLIUM_DRIVER", None)
elif RENDERER == "llvmpipe":
    os.environ.update({"__GLX_VENDOR_LIBRARY_NAME": "mesa", "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/50_mesa.json",
                       "LIBGL_ALWAYS_SOFTWARE": "1", "GALLIUM_DRIVER": "llvmpipe"}); os.environ.setdefault("LP_NUM_THREADS", "4")
else:
    raise ValueError(f"PERCEPTION_RENDERER must be nvidia or llvmpipe, not {RENDERER}")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from .camera_model import D405_SIZE  # noqa: E402

ARM_JOINTS = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")


def strip_plugins(xml):
    """Remove the engine plugin of the leaf cutter (<extension> block and the sensor that instantiates it): the mirror has no
    dynamics and must not need the physics plugin library."""
    xml = re.sub(r"<extension>.*?</extension>", "", xml, flags=re.S)
    return re.sub(r"<plugin\b[^>]*/>", "", xml)


def load_model(mjcf_path):
    """MjModel of an MJCF without the physics plugins (a sibling file <mjcf>.mirror.xml is written: relative paths stay valid)."""
    xml = strip_plugins(open(mjcf_path).read()); out = mjcf_path + ".mirror.xml"
    if not os.path.exists(out) or open(out).read() != xml:
        open(out, "w").write(xml)
    return mujoco.MjModel.from_xml_path(out)


class MirrorModel:
    def __init__(self, mjcf_path=None, camera="d405_color", size=D405_SIZE, model=None, znear_m=0.03, zfar_m=3.0):
        self.model = model if model is not None else load_model(mjcf_path)
        m = self.model; self.data = mujoco.MjData(m); self.size = tuple(size)
        ext = float(m.stat.extent)                                         # znear / zfar are given relative to the model extent
        m.vis.map.znear = znear_m / ext; m.vis.map.zfar = zfar_m / ext
        self.cam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, camera)
        if self.cam_id < 0: raise ValueError(f"camera '{camera}' not in the MJCF (generate with --d405 on / --world tomato_aisle)")
        kf = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home")
        if kf >= 0: mujoco.mj_resetDataKeyframe(m, self.data, kf)
        self._qpos_home = self.data.qpos.copy()
        self._jadr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i): int(m.jnt_qposadr[i]) for i in range(m.njnt)
                      if int(m.jnt_type[i]) in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))}
        self._free = {}                                                    # body name -> qpos address of its free joint
        for i in range(m.njnt):
            if int(m.jnt_type[i]) == int(mujoco.mjtJoint.mjJNT_FREE):
                self._free[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.jnt_bodyid[i]))] = int(m.jnt_qposadr[i])
        m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), self.size[0]); m.vis.global_.offheight = max(int(m.vis.global_.offheight), self.size[1])
        self.renderer = mujoco.Renderer(m, self.size[1], self.size[0])
        self.update()

    # ------------------------------------------------------------------------------------------ state
    def set_joints(self, names, positions):
        for n, p in zip(names, positions):
            a = self._jadr.get(n)
            if a is not None: self.data.qpos[a] = p

    def set_free(self, body, pos, quat_wxyz):
        a = self._free.get(body)
        if a is None: return False
        self.data.qpos[a:a + 3] = pos; self.data.qpos[a + 3:a + 7] = quat_wxyz; return True

    def set_base_pose(self, x, y, yaw):
        """Base free joint for the footprint pose (x, y, yaw) from the home keyframe pose (footprint at the origin)."""
        a = self._free["base_link"]; q0 = self._qpos_home[a:a + 7]; c, s = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, -s], [s, c]]); self.data.qpos[a:a + 2] = np.array([x, y]) + R @ q0[:2]; self.data.qpos[a + 2] = q0[2]
        qz = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]); w, v = qz[0], qz[1:]; w0, v0 = q0[3], q0[4:7]
        self.data.qpos[a + 3] = w * w0 - v @ v0; self.data.qpos[a + 4:a + 7] = w * v0 + w0 * v + np.cross(v, v0)

    def update(self):
        mujoco.mj_kinematics(self.model, self.data); mujoco.mj_camlight(self.model, self.data)

    # ------------------------------------------------------------------------------------------ geometry
    def camera_pose(self):
        """(R, t): optical frame -> world (R columns: x right, y down, z forward)."""
        Rc = self.data.cam_xmat[self.cam_id].reshape(3, 3)               # MuJoCo camera: x right, y up, z backward
        return Rc @ np.diag([1.0, -1.0, -1.0]), self.data.cam_xpos[self.cam_id].copy()

    def body_world(self, body, local):
        b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body)
        return self.data.xpos[b] + self.data.xmat[b].reshape(3, 3) @ np.asarray(local, float)

    def site_world(self, site):
        s = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, site)
        return self.data.site_xpos[s].copy(), self.data.site_xmat[s].reshape(3, 3).copy()

    # ------------------------------------------------------------------------------------------ rendering
    def render_color(self, markers=()):
        """uint8 HxWx3. markers: [(xyz_world, radius_m)] magenta probe spheres drawn into the scene (rule P1 evidence), not part of the model."""
        r = self.renderer; r.update_scene(self.data, camera=self.cam_id)
        for xyz, rad in markers: self._marker(r.scene, xyz, rad)
        return r.render().copy()

    def render_depth(self):
        """float32 HxW, metres along the optical axis (>= zfar where nothing is hit). Costs one more render pass: call it on request."""
        r = self.renderer; r.enable_depth_rendering(); r.update_scene(self.data, camera=self.cam_id); d = r.render().copy(); r.disable_depth_rendering()
        return d

    def render_seg(self):
        """int32 HxW: geom id per pixel (-1 = none)."""
        r = self.renderer; r.enable_segmentation_rendering(); r.update_scene(self.data, camera=self.cam_id); sg = r.render().copy(); r.disable_segmentation_rendering()
        return np.where(sg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), sg[..., 0], -1).astype(np.int32)

    def render(self):
        """(rgb, depth): colour and depth (two passes)."""
        return self.render_color(), self.render_depth()

    @staticmethod
    def _marker(scene, xyz, rad):
        if scene.ngeom >= scene.maxgeom: return
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, int(mujoco.mjtGeom.mjGEOM_SPHERE), np.array([rad, 0, 0]), np.asarray(xyz, float), np.eye(3).flatten(), np.array([1.0, 0.0, 1.0, 1.0], np.float32))
        g.emission = 1.0; g.specular = 0.0; scene.ngeom += 1

    def geom_name_of_mesh(self, gid):
        m = self.model; d = int(m.geom_dataid[gid])
        return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, d) if d >= 0 else None

    def close(self):
        try: self.renderer.close()
        except Exception: pass
