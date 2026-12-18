#!/usr/bin/env python3
"""Close-up bench (simulation, no mission): for every target leaf of a recorded camera run, plan the close-ups with what the robot had seen at that stop, render each planned
picture (simulated D405) and measure the cut point. Compares viewpoint settings in minutes instead of one mission per try. The plants stand as recorded, the arm is placed
without contact, so the numbers are for TUNING, not a result. The start (joint, direction) = truth + the size of error the scan step makes (8 mm, 8 deg), fixed seed.
usage: close_up_bench.py <run dir> <stop 1-3> [n_views] [cfg json]...   (yolo venv, workspace sourced, NVIDIA EGL)"""
import glob, json, os, re, sys
os.environ.setdefault("MUJOCO_GL", "egl"); os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", "/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
import numpy as np
from greenhouse_a5_bringup import cam_gateway_core as C
from greenhouse_perception.camera_model import Intrinsics
from greenhouse_perception.d405_noise import D405Noise, FIELD_2026_12_17
from greenhouse_perception.mirror import MirrorModel

ARM = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")


class Replay:
    """The recorded scene of a run at any time, seen by the simulated camera."""

    def __init__(self, run):
        self.R = os.path.join(os.path.expanduser(run), ""); h = json.load(open(self.R + "leaf_cut.header.json")); self.m = MirrorModel(h["mjcf_source"], size=(848, 480), zfar_m=12.0); n = h["row_len"]
        A = np.memmap(self.R + "leaf_cut.bin", dtype="<f8", mode="r"); self.A = A[:len(A) // n * n].reshape(-1, n); self.nq = h["nq"]; self.t = self.A[:, 0]; self.intr = Intrinsics.from_fovy(848, 480)
        self.noise = D405Noise(1, self.intr.fx, **FIELD_2026_12_17); self.kin, self.fk = C.make_camera_fk(open(self.R + "model/robot_mission.urdf").read()); self.ct = C.camera_in_tool(self.kin, self.fk)
        self.man = json.load(open(self.R + "model/robot_mission.aisle.json"))

    def state(self, t, q=None):
        self.m.data.qpos[:] = self.A[min(np.searchsorted(self.t, t), len(self.t) - 1), 1:1 + self.nq]
        if q is not None: self.m.set_joints(ARM, q)
        self.m.update(); R, p = self.m.camera_pose(); T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p; return T

    def picture(self, frames=1):
        rgb = self.m.render_color().copy(); d = self.m.render_depth().copy(); Z = [self.noise.depth(d, rgb) for _ in range(frames)]; z = C.fuse_depth(Z) if frames > 1 else Z[0]
        return rgb, C.without_own_gripper(np.where((z > 0.05) & (z < 0.6), z, np.nan), self.intr, self.ct)


def main():
    s = Replay(sys.argv[1]); stop = int(sys.argv[2]); nv = int(sys.argv[3]) if len(sys.argv) > 3 else 4; cfgs = [json.loads(c) for c in sys.argv[4:]] or [{}]; area = s.man["areas"][stop - 1]; seen = C.Seen(); t0 = None
    for f in sorted(glob.glob(s.R + "scan_*.npz"), key=lambda f: int(re.search(r"_(\d+)\.npz", f)[1])):
        z = np.load(f)
        if abs(z["cam"][0, 3] - area["stop_pose"]["x"]) > 0.8: continue
        t0 = int(re.search(r"_(\d+)\.npz", f)[1]) / 1e3; T = s.state(t0); d = z["depth_mm"] / 1000.0; seen.add(C.cloud_from_depth(C.without_own_gripper(np.where(d > 0, d, np.nan), s.intr, s.ct), s.intr, T, 2, 0.5))
    if t0 is None: print("no scan pictures at stop", stop); return
    s.state(t0); bp, bq = s.m.body_world("base_link", [0, 0, 0]), np.stack([s.m.body_world("base_link", e) for e in np.eye(3)], 1); bR = bq - bp[:, None]; rng = np.random.default_rng(stop)
    import time
    for side in area["sides"].values():
        for t in side:
            J0, d0 = np.array(t["petiole_base_world"]), np.array(t["petiole_dir_world"]); e = rng.normal(0, 1, 3); J = J0 + 0.008 * e / np.linalg.norm(e); w = np.cross(d0, rng.normal(0, 1, 3)); d = d0 + np.tan(np.radians(8)) * w / np.linalg.norm(w); d /= np.linalg.norm(d)
            for c in cfgs:
                cfg = C.CamConfig(stem_line_y=0.46, **c); tr = C.Track(t["id"], "left" if J[1] > 0 else "right", J + 0.016 * d, J, d, np.array(t["stem_xy_world"])); V = [v for v in C.close_up_views(s.kin, s.fk, tr, bp, bR, seen, cfg) if v["visible"] >= 0.15][:nv]; out = []; cuts = []
                for v in V:
                    T = s.state(t0, v["q"]); _, depth = s.picture(5); k0 = time.time(); r, why, note = C.refine_cut_trace(depth, s.intr, T, tr, cfg); tag = f"{time.time() - k0:.1f} s vis {v['visible']:.1f} split {v['split']:.2f} push {v['push']}"
                    if r is None: out.append(f"{tag}: no ({note[:38]})")
                    else: P = np.array(t["petiole_curve_world"]); ax = 1e3 * np.min(np.linalg.norm(P - r["cut"], axis=1)); al = 1e3 * np.linalg.norm(r["cut"] - np.array(t["cut_point_world"])); cuts.append(r["cut"]); out.append(f"{tag}: CUT {al:.1f} mm from the true cut")
                print(f"{t['id']} gap {t['gap_mm']:.0f} {json.dumps(c)} answers {len(cuts)}/{len(V)} | " + " | ".join(out), flush=True)


if __name__ == "__main__":
    main()
