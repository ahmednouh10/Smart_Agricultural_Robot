#!/usr/bin/env python3
"""Phase 1 analysis (pure numpy, seconds, no ROS, no GPU): how much of the robot's OWN wrist/blade body would the stock MoveIt
self filter leave in the octomap?

What MoveIt 2.5.10 does (verified from the installed libmoveit_mesh_filter shader string + upstream humble source, see OCTOMAP_DESIGN.md 3):
  * the self filter renders the robot's COLLISION shapes (link->getShapes()), padded by padding_offset (+ padding_scale * 0.00317 * z^2);
  * a depth pixel is 'background' (becomes an occupied voxel) when the sensor depth is NEARER than the rendered model depth, or when no
    model surface is rendered on that ray; it is ignored when it lies on/behind the model surface (label shape / shadow).
This script casts the 640x360 D405 pixel rays against the real VISUAL meshes (wrist_cutter, right/left blade) and against the padded
COLLISION boxes (URDF), and counts the pixels where the visible robot surface is nearer than the padded collision box = stamped.
The wrist collision box is assumed NOT to hide anything: the camera sits INSIDE it and only front faces are drawn (INFERRED, must be
tested in Phase 2; if it were wrong the octomap would be empty beyond about 80 mm, an easy failure signature).  Source numbers are read from the URDF xacro and the STL meshes; the only typed
numbers are the simulated D405 model (640x360, 87x58 deg, depth 0.07-0.50 m, from d405_sim_camera / PERCEPTION_DESIGN).
Padding is modelled as a uniform inflation of each box by padding_offset (the real filter moves vertices along their normals).

Run: python3 self_filter_check.py [--near 0.08] [--json out.json]   (default near = 0.07 = the sensor minimum)
"""
import json
import math
import os
import re
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", "..", ".."))
DESC = os.path.join(ROOT, "ros2_ws", "src", "greenhouse_robot_description")
XACRO = open(os.path.join(DESC, "urdf", "greenhouse_robot_body.xacro")).read()
W, H, HFOV, VFOV, ZMIN, ZMAX = 640, 360, 87.0, 58.0, 0.07, 0.50


def floats(s):
    return np.array([float(v) for v in s.split()])


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_rot(a, q):
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def joint_origin(name):
    m = re.search(r'<joint name="%s".*?<origin xyz="([^"]+)"' % re.escape(name), XACRO, re.S)
    return floats(m.group(1))


def link_geom(link):
    blk = re.search(r'<link name="%s">(.*?)</link>' % link, XACRO, re.S).group(1)
    vis = re.search(r'<visual>.*?<origin xyz="([^"]+)" rpy="([^"]+)"/>.*?filename="[^"]*/([^"/]+\.stl)"', blk, re.S)
    col = re.search(r'<collision>.*?<origin xyz="([^"]+)" rpy="([^"]+)"/>.*?<box size="([^"]+)"', blk, re.S)
    return dict(vis_xyz=floats(vis.group(1)), vis_rpy=floats(vis.group(2)), mesh=vis.group(3),
                col_xyz=floats(col.group(1)), col_rpy=floats(col.group(2)), col_size=floats(col.group(3)))


def load_stl(name):
    b = open(os.path.join(DESC, "meshes", name), "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def place(tris, R, t):
    return tris @ R.T + t


def ray_tri(o, d, tris, chunk=500):
    """Nearest FRONT-face hit per ray (d.x = 1, so t = depth along the optical axis); Moller-Trumbore, vectorised.
    Back faces are skipped like the MuJoCo renderer and the MoveIt mesh filter do (camera inside a closed mesh sees nothing of it)."""
    out = np.full(len(d), np.inf)
    v0, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    nrm = np.cross(e1, e2)  # STL winding: counter-clockwise seen from outside = outward normal
    for i in range(0, len(tris), chunk):
        a, b, c, nn = v0[i:i + chunk], e1[i:i + chunk], e2[i:i + chunk], nrm[i:i + chunk]
        p = np.cross(d[:, None, :], c[None, :, :])
        det = np.einsum("tk,rtk->rt", b, p)
        ok = np.abs(det) > 1e-14
        inv = np.where(ok, 1.0 / np.where(ok, det, 1), 0)
        s = o - a
        u = np.einsum("tk,rtk->rt", s, p) * inv
        q = np.cross(s, b)
        v = np.einsum("rk,tk->rt", d, q) * inv
        t = np.einsum("tk,tk->t", c, q)[None, :] * inv
        front = np.einsum("rk,tk->rt", d, nn) < 0  # single-sided: only faces whose outward normal looks at the camera
        hit = ok & front & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6)
        out = np.minimum(out, np.where(hit, t, np.inf).min(axis=1))
    return out


def ray_obb(o, d, R, c, size, pad):
    """Depth of the face a ray enters on an oriented box inflated by pad; inf if missed or the origin is inside."""
    oo = (o - c) @ R
    dd = d @ R
    h = size / 2 + pad
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-h - oo) / dd
        t2 = (h - oo) / dd
    tn = np.nanmax(np.minimum(t1, t2), axis=1)
    tf = np.nanmin(np.maximum(t1, t2), axis=1)
    return np.where((tn <= tf) & (tn > 0), tn, np.inf)


def main():
    cam = joint_origin("camera_joint")
    fx = (W / 2) / math.tan(math.radians(HFOV / 2))
    fy = (H / 2) / math.tan(math.radians(VFOV / 2))
    near = float(sys.argv[sys.argv.index("--near") + 1]) if "--near" in sys.argv else ZMIN  # near_clipping_plane_distance of the updater
    st = 3  # every 3rd pixel; pixel counts are scaled back by st^2
    px, py = np.meshgrid(np.arange(0, W, st) + 0.5, np.arange(0, H, st) + 0.5)
    # wrist frame: x forward (= optical z), image right = -y, image down = -z
    d = np.stack([np.ones(px.size), -(px.ravel() - W / 2) / fx, -(py.ravel() - H / 2) / fy], axis=1)
    wr, rb, lb = link_geom("wrist_link"), link_geom("right_blade_link"), link_geom("left_blade_link")
    Rj, Lj = joint_origin("right_blade_joint"), joint_origin("left_blade_joint")
    wrist_tris = place(load_stl(wr["mesh"]), rpy(*wr["vis_rpy"]), wr["vis_xyz"])
    wbox_R, wbox_c, wbox_s = rpy(*wr["col_rpy"]), wr["col_xyz"], wr["col_size"]
    res = dict(camera_xyz_mm=(cam * 1e3).round(1).tolist(), rays=int(len(d)), pixel_stride=st,
               camera_inside_wrist_collision_box=bool(np.all(np.abs(cam - wbox_c) < wbox_s / 2)),
               wrist_box_front_face_ahead_of_lens_mm=round(float(wbox_c[0] + wbox_s[0] / 2 - cam[0]) * 1e3, 1), cases=[])
    for q in (0.0, 0.1745):
        Rr, Rl = axis_rot(np.array([0, 0, -1.0]), q), axis_rot(np.array([0, 0, 1.0]), q)
        bodies = {
            "right_blade": (place(load_stl(rb["mesh"]), Rr @ rpy(*rb["vis_rpy"]), Rr @ rb["vis_xyz"] + Rj),
                            Rr @ rpy(*rb["col_rpy"]), Rr @ rb["col_xyz"] + Rj, rb["col_size"]),
            "left_blade": (place(load_stl(lb["mesh"]), Rl @ rpy(*lb["vis_rpy"]), Rl @ lb["vis_xyz"] + Lj),
                           Rl @ rpy(*lb["col_rpy"]), Rl @ lb["col_xyz"] + Lj, lb["col_size"])}
        t_body = {k: ray_tri(cam, d, v[0]) for k, v in bodies.items()}
        t_body["wrist"] = ray_tri(cam, d, wrist_tris)
        names = list(t_body)
        T = np.stack([t_body[k] for k in names], axis=1)
        first, tvis = np.argmin(T, axis=1), T.min(axis=1)
        inrange = np.isfinite(tvis) & (tvis >= near) & (tvis <= ZMAX)
        rows_px = np.repeat(np.arange(0, H, st) + 0.5, len(np.arange(0, W, st)))  # pixel row of each ray
        cols_px = np.tile(np.arange(0, W, st) + 0.5, len(np.arange(0, H, st)))
        for pad in (0.0, 0.005, 0.01, 0.02, 0.03):
            row = dict(blade_q_rad=q, padding_m=pad, bodies={})
            tbox = {k: ray_obb(cam, d, v[1], v[2], v[3], pad) for k, v in bodies.items()}
            # the wrist collision box is NOT in the model depth: the camera is inside it and only front faces are drawn (INFERRED)
            tm = np.min(np.stack([tbox["right_blade"], tbox["left_blade"]], axis=1), axis=1)
            leak = inrange & (tvis < tm - 1e-4)
            row["masked_image_fraction"] = round(float(np.isfinite(tm).mean()), 4)  # rays that enter a padded blade box (everything behind is ignored)
            tcp = joint_origin("tcp_joint")
            for so in (0.12, 0.08, 0.03, 0.0):  # is the cut point on its own camera ray hidden behind a padded blade box?
                pt = tcp + np.array([so, 0, 0]); dr = (pt - cam) / (pt - cam)[0]; ts = float(ray_obb(cam, dr[None, :], bodies["right_blade"][1], bodies["right_blade"][2], bodies["right_blade"][3], pad)[0])
                tl = float(ray_obb(cam, dr[None, :], bodies["left_blade"][1], bodies["left_blade"][2], bodies["left_blade"][3], pad)[0])
                row.setdefault("cut_point_masked", {})["standoff_%dmm" % round(so * 1e3)] = bool(min(ts, tl) < (pt - cam)[0])
            for i, n in enumerate(names):
                sel = inrange & (first == i)
                e = dict(visible_pixels=int(sel.sum() * st * st), stamped_pixels=int((leak & sel).sum() * st * st))
                if sel.any():
                    e["visible_depth_mm"] = [round(float(tvis[sel].min()) * 1e3, 1), round(float(tvis[sel].max()) * 1e3, 1)]
                    e["visible_rows"] = [int(rows_px[sel].min()), int(rows_px[sel].max())]
                    e["visible_cols"] = [int(cols_px[sel].min()), int(cols_px[sel].max())]
                if (leak & sel).any():
                    P = cam + d[leak & sel] * tvis[leak & sel][:, None]  # points in the wrist frame
                    for r in (0.005, 0.010):
                        e["voxels_%dmm" % round(r * 1e3)] = int(len({tuple(v) for v in np.floor(P / r).astype(int)}))
                row["bodies"][n] = e
            res["cases"].append(row)
    if "--json" in sys.argv:
        json.dump(res, open(sys.argv[sys.argv.index("--json") + 1], "w"), indent=1)
    print("camera inside the wrist collision box:", res["camera_inside_wrist_collision_box"],
          "| wrist box front face ahead of the lens [mm]:", res["wrist_box_front_face_ahead_of_lens_mm"])
    for c in res["cases"]:
        s = "  ".join("%s %d/%d px (%s vox@5mm)" % (n, v["stamped_pixels"], v["visible_pixels"], v.get("voxels_5mm", 0)) for n, v in c["bodies"].items())
        print("q=%.4f padding %4.1f mm  masked image %5.1f %%  cut point hidden %s  stamped/visible: %s" % (
            c["blade_q_rad"], c["padding_m"] * 1e3, 100 * c["masked_image_fraction"], c["cut_point_masked"], s))
    c0 = res["cases"][0]["bodies"]
    for n, v in c0.items():
        print(n, "visible depth mm", v.get("visible_depth_mm"), "rows", v.get("visible_rows"), "cols", v.get("visible_cols"))


if __name__ == "__main__":
    main()
