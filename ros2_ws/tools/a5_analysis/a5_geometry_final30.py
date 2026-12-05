#!/usr/bin/env python3
"""A5 analysis 1: camera / TCP / blade geometry along the final 30 mm, and where visual feedback is valid.

Reads the CAD numbers from the committed xacro (through docs/architecture/proposed_a5/d405_geometry.py and the blade STL meshes) and the jaw capture
region from sim_results/perception/jaw_capture.json. Pure numpy. Writes docs/rnd/2026-12-05/drafts/servo/analysis/geometry_final30.json.

Frames: wrist_link (x = approach direction of the TCP, y = jaw-gap direction, z = vertical at pitch 0). The camera looks along wrist +x
(rpy of camera_joint = 0), so image depth = x, image horizontal = y, image vertical = z (DOWN in the image = -z).
Occlusion = the segment camera -> petiole point crosses a triangle of the (open) blade meshes. Labels: geometry VERIFIED from CAD files,
D405 image model = the simulated D405 (640 x 360, 87 x 58 deg), pixel numbers INFERRED from the pinhole model."""
import importlib.util
import math
import os
import re
import struct

import numpy as np

from _common import REPO, WS, XACRO_BODY, load_json, write_json

D405 = os.path.join(REPO, "docs", "architecture", "proposed_a5", "d405_geometry.py")
JAW = os.path.join(WS, "sim_results", "perception", "jaw_capture.json")
MESH = os.path.join(WS, "src", "greenhouse_robot_description", "meshes")
STANDOFFS_MM = (30, 20, 10, 0)
OFFSETS_MM = (0.0, 1.0, 2.39, 5.0, 8.0)


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def read_stl(path):
    b = open(path, "rb").read(); n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    return a["v"].reshape(-1, 3, 3).astype(float)


def seg_hits(p0, p1, tris, eps=1e-12):
    """Moller-Trumbore: does the segment p0 -> p1 cross any triangle of `tris` (N, 3, 3)? Returns the number of crossings."""
    d = p1 - p0; e1 = tris[:, 1] - tris[:, 0]; e2 = tris[:, 2] - tris[:, 0]
    h = np.cross(d, e2); a = np.einsum("ij,ij->i", e1, h); ok = np.abs(a) > eps
    f = np.where(ok, 1.0 / np.where(ok, a, 1.0), 0.0); s = p0 - tris[:, 0]
    u = f * np.einsum("ij,ij->i", s, h); q = np.cross(s, e1); v = f * (q @ d); t = f * np.einsum("ij,ij->i", e2, q)
    return int(np.sum(ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6) & (t < 1 - 1e-6)))


def blade_meshes(text, q_open):
    """Blade triangles in the wrist_link frame at blade opening q_open (rad; right rotates about -z, left about +z)."""
    out = {}
    for side, sgn in (("right", -1.0), ("left", +1.0)):
        piv = np.array([float(v) for v in re.search(r'<joint name="%s_blade_joint".*?<origin xyz="([^"]+)"' % side, text, re.S).group(1).split()])
        m = re.search(r'<link name="%s_blade_link">.*?<visual>\s*<origin xyz="([^"]+)" rpy="([^"]+)"' % side, text, re.S)
        vo = np.array([float(v) for v in m.group(1).split()]); vr = _rpy(*[float(v) for v in m.group(2).split()])
        V = read_stl(os.path.join(MESH, "%s_blade.stl" % side))
        Rj = _rz(sgn * q_open)
        out[side] = ((V @ vr.T + vo) @ Rj.T) + piv
    return out


def main():
    spec = importlib.util.spec_from_file_location("d405_geometry", D405); g = importlib.util.module_from_spec(spec); spec.loader.exec_module(g)
    text = open(XACRO_BODY).read()
    cam = np.array(g.joint_xyz(text, "camera_joint")); tcp = np.array(g.joint_xyz(text, "tcp_joint"))
    W, H, hf, vf, zmin = g.W, g.H, g.HFOV, g.VFOV, g.ZMIN
    fx = (W / 2) / math.tan(math.radians(hf / 2)); fy = (H / 2) / math.tan(math.radians(vf / 2))
    jaw = load_json(JAW); half = jaw["capture_half_width_mm"]; centre_off = jaw["centre_offset_mm"]
    q_open = float(jaw["open"]["blade_q_rad"])
    tris = blade_meshes(text, q_open); allt = np.vstack([tris["right"], tris["left"]])
    res = dict(source=dict(xacro=os.path.relpath(XACRO_BODY, REPO), jaw_capture=os.path.relpath(JAW, REPO), d405_geometry=os.path.relpath(D405, REPO)),
               camera_xyz_mm=(cam * 1e3).tolist(), tcp_xyz_mm=(tcp * 1e3).tolist(), tcp_ahead_of_camera_mm=float((tcp[0] - cam[0]) * 1e3),
               tcp_below_camera_mm=float((cam[2] - tcp[2]) * 1e3), tcp_y_minus_camera_y_mm=float((tcp[1] - cam[1]) * 1e3),
               image=dict(w=W, h=H, hfov_deg=hf, vfov_deg=vf, fx_px=fx, fy_px=fy, min_depth_mm=zmin * 1e3),
               capture=dict(half_width_mm=half, centre_offset_mm=centre_off, interval_mm=jaw["capture_interval_mm_about_tcp"], jaw_gap_open_mm=jaw["open"]["gap_mm"],
                            axis="wrist y = tcp y (jaw-gap direction, across the jaw plane); the vertical axis (wrist z) is not computed in jaw_capture.json -> the project rule A-P7 applies 2.39 mm isotropically (conservative)"))
    rows = []
    for s in STANDOFFS_MM:
        tgt = tcp + np.array([s / 1e3, 0, 0]); d = (tgt[0] - cam[0]); dz = cam[2] - tgt[2]
        row = H / 2 + fy * dz / d; ang = math.degrees(math.atan2(dz, d))
        rec = dict(standoff_mm=s, depth_mm=d * 1e3, below_axis_mm=dz * 1e3, image_row=row, row_margin_to_bottom_px=H - row, angle_below_axis_deg=ang,
                   in_fov=bool(ang <= vf / 2), above_min_depth=bool(d >= zmin), px_per_mm_lateral=fx / (d * 1e3), px_per_mm_vertical=fy / (d * 1e3),
                   capture_halfwidth_px=half * fx / (d * 1e3), occluded={})
        for e in OFFSETS_MM:
            for axis, vec in (("y", np.array([0, 1.0, 0])), ("z", np.array([0, 0, 1.0]))):
                p = tgt + vec * e / 1e3
                rec["occluded"]["%s=%.2f" % (axis, e)] = seg_hits(cam, p, allt)
        rows.append(rec)
    res["rows"] = rows
    # blade tip and jaw inner edges in the image (jaws open): where the blades appear and how far the petiole row is above them
    P = allt.reshape(-1, 3); tip_x = float(P[:, 0].max()); d_tip = tip_x - cam[0]; zc = 0.5 * float(P[:, 2].min() + P[:, 2].max())
    res["blade_open"] = dict(q_rad=q_open, tip_x_mm=tip_x * 1e3, tip_depth_mm=d_tip * 1e3, z_min_mm=float(P[:, 2].min() * 1e3), z_max_mm=float(P[:, 2].max() * 1e3),
                             tip_row_at_blade_mid_height=H / 2 + fy * (cam[2] - zc) / d_tip, tip_x_ahead_of_tcp_mm=(tip_x - tcp[0]) * 1e3,
                             y_min_mm=float(P[:, 1].min() * 1e3), y_max_mm=float(P[:, 1].max() * 1e3), tcp_z_mm=float(tcp[2] * 1e3))
    # contamination of the depth fit: refit_local() (optionb_core.py, tube = 6 mm) keeps the depth points within 6 mm of the petiole axis. The open blades
    # enter that tube when their nearest mesh point is closer than the tube to the petiole axis (axis through the cut point, perpendicular to the approach,
    # at angle phi from the jaw-gap direction y; the real petiole angle varies per leaf, so three angles are shown)
    tube = 0.006; cont = []
    for s_mm in (60, 45, 30, 25, 20, 15, 10, 5, 0):
        tgt = tcp + np.array([s_mm / 1e3, 0, 0]); rec = dict(standoff_mm=s_mm)
        for phi in (0, 45, 90):
            ax = np.array([0, math.cos(math.radians(phi)), math.sin(math.radians(phi))]); rel = P - tgt
            dist = np.linalg.norm(rel - np.outer(rel @ ax, ax), axis=1); rec["min_blade_dist_mm_phi%d" % phi] = float(dist.min() * 1e3)
        rec["blade_in_6mm_tube_any_phi"] = bool(min(rec["min_blade_dist_mm_phi%d" % f] for f in (0, 45, 90)) < tube * 1e3); cont.append(rec)
    clean = sorted(c["standoff_mm"] for c in cont if not c["blade_in_6mm_tube_any_phi"])
    res["fit_tube_contamination"] = dict(tube_mm=tube * 1e3, note="mesh-vertex distances (coarse: the true surface can be closer)", rows=cont, standoffs_clean_mm=clean,
                                         dirty_standoffs_mm=sorted(c["standoff_mm"] for c in cont if c["blade_in_6mm_tube_any_phi"]),
                                         min_dist_at_30mm=min(cont[2]["min_blade_dist_mm_phi%d" % f] for f in (0, 45, 90)))
    first_occ = [r["standoff_mm"] for r in rows if r["occluded"]["y=0.00"] > 0]
    res["summary"] = dict(first_standoff_with_cut_point_occluded_mm=max(first_occ) if first_occ else None,
                          cut_point_visible_at_all_listed_standoffs=bool(not first_occ), cut_point_in_fov_all=bool(all(r["in_fov"] for r in rows)),
                          depth_above_70mm_all=bool(all(r["above_min_depth"] for r in rows)),
                          lateral_offset_occluded_at_30mm=[k for k, v in rows[0]["occluded"].items() if v > 0])
    write_json(res, "geometry_final30.json")
    return res


if __name__ == "__main__":
    r = main()
    print("TCP %.1f mm ahead of and %.1f mm below the camera (lateral offset %.2f mm)" % (r["tcp_ahead_of_camera_mm"], r["tcp_below_camera_mm"], r["tcp_y_minus_camera_y_mm"]))
    for x in r["rows"]:
        print("standoff %2d mm: depth %.1f mm row %.1f/%d px/mm lat %.2f vert %.2f capture +-%.1f px in_fov %s occluded %s" % (
            x["standoff_mm"], x["depth_mm"], x["image_row"], r["image"]["h"], x["px_per_mm_lateral"], x["px_per_mm_vertical"], x["capture_halfwidth_px"], x["in_fov"],
            {k: v for k, v in x["occluded"].items() if v}))
    print(r["blade_open"]); print(r["summary"])
