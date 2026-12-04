#!/usr/bin/env python3
"""Phase-2 smoke test (information only; the graded runs are Phase 3): ONE frame of the tomato aisle from one look pose of the wrist
camera (mirror model, no simulation), then best.pt on that frame, 3-D lift of the leaflet bases and the petiole estimator.
Two separate processes so that rendering and YOLO never run at the same time (laptop thermal rules):

  source install/setup.bash
  nice -n 19 ~/venvs/yolo/bin/python tools/perception_smoke/smoke_render.py render MJCF OUT_DIR TARGET     # one 848x480 render
  (wait for the CPU to cool down)
  nice -n 19 ~/venvs/yolo/bin/python tools/perception_smoke/smoke_render.py detect MJCF OUT_DIR TARGET     # YOLO, 2 threads

MJCF: generated model (generate_mjcf.py --world tomato_aisle; manifest <mjcf>.aisle.json next to it). Writes OUT_DIR/<TARGET>_frame.npz
(not committed), <TARGET>_rgb.png, <TARGET>_det.png and <TARGET>_smoke.json (all numbers generated here). Mesa llvmpipe (CPU) only; refuses to
start at > 65 C CPU (or unreadable)."""
import json, os, sys, time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.camera_model import DEPTH_RANGE_M, Intrinsics, depth_from_mm16, depth_to_mm16, homogeneous
from greenhouse_perception.thermal import cpu_temp_c


def load(mjcf, tid):
    man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json"))
    area = next(a for a in man["areas"] for s in ("left", "right") for y in a["sides"][s] if y["id"] == tid)
    return man, next(y for s in ("left", "right") for y in area["sides"][s] if y["id"] == tid), area["stop_pose"]


def render(mjcf, out, tid):
    from greenhouse_perception.mirror import ARM_JOINTS, MirrorModel
    from greenhouse_perception.scan import solve_look_pose
    from PIL import Image
    man, x, stop = load(mjcf, tid); mir = MirrorModel(mjcf)
    target = np.mean([l["base_design_world"] for l in x["leaflets"]], 0)
    q, err = solve_look_pose(mir, (stop["x"], stop["y"], stop["yaw"]), target, standoff=0.30, pitch_pref=0.5,
                             az_pref=np.radians(x["petiole_azimuth_deg"] + 180), w_az=0.05)          # looking along the petiole from the aisle
    t0 = time.perf_counter(); rgb, depth = mir.render(); dt = time.perf_counter() - t0
    R, tc = mir.camera_pose(); tru = [mir.body_world(l["segment_body"], l["base_local"]).tolist() for l in x["leaflets"]]
    np.savez_compressed(f"{out}/{tid}_frame.npz", rgb=rgb, depth=depth, R=R, t=tc, truth=np.array(tru), cut=np.array(x["cut_point_world"]))
    Image.fromarray(rgb).save(f"{out}/{tid}_rgb.png")
    json.dump(dict(target=tid, joints=[round(float(v), 4) for v in q], look_residual_m=round(err, 5), render_s=round(dt, 3), cpu_temp_c=cpu_temp_c(),
                   gl=os.environ.get("GALLIUM_DRIVER")), open(f"{out}/{tid}_render.json", "w"))
    print(f"rendered {tid}: look pose residual {err:.4f}, render {dt:.2f} s")


def detect(mjcf, out, tid):
    from greenhouse_perception.detector_core import LeafletDetector, lift_detections
    from greenhouse_perception.estimator_core import estimate_leaf, find_stems, group_leaflets
    from PIL import Image, ImageDraw
    man, x, stop = load(mjcf, tid); f = np.load(f"{out}/{tid}_frame.npz"); rgb, depth, R, tc, tru = f["rgb"], f["depth"], f["R"], f["t"], f["truth"]
    intr = Intrinsics.from_fovy(rgb.shape[1], rgb.shape[0], 58.0); Tw = homogeneous(R, tc)
    d_img = depth_from_mm16(depth_to_mm16(depth, DEPTH_RANGE_M))
    u, v, z = intr.project((tru - tc) @ R); vis = []
    for i in range(len(tru)):
        ok = bool(intr.fills_image(u[i], v[i], 3) and 0.10 <= z[i] <= 0.50)
        if ok:
            dd = d_img[int(round(v[i])), int(round(u[i]))]; ok = bool(np.isfinite(dd) and abs(dd - z[i]) < 0.02)       # not occluded
        vis.append(ok)
    det = LeafletDetector(os.path.expanduser("~/Assem6_urdf/models/best.pt"), threads=2)
    t0 = time.perf_counter(); dets = det.detect(rgb); t_det = time.perf_counter() - t0
    lifted = lift_detections(dets, d_img, intr, Tw)                          # world frame stands in for base_footprint (z up, stem vertical)
    in_box, kp25 = set(), set()
    for i in range(len(tru)):
        if not vis[i]: continue
        for d in dets:
            if d.box[0] <= u[i] <= d.box[2] and d.box[1] <= v[i] <= d.box[3]: in_box.add(i)
            if np.hypot(d.kpt[0] - u[i], d.kpt[1] - v[i]) <= 25: kp25.add(i)
    est = []; pts = np.array([d.extra["base"] for d in lifted]) if lifted else np.zeros((0, 3))
    if len(pts):
        vv, uu = np.mgrid[0:rgb.shape[0]:3, 0:rgb.shape[1]:3]; zz = d_img[::3, ::3]; ok = np.isfinite(zz)
        P = (Tw[:3, :3] @ intr.unproject(uu[ok], vv[ok], zz[ok]).T).T + Tw[:3, 3]
        c = pts[:, :2].mean(0); P = P[np.linalg.norm(P[:, :2] - c, axis=1) <= 0.35 + np.ptp(pts[:, :2], 0).max()]
        stems = find_stems(P)
        for idx in group_leaflets(pts):
            e = estimate_leaf(pts[idx], [lifted[i].cls_name for i in idx], [lifted[i].score for i in idx], stems, tc[:2])
            est.append(dict(n=int(e.n_detected), diseased=int(e.n_diseased), not_healthy=bool(e.not_healthy), reason=e.reason, stem_points=int(e.stem_points),
                            cut=None if e.cut is None else [round(float(q), 4) for q in e.cut]))
    cuts = [np.array(e["cut"]) for e in est if e["cut"] is not None]
    err = min((float(np.linalg.norm(c - f["cut"])) for c in cuts), default=None)
    im = Image.fromarray(rgb); dr = ImageDraw.Draw(im)
    for d in dets:
        dr.rectangle(d.box, outline=(0, 120, 255), width=2); dr.text((d.box[0] + 2, d.box[1] + 2), f"{d.cls_name} {d.score:.2f}", fill=(255, 255, 0))
        dr.ellipse([d.kpt[0] - 3, d.kpt[1] - 3, d.kpt[0] + 3, d.kpt[1] + 3], fill=(255, 0, 0))
    for i in range(len(tru)):
        if np.isfinite(u[i]): dr.ellipse([u[i] - 4, v[i] - 4, u[i] + 4, v[i] + 4], outline=(0, 255, 0) if vis[i] else (255, 255, 255), width=1)
    im.save(f"{out}/{tid}_det.png")
    res = dict(target=tid, photo_class=x["photo_class"], n_leaflets=len(tru), n_visible_truth=int(sum(vis)), n_detections=len(dets),
               n_truth_visible_in_a_box=len(in_box), n_truth_visible_with_keypoint_25px=len(kp25), classes=[d.cls_name for d in dets],
               scores=[round(d.score, 2) for d in dets], depth_source=[d.depth_source for d in lifted], leaves=est, cut_error_m_nearest_estimate=err,
               detect_s=round(t_det, 3), cpu_temp_c=cpu_temp_c())
    json.dump(res, open(f"{out}/{tid}_smoke.json", "w"), indent=1); print(json.dumps(res))


if __name__ == "__main__":
    mode, mjcf, out, tid = sys.argv[1:5]; os.makedirs(out, exist_ok=True); t = cpu_temp_c()
    if t is None or t > 65: sys.exit(f"thermal guard: CPU {t} C (unreadable or > 65): not starting")
    {"render": render, "detect": detect}[mode](mjcf, out, tid)
