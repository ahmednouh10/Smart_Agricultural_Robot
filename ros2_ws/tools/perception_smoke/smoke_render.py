#!/usr/bin/env python3
"""Phase-2 smoke test (information only; the graded runs are Phase 3): single frames of the tomato aisle from look poses of the wrist
camera (mirror model, no simulation), best.pt on each frame, leaflet lift to 3-D and the petiole estimator.

  source install/setup.bash;  nice -n 10 ~/venvs/yolo/bin/python tools/perception_smoke/smoke_render.py MJCF OUT_DIR [targets ...]

MJCF: generated model (generate_mjcf.py --world tomato_aisle; manifest <mjcf>.aisle.json next to it). Writes OUT_DIR/<target>_{rgb,det}.png
and OUT_DIR/smoke.json (all numbers generated here). Mesa EGL only; refuses to start at >= 85 C CPU (or unreadable)."""
import json, os, sys, time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.camera_model import DEPTH_RANGE_M, Intrinsics, depth_to_mm16, depth_from_mm16, homogeneous
from greenhouse_perception.detector_core import LeafletDetector, lift_detections
from greenhouse_perception.estimator_core import estimate_leaf, find_stems, group_leaflets
from greenhouse_perception.mirror import ARM_JOINTS, MirrorModel
from greenhouse_perception.reach import ArmReach
from greenhouse_perception.scan import solve_look_pose
from greenhouse_perception.thermal import cpu_temp_c


def main():
    mjcf, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
    t = cpu_temp_c()
    if t is None or t >= 85: sys.exit(f"thermal guard: CPU {t} C (unreadable or >= 85): not starting")
    man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json"))
    tg = {x["id"]: x for a in man["areas"] for s in ("left", "right") for x in a["sides"][s]}
    ids = sys.argv[3:] or ["a1_L1", "a1_L2", "a1_R1", "a1_R2"]
    mir = MirrorModel(mjcf); intr = Intrinsics.from_fovy(*mir.size, fovy_deg=float(mir.model.cam_fovy[mir.cam_id]))
    det = LeafletDetector(os.path.expanduser("~/Assem6_urdf/models/best.pt")); reach = ArmReach()
    res = []; from PIL import Image, ImageDraw
    for tid in ids:
        x = tg[tid]; stop = next(a for a in man["areas"] if tid in [y["id"] for s in ("left", "right") for y in a["sides"][s]])["stop_pose"]
        bases = np.array([l["base_design_world"] for l in x["leaflets"]]); target = bases.mean(0)

        def visible(R, tc, depth_img):
            pc = (tru - tc) @ R; u, v, z = intr.project(pc); vis = []
            for i in range(len(tru)):
                ok = bool(intr.fills_image(u[i], v[i], 3) and 0.10 <= z[i] <= 0.50)
                if ok:
                    dd = depth_img[int(round(v[i])), int(round(u[i]))]; ok = bool(np.isfinite(dd) and abs(dd - z[i]) < 0.02)       # not occluded
                vis.append(ok)
            return u, v, z, vis
        tru = np.array([mir.body_world(l["segment_body"], l["base_local"]) for l in x["leaflets"]])
        best = None; tried = []                                               # view planning: look from the base positions near the stop pose
        for dx in (0.0, -0.15, 0.15):
            for off in (180, 150, -150, 120, -120, 90, -90):
                for pitch in (0.5, 0.9):
                    az = np.radians(x["petiole_azimuth_deg"] + off)
                    q, err = solve_look_pose(mir, (stop["x"] + dx, stop["y"], stop["yaw"]), target, standoff=0.30, pitch_pref=pitch, az_pref=az, w_az=0.05)
                    tried.append(err)
                    if err > 0.05: continue
                    rgb, depth = mir.render(); R, tc = mir.camera_pose(); d_ = depth_from_mm16(depth_to_mm16(depth, DEPTH_RANGE_M))
                    nv = sum(visible(R, tc, d_)[3])
                    if best is None or nv > best[0]: best = (nv, q.copy(), err, off, pitch, dx)
        if best is None: res.append(dict(target=tid, error="no look pose", tried=[round(float(t), 3) for t in tried])); print(json.dumps(res[-1])); continue
        _, q, err, off, pitch, dx = best; mir.set_base_pose(stop['x'] + dx, stop['y'], stop['yaw']); mir.set_joints(ARM_JOINTS, q); mir.update()
        t0 = time.perf_counter(); rgb, depth = mir.render(); t_render = time.perf_counter() - t0
        R, tc = mir.camera_pose(); Tw = homogeneous(R, tc)
        d_img = depth_from_mm16(depth_to_mm16(depth, DEPTH_RANGE_M)); u, v, z, vis = visible(R, tc, d_img)
        t0 = time.perf_counter(); dets = det.detect(rgb); t_det = time.perf_counter() - t0
        lifted = lift_detections(dets, d_img, intr, Tw)                      # world frame here (Tw = optical -> world)
        matched, matched_k = set(), set()          # truth leaflet base inside a detection box / a keypoint within 25 px of it
        for i in range(len(tru)):
            if not vis[i]: continue
            for d in dets:
                if d.box[0] <= u[i] <= d.box[2] and d.box[1] <= v[i] <= d.box[3]: matched.add(i)
                if np.hypot(d.kpt[0] - u[i], d.kpt[1] - v[i]) <= 25: matched_k.add(i)
        # estimator on the frame (world frame stands in for base_footprint: z up, the stem is vertical there too)
        pts = np.array([d.extra["base"] for d in lifted]) if lifted else np.zeros((0, 3))
        est = []
        if len(pts):
            cloud = Tw[:3, :3] @ intr.unproject(*np.meshgrid(np.arange(0, 848, 3), np.arange(0, 480, 3)), d_img[::3, ::3]).reshape(-1, 3).T
            P = (cloud.T + Tw[:3, 3]); P = P[np.isfinite(P).all(1)]
            c = pts[:, :2].mean(0); P = P[np.linalg.norm(P[:, :2] - c, axis=1) <= 0.35 + np.ptp(pts[:, :2], 0).max()]
            stems = find_stems(P)
            for idx in group_leaflets(pts):
                e = estimate_leaf(pts[idx], [lifted[i].cls_name for i in idx], [lifted[i].score for i in idx], stems, tc[:2])
                est.append(dict(n=int(e.n_detected), diseased=int(e.n_diseased), not_healthy=bool(e.not_healthy), reason=e.reason,
                                cut=None if e.cut is None else [round(float(v), 4) for v in e.cut], stem_points=int(e.stem_points)))
        truth_cut = np.array(x["cut_point_world"])
        near = [e for e in est if e["cut"] is not None]
        cut_err = min((float(np.linalg.norm(np.array(e["cut"]) - truth_cut)) for e in near), default=None)
        im = Image.fromarray(rgb); dr = ImageDraw.Draw(im)
        for d in dets:
            dr.rectangle(d.box, outline=(0, 120, 255), width=2); dr.text((d.box[0] + 2, d.box[1] + 2), f"{d.cls_name} {d.score:.2f}", fill=(255, 255, 0))
            dr.ellipse([d.kpt[0] - 3, d.kpt[1] - 3, d.kpt[0] + 3, d.kpt[1] + 3], fill=(255, 0, 0))
        for i in range(len(tru)):
            if np.isfinite(u[i]): dr.ellipse([u[i] - 4, v[i] - 4, u[i] + 4, v[i] + 4], outline=(0, 255, 0) if vis[i] else (255, 255, 255), width=1)
        im.save(f"{out}/{tid}_det.png"); Image.fromarray(rgb).save(f"{out}/{tid}_rgb.png")
        res.append(dict(target=tid, photo_class=x["photo_class"], look_pose_joints=[round(float(v), 4) for v in q], look_pose_residual_m=round(err, 5), view_azimuth_offset_deg=off, pitch_pref=pitch, base_dx=dx,
                        n_leaflets=len(tru), n_visible_truth=int(sum(vis)), n_detections=len(dets), n_truth_visible_in_a_box=len(matched), n_truth_visible_with_keypoint_25px=len(matched_k),
                        classes=[d.cls_name for d in dets], scores=[round(d.score, 2) for d in dets], keypoint_depth_source=[d.depth_source for d in lifted],
                        leaves=est, cut_error_m_nearest_estimate=None if cut_err is None else round(cut_err, 4),
                        render_s=round(t_render, 3), detect_s=round(t_det, 3)))
        print(json.dumps(res[-1]))
    tot_v = sum(r.get("n_visible_truth", 0) for r in res); tot_m = sum(r.get("n_truth_visible_in_a_box", 0) for r in res); tot_k = sum(r.get("n_truth_visible_with_keypoint_25px", 0) for r in res)
    json.dump(dict(mjcf=mjcf, cpu_temp_c_start=t, results=res, visible_truth_leaflets=tot_v, in_a_box=tot_m, keypoint_within_25px=tot_k, detections=sum(r.get('n_detections', 0) for r in res)),
              open(f"{out}/smoke.json", "w"), indent=1)
    print(f"visible truth leaflets {tot_v}, in a detection box {tot_m}, keypoint within 25 px {tot_k}")


if __name__ == "__main__":
    main()
