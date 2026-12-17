#!/usr/bin/env python3
"""Offline end-to-end check of the camera gateway core (step 6, Phase 2) on rendered frames of one area, BEFORE the ROS node:
ScanSide views (robot + row geometry only) -> best.pt -> option B fits -> fused tracks with stable ids -> look pose (gateway rule) ->
close-up refit. The pipeline gets only images, the camera pose from the URDF chain + the stop pose; ground truth (the manifest) is read
ONLY by the scoring at the end.
  ~/venvs/yolo/bin/python tools/perception_eval/cam_gateway_offline.py <run_dir> [--area 1] [--out result.json]"""
import argparse
import json
import os
import time

import numpy as np

from greenhouse_a5_bringup import cam_gateway_core as C
from greenhouse_a5_bringup.gateway_core import GatewayConfig, Planner
from greenhouse_perception.camera_model import DEPTH_RANGE_M, Intrinsics, depth_from_mm16, depth_to_mm16
from greenhouse_perception.detector_core import LeafletDetector
from greenhouse_perception.mirror import ARM_JOINTS, MirrorModel


def T_odom_cam(fk, kin, q, base_xy):
    p, R = fk.pose(q)
    T = np.eye(4)
    T[:3, :3] = R[0]
    T[:3, 3] = p[0] + kin.bf_bl + np.array([base_xy[0], base_xy[1], 0.0])     # base_link -> odom (base parked, yaw 0)
    return T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--area", type=int, default=1)
    ap.add_argument("--out", default="")
    ap.add_argument("--cfg", default="{}", help='JSON overrides of CamConfig, e.g. {"scan_y_inset": 0.1}')
    ap.add_argument("--remove-upper", action="store_true", help="move the upper target leaves (L2/R2) away first, as if already cut (top-down order)")
    ap.add_argument("--dump", default="", help="directory for the scan and close-up clouds (.npz), to develop the fits without rendering")
    a = ap.parse_args()
    if a.dump:
        os.makedirs(a.dump, exist_ok=True)
    model = os.path.join(a.run_dir, "model")
    urdf = open(os.path.join(model, "robot_mission.urdf")).read()
    kin, fk = C.make_camera_fk(urdf)
    cfg = C.CamConfig(**{k: tuple(v) if isinstance(v, list) else v for k, v in json.loads(a.cfg).items()})
    mir = MirrorModel(os.path.join(model, "robot_mission.xml"), "d405_color")
    intr = Intrinsics.from_fovy(*mir.size, fovy_deg=float(mir.model.cam_fovy[mir.cam_id]))
    det = LeafletDetector(os.path.expanduser("~/Assem6_urdf/models/best.pt"), threads=2)
    man = json.load(open(os.path.join(model, "robot_mission.aisle.json")))           # SCORING ONLY (below)
    area = [x for x in man["areas"] if x["index"] == a.area][0]
    stop = area["stop_pose"]
    base = dict(p=np.array([stop["x"], stop["y"], 0.0]) + kin.bf_bl, quat=np.array([1.0, 0, 0, 0]))   # base_LINK pose (Planner works in base_link)
    mir.set_base_pose(stop["x"], stop["y"], stop["yaw"])
    z_home = float(mir.data.qpos[mir._free["base_link"] + 2])            # home keyframe: 2 mm above the settled robot (2026-12-16: gave a false -2 mm bias)
    mir.data.qpos[mir._free["base_link"] + 2] = kin.bf_bl[2]
    print("base height of the rendered robot set from %.4f to %.4f m" % (z_home, kin.bf_bl[2]))
    if a.remove_upper:                                     # simulate the top-down order: the upper leaves are already cut
        for s_ in ("left", "right"):
            for t_ in area["sides"][s_]:
                if t_["id"].endswith("2"):
                    mir.set_free(t_["leaf_body"], [0.0, 0.0, -5.0], [1.0, 0.0, 0.0, 0.0])
        area = dict(area, sides={s_: [t_ for t_ in area["sides"][s_] if not t_["id"].endswith("2")] for s_ in ("left", "right")})
    planner = Planner(kin, GatewayConfig())
    tr = C.LeafTracker(cfg)
    res = dict(area=a.area, sides={})

    def frame(q):
        mir.set_joints(ARM_JOINTS, q)
        mir.update()
        rgb = mir.render_color()
        depth = depth_from_mm16(depth_to_mm16(mir.render_depth(), DEPTH_RANGE_M))
        return rgb, depth

    for side in ("left", "right"):
        S = dict(views=0, frames=[], t={})
        t0 = time.perf_counter()
        wide = C.wide_views(kin, fk, side, cfg)
        clouds = []
        for v in wide:                                   # stage 1: stems from depth
            _, depth = frame(v["q"])
            clouds.append(C.cloud_from_depth(depth, intr, T_odom_cam(fk, kin, v["q"], (stop["x"], stop["y"])), 2, 0.6))
        stems = C.find_row_stems(np.vstack(clouds) if clouds else np.zeros((0, 3)), side, cfg)
        views = C.stem_views(kin, fk, stems, base, side, cfg)
        S["t"]["view_solve_s"] = time.perf_counter() - t0
        S["views"] = len(views)
        S["stems"] = [[round(float(s[0]), 3), round(float(s[1]), 3)] for s in stems]
        mem = C.ScanMemory()
        for v in views:
            t = time.perf_counter(); rgb, depth = frame(v["q"]); tr_ = time.perf_counter() - t
            t = time.perf_counter(); dets = det.detect(rgb); ty = time.perf_counter() - t
            t = time.perf_counter(); cands, _ = C.analyse_scan(dets, depth, intr, T_odom_cam(fk, kin, v["q"], (stop["x"], stop["y"])), cfg, stems=stems, memory=mem); ta = time.perf_counter() - t
            n_new = tr.add(side, cands)
            if a.dump:
                T = T_odom_cam(fk, kin, v["q"], (stop["x"], stop["y"]))
                np.savez_compressed(os.path.join(a.dump, f"scan_a{a.area}_{side}_{len(S['frames'])}.npz"), cloud=C.cloud_from_depth(depth, intr, T, 1, cfg.max_range).astype(np.float32),
                                    cam=T, stems=np.array(stems, float), rgb=rgb, centres=np.array([c["centre"] for c in cands if c["not_healthy"]], float))
            S["frames"].append(dict(dets=len(dets), cands=len(cands), not_healthy=sum(c["not_healthy"] for c in cands),
                                    with_cut=sum("coarse_cut" in c for c in cands), new_tracks=n_new, render_s=tr_, yolo_s=ty, analyse_s=ta,
                                    pitch_deg=np.degrees(v["pitch"]), standoff=v["standoff"]))
        S["tracks"] = [tid for tid, t_ in tr.tracks.items() if t_.side == side]
        res["sides"][side] = S

    # ---------------- scoring (ground truth only here) + close-up refit with the gateway's look-pose rule
    targets = [dict(t, side=s) for s in ("left", "right") for t in area["sides"][s]]
    leaves = {lf.id: lf for lf in tr.leaves(cfg)}
    rows = []
    for t in targets:
        cw = np.array(t["cut_point_world"])
        best = min(leaves.values(), key=lambda lf: np.linalg.norm(lf.cut_world - cw), default=None)
        d = float(np.linalg.norm(best.cut_world - cw)) if best is not None else None
        row = dict(target=t["id"], side=t["side"], track=best.id if best is not None and d < 0.05 else None,
                   coarse_err_mm=None if d is None else 1e3 * d)
        if row["track"]:
            lf = leaves[row["track"]]
            pl, why = planner.plan(lf, base)
            row["plan"] = why or "ok"
            if pl is not None:
                lp = planner.look_pose(pl)
                if lp is not None:
                    q = lp[0]
                    rgb, depth = frame(q)
                    T = T_odom_cam(fk, kin, q, (stop["x"], stop["y"]))
                    cloud = C.cloud_from_depth(depth, intr, T, 1, cfg.max_range)
                    if a.dump:
                        k_ = tr.tracks[lf.id]
                        np.savez_compressed(os.path.join(a.dump, f"closeup_a{a.area}_{t['id']}.npz"), cloud=cloud.astype(np.float32), cam=T, cut=k_.cut, junction=k_.junction,
                                            dir=k_.dir, stem_xy=k_.stem_xy, rgb=rgb)
                    t1 = time.perf_counter()
                    r, reason, note = C.refine_cut(cloud, tr.tracks[lf.id], T[:3, 3], cfg)
                    row["refine_s"] = time.perf_counter() - t1
                    row["refine"] = reason if r is None else "OK"
                    row["refine_note"] = note
                    if r is not None:
                        row["refined_err_mm"] = 1e3 * float(np.linalg.norm(r["cut"] - cw))
                        # A-B4 reference: distance to the physical capsule axis (petiole_base_world + s * petiole_dir_world)
                        p0, dd = np.array(t["petiole_base_world"]), np.array(t["petiole_dir_world"])
                        row["capsule_axis_mm"] = 1e3 * float(np.linalg.norm(np.cross(r["cut"] - p0, dd / np.linalg.norm(dd))))
                        row["clearance_mm"] = 1e3 * r["clearance"]
                else:
                    row["refine"] = "no look pose"
        rows.append(row)
    res["targets"] = rows
    res["n_tracks"] = len(tr.tracks)
    res["n_matched"] = sum(1 for r in rows if r["track"])
    res["n_refined_within_2_39mm"] = sum(1 for r in rows if r.get("capsule_axis_mm") is not None and r["capsule_axis_mm"] <= 2.39)
    print(json.dumps({k: v for k, v in res.items() if k != "sides"}, indent=1, default=float))
    for s, S in res["sides"].items():
        print(s, "views", S["views"], "view solve %.2f s" % S["t"]["view_solve_s"], "frames:",
              [(f["dets"], f["not_healthy"], f["with_cut"], round(f["analyse_s"], 2), round(f["pitch_deg"]), round(f["standoff"], 2)) for f in S["frames"]])
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1, default=float)
    mir.close()


if __name__ == "__main__":
    main()
