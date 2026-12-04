#!/usr/bin/env python3
"""Phase 3, step 1 (RENDER only; YOLO runs later in a separate process): look-pose frames of the tomato aisle for the perception rules.

  source install/setup.bash
  nice -n 19 ~/venvs/yolo/bin/python tools/perception_eval/render_views.py MJCF OUT_DIR AREA   # AREA = 1, 2 or 3

For every target leaf of the area (base parked at the area's stop pose): ViewPlanner (scan.py) evaluates close side views, the view with the
largest visible true-leaflet area is 'best' (uses the true leaflet geometry: ONLY to choose / score views for the evaluation) and the first
feasible candidate of the fixed list is 'fixed' (what a real robot without that knowledge would take). Also the pre-cut re-look pose (manifest
ik_at_stop.precut) and one view per distractor leaf of the area (if the arm can look at it). Per frame: colour, depth (float m), segmentation,
a second colour render with magenta PROBE spheres at known points (rule P1), the camera pose, the truth. llvmpipe only; CPU temperature checked
before every frame (refuses > 65 C: it waits, never relaxes)."""
import json, os, sys, time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.camera_model import Intrinsics
from greenhouse_perception.mirror import ARM_JOINTS, MirrorModel
from greenhouse_perception.scan import ViewPlanner, solve_look_pose
from greenhouse_perception.thermal import cpu_temp_c


def cool(limit=65.0):
    """Wait until the CPU is <= limit (fail closed if unreadable)."""
    while True:
        t = cpu_temp_c()
        if t is not None and t <= limit: return t
        time.sleep(3)


def save_frame(mir, out, name, q, stop, probes, truth_extra, meta):
    cool(); mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); mir.set_joints(ARM_JOINTS, q); mir.update()
    rgb = mir.render_color(); depth = mir.render_depth(); seg = mir.render_seg(); probe = mir.render_color(markers=probes)
    R, t = mir.camera_pose()
    np.savez_compressed(f"{out}/{name}.npz", rgb=rgb, depth=depth.astype(np.float32), seg=seg.astype(np.int16), probe=probe, R=R, t=t, q=np.array(q), stop=np.array([stop["x"], stop["y"], stop["yaw"]]),
                        probes=np.array([p[0] for p in probes]).reshape(-1, 3), **truth_extra)
    json.dump(dict(name=name, q=[float(v) for v in q], cpu_temp_c=cpu_temp_c(), **meta), open(f"{out}/{name}.json", "w"))
    return R, t


def main(mjcf, out, area_i):
    os.makedirs(out, exist_ok=True); man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json"))
    area = man["areas"][area_i - 1]; stop = area["stop_pose"]; mir = MirrorModel(mjcf); intr = Intrinsics.from_fovy(*mir.size, fovy_deg=float(mir.model.cam_fovy[mir.cam_id]))
    import mujoco
    stems = [mir.model.body_pos[b][:2] for b in range(mir.model.nbody) if (mujoco.mj_id2name(mir.model, mujoco.mjtObj.mjOBJ_BODY, b) or "").startswith("plant_")]
    vp = ViewPlanner(mir, stems); summary = []
    for side in ("left", "right"):
        for tgt in area["sides"][side]:
            tid = tgt["id"]; cool(); mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); mir.update()
            best, fixed, allv = vp.plan(tid, tgt, stop, intr)
            tru = np.array([[0, 0, 0]])
            if best is None: summary.append(dict(target=tid, error="no feasible close view")); print(tid, "no feasible view"); continue
            leaflets = tgt["leaflets"]; stem = np.array(list(tgt["stem_xy_world"]) + [tgt["cut_point_world"][2]]); cut = np.array(tgt["cut_point_world"])
            views = {"best": best, "fixed": fixed}
            for vn, v in views.items():
                if vn == "fixed" and v is best: pass
                mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); mir.set_joints(ARM_JOINTS, v["q"]); mir.update()
                truth = np.array([mir.body_world(l["segment_body"], l["base_local"]) for l in leaflets])          # true bases in THIS model state
                probes = [(p, 0.003) for p in list(truth) + [cut, stem, stem + [0, 0, 0.05], stem - [0, 0, 0.05]]]
                save_frame(mir, out, f"{tid}_{vn}", v["q"], stop, probes, dict(truth=truth, cut=cut, stem=stem),
                           dict(target=tid, view=vn, standoff=v["standoff"], offset_deg=v["offset_deg"], plan_err=v["err"], cam_dist=v["dist"], score_px=v["score"], n_half=v["n_half"],
                                leaflets={str(i): d for i, d in v["leaflets"].items()}, n_candidates=len(allv)))
            # pre-cut re-look pose from the manifest (the robot's cut plan), same frame products
            q = tgt["ik_at_stop"]["precut"]; mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); mir.set_joints(ARM_JOINTS, q); mir.update()
            truth = np.array([mir.body_world(l["segment_body"], l["base_local"]) for l in leaflets]); probes = [(p, 0.003) for p in [cut, stem]]
            save_frame(mir, out, f"{tid}_relook", q, stop, probes, dict(truth=truth, cut=cut, stem=stem), dict(target=tid, view="relook"))
            summary.append(dict(target=tid, best=dict(standoff=best["standoff"], offset_deg=best["offset_deg"], score_px=best["score"], n_half=best["n_half"]),
                                fixed=dict(standoff=fixed["standoff"], offset_deg=fixed["offset_deg"], score_px=fixed["score"]), n_candidates=len(allv)))
            print(json.dumps(summary[-1]))
    # distractor views: the distractor leaves nearest (in x) to this area's stop pose, one per side, if the arm can look at them
    dist = sorted(man["perception"]["distractors"], key=lambda d: abs(d["stem_xy_world"][0] - stop["x"] - 0.45))[:6]
    for k, dd in enumerate(dist):
        cool(); c = np.mean([l["base_world"] for l in dd["leaflets"]], 0)
        q, err = solve_look_pose(mir, (stop["x"], stop["y"], stop["yaw"]), c, standoff=0.30, pitch_pref=0.5)
        if err > 0.03: summary.append(dict(distractor=dd["id"], error=f"arm cannot look at it (residual {err:.3f})")); continue
        truth = np.array([l["base_world"] for l in dd["leaflets"]]); cut = np.array(dd["cut_point_world"])
        save_frame(mir, out, f"{dd['id']}_view", q, stop, [(p, 0.003) for p in list(truth) + [cut]], dict(truth=truth, cut=cut, stem=np.zeros(3)), dict(distractor=dd["id"], view="distractor"))
        summary.append(dict(distractor=dd["id"], residual=err))
    json.dump(summary, open(f"{out}/summary_area{area_i}.json", "w"), indent=1)


if __name__ == "__main__":
    t = cpu_temp_c()
    if t is None: sys.exit("CPU temperature unreadable: not starting")
    cool(); main(sys.argv[1], sys.argv[2], int(sys.argv[3]))
