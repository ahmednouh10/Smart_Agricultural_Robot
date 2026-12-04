#!/usr/bin/env python3
"""Option B runs (B1-B6): scan -> leaf candidates (Q4) -> stem + petiole from depth -> coarse cut point -> reachability -> close-up -> refined cut
point -> pre-cut re-look -> corrected cut point, for the 12 target leaves of the tomato aisle. Writes optionb_estimates.json; the ground truth is
NOT read here (only the stop poses, the layout of the rows and the nominal cut HEIGHTS from tomato_aisle.yaml: what the robot's map provides);
optionb_eval.py scores the estimates afterwards.

  source install/setup.bash ; nice -n 19 ~/venvs/yolo/bin/python tools/perception_eval/optionb_run.py MJCF OUT_DIR
Render: NVIDIA EGL (amendment A2); YOLO on CUDA, 2 torch threads; CPU temperature is checked before every target (waits until <= 65 C)."""
import json, os, sys, time

import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.camera_model import DEPTH_RANGE_M, Intrinsics, depth_from_mm16, depth_to_mm16
from greenhouse_perception.detector_core import LeafletDetector
from greenhouse_perception.estimator_core import find_stems
from greenhouse_perception.mirror import ARM_JOINTS, MirrorModel
from greenhouse_perception.optionb_core import closeup_candidates, cut_from_axes, fit_petiole, fit_stem, leaf_candidates
from greenhouse_perception.reach import ArmReach
from greenhouse_perception.scan import ViewPlanner, solve_look_pose
from greenhouse_perception.thermal import cpu_temp_c

H0 = np.array([0.0, 0.0, 0.2231])          # base_footprint -> base_link (URDF base_footprint_joint)
CFG = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_robot_mujoco", "config", "tomato_aisle.yaml")))


def cool(limit=65.0):
    while True:
        t = cpu_temp_c()
        if t is not None and t <= limit: return t
        time.sleep(3)


class Run:
    def __init__(self, mjcf, out):
        self.out = out; os.makedirs(out, exist_ok=True); self.man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json"))
        self.mir = MirrorModel(mjcf); self.intr = Intrinsics.from_fovy(*self.mir.size, fovy_deg=float(self.mir.model.cam_fovy[self.mir.cam_id]))
        import mujoco
        m = self.mir.model; stems = [m.body_pos[b][:2] for b in range(m.nbody) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "").startswith("plant_")]
        L = self.man["layout"]; self.plants = np.array([[x, L["stem_line_y"]] for x in L["plants_left_x"]] + [[x, -L["stem_line_y"]] for x in L["plants_right_x"]])   # the row map
        self.vp = ViewPlanner(self.mir, stems); self.reach = ArmReach(); self.det = LeafletDetector(os.path.expanduser("~/Assem6_urdf/models/best.pt"), threads=2)
        self.det.detect(np.zeros((360, 640, 3), np.uint8))                                  # warm-up (CUDA init)

    def cloud(self, depth, stride):
        d = depth_from_mm16(depth_to_mm16(depth, DEPTH_RANGE_M))[::stride, ::stride]; vv, uu = np.mgrid[0:self.intr.height:stride, 0:self.intr.width:stride]; ok = np.isfinite(d)
        R, t = self.mir.camera_pose(); return (R @ self.intr.unproject(uu[ok], vv[ok], d[ok]).T).T + t, d

    def frame(self, q, stop):
        self.mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); self.mir.set_joints(ARM_JOINTS, q); self.mir.update()
        return self.mir.render_color(), self.mir.render_depth()

    def base_pt(self, p, stop): return np.asarray(p) - np.array([stop["x"], stop["y"], 0.0]) - H0

    def reachable(self, p, stop): return bool(self.reach.reachable(self.base_pt(p, stop)))

    def stem_and_petiole(self, cloud, centre, zr, z_hint=None, stem=None):
        """Nearest stem to the candidate centre, then the petiole towards it. Returns (stem, pet, notes)."""
        if stem is None:
            # the stem of the candidate's plant: nearest plant of the row map (position +- 2 cm from the layout), then a cylinder fit of the vertical strip there;
            # fallback: the nearest vertical strip found in the cloud
            nom = self.plants[np.argmin(np.hypot(*(self.plants - centre[:2]).T))]; stem = fit_stem(cloud, nom, (centre[2] - zr[0], centre[2] + zr[1]), search=0.04)
            if stem is None:
                near = cloud[np.hypot(*(cloud[:, :2] - centre[:2]).T) <= 0.30]; cands = find_stems(near) if len(near) > 60 else []
                if not cands: return None, None, "no stem strip in the cloud"
                c = min(cands, key=lambda s_: np.hypot(*(s_["xy"] - centre[:2]))); stem = fit_stem(cloud, c["xy"], (centre[2] - zr[0], centre[2] + zr[1]))
            if stem is None: return None, None, "stem cylinder fit failed"
        pet = fit_petiole(cloud, stem, centre, z_hint=z_hint if z_hint is not None else centre[2] + 0.03, region=0.03)
        return stem, pet, ("" if pet is not None else "petiole not found")

    def analyse_scan(self, dets, depth, stop):
        """Leaf candidates (Q4) of a scan frame; for each NOT HEALTHY one: stem + petiole from depth, coarse cut point, reachability."""
        R, tc = self.mir.camera_pose(); Tw = np.eye(4); Tw[:3, :3] = R; Tw[:3, 3] = tc
        d_mm = depth_from_mm16(depth_to_mm16(depth, DEPTH_RANGE_M)); cands = leaf_candidates(dets, d_mm, self.intr, Tw); cl, _ = self.cloud(depth, 2); out = []
        for c in cands:
            ce = dict(centre=c["centre"].tolist(), not_healthy=c["not_healthy"], classes=c["classes"], scores=c["scores"], boxes=c["boxes"])
            if c["not_healthy"]:
                stem, pet, note = self.stem_and_petiole(cl, c["centre"], (0.12, 0.12)); ce["note"] = note
                if stem is not None and pet is not None:
                    cut, J, d = cut_from_axes(stem, pet)
                    ce.update(coarse_cut=cut.tolist(), junction=J.tolist(), petiole_dir=d.tolist(), petiole_r=pet["r"], stem_xy=stem["xy_at"](J[2]).tolist(), stem_r=stem["r"],
                              stem_diameter_ok=stem["diameter_ok"], petiole_diameter_ok=pet["diameter_ok"], reachable=self.reachable(cut, stop))
            out.append(ce)
        return out, cl

    def distractor_scans(self):
        """Scan frames of the distractor leaves the arm can look at (nearest 6 per area): same scan stage, no close-up (P10 / B5 evidence)."""
        res = []
        for area in self.man["areas"]:
            stop = area["stop_pose"]
            for dd in sorted(self.man["perception"]["distractors"], key=lambda d: abs(d["stem_xy_world"][0] - stop["x"] - 0.45))[:6]:
                cool(); c = np.mean([l["base_world"] for l in dd["leaflets"]], 0)
                q, err = solve_look_pose(self.mir, (stop["x"], stop["y"], stop["yaw"]), c, standoff=0.30, pitch_pref=0.5)
                if err > 0.03: continue
                rgb, depth = self.frame(q, stop); dets = self.det.detect(rgb); cands, _ = self.analyse_scan(dets, depth, stop)
                res.append(dict(frame=dd["id"] + "_view", area=area["index"], n_detections=len(dets), candidates=cands))
        return res

    def plan_closeup(self, C1, d1, stop):
        """First feasible close-up pose (camera 0.10-0.15 m from the coarse cut point C1, roughly perpendicular to the petiole direction d1, analytic
        look-pose solution, arm clear of the stems) at `stop`: (candidate, q, residual, distance) or None. Uses only the coarse estimate."""
        for cu in closeup_candidates(C1, d1):
            if not (0.10 <= cu["standoff"] <= 0.15): continue
            az_v = np.degrees(np.arctan2(cu["view_dir"][1], cu["view_dir"][0]))
            q2, err = solve_look_pose(self.mir, (stop["x"], stop["y"], stop["yaw"]), C1, standoff=cu["standoff"], pitch_pref=0.8, az_pref=np.radians(az_v), w_az=0.05)
            Rv, tv = self.mir.camera_pose(); dist = float(np.linalg.norm(C1 - tv))
            if err <= 0.01 and 0.09 <= dist <= 0.17 and self.vp.arm_clear(): return cu, q2, err, dist
        return None

    def refine(self, ce, stop, chosen=None):
        """Close-up from `stop`, refined cut point, pre-cut re-look, corrected cut point (fills ce). chosen = a plan_closeup() result to reuse."""
        C1 = np.array(ce["coarse_cut"]); d1 = np.array(ce["petiole_dir"]); t = time.perf_counter()
        if chosen is None: chosen = self.plan_closeup(C1, d1, stop)
        ce["steps"] = dict(closeup_plan_s=time.perf_counter() - t)
        if chosen is None: ce["closeup"] = "no feasible close-up pose"; return
        cu, q2, err, dist = chosen; ce["closeup_view"] = dict(standoff=cu["standoff"], offset_deg=cu["offset_deg"], dist=dist, residual=err, q=[float(v) for v in q2])
        t = time.perf_counter(); rgb2, depth2 = self.frame(q2, stop); cl2, _ = self.cloud(depth2, 1); ce["steps"]["closeup_render_s"] = time.perf_counter() - t
        t = time.perf_counter(); stem2, pet2, note2 = self.stem_and_petiole(cl2, C1 + 0.0, (0.06, 0.06), z_hint=ce["junction"][2], stem=None)
        if stem2 is None or pet2 is None:
            # stem seeded from the coarse estimate (the close-up may show only a part of the stem strip)
            stem2 = fit_stem(cl2, np.array(ce["stem_xy"]), (ce["junction"][2] - 0.06, ce["junction"][2] + 0.06))
            pet2 = fit_petiole(cl2, stem2, C1, z_hint=ce["junction"][2], region=0.03) if stem2 is not None else None
        ce["steps"]["closeup_estimate_s"] = time.perf_counter() - t
        if stem2 is None or pet2 is None: ce["closeup"] = "close-up fit failed: " + note2; return
        C2, J2, d2 = cut_from_axes(stem2, pet2); ce.update(refined_cut=C2.tolist(), refined_dir=d2.tolist(), closeup="ok", refined_petiole_r=pet2["r"], refined_stem_r=stem2["r"])
        # ---- pre-cut re-look: the camera at the pre-cut pose of the refined cut (analytic IK, 30 mm before the cut along the approach), depth look at the
        #      petiole, lateral correction of the cut point
        t = time.perf_counter(); cb = self.base_pt(C2, stop); sols = [s for s in self.reach.solutions(cb)]
        if not sols: ce["relook"] = "no IK solution for the refined cut"; return
        ref = np.array(q2); sol = min(sols, key=lambda s: float(np.abs(s["q"] - ref).sum())); p_, Rt = self.reach.ik.fk(sol["q"]); a = Rt[:, 2]
        sp = self.reach.ik.best(cb - 0.03 * a, self.reach.pitch, branch=sol["branch"], seed=sol["q"], min_sin_phi=0.1)
        if sp is None: ce["relook"] = "no IK solution for the pre-cut pose"; return
        ce["precut_q"] = [float(v) for v in sp["q"]]; rgb3, depth3 = self.frame(sp["q"], stop); cl3, _ = self.cloud(depth3, 1); ce["steps"]["relook_render_s"] = time.perf_counter() - t
        t = time.perf_counter(); pet3 = fit_petiole(cl3, stem2, C2 + 0.02 * d2, z_hint=C2[2], region=0.03, max_len=0.12)
        if pet3 is None: ce["relook"] = "petiole not found at the pre-cut pose (kept the close-up estimate)"; ce["final_cut"] = C2.tolist(); ce["final_dir"] = d2.tolist()
        else:                                                                                  # lateral correction: nearest point of the new axis to C2
            tt = float((C2 - pet3["p0"]) @ pet3["d"]); C3 = pet3["p0"] + tt * pet3["d"]; ce.update(relook="ok", final_cut=C3.tolist(), final_dir=pet3["d"].tolist(), relook_shift_mm=1e3 * float(np.linalg.norm(C3 - C2)))
        ce["steps"]["relook_estimate_s"] = time.perf_counter() - t

    def process_target(self, area, side, tid):
        stop = area["stop_pose"]; sg = 1 if side == "left" else -1; E = dict(id=tid, side=side, area=area["index"], steps={}); T0 = time.perf_counter()
        # ---- nominal band point (the robot's map: plant row position, nominal cut height): NOT the true leaf
        pl = int(area["target_plants"][side][-2:]); xs = self.man["layout"]["plants_left_x" if side == "left" else "plants_right_x"][pl]
        k = int(tid[-1]) - 1; zc = CFG["target"]["cut_heights"][k]; nom = np.array([xs, sg * (self.man["layout"]["stem_line_y"] - 0.10), zc - 0.04]); az = -90.0 * sg
        self.mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); self.mir.update(); t = time.perf_counter(); views = []
        for fb in (False, True):                                      # up to 3 feasible scan views of the band (fixed candidate order, row map only)
            for so, off in self.vp.candidates(az, fb):
                ok, q, err, dist = self.vp.solve_candidate(stop, nom, az, so, off)
                if ok: views.append((so, off, q))
                if len(views) >= 3: break
            if views: break
        E["steps"]["scan_plan_s"] = time.perf_counter() - t
        if not views: E["error"] = "no feasible scan view"; return E
        E["scan_views"] = [dict(standoff=so, offset_deg=off, q=[float(v) for v in q]) for so, off, q in views]; E["candidates"] = []; E["n_detections"] = 0
        for so, off, q in views:
            t = time.perf_counter(); rgb, depth = self.frame(q, stop); E["steps"]["scan_render_s"] = E["steps"].get("scan_render_s", 0) + time.perf_counter() - t
            t = time.perf_counter(); dets = self.det.detect(rgb); E["steps"]["scan_yolo_s"] = E["steps"].get("scan_yolo_s", 0) + time.perf_counter() - t; E["n_detections"] += len(dets)
            t = time.perf_counter(); cs, _ = self.analyse_scan(dets, depth, stop); E["steps"]["scan_estimate_s"] = E["steps"].get("scan_estimate_s", 0) + time.perf_counter() - t
            for ce in cs:
                ce["scan_view"] = dict(standoff=so, offset_deg=off)
                if "coarse_cut" in ce and any("coarse_cut" in o and np.linalg.norm(np.array(o["coarse_cut"]) - np.array(ce["coarse_cut"])) < 0.03 for o in E["candidates"]): ce["duplicate"] = True
            E["candidates"] += cs
        # ---- close-up + re-look for every reachable candidate (a real robot does it for each cut target it issues; here only for the candidates
        #      that carry a coarse cut: they are the issued targets). Planned from the coarse estimate only.
        for ce in E["candidates"]:
            if "coarse_cut" not in ce or not ce["reachable"] or ce.get("duplicate"): continue
            self.refine(ce, stop)
        E["steps"]["target_total_s"] = time.perf_counter() - T0
        return E


def main(mjcf, out):
    R = Run(mjcf, out); res = []
    for area in R.man["areas"]:
        for side in ("left", "right"):
            for tgt in area["sides"][side]:
                cool(); E = R.process_target(area, side, tgt["id"]); res.append(E)
                json.dump(dict(estimates=res, cpu_temp_c=cpu_temp_c()), open(f"{out}/optionb_estimates.json", "w"), indent=1)
                print(tgt["id"], E.get("error", ""), [(c.get("not_healthy"), "coarse_cut" in c, c.get("closeup"), c.get("relook")) for c in E.get("candidates", [])], flush=True)
    extra = R.distractor_scans(); json.dump(dict(estimates=res, distractor_scans=extra, cpu_temp_c=cpu_temp_c()), open(f"{out}/optionb_estimates.json", "w"), indent=1)
    print("distractor scans:", [(x["frame"], len(x["candidates"])) for x in extra], flush=True)


if __name__ == "__main__":
    t = cpu_temp_c()
    if t is None: sys.exit("CPU temperature unreadable")
    cool(); main(sys.argv[1], sys.argv[2])
