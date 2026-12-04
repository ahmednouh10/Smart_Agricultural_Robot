#!/usr/bin/env python3
"""Option B + design amendment A4 (stage 1, offline): multi-stop scan (A3) -> fused leaf candidates / stem / petiole -> for every reachable leaf a
NEXT-BEST-VIEW loop (up to 4 views) over lift x wrist pitch (-90..+90 deg) x standoff 0.10-0.25 m x azimuth from every stop of the area, with a full
arm-vs-plant collision check, planned from the robot's coarse estimate only -> petiole / stem refit on every view -> stop when two consistent confident
views exist -> cut point = clearest petiole point 3-5 cm from the stem axis (>= the B8 clearance) -> pre-cut re-look (lateral correction).
Writes optionb_a4_estimates.json; scored by optionb_eval.py --tag a4 (ground truth only there).
  nice -n 19 ~/venvs/yolo/bin/python tools/perception_eval/optionb_a4.py MJCF OUT_DIR"""
import json, os, sys, time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from optionb_multistop import MultiRun
from optionb_run import H0, cool, cpu_temp_c
from greenhouse_perception.optionb_core import CLEARANCE_B8, choose_cut_distance, cut_from_axes, fit_petiole, fit_stem, refit_local
from greenhouse_perception.mirror import ARM_JOINTS
from greenhouse_perception.viewsearch import ArmCameraFK, ObstacleField, VoxelOccupancy, solve_views_seeded, visibility

PITCHES = np.radians(np.arange(-90, 91, 22.5)); STANDOFFS = (0.10, 0.14, 0.18, 0.25); AZIMUTHS = np.radians(np.arange(0, 360, 45))
RELOOK_ANG = 8.0; RELOOK_SHIFT = 0.008; GATE_J = 0.035; GATE_ANG = 35.0; BUDGET = 4; N_GOOD = 250; LEN_GOOD = 0.03; TOP_K = 25


class A4Run(MultiRun):
    def __init__(self, mjcf, out):
        super().__init__(mjcf, out); self.fk = ArmCameraFK.from_mirror(self.reach.ik, self.mir); self.hz = float(self.mir._qpos_home[2])
        self.mir.set_base_pose(0, 0, 0); self.mir.update(); self.obst = ObstacleField.from_mirror(self.mir)
        m = self.mir.model; self.arm_g = list(self.vp.arm_geoms)
        self.dverts = {g: m.mesh_vert[m.mesh_vertadr[m.geom_dataid[g]]:m.mesh_vertadr[m.geom_dataid[g]] + m.mesh_vertnum[m.geom_dataid[g]]][::6] for g in self.arm_g}
        print(f"obstacles: rigid {len(self.obst.rp)}, soft {len(self.obst.sp)}", flush=True)

    def ev(self, kind, **kw):
        """Event hook (no-op here): the one-leaf demo (tools/perception_demo) overrides it to log pipeline steps with the simulation time."""

    # --------------------------------------------------------------------------------------------- scan (A3) keeping the clouds
    def scan_stop(self, stop, nom, az, E):
        views = []; self.mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); self.mir.update()
        for fb in (False, True):
            for so, off in self.vp.candidates(az, fb):
                ok, q, err, dist = self.vp.solve_candidate(stop, nom, az, so, off)
                if ok: views.append((so, off, q))
                if len(views) >= 2: break
            if views: break
        out = []
        for so, off, q in views:
            t = time.perf_counter(); rgb, depth = self.frame(q, stop); E["steps"]["scan_render_s"] = E["steps"].get("scan_render_s", 0) + time.perf_counter() - t
            t = time.perf_counter(); dets = self.det.detect(rgb); E["steps"]["scan_yolo_s"] = E["steps"].get("scan_yolo_s", 0) + time.perf_counter() - t; E["n_detections"] += len(dets); self.ev("detect", dets=dets, stop=stop)
            t = time.perf_counter(); cs, cl = self.analyse_scan(dets, depth, stop); E["steps"]["scan_estimate_s"] = E["steps"].get("scan_estimate_s", 0) + time.perf_counter() - t
            self._clouds.append(cl[::3]); self.ev("scan_candidates", cands=cs)
            for ce in cs: ce["scan_view"] = dict(standoff=so, offset_deg=off)
            out += cs
        return out

    # --------------------------------------------------------------------------------------------- arm collision
    def arm_world_points(self, q, stop):
        self.mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); self.mir.set_joints(ARM_JOINTS, q); self.mir.update(); d = self.mir.data
        return np.vstack([self.dverts[g] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] for g in self.arm_g])

    def collision_free(self, q, stop, ignore):
        ok, rg, sg = self.obst.check(self.arm_world_points(q, stop), ignore); return ok, rg, sg

    # --------------------------------------------------------------------------------------------- next-best view search
    def candidate_views(self, stop, C, J, d, occ, used, ignore, seeds=12):
        """Ranked collision-free views at `stop` for the petiole near the planning point C (junction J, direction d), from the voxel occupancy `occ`."""
        base = np.array([stop["x"], stop["y"], 0.0]) + np.array([0, 0, self.hz])
        r = solve_views_seeded(self.fk, C - base, rng=np.random.default_rng(1))
        if len(r["q"]) == 0: return [], dict(solved=0)
        key = np.round(r["q"] / 0.06).astype(int); _, first = np.unique(key, axis=0, return_index=True); idx = np.sort(first)           # dedupe
        samples = [J + t * d for t in np.linspace(0.028, 0.058, 7)]; sc = []
        for i in idx:
            cam = base + r["pos"][i]; z = r["zaxis"][i]
            if any(np.linalg.norm(cam - u["pos"]) < 0.03 and np.degrees(np.arccos(np.clip(z @ u["z"], -1, 1))) < 15 for u in used): continue
            sinv = float(np.sqrt(max(1 - (z @ d) ** 2, 0.0))); sc.append((sinv, i, cam, z))
        sc.sort(key=lambda x: -x[0]); sc = sc[:80]; scored = []
        for sinv, i, cam, z in sc:                                                          # visibility only for the 80 most side-on, then collision for the best
            v = visibility(cam, samples, occ, ignore_line=(J, d)); scored.append((v * (0.4 + 0.6 * sinv), v, sinv, i, cam, z))
        scored.sort(key=lambda x: -x[0]); out = []; ncoll = 0
        for s, v, sinv, i, cam, z in scored[:TOP_K]:
            if v < 0.4: break
            ncoll += 1; ok, rg, sg = self.collision_free(r["q"][i], stop, ignore)
            if ok: out.append(dict(q=r["q"][i].tolist(), pos=cam, z=z, score=float(s), visible=float(v), sin_view=float(sinv), standoff=float(r["standoff"][i]), pitch_deg=float(np.degrees(r["pitch"][i])), rigid_gap_mm=1e3 * rg))
        return out, dict(solved=int(len(r["q"])), unique=int(len(idx)), scored=len(scored), collision_checked=ncoll, feasible=len(out))

    def estimate_view(self, cl, cam, ce_prior, coarse=None):
        """Stem + petiole fit on one view's cloud, seeded from the prior estimate. Returns dict(J, d, stem_xy, stem_r, pet_r, n, length) or None."""
        J0, d0 = np.array(ce_prior["junction"]), np.array(ce_prior["petiole_dir"]); sxy = np.array(ce_prior["stem_xy"])
        stem = fit_stem(cl, sxy, (J0[2] - 0.06, J0[2] + 0.06))
        if stem is None: return None
        pet = fit_petiole(cl, stem, J0 + 0.05 * d0, z_hint=J0[2], region=0.03, max_len=0.12)
        if pet is None: return None
        cut, J, d = cut_from_axes(stem, pet, 0.0); rel = cl - J; t = rel @ d; rad = np.linalg.norm(rel - np.outer(t, d), axis=1); on = (rad <= pet["r"] + 0.0015) & (t > 0.0) & (t < 0.12)
        length = float(np.ptp(t[on])) if on.sum() > 5 else 0.0
        if coarse is not None:                                                                    # sanity gate against the robot's own coarse estimate: another leaf's petiole is rejected
            Jc, dc = coarse
            if np.linalg.norm(J - Jc) > GATE_J or np.degrees(np.arccos(np.clip(d @ dc, -1, 1))) > GATE_ANG: return None
        return dict(J=J, d=d, stem=stem, pet=pet, n=int(on.sum()), length=length, cloud=cl, cam=cam, stem_xy=stem["xy_at"](J[2]), stem_r=stem["r"], pet_r=pet["r"], ok=bool(stem["diameter_ok"] and pet["diameter_ok"]))

    @staticmethod
    def consistent(a, b, ang=3.0, tol=0.0025):
        return (np.degrees(np.arccos(np.clip(a["d"] @ b["d"], -1, 1))) <= ang and np.linalg.norm((a["J"] + 0.045 * a["d"]) - (b["J"] + 0.045 * b["d"])) <= tol)

    def nbv(self, ce, stops, clouds):
        """Next-best-view loop for one fused leaf; fills ce (views, refined cut, chosen distance, ...)."""
        T0 = time.perf_counter(); C = np.array(ce["junction"]) + 0.045 * np.array(ce["petiole_dir"]); J, d = np.array(ce["junction"]), np.array(ce["petiole_dir"]); prior = dict(ce); coarse = (J.copy(), d.copy())
        occ_pts = [c for c in clouds]; used = []; est = []; log = []
        ignore = (C, 0.12)                                                                      # target-leaf region: the soft clearance is not applied inside
        for it in range(BUDGET):
            occ = VoxelOccupancy(np.vstack(occ_pts)); best = None; info = {}
            for k in ce["reachable_from_stops"] or range(len(stops)):
                cands, inf = self.candidate_views(stops[k]["stop"], C, J, d, occ, used, ignore)
                info[k] = inf
                if cands and (best is None or cands[0]["score"] > best[1]["score"]): best = (k, cands[0])
            if best is None: log.append(dict(view=it, error="no collision-free view", search=info)); break
            k, v = best; stop = stops[k]["stop"]; used.append(dict(pos=v["pos"], z=v["z"]))
            self.ev("nbv_view", it=it, stop_idx=k, view=v); rgb, depth = self.frame(v["q"], stop); cl, _ = self.cloud(depth, 1); e = self.estimate_view(cl, v["pos"], prior, coarse)
            rec = dict(view=it, stop=k, q=v["q"], pitch_deg=v["pitch_deg"], standoff=v["standoff"], score=v["score"], visible=v["visible"], sin_view=v["sin_view"], rigid_gap_mm=v["rigid_gap_mm"], search=info)
            if e is None: rec["fit"] = False; occ_pts.append(cl[::6]); log.append(rec); continue
            self.ev("nbv_fit", it=it, est=e)
            rec.update(fit=True, n=e["n"], length=e["length"], ok=e["ok"], good=bool(e["n"] >= N_GOOD and e["length"] >= LEN_GOOD and e["ok"])); est.append(e); e["stop_idx"] = k; e["q"] = v["q"]
            prior = dict(prior, junction=e["J"].tolist(), petiole_dir=e["d"].tolist(), stem_xy=e["stem_xy"].tolist()); J, d = e["J"], e["d"]; C = J + 0.045 * d; log.append(rec)
            good = [x for x in est if x["n"] >= N_GOOD and x["length"] >= LEN_GOOD and x["ok"]]
            pair = next(((a, b) for i, a in enumerate(good) for b in good[i + 1:] if self.consistent(a, b)), None)
            if pair: rec["stopped"] = "two consistent confident views"; break
        ce["nbv"] = dict(views=log, views_used=len(log), time_s=time.perf_counter() - T0, converged=bool(est and any(l.get("stopped") for l in log)))
        if not est: ce["closeup"] = "no usable close-up view"; return
        good = [x for x in est if x["n"] >= N_GOOD and x["length"] >= LEN_GOOD and x["ok"]] or [max(est, key=lambda x: x["n"])]
        grp = next(([a, b] for i, a in enumerate(good) for b in good[i + 1:] if self.consistent(a, b)), [max(good, key=lambda x: x["n"])])
        d_avg = np.mean([x["d"] for x in grp], 0); d_avg /= np.linalg.norm(d_avg); J_avg = np.mean([x["J"] for x in grp], 0); bestv = max(grp, key=lambda x: x["n"])
        pet = dict(bestv["pet"], p0=J_avg, d=d_avg); stem = bestv["stem"]
        # stem axis re-fit on the clouds of ALL views (the stem is seen from several sides, the petiole band itself is left out), junction = petiole axis crossing the new stem axis
        zc = float(J_avg[2]); allcl = np.vstack([x["cloud"] for x in est]); allcl = allcl[np.abs(allcl[:, 2] - zc) > 0.012]; st2 = fit_stem(allcl, stem["xy_at"](zc), (zc - 0.07, zc + 0.07))
        ce["stem_refit"] = None if st2 is None else dict(r=st2["r"], diameter_ok=st2["diameter_ok"], n=st2["n"], shift_mm=1e3 * float(np.linalg.norm(st2["xy_at"](zc) - stem["xy_at"](zc))), old_r=stem["r"])
        if st2 is not None and st2["diameter_ok"] and np.linalg.norm(st2["xy_at"](zc) - stem["xy_at"](zc)) <= 0.02:
            ce["stem_refit_shift_mm"] = 1e3 * float(np.linalg.norm(st2["xy_at"](zc) - stem["xy_at"](zc))); stem = st2; _, J_avg, d_avg = cut_from_axes(stem, pet, 0.0); pet = dict(pet, p0=J_avg, d=d_avg)
        rule = choose_cut_distance(bestv["cloud"], stem, pet, bestv["cam"])
        if rule is None: ce["closeup"] = "no unoccluded petiole point in the 4-5 cm window"; return
        stop = stops[bestv["stop_idx"]]["stop"]; C2 = J_avg + rule["d"] * d_avg; self.ev("cut_choice", rule=rule, stem=stem, pet=pet, d_avg=d_avg, J_avg=J_avg, C2=C2)
        ce.update(closeup="ok", refined_cut=C2.tolist(), refined_dir=d_avg.tolist(), cut_distance=rule["d"], cut_inliers=rule["inliers"], closeup_stop=bestv["stop_idx"], refined_petiole_r=pet["r"], refined_stem_r=stem["r"])
        # pre-cut re-look (analytic IK, 30 mm before the cut along the approach), lateral correction of the cut point
        t = time.perf_counter(); order = [bestv["stop_idx"]] + [k for k in range(len(stops)) if k != bestv["stop_idx"]]; sols = []
        for k in order:                                                                            # the stop from which the refined cut is reachable (close-up stop first)
            stop = stops[k]["stop"]; cb = self.base_pt(C2, stop); sols = self.reach.solutions(cb)
            if sols: ce["cut_stop"] = k; break
        if not sols: ce["relook"] = "no IK solution for the refined cut from any stop"; return
        sol = min(sols, key=lambda s: float(np.abs(s["q"] - np.array(bestv["q"])).sum())); p_, Rt = self.reach.ik.fk(sol["q"]); a = Rt[:, 2]
        sp = self.reach.ik.best(cb - 0.03 * a, self.reach.pitch, branch=sol["branch"], seed=sol["q"], min_sin_phi=0.1); ce["cut_plan"] = dict(q_cut=sol["q"].tolist(), branch=sol["branch"], stop_idx=k)
        if sp is None: ce["relook"] = "no IK solution for the pre-cut pose"; return
        self.ev("relook_view", C2=C2, stop_idx=k); rgb3, depth3 = self.frame(sp["q"], stop); cl3, _ = self.cloud(depth3, 1)
        relp = cl3 - J_avg; tt_ = relp @ d_avg; rr_ = np.linalg.norm(relp - np.outer(tt_, d_avg), axis=1)
        ce["relook_diag"] = dict(n_cloud=int(len(cl3)), n_tube=int(((tt_ >= 0.012) & (tt_ <= 0.075) & (rr_ <= 0.006)).sum()), n_tube_wide=int(((tt_ >= 0.0) & (tt_ <= 0.1) & (rr_ <= 0.02)).sum()))
        pet3 = refit_local(cl3, J_avg, d_avg, pet["r"])
        if pet3 is not None and (np.degrees(np.arccos(np.clip(pet3["d"] @ d_avg, -1, 1))) > RELOOK_ANG or np.linalg.norm(pet3["p0"] + ((C2 - pet3["p0"]) @ pet3["d"]) * pet3["d"] - C2) > RELOOK_SHIFT):
            ce["relook_rejected"] = dict(p0=pet3["p0"].tolist(), d=pet3["d"].tolist(), n=pet3["n"]); pet3 = None
        if pet3 is None: ce["relook"] = "petiole not found or inconsistent at the pre-cut pose (kept the close-up estimate)"; ce["final_cut"] = C2.tolist(); ce["final_dir"] = d_avg.tolist()
        else:
            ce["relook_fit"] = dict(p0=pet3["p0"].tolist(), d=pet3["d"].tolist(), r=pet3["r"], n=pet3["n"], pre_cut_q=sp["q"].tolist())
            tt = float((C2 - pet3["p0"]) @ pet3["d"]); C3 = pet3["p0"] + tt * pet3["d"]; ce.update(relook="ok", final_cut=C3.tolist(), final_dir=pet3["d"].tolist(), relook_shift_mm=1e3 * float(np.linalg.norm(C3 - C2)))
        ce["nbv"]["relook_s"] = time.perf_counter() - t

    def process_target_a4(self, area, side, tid, stops):
        E = dict(id=tid, side=side, area=area["index"], steps={}, n_detections=0); T0 = time.perf_counter(); nom, _, az = self.nominal(area, side, tid); allc = []; self._clouds = []
        for k, s in enumerate(stops):
            for c in self.scan_stop(s["stop"], nom, az, E): c["stop_idx"] = k; allc.append(c)
        t = time.perf_counter(); E["candidates"] = self.fuse(allc); E["steps"]["fuse_s"] = time.perf_counter() - t; E["stops"] = [dict(dx=s["dx"], **s["stop"]) for s in stops]
        clouds = self._clouds
        for ce in E["candidates"]:
            if "coarse_cut" not in ce or not ce.get("not_healthy"): continue                       # every not-healthy candidate gets views; reachability is decided on the refined cut
            self.nbv(ce, stops, clouds); ce["steps"] = dict(nbv_s=ce["nbv"]["time_s"], views=ce["nbv"]["views_used"])
        E["steps"]["target_total_s"] = time.perf_counter() - T0; return E


def main(mjcf, out):
    R = A4Run(mjcf, out); res = []; areas = []; v = 0.20
    for area in R.man["areas"]:
        stops = R.stops_for(area); t0 = time.perf_counter(); tl = len(res)
        for side in ("left", "right"):
            for tgt in area["sides"][side]:
                if os.environ.get("A4_ONLY") and tgt["id"] not in os.environ["A4_ONLY"].split(","): continue
                cool(); E = R.process_target_a4(area, side, tgt["id"], stops); res.append(E)
                print(tgt["id"], [(c.get("not_healthy"), "coarse_cut" in c, c.get("closeup"), c.get("relook"), (c.get("nbv") or {}).get("views_used")) for c in E["candidates"] if c.get("not_healthy")], flush=True)
                json.dump(dict(estimates=res, areas=areas, cpu_temp_c=cpu_temp_c()), open(f"{out}/optionb_a4_estimates.json", "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        xs = sorted(s["stop"]["x"] for s in stops); drive = (xs[-1] - xs[0]) * 2 / v if len(xs) > 1 else 0.0
        areas.append(dict(area=area["index"], n_stops=len(stops), dx=[s["dx"] for s in stops], compute_s=time.perf_counter() - t0, extra_drive_s_estimate=drive, extra_hold_s_estimate=0.3 * max(len(stops) - 1, 0) * 2))
    extra = R.distractor_scans(); json.dump(dict(estimates=res, areas=areas, distractor_scans=extra, cpu_temp_c=cpu_temp_c()), open(f"{out}/optionb_a4_estimates.json", "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))


if __name__ == "__main__":
    if cpu_temp_c() is None: sys.exit("CPU temperature unreadable")
    cool(); main(sys.argv[1], sys.argv[2])
