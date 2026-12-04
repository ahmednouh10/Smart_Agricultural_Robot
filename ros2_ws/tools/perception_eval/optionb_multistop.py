#!/usr/bin/env python3
"""Option B with 2-3 parking positions per work area (design amendment A3). Same pipeline as optionb_run.py, plus:
  * stops: the area's stop pose and +-0.20 m along x (same y, yaw), kept if the arm can reach >= 2 of the area's 4 nominal band points (analytic IK) from it;
    chosen from reach and aisle clearance only (the base only moves along the aisle axis), NO ground truth;
  * scan (<= 2 feasible views per stop, planned from the row map) at every stop; candidates / stem / petiole estimates are FUSED in the world frame
    with the stop poses the robot knows (the mirror state of each frame is set from that stop pose; the estimator never sees ground truth);
  * close-up + pre-cut re-look from the stop with the best feasible close-up per leaf (smallest residual + distance error).
Writes optionb_ms_estimates.json (same layout as optionb_estimates.json plus per-area time); scored by optionb_eval.py --tag ms.
  nice -n 19 ~/venvs/yolo/bin/python tools/perception_eval/optionb_multistop.py MJCF OUT_DIR"""
import json, os, sys, time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from optionb_run import CFG, Run, cool, cpu_temp_c

DX = (0.0, -0.20, 0.20)
MISSION = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mujoco_mission", "mission.yaml")))


class MultiRun(Run):
    def nominal(self, area, side, tid):
        sg = 1 if side == "left" else -1; pl = int(area["target_plants"][side][-2:])
        xs = self.man["layout"]["plants_left_x" if side == "left" else "plants_right_x"][pl]; zc = CFG["target"]["cut_heights"][int(tid[-1]) - 1]
        return np.array([xs, sg * (self.man["layout"]["stem_line_y"] - 0.10), zc - 0.04]), np.array([xs, sg * (self.man["layout"]["stem_line_y"] - 0.06), zc]), -90.0 * sg

    def stops_for(self, area):
        base = area["stop_pose"]; pts = [self.nominal(area, s, t["id"])[1] for s in ("left", "right") for t in area["sides"][s]]; out = []
        for dx in DX:
            st = dict(x=base["x"] + dx, y=base["y"], yaw=base["yaw"]); n = sum(self.reachable(p, st) for p in pts)
            if dx == 0.0 or n >= 2: out.append(dict(stop=st, dx=dx, nominal_points_reachable=int(n)))
        return out

    def scan_stop(self, stop, nom, az, E):
        views = []
        self.mir.set_base_pose(stop["x"], stop["y"], stop["yaw"]); self.mir.update()
        for fb in (False, True):
            for so, off in self.vp.candidates(az, fb):
                ok, q, err, dist = self.vp.solve_candidate(stop, nom, az, so, off)
                if ok: views.append((so, off, q))
                if len(views) >= 2: break
            if views: break
        out = []
        for so, off, q in views:
            t = time.perf_counter(); rgb, depth = self.frame(q, stop); E["steps"]["scan_render_s"] = E["steps"].get("scan_render_s", 0) + time.perf_counter() - t
            t = time.perf_counter(); dets = self.det.detect(rgb); E["steps"]["scan_yolo_s"] = E["steps"].get("scan_yolo_s", 0) + time.perf_counter() - t; E["n_detections"] += len(dets)
            t = time.perf_counter(); cs, _ = self.analyse_scan(dets, depth, stop); E["steps"]["scan_estimate_s"] = E["steps"].get("scan_estimate_s", 0) + time.perf_counter() - t
            for ce in cs: ce["scan_view"] = dict(standoff=so, offset_deg=off)
            out += cs
        return out

    @staticmethod
    def fuse(cands):
        """Fuse leaf candidates of all stops in the world frame. Candidates with a coarse cut: clusters within 3 cm (single linkage); the fused estimate is the
        mean over the members whose stem/petiole diameters are plausible (all members if none is), direction = mean direction. Candidates without a cut:
        clusters of centres within 8 cm (selection only)."""
        out = []; used = set()
        withcut = [i for i, c in enumerate(cands) if c["not_healthy"] and "coarse_cut" in c]
        for i in withcut:
            if i in used: continue
            grp = [i]; used.add(i); changed = True
            while changed:
                changed = False
                for j in withcut:
                    if j not in used and any(np.linalg.norm(np.array(cands[j]["coarse_cut"]) - np.array(cands[k]["coarse_cut"])) < 0.03 for k in grp): grp.append(j); used.add(j); changed = True
            good = [k for k in grp if cands[k].get("stem_diameter_ok") and cands[k].get("petiole_diameter_ok")] or grp
            f = dict(cands[good[0]]); f["coarse_cut"] = np.mean([cands[k]["coarse_cut"] for k in good], 0).tolist()
            d = np.mean([cands[k]["petiole_dir"] for k in good], 0); f["petiole_dir"] = (d / np.linalg.norm(d)).tolist(); f["junction"] = np.mean([cands[k]["junction"] for k in good], 0).tolist()
            f["stem_xy"] = np.mean([cands[k]["stem_xy"] for k in good], 0).tolist(); f["fused_from"] = len(grp); f["reachable_from_stops"] = sorted({cands[k]["stop_idx"] for k in grp if cands[k]["reachable"]})
            f["reachable"] = bool(f["reachable_from_stops"]); f["stops_seen"] = sorted({cands[k]["stop_idx"] for k in grp}); out.append(f)
        rest = [i for i, c in enumerate(cands) if i not in used]
        for i in rest:
            if i in used: continue
            grp = [i]; used.add(i)
            for j in rest:
                if j not in used and np.linalg.norm(np.array(cands[j]["centre"]) - np.array(cands[i]["centre"])) < 0.08: grp.append(j); used.add(j)
            f = dict(cands[i]); f["not_healthy"] = any(cands[k]["not_healthy"] for k in grp); f["fused_from"] = len(grp); f["stops_seen"] = sorted({cands[k]["stop_idx"] for k in grp}); out.append(f)
        return out

    def process_target_ms(self, area, side, tid, stops):
        E = dict(id=tid, side=side, area=area["index"], steps={}, n_detections=0); T0 = time.perf_counter(); nom, _, az = self.nominal(area, side, tid); allc = []
        for k, s in enumerate(stops):
            for c in self.scan_stop(s["stop"], nom, az, E): c["stop_idx"] = k; allc.append(c)
        t = time.perf_counter(); E["candidates"] = self.fuse(allc); E["steps"]["fuse_s"] = time.perf_counter() - t; E["stops"] = [dict(dx=s["dx"], **s["stop"]) for s in stops]
        for ce in E["candidates"]:
            if "coarse_cut" not in ce or not ce["reachable"]: continue
            C1, d1 = np.array(ce["coarse_cut"]), np.array(ce["petiole_dir"]); t = time.perf_counter(); best = None
            for k in ce["reachable_from_stops"]:                                                   # the stop with the best feasible close-up
                ch = self.plan_closeup(C1, d1, stops[k]["stop"])
                if ch is not None:
                    score = ch[2] + abs(ch[3] - 0.125)
                    if best is None or score < best[0]: best = (score, k, ch)
            ce["steps"] = dict(closeup_select_s=time.perf_counter() - t)
            if best is None: ce["closeup"] = "no feasible close-up pose from any stop"; continue
            ce["closeup_stop"] = best[1]; st = ce["steps"]; self.refine(ce, stops[best[1]]["stop"], chosen=best[2]); ce["steps"].update(st)
        E["steps"]["target_total_s"] = time.perf_counter() - T0
        return E


def main(mjcf, out):
    R = MultiRun(mjcf, out); res = []; areas = []
    v = MISSION["drive"]["v_max"]
    for area in R.man["areas"]:
        stops = R.stops_for(area); t0 = time.perf_counter(); tl = len(res)
        for side in ("left", "right"):
            for tgt in area["sides"][side]:
                cool(); E = R.process_target_ms(area, side, tgt["id"], stops); res.append(E)
                print(tgt["id"], f"stops={len(stops)}", [(c.get("not_healthy"), "coarse_cut" in c, c.get("closeup"), c.get("relook")) for c in E["candidates"]], flush=True)
        xs = sorted(s["stop"]["x"] for s in stops); drive = (xs[-1] - xs[0]) * 2 / v if len(xs) > 1 else 0.0      # sweep the stops and come back (upper bound on the extra driving)
        areas.append(dict(area=area["index"], n_stops=len(stops), dx=[s["dx"] for s in stops], nominal_points_reachable=[s["nominal_points_reachable"] for s in stops],
                          compute_s=time.perf_counter() - t0, extra_drive_s_estimate=drive, extra_hold_s_estimate=0.3 * max(len(stops) - 1, 0) * 2,
                          scan_compute_s=sum(e["steps"].get("scan_yolo_s", 0) + e["steps"].get("scan_estimate_s", 0) + e["steps"].get("scan_render_s", 0) for e in res[tl:])))
        json.dump(dict(estimates=res, areas=areas, cpu_temp_c=cpu_temp_c()), open(f"{out}/optionb_ms_estimates.json", "w"), indent=1)
    extra = R.distractor_scans(); json.dump(dict(estimates=res, areas=areas, distractor_scans=extra, cpu_temp_c=cpu_temp_c()), open(f"{out}/optionb_ms_estimates.json", "w"), indent=1)


if __name__ == "__main__":
    if cpu_temp_c() is None: sys.exit("CPU temperature unreadable")
    cool(); main(sys.argv[1], sys.argv[2])
