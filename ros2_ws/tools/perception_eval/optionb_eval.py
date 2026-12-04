#!/usr/bin/env python3
"""Option B scoring (B1-B7) AFTER optionb_run.py has written its estimates (the ground truth is read only here).
  python3 tools/perception_eval/optionb_eval.py MJCF ESTIMATES_DIR OUT_DIR [--mission mission_result.json]
Writes optionb_results.json and the option-B section of SUMMARY.md (the earlier P-verdicts stay in the file as history)."""
import json, os, sys

import numpy as np


def main(mjcf, est_dir, out, mission=None):
    man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json")); jaw = json.load(open(os.path.join(out, "jaw_capture.json")))["p7_threshold_mm"]
    E = json.load(open(os.path.join(est_dir, "optionb_estimates.json"))); per = man["perception"]
    targets = {t["id"]: t for a in man["areas"] for s in ("left", "right") for t in a["sides"][s]}
    cen = {k: np.mean([l["base_design_world"] for l in t["leaflets"]], 0) for k, t in targets.items()}
    cen.update({h["id"]: np.mean([l["base_world"] for l in h["leaflets"]], 0) for h in per["healthy_leaves"]}); cen.update({d["id"]: np.mean([l["base_world"] for l in d["leaflets"]], 0) for d in per["distractors"]})
    role = {**{k: "target" for k in targets}, **{h["id"]: "healthy" for h in per["healthy_leaves"]}, **{d["id"]: "distractor" for d in per["distractors"]}}
    dcut = {d["id"]: np.array(d["cut_point_world"]) for d in per["distractors"]}
    rows = []; healthy_sel = set(); distr_issued = []; false_issued = 0; issued_total = 0
    for e in E["estimates"]:
        tg = targets[e["id"]]; true_cut = np.array(tg["cut_point_world"]); true_dir = np.array(tg["petiole_dir_world"]); r = dict(target=e["id"], photo_class=tg["photo_class"])
        sel = [c for c in e.get("candidates", []) if c["not_healthy"] and np.linalg.norm(np.array(c["centre"]) - cen[e["id"]]) <= 0.12]
        r["selected"] = bool(sel); best = None
        for c in e.get("candidates", []):
            if "coarse_cut" in c:
                dd = np.linalg.norm(np.array(c["coarse_cut"]) - true_cut)
                if dd <= 0.05 and (best is None or dd < best[0]): best = (dd, c)
        r["coarse_found"] = best is not None
        if best:
            c = best[1]; r["coarse_err_mm"] = 1e3 * best[0]; r["axis_angle_deg"] = float(np.degrees(np.arccos(np.clip(np.array(c["petiole_dir"]) @ true_dir, -1, 1))))
            r["reachable"] = c["reachable"]; r["closeup"] = c.get("closeup"); r["relook"] = c.get("relook")
            for k in ("refined_cut", "final_cut"):
                if k in c: r[k + "_err_mm"] = 1e3 * float(np.linalg.norm(np.array(c[k]) - true_cut))
            r["steps_s"] = {**e["steps"], **c.get("steps", {})}
        else: r["steps_s"] = dict(e.get("steps", {})); r["note"] = [c.get("note") for c in e.get("candidates", []) if c["not_healthy"]]
        rows.append(r)
        for c in e.get("candidates", []):                                    # B5 over all candidates of the target scan frames
            if not c["not_healthy"]: continue
            near = min(cen, key=lambda k: np.linalg.norm(np.array(c["centre"]) - cen[k])); inr = np.linalg.norm(np.array(c["centre"]) - cen[near]) <= 0.12
            if inr and role[near] == "healthy": healthy_sel.add(near)
            if "coarse_cut" in c and c["reachable"]:
                issued_total += 1; cc = np.array(c["coarse_cut"]); nd = [d for d, v in dcut.items() if np.linalg.norm(cc - v) < 0.06]
                if nd: distr_issued.append(dict(frame=e["id"], distractor=nd))
                elif np.linalg.norm(cc - true_cut) > 0.05 and not any(np.linalg.norm(cc - np.array(t["cut_point_world"])) <= 0.05 for t in targets.values()): false_issued += 1
    for x in E.get("distractor_scans", []):
        for c in x["candidates"]:
            if not c["not_healthy"]: continue
            near = min(cen, key=lambda k: np.linalg.norm(np.array(c["centre"]) - cen[k]))
            if np.linalg.norm(np.array(c["centre"]) - cen[near]) <= 0.12 and role[near] == "healthy": healthy_sel.add(near)
            if "coarse_cut" in c and c["reachable"]:
                issued_total += 1; nd = [d for d, v in dcut.items() if np.linalg.norm(np.array(c["coarse_cut"]) - v) < 0.06]
                if nd: distr_issued.append(dict(frame=x["frame"], distractor=nd))
    inf = np.inf; med = lambda v: float(np.median(v)) if len(v) else None
    ce = [r.get("coarse_err_mm", inf) if r.get("coarse_found") else inf for r in rows]; fe = [r.get("final_cut_err_mm", r.get("refined_cut_err_mm", inf)) for r in rows]; re_ = [r.get("refined_cut_err_mm", inf) for r in rows]
    pf = [r for r in rows if r.get("coarse_found")]; ax = [r["axis_angle_deg"] for r in pf]
    B = dict(B1=dict(selected=int(sum(r["selected"] for r in rows)), of=12), B2=dict(petiole_found=len(pf), axis_ok_le_10deg=int(sum(a <= 10 for a in ax)), median_axis_deg=med(ax)),
             B3=dict(n=len(pf), median_mm_found=med([c for c in ce if np.isfinite(c)]), median_mm_all12=float(np.median(ce))),
             B4=dict(jaw_mm=jaw, final_within_jaw=int(sum(x <= jaw for x in fe)), refined_within_jaw=int(sum(x <= jaw for x in re_)), n_final=int(np.isfinite(fe).sum()), n_refined=int(np.isfinite(re_).sum()),
                     median_final_mm_with_estimate=med([x for x in fe if np.isfinite(x)]), median_refined_mm_with_estimate=med([x for x in re_ if np.isfinite(x)]), final_errors_mm=[None if not np.isfinite(x) else x for x in fe]),
             B5=dict(healthy_leaves_selected=len(healthy_sel), distractor_cut_targets=len(distr_issued), distractor_violations=distr_issued, cut_targets_issued_total=issued_total, false_cut_targets=false_issued),
             B6=dict(median_scan_compute_s=med([r["steps_s"].get("scan_yolo_s", 0) + r["steps_s"].get("scan_estimate_s", 0) for r in rows]),
                     median_target_total_s=med([r["steps_s"].get("target_total_s", 0) for r in rows]),
                     median_closeup_estimate_s=med([r["steps_s"]["closeup_estimate_s"] for r in rows if "closeup_estimate_s" in r["steps_s"]]),
                     median_relook_estimate_s=med([r["steps_s"]["relook_estimate_s"] for r in rows if "relook_estimate_s" in r["steps_s"]])))
    mres = json.load(open(mission)) if mission else None
    res = dict(rows=rows, **B, mission=mres, cpu_temp_c=E.get("cpu_temp_c")); json.dump(res, open(os.path.join(out, "optionb_results.json"), "w"), indent=1)
    f = lambda v, n=1: "n/a" if v is None else (f"{v:.{n}f}" if np.isfinite(v) else "inf")
    V = {"B1": (B["B1"]["selected"] >= 10, f"{B['B1']['selected']}/12 target leaves selected not healthy (rule Q4, scan view planned from the row map only)"),
         "B2": (len(pf) >= 10 and sum(a <= 10 for a in ax) >= 10, f"petiole + stem found for {len(pf)}/12 (coarse cut within 5 cm of the true one); axis within 10 deg for {B['B2']['axis_ok_le_10deg']}; median angle {f(B['B2']['median_axis_deg'])} deg"),
         "B3": (B["B3"]["median_mm_all12"] <= 15, f"median {f(B['B3']['median_mm_found'])} mm over the {len(pf)} found, {f(B['B3']['median_mm_all12'])} counting missing as inf (limit 15)"),
         "B4": (B["B4"]["final_within_jaw"] >= 10, f"{B['B4']['final_within_jaw']}/12 final cut points within {f(jaw, 2)} mm (refined only: {B['B4']['refined_within_jaw']}); estimates exist for {B['B4']['n_final']}/12; median with estimate {f(B['B4']['median_final_mm_with_estimate'], 2)} mm"),
         "B5": (len(distr_issued) == 0, f"healthy leaves selected not healthy (reported): {len(healthy_sel)}; cut targets on distractors: {len(distr_issued)} (0 required); {issued_total} cut targets issued in total, {false_issued} not on a target leaf"),
         "B6": (None, f"reported, not gated: compute per target (YOLO + estimates; arm moves not simulated here) median {f(B['B6']['median_target_total_s'], 2)} s; scan YOLO+estimate {f(B['B6']['median_scan_compute_s'], 2)} s vs the 0.5 s look budget; close-up fit {f(B['B6']['median_closeup_estimate_s'], 2)} s, re-look fit {f(B['B6']['median_relook_estimate_s'], 2)} s"),
         "B7": (None, "NOT RUN: " + (mres.get("reason", "") if mres else "see report"))}
    L = ["", "## Option B (section 15, rules B1-B7 = RULES.md amendment A-B): results generated by tools/perception_eval/optionb_run.py + optionb_eval.py", "",
         "The leaflet-keypoint verdicts P3, P4, P5, P7 above stay as history. Option B: the model decides WHICH leaf (Q4), depth geometry decides WHERE.", "",
         "| Rule | Verdict | Evidence |", "|---|---|---|"]
    for k in ("B1", "B2", "B3", "B4", "B5", "B6", "B7"):
        ok, ev = V[k]; L.append(f"| {k} | {'NOT RUN' if (ok is None and ev.startswith('NOT RUN')) else ('REPORTED' if ok is None else ('PASS' if ok else 'FAIL'))} | {ev} |")
    L += ["", "| target | selected | coarse found | coarse err [mm] | axis [deg] | refined err [mm] | final err [mm] | close-up | re-look |", "|---|---|---|---|---|---|---|---|---|"]
    for r in rows: L.append(f"| {r['target']} | {r['selected']} | {r['coarse_found']} | {f(r.get('coarse_err_mm'))} | {f(r.get('axis_angle_deg'))} | {f(r.get('refined_cut_err_mm'), 2)} | {f(r.get('final_cut_err_mm'), 2)} | {r.get('closeup', '')} | {r.get('relook', '')} |")
    L += ["", "Scoring definitions: selected = a not-healthy candidate within 12 cm of the true leaf centre; found = a coarse cut point within 5 cm of the true cut point; errors are 3-D distances to the manifest `cut_point_world`; axis angle vs `petiole_dir_world`; "
          "ground truth only here, after the estimates were written; scan, close-up and re-look views are planned from the row map (plant positions, nominal cut heights) and the coarse estimate only. "
          "The pre-cut re-look uses the pre-cut pose of the refined cut (analytic IK) and corrects the cut point laterally. Simulation depth is ideal (no sensor noise): B4 is an upper bound.", ""]
    sm = os.path.join(out, "SUMMARY.md"); s = open(sm).read(); k = s.find("\n## Option B")
    open(sm, "w").write((s if k < 0 else s[:k]).rstrip("\n") + "\n" + "\n".join(L))


if __name__ == "__main__":
    a = sys.argv[1:]; main(a[0], a[1], a[2], a[a.index("--mission") + 1] if "--mission" in a else None)
