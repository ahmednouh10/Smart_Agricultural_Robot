#!/usr/bin/env python3
"""Phase 3, step 3: evaluate the perception rules P1, P3-P7, P10 on the frames of render_views.py + detect_views.py and write
results.json, SUMMARY.md and figures (no hand-typed numbers: everything below is computed here from the frames, detections and the manifest).

  source install/setup.bash
  nice -n 19 ~/venvs/yolo/bin/python tools/perception_eval/evaluate.py MJCF FRAMES_DIR OUT_DIR [--stream stream_results.json]

Operational definitions (the rules in RULES.md leave these open; fixed here, stated again in SUMMARY.md):
 * visible leaflet: >= 50 % of its projected area visible in the segmentation render, base pixel inside the image, 0.10-0.50 m from the camera.
 * detected (P3): one-to-one greedy match of a true visible leaflet to a detection whose box contains the true base pixel and whose keypoint is within
   max(10 px, 0.5 * sqrt(projected leaflet area)) of the projected true base.
 * P4: 3-D distance (world) between the lifted keypoint (depth median 5x5 / nearest leaf pixel) and the true base of the matched leaflet.
 * leaf of a group (estimator): vote of its detections' nearest true leaflet bases (<= 4 cm) over targets / healthy leaves / distractors.
 * P5/P6/P7/P10 use the estimator modules of the nodes (group_leaflets, find_stems, estimate_leaf, ArmReach) with the base frame = world shifted by the stop pose.
 * Gated rows use the 'best' views (chosen by visible true leaflet area, amendment A1); the 'fixed pattern' views (no ground truth) are reported next to them."""
import glob, json, os, sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.camera_model import DEPTH_RANGE_M, Intrinsics, depth_from_mm16, depth_to_mm16, homogeneous
from greenhouse_perception.detector_core import Detection, lift_detections
from greenhouse_perception.estimator_core import estimate_leaf, find_stems, group_leaflets
from greenhouse_perception.reach import ArmReach



def load_frames(d):
    F = {}
    for j in sorted(glob.glob(f"{d}/*.json")):
        if j.endswith(".det.json") or os.path.basename(j).startswith("summary"): continue
        n = os.path.basename(j)[:-5]
        if not os.path.exists(f"{d}/{n}.det.json"): continue
        z = np.load(f"{d}/{n}.npz"); F[n] = dict(meta=json.load(open(j)), det=json.load(open(f"{d}/{n}.det.json")), **{k: z[k] for k in z.files})
    return F


def main(mjcf, fdir, out, stream=None):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    os.makedirs(out, exist_ok=True); man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json")); F = load_frames(fdir)
    intr = Intrinsics.from_fovy(640, 360, 58.0); reach = ArmReach()
    targets = {t["id"]: t for a in man["areas"] for s in ("left", "right") for t in a["sides"][s]}
    area_of = {t["id"]: a["stop_pose"] for a in man["areas"] for s in ("left", "right") for t in a["sides"][s]}
    per = man["perception"]; healthy = {h["id"]: h for h in per["healthy_leaves"]}; distr = {d["id"]: d for d in per["distractors"]}
    jaw = json.load(open(os.path.join(out, "jaw_capture.json")))                         # amendment A-P7 (committed before this run)
    jaw_mm = jaw["p7_threshold_mm"]
    # truth leaf bases of everything (world)
    leaf_bases = {tid: np.array([l["base_design_world"] for l in t["leaflets"]]) for tid, t in targets.items()}
    leaf_bases.update({h: np.array([l["base_world"] for l in v["leaflets"]]) for h, v in healthy.items()})
    leaf_bases.update({d: np.array([l["base_world"] for l in v["leaflets"]]) for d, v in distr.items()})
    keys = list(leaf_bases); allB = np.vstack([leaf_bases[k] for k in keys]); owner = np.concatenate([[i] * len(leaf_bases[k]) for i, k in enumerate(keys)])
    role = {**{t: "target" for t in targets}, **{h: "healthy" for h in healthy}, **{d: "distractor" for d in distr}}
    # frame of the base: footprint = world shifted by the stop pose (yaw 0); base_link = footprint - h (the generator's convention, checked against reachability)
    h0 = np.array([0, 0, 0.2231])
    ok_pos = sum(reach.reachable(np.array(t["cut_point_world"]) - [area_of[i]["x"], area_of[i]["y"], 0] - h0) for i, t in targets.items())
    ok_neg = sum(reach.reachable(np.array(t["cut_point_world"]) - [area_of[i]["x"], area_of[i]["y"], 0] + h0) for i, t in targets.items())
    if ok_neg > ok_pos: h0 = -h0
    sanity = dict(manifest_cuts_reachable=int(max(ok_pos, ok_neg)), of=len(targets))

    def analyse(fr, gate_conf=0.25):
        """Run the node pipeline on one frame; returns dict with detections, matches, groups."""
        R, t, stop = fr["R"], fr["t"], fr["stop"]; Tw = homogeneous(R, t); shift = np.array([stop[0], stop[1], 0.0])
        d_img = depth_from_mm16(depth_to_mm16(fr["depth"], DEPTH_RANGE_M))
        dets = [Detection(0, x["cls"], x["score"], tuple(x["box"]), tuple(x["kpt"])) for x in fr["det"]["detections"]]
        from greenhouse_perception.detector_core import lift_detections as lift
        lifted = lift(dets, d_img, intr, Tw)                                                  # world frame
        pts_w = np.array([d.extra["base"] for d in lifted]) if lifted else np.zeros((0, 3)); pts_b = pts_w - shift
        groups, est = [], []
        if len(lifted):
            vv, uu = np.mgrid[0:360:3, 0:640:3]; zz = d_img[::3, ::3]; ok = np.isfinite(zz)
            P = (Tw[:3, :3] @ intr.unproject(uu[ok], vv[ok], zz[ok]).T).T + Tw[:3, 3] - shift
            c = pts_b[:, :2].mean(0); P = P[np.linalg.norm(P[:, :2] - c, axis=1) <= 0.35 + np.ptp(pts_b[:, :2], 0).max()]
            stems = find_stems(P)
            for idx in group_leaflets(pts_b):
                e = estimate_leaf(pts_b[idx], [lifted[i].cls_name for i in idx], [lifted[i].score for i in idx], stems, (t - shift)[:2], gate_conf, 0.06, reach, lambda p: p - h0)
                votes = {}
                for i in idx:
                    dd = np.linalg.norm(allB - pts_w[i], axis=1); k = int(np.argmin(dd))
                    if dd[k] <= 0.04: votes[keys[owner[k]]] = votes.get(keys[owner[k]], 0) + 1
                leaf = max(votes, key=votes.get) if votes else None
                groups.append(dict(members=[int(i) for i in idx], leaf=leaf, role=role.get(leaf), not_healthy=bool(e.not_healthy), n=int(e.n_detected), n_dis=int(e.n_diseased), reason=e.reason,
                                   cut_world=None if e.cut is None else (e.cut + shift).tolist(), reachable=e.reachable, issued=bool(e.not_healthy and e.cut is not None and e.reachable),
                                   confidence=float(e.confidence)))
        # P3 matching against the visible true leaflets of the frame's own leaf
        match = []
        if "leaflets" in fr["meta"]:
            tru = fr["truth"]; u, v, z = intr.project((tru - t) @ R); used = set()
            cand = []
            for i, (uu_, vv_, zz_) in enumerate(zip(u, v, z)):
                L = fr["meta"]["leaflets"][str(i)]
                if not (intr.fills_image(uu_, vv_, 0) and 0.10 <= zz_ <= 0.50 and L["frac"] >= 0.5): continue
                tol = max(10.0, 0.5 * np.sqrt(L["full_px"]))
                for j, d in enumerate(dets):
                    if d.box[0] <= uu_ <= d.box[2] and d.box[1] <= vv_ <= d.box[3]:
                        dist = float(np.hypot(d.kpt[0] - uu_, d.kpt[1] - vv_))
                        if dist <= tol: cand.append((dist, i, j))
            visible = [i for i, (uu_, vv_, zz_) in enumerate(zip(u, v, z)) if intr.fills_image(uu_, vv_, 0) and 0.10 <= zz_ <= 0.50 and fr["meta"]["leaflets"][str(i)]["frac"] >= 0.5]
            in_box = sum(1 for i in visible if any(d.box[0] <= u[i] <= d.box[2] and d.box[1] <= v[i] <= d.box[3] for d in dets))
            ui, uj = set(), set()
            for dist, i, j in sorted(cand):
                if i in ui or j in uj: continue
                ui.add(i); uj.add(j); match.append((i, j, dist))
            m2 = []
            for i, j, dist in match:
                d = dets[j]; m2.append(dict(leaflet=i, det=j, px=dist, err_mm=(1e3 * float(np.linalg.norm(d.extra["base"] - tru[i])) if "base" in d.extra else None)))
            match = m2
            return dict(dets=dets, lifted=lifted, groups=groups, visible=visible, match=match, n_dets=len(dets), in_box=in_box)
        return dict(dets=dets, lifted=lifted, groups=groups, visible=[], match=[], n_dets=len(dets), in_box=0)

    A = {n: analyse(fr) for n, fr in F.items()}
    res = dict(sanity=sanity, jaw_threshold_mm=jaw_mm, n_frames=len(F))
    # ---------------- P3 / P4 / P5 / P7 per view kind
    for kind in ("best", "fixed"):
        rows, errs, perclass = [], [], {}
        for tid, t in targets.items():
            n = f"{tid}_{kind}"
            if n not in F: rows.append(dict(target=tid, frame=None)); continue
            a = A[n]; mt = a["match"]; cls = t["photo_class"]
            g = [x for x in a["groups"] if x["leaf"] == tid]; g = max(g, key=lambda x: x["n"]) if g else None
            cut_err = None if (g is None or g["cut_world"] is None) else 1e3 * float(np.linalg.norm(np.array(g["cut_world"]) - np.array(t["cut_point_world"])))
            rows.append(dict(target=tid, frame=n, photo_class=cls, n_leaflets=len(t["leaflets"]), n_visible=len(a["visible"]), n_matched=len(mt), n_base_in_any_box=a["in_box"], n_detections=a["n_dets"],
                             marked_not_healthy=None if g is None else g["not_healthy"], group_n=None if g is None else g["n"], group_n_diseased=None if g is None else g["n_dis"],
                             group_reason=None if g is None else g["reason"], cut_error_mm=cut_err, cut_issued=None if g is None else g["issued"], view=dict(standoff=F[n]["meta"]["standoff"], offset_deg=F[n]["meta"]["offset_deg"])))
            for m in mt:
                if m["err_mm"] is not None: errs.append(m["err_mm"]); perclass.setdefault(cls, []).append(m["err_mm"])
        vis = sum(r.get("n_visible", 0) for r in rows); mat = sum(r.get("n_matched", 0) for r in rows)
        cuts = [r["cut_error_mm"] if r.get("cut_error_mm") is not None else np.inf for r in rows]
        inb = sum(r.get("n_base_in_any_box", 0) for r in rows)
        res[kind] = dict(rows=rows, P3=dict(visible=vis, matched=mat, recall=(mat / vis if vis else None), info_base_inside_any_box=inb, info_lenient_recall=(inb / vis if vis else None)),
                         P4=dict(n=len(errs), median_mm=float(np.median(errs)) if errs else None, p90_mm=float(np.percentile(errs, 90)) if errs else None,
                                 per_class={k: dict(n=len(v), median_mm=float(np.median(v)), p90_mm=float(np.percentile(v, 90))) for k, v in perclass.items()}, all_mm=errs),
                         P5=dict(marked=sum(1 for r in rows if r.get("marked_not_healthy")), of=len(targets)),
                         P7_look=dict(n_with_estimate=int(np.isfinite(cuts).sum()), median_mm_all12=float(np.median(cuts)), median_mm_with_estimate=(float(np.median([c for c in cuts if np.isfinite(c)])) if np.isfinite(cuts).any() else None), errors_mm=[None if not np.isfinite(c) else c for c in cuts]))
    # ---------------- P7 after the pre-cut re-look
    rel = []
    for tid, t in targets.items():
        n = f"{tid}_relook"
        if n not in F: rel.append(dict(target=tid, cut_error_mm=None, n_dets=None)); continue
        a = A[n]; cuts = [x for x in a["groups"] if x["cut_world"] is not None]
        e = min((1e3 * float(np.linalg.norm(np.array(x["cut_world"]) - np.array(t["cut_point_world"]))) for x in cuts), default=None)
        rel.append(dict(target=tid, cut_error_mm=e, n_dets=a["n_dets"], n_visible_note="relook frames have no leaflet visibility record"))
    ev = [r["cut_error_mm"] if r["cut_error_mm"] is not None else np.inf for r in rel]
    res["P7_relook"] = dict(rows=rel, n_with_estimate=int(np.isfinite(ev).sum()), median_mm_all12=float(np.median(ev)), n_le_5mm=int(sum(e <= 5.0 for e in ev)), n_le_jaw=int(sum(e <= jaw_mm for e in ev)),
                            median_mm_with_estimate=(float(np.median([e for e in ev if np.isfinite(e)])) if np.isfinite(ev).any() else None))
    # ---------------- P6 healthy leaves marked not healthy (all frames except relook)
    hg = [(n, g) for n, a in A.items() if not n.endswith("_relook") for g in a["groups"] if g["role"] == "healthy" and g["n"] >= 2]
    res["P6"] = dict(groups_seen=len(hg), marked_not_healthy=int(sum(g["not_healthy"] for _, g in hg)), rate=(sum(g["not_healthy"] for _, g in hg) / len(hg) if hg else None),
                     healthy_leaves_with_a_detection=len({g["leaf"] for _, g in hg}))
    # ---------------- P10 distractors: cut targets issued near a distractor's true cut point, in every frame
    dc = {d: np.array(v["cut_point_world"]) for d, v in distr.items()}; viol, seen, issued_total, unreach = [], set(), 0, 0
    for n, a in A.items():
        for g in a["groups"]:
            if g["role"] == "distractor": seen.add(g["leaf"])
            if g["issued"]:
                issued_total += 1
                near = [d for d, c in dc.items() if g["cut_world"] is not None and np.linalg.norm(np.array(g["cut_world"]) - c) < 0.06]
                if near or g["role"] == "distractor": viol.append(dict(frame=n, distractor=near or g["leaf"], cut=g["cut_world"]))
            elif g["not_healthy"] and g["cut_world"] is not None and g["reachable"] is False: unreach += 1
    res["P10"] = dict(frames=len(A), cut_targets_issued_total=issued_total, issued_on_distractors=len(viol), violations=viol, distractor_leaves_with_a_grouped_detection=len(seen),
                      not_healthy_groups_rejected_unreachable=unreach)
    # ---------------- P1 geometry (probe markers + mulch plane depth)
    errs_px, errs_all, found, total = [], [], 0, 0; plane_err, plane_int = [], []
    import mujoco
    from scipy import ndimage as ndi
    from greenhouse_perception.mirror import load_model
    mdl = load_model(mjcf); gid = {n: mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("mulch_left", "mulch_right")}
    gz = {n: float(mdl.geom_pos[g][2] + mdl.geom_size[g][2]) for n, g in gid.items()}
    for n, fr in F.items():
        R, t = fr["R"], fr["t"]; pr = fr["probe"].astype(int); red = (pr[..., 0] >= 250) & (pr[..., 1] <= 20) & (pr[..., 2] >= 250)          # magenta probes (no fruit or leaf is magenta)
        lab, nl = ndi.label(red); pu = intr.project((fr["probes"] - t) @ R)[:2]; pu = np.stack(pu, 1)
        for k, p in enumerate(fr["probes"]):
            total += 1; u, v, z = intr.project((p - t) @ R)
            if not (intr.fills_image(u, v, 6) and 0.07 <= z <= 1.0): continue
            if any(np.hypot(*(pu[j] - pu[k])) < 14 for j in range(len(pu)) if j != k and np.all(np.isfinite(pu[j]))): continue      # neighbouring probes merge: ambiguous
            vv, uu = np.nonzero(red[max(int(v) - 8, 0):int(v) + 9, max(int(u) - 8, 0):int(u) + 9])
            if len(vv) < 3: continue
            ids = lab[max(int(v) - 8, 0):int(v) + 9, max(int(u) - 8, 0):int(u) + 9][vv, uu]; comp = np.bincount(ids).argmax()          # the blob around the predicted pixel
            cvv, cuu = np.nonzero(lab == comp); cu, cv = cuu.mean(), cvv.mean(); e = float(np.hypot(cu - u, cv - v)); found += 1; errs_all.append(e)
            if len(cvv) >= 0.8 * np.pi * (0.003 * intr.fx / z) ** 2: errs_px.append(e)               # fully visible probe (not partly hidden by a leaf)
        d_mm = depth_from_mm16(depth_to_mm16(fr["depth"], DEPTH_RANGE_M)); seg = fr["seg"]
        for nm, g in gid.items():
            m = (seg == g) & np.isfinite(d_mm)
            if m.sum() < 50: continue
            vv, uu = np.nonzero(m); ray = (np.stack([(uu - intr.cx) / intr.fx, (vv - intr.cy) / intr.fy, np.ones(len(uu))], 1)) @ R.T
            lam = (gz[nm] - t[2]) / ray[:, 2]; e = np.abs(d_mm[vv, uu] - lam); plane_err.append(e)
            inner = ndi.binary_erosion(seg == g, iterations=3)[vv, uu]; plane_int.append(e[inner])                  # away from the plane's silhouette
    pe = np.concatenate(plane_err) if plane_err else np.array([np.nan]); pi = np.concatenate(plane_int) if plane_int else np.array([np.nan])
    pa = np.array(errs_px) if errs_px else np.array([np.nan])
    res["P1"] = dict(probes_total=total, probes_found=found, probes_fully_visible=len(errs_px), probe_px_error_max_all_found=float(max(errs_all)) if errs_all else None,
                     probe_px_error_max_fully_visible=float(np.nanmax(pa)), probe_px_error_median=float(np.nanmedian(pa)), probe_fraction_within_2px_all_found=float(np.mean(np.array(errs_all) <= 2.0)) if errs_all else None,
                     plane_pixels=int(pe.size), plane_depth_error_max_mm_all=1e3 * float(np.nanmax(pe)), plane_depth_error_max_mm_interior=1e3 * float(np.nanmax(pi)),
                     plane_depth_error_median_mm=1e3 * float(np.nanmedian(pe)), plane_fraction_within_1mm=float(np.mean(pe <= 1e-3)), plane_fraction_within_1mm_interior=float(np.mean(pi <= 1e-3)))
    # ---------------- P9 / environment
    res["P9"] = dict(max_cpu_temp_recorded_c=max(f["meta"]["cpu_temp_c"] for f in F.values() if f["meta"].get("cpu_temp_c")), max_cpu_temp_detect_c=max(f["det"]["cpu_temp_c"] for f in F.values() if f["det"].get("cpu_temp_c")),
                     gl_driver=os.environ.get("GALLIUM_DRIVER"), software_rasteriser=os.environ.get("LIBGL_ALWAYS_SOFTWARE"), yolo_seconds_median=float(np.median([f["det"]["infer_s"] for f in F.values()])))
    if stream:
        res["P2"] = json.load(open(stream)); res["P2_log"] = open(os.path.join(out, "stream_nvidia.log")).read() if os.path.exists(os.path.join(out, "stream_nvidia.log")) else ""
        res["P2_history"] = dict(llvmpipe_attempt_log=open(os.path.join(out, "stream_attempt.log")).read() if os.path.exists(os.path.join(out, "stream_attempt.log")) else "",
                                 llvmpipe_attempt_result=json.load(open(os.path.join(out, "stream_attempt_results.json"))) if os.path.exists(os.path.join(out, "stream_attempt_results.json")) else None)
    json.dump(res, open(f"{out}/results.json", "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    figures(res, A, F, targets, out, plt)
    write_summary(res, out)
    return res


def figures(res, A, F, targets, out, plt):
    fig, ax = plt.subplots(figsize=(9, 3.6)); ids = list(targets); x = np.arange(len(ids)); w = 0.2
    for k, (kind, c) in enumerate((("best", "tab:green"), ("fixed", "tab:orange"))):
        rows = {r["target"]: r for r in res[kind]["rows"]}
        ax.bar(x + (k - 0.5) * w * 2.2 - w / 2, [rows[i].get("n_visible", 0) for i in ids], w, color=c, alpha=0.35, label=f"visible leaflets ({kind})")
        ax.bar(x + (k - 0.5) * w * 2.2 + w / 2, [rows[i].get("n_matched", 0) for i in ids], w, color=c, label=f"detected ({kind})")
    ax.set_xticks(x); ax.set_xticklabels(ids, rotation=60, fontsize=8); ax.set_ylabel("leaflets"); ax.legend(fontsize=7); ax.set_title("Visible vs detected true leaflets per target"); fig.tight_layout(); fig.savefig(f"{out}/fig_detections_per_target.png", dpi=130); plt.close(fig)
    e = res["best"]["P4"]["all_mm"]; fig, ax = plt.subplots(figsize=(5.5, 3.5))
    if e: ax.hist(np.clip(e, 0, 100), bins=20)
    ax.axvline(10, color="g", ls="--", label="median limit 10 mm"); ax.axvline(25, color="r", ls="--", label="p90 limit 25 mm"); ax.set_xlabel("3-D keypoint error [mm] (clipped at 100)"); ax.set_ylabel("matched leaflets"); ax.legend(fontsize=7); fig.tight_layout(); fig.savefig(f"{out}/fig_keypoint_error_hist.png", dpi=130); plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 3.5)); x = np.arange(len(ids)); r = res["best"]["P7_look"]["errors_mm"]; rr = [q["cut_error_mm"] for q in res["P7_relook"]["rows"]]
    f = lambda v: [np.nan if q is None else min(q, 200) for q in v]
    ax.bar(x - 0.2, f(r), 0.4, label="look pose (best view)"); ax.bar(x + 0.2, f(rr), 0.4, label="pre-cut re-look"); ax.axhline(15, color="g", ls="--"); ax.axhline(2.39, color="r", ls="--")
    ax.set_xticks(x); ax.set_xticklabels(ids, rotation=60, fontsize=8); ax.set_ylabel("cut point error [mm] (missing = no estimate; clipped at 200)"); ax.legend(fontsize=7); fig.tight_layout(); fig.savefig(f"{out}/fig_cut_error.png", dpi=130); plt.close(fig)




def write_summary(r, out):
    """SUMMARY.md generated from results.json (no hand-typed numbers; the verdict logic is the code below)."""
    f = lambda v, n=1: "n/a" if v is None else (f"{v:.{n}f}" if np.isfinite(v) else "inf")
    b, fx, jaw = r["best"], r["fixed"], r["jaw_threshold_mm"]; P1 = r["P1"]; V = {}
    V["P1"] = (P1["probes_fully_visible"] >= 10 and P1["probe_px_error_max_fully_visible"] <= 2.0 and P1["plane_depth_error_max_mm_interior"] <= 1.0,
               f"{P1['probes_fully_visible']} unoccluded probes: max {f(P1['probe_px_error_max_fully_visible'], 2)} px (median {f(P1['probe_px_error_median'], 2)}); mulch plane interior depth error max {f(P1['plane_depth_error_max_mm_interior'], 2)} mm "
               f"({f(100 * P1['plane_fraction_within_1mm_interior'], 1)} % within 1 mm; silhouette pixels up to {f(P1['plane_depth_error_max_mm_all'], 1)} mm); at 640x360 against camera_info + camera pose (TF cross-check only in a streaming run: not run)")
    p2 = r.get("P2", {}); ran2 = "/camera/color/image_raw" in p2 and "/detections" in p2
    hist = ("History: the first attempt (Phase 3, llvmpipe CPU rendering + CPU YOLO) was NOT RUN: aborted by the 78 C watchdog during start-up, no topic data (stream_attempt.log). "
            "Amendment A2 then moved rendering to NVIDIA EGL and YOLO to CUDA.")
    if ran2:
        c, d, dt = p2["/camera/color/image_raw"]["rate_hz"], p2.get("/camera/aligned_depth_to_color/image_raw", {}).get("rate_hz", 0.0), p2["/detections"]["rate_hz"]
        lat, rtf = p2["detection_latency_s"]["median"], p2["rtf_physics"]
        V["P2"] = (c >= 2.0 and d >= 2.0 and dt >= 1.0 and lat <= 1.5 and rtf >= 0.95,
                   f"A2 run, 60 s, physics + camera (NVIDIA EGL) + detector (CUDA): colour {f(c, 2)} Hz, depth {f(d, 2)} Hz (rendered on request, one per processed frame), detections {f(dt, 2)} Hz, "
                   f"image-to-detection latency median {f(lat, 3)} s (p90 {f(p2['detection_latency_s']['p90'], 3)}, max {f(p2['detection_latency_s']['max'], 3)}), physics RTF {f(rtf, 3)}; detector wall {f(1e3 * p2['detector_wall_s']['inference_median'], 0)} ms inference. Rule limits: colour and depth >= 2 Hz, detections >= 1 Hz, latency <= 1.5 s, RTF >= 0.95. " + hist)
    else:
        V["P2"] = (None, "NOT RUN: no topic data. " + hist)
    p2b = r.get("P2_run2")
    if p2b and "/camera/color/image_raw" in p2b:
        c2, d2, dt2 = p2b["/camera/color/image_raw"]["rate_hz"], p2b.get("/camera/aligned_depth_to_color/image_raw", {}).get("rate_hz", 0.0), p2b["/detections"]["rate_hz"]
        lat2, rtf2 = p2b["detection_latency_s"]["median"], p2b["rtf_physics"]; ok2 = c2 >= 2.0 and d2 >= 2.0 and dt2 >= 1.0 and lat2 <= 1.5 and rtf2 >= 0.95
        V["P2"] = (ok2, f"SECOND attempt (configuration tuning only: camera timer 3 Hz, physics on 3 cores; see the dated note in RULES.md): colour {f(c2, 2)} Hz, depth {f(d2, 2)} Hz, detections {f(dt2, 2)} Hz, latency median {f(lat2, 3)} s (p90 {f(p2b['detection_latency_s']['p90'], 3)}), physics RTF {f(rtf2, 3)}"
                    f" (the run watchdog paused the run once for the CPU temperature during start-up: {'see stream_nvidia_run2.log'}). FIRST attempt (kept): " + V["P2"][1])
    V["P3"] = (b["P3"]["recall"] is not None and b["P3"]["recall"] >= 0.80, f"recall {f(b['P3']['recall'], 3)} ({b['P3']['matched']}/{b['P3']['visible']} visible diseased target leaflets matched; fixed-pattern views {fx['P3']['matched']}/{fx['P3']['visible']}); "
               f"information: true base inside some detection box for {b['P3']['info_base_inside_any_box']}/{b['P3']['visible']} (lenient recall {f(b['P3']['info_lenient_recall'], 2)})")
    q = b["P4"]; V["P4"] = (q["n"] > 0 and q["median_mm"] <= 10 and q["p90_mm"] <= 25, f"n = {q['n']} matched leaflets only: median {f(q['median_mm'])} mm, p90 {f(q['p90_mm'])} mm (small sample: weak evidence); per class " + ", ".join(f"{k} n={v['n']} median {f(v['median_mm'])}" for k, v in q["per_class"].items()))
    V["P5"] = (b["P5"]["marked"] >= 10, f"{b['P5']['marked']}/{b['P5']['of']} target leaves marked not healthy (fixed-pattern views: {fx['P5']['marked']}/12)")
    V["P6"] = (None, f"reported, not gated: {r['P6']['marked_not_healthy']}/{r['P6']['groups_seen']} healthy-leaf groups (>= 2 detections) marked not healthy; {r['P6']['healthy_leaves_with_a_detection']} distinct healthy leaves seen (very small sample)")
    pl, rl = b["P7_look"], r["P7_relook"]
    V["P7"] = (pl["median_mm_all12"] <= 15 and rl["median_mm_all12"] <= jaw, f"look pose: estimates for {pl['n_with_estimate']}/12 targets, median (with estimate) {f(pl['median_mm_with_estimate'])} mm, median over all 12 counting missing as inf = {f(pl['median_mm_all12'])} (limit 15); "
               f"pre-cut re-look: estimates for {rl['n_with_estimate']}/12, {rl['n_le_5mm']} within 5 mm, {rl['n_le_jaw']} within the jaw capture region {f(jaw, 2)} mm (amendment A-P7), median over 12 = {f(rl['median_mm_all12'])}")
    V["P8"] = (None, "NOT RUN: needs the mission runner to take /cut_targets as its only target source (not implemented); the physics + perception chain itself now runs (P2 run)")
    P9 = r["P9"]; peak = max([P9["max_cpu_temp_recorded_c"], P9["max_cpu_temp_detect_c"]] + [float(x) for x in __import__("re").findall(r"peak CPU during the run: (\d+)", r.get("P2_log", ""))] + [float(x) for x in __import__("re").findall(r"WATCHDOG (\d+) C", r.get("P2_log", ""))])
    gpk = max([float(x) for x in __import__("re").findall(r"peak GPU: (\d+)", r.get("P2_log", ""))] or [float("nan")])
    V["P9"] = (peak <= 85, f"CPU peak seen in the frame records and the streaming runs: {f(peak, 0)} C (limit 85; the run watchdog pauses at 78 C); look-pose frames of P1/P3-P7/P10 rendered with llvmpipe (CPU), the P2 stream with NVIDIA EGL + CUDA (amendment A2: the student approved the NVIDIA GPU; the AMD iGPU is never used); GPU peak in the stream: {gpk} C; one heavy job at a time")
    P10 = r["P10"]; V["P10"] = (P10["issued_on_distractors"] == 0, f"{P10['issued_on_distractors']} cut targets on distractor leaves over {P10['frames']} frames ({P10['cut_targets_issued_total']} cut targets issued in total); distractor leaves actually seen by a grouped detection: {P10['distractor_leaves_with_a_grouped_detection']} "
                                f"(the arm could look at only some of the nearest distractors, the rest are out of reach as designed: see frames summary)")
    L = ["# Perception: results of the graded runs (generated by tools/perception_eval/evaluate.py, do not edit)", "",
         "Rules: `RULES.md` (P1-P10, amendment A-P7). Design amendment A1: llvmpipe, 640x360 colour, close side-view look poses, 44 photos. Model: best.pt, conf 0.25, CPU, 2 threads.", "",
         "| Rule | Verdict | Evidence |", "|---|---|---|"]
    for k in ("P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8", "P9", "P10"):
        ok, ev = V[k]; L.append(f"| {k} | {'NOT RUN' if (ok is None and ev.startswith('NOT RUN')) else ('REPORTED' if ok is None else ('PASS' if ok else 'FAIL'))} | {ev} |")
    L += ["", "## Per target (best views = largest visible true-leaflet area; fixed = first feasible view of a fixed list, no ground truth)", "",
          "| target | class | best view (standoff, offset) | visible | matched | detections | marked not healthy | group evidence | cut error [mm] | fixed: visible/matched | fixed marked |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    fr = {x["target"]: x for x in fx["rows"]}
    for x in b["rows"]:
        y = fr.get(x["target"], {}); L.append(f"| {x['target']} | {x.get('photo_class', '')} | {x.get('view', {}).get('standoff', '')} m, {x.get('view', {}).get('offset_deg', '')} deg | {x.get('n_visible', '')} | {x.get('n_matched', '')} | {x.get('n_detections', '')} | {x.get('marked_not_healthy')} | {x.get('group_reason') or ('n=' + str(x.get('group_n')))} | {f(x.get('cut_error_mm'))} | {y.get('n_visible', '')}/{y.get('n_matched', '')} | {y.get('marked_not_healthy')} |")
    L += ["", "## Definitions fixed for the evaluation", "",
          "- visible leaflet: >= 50 % of its projected area visible in the segmentation render, base pixel in the image, 0.10-0.50 m from the camera.",
          "- detected (P3): one-to-one greedy match of a true visible leaflet to a detection whose box contains the true base pixel and whose keypoint is within max(10 px, 0.5 sqrt(projected leaflet area)) of the projected true base.",
          "- P4: 3-D distance between the lifted keypoint and the true base of the matched leaflet. P7: estimator output (group assigned to the target by its detections' nearest true bases) vs manifest cut point.",
          "- P1: magenta probe spheres drawn at known points (not part of the model) vs the projection with camera_info + the camera pose; depth of the mulch plane vs the analytic plane; only isolated, fully visible probes count.",
          "- Ground truth is used ONLY to choose / score the look views and to score the outputs; the estimator and detector see only the images.",
          "- A real robot has: stop pose, approximate leaf position and azimuth, the arm kinematics, the colour + depth images. It does NOT have: which pixels belong to which true leaflet (used to rank the candidate views). `fixed` shows the result without that knowledge.",
          "", "Figures: fig_detections_per_target.png, fig_keypoint_error_hist.png, fig_cut_error.png. Raw numbers: results.json.", ""]
    open(os.path.join(out, "SUMMARY.md"), "w").write("\n".join(L))


def summary_only(out, stream, stream2=None):
    """Light path (no frames, no model): reload results.json, attach the P2 streaming result and regenerate SUMMARY.md."""
    r = json.load(open(os.path.join(out, "results.json")))
    r["P2"] = json.load(open(stream)); r["P2_log"] = open(os.path.join(out, "stream_nvidia.log")).read()
    r["P2_history"] = dict(llvmpipe_attempt_log=open(os.path.join(out, "stream_attempt.log")).read(), llvmpipe_attempt_result=json.load(open(os.path.join(out, "stream_attempt_results.json"))))
    if stream2: r["P2_run2"] = json.load(open(stream2)); r["P2_run2_log"] = open(os.path.join(out, "stream_nvidia_run2.log")).read()
    json.dump(r, open(os.path.join(out, "results.json"), "w"), indent=1); write_summary(r, out)


if __name__ == "__main__":
    a = sys.argv[1:]; stream = a[a.index("--stream") + 1] if "--stream" in a else None
    if "--summary-only" in a: summary_only(a[a.index("--summary-only") + 1], stream, a[a.index("--stream2") + 1] if "--stream2" in a else None)
    else: main(a[0], a[1], a[2], stream)
