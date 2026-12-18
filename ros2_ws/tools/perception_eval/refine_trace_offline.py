#!/usr/bin/env python3
"""Offline: the gateway's close-up refinement (refine_cut_trace and the older refine_cut) on the close-up views a mission saved (refine_*.npz), against the scene's truth.
The odometry drifts along the row, so each view is shifted so that the fitted stem lies on the true stem (the cut is judged relative to its own stem; SIMULATION).
usage: refine_trace_offline.py <run dir> [picture.jpg]"""
import glob, json, os, sys, time
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, "../../src", p) for p in ("greenhouse_perception", "greenhouse_a5_bringup", "greenhouse_arm_commander")]
from greenhouse_a5_bringup import cam_gateway_core as C       # noqa: E402
from greenhouse_perception.camera_model import Intrinsics      # noqa: E402

run = sys.argv[1]; man = json.load(open(glob.glob(run + "/model/*.aisle.json")[0])); TG = [t for a in man["areas"] for s in a["sides"].values() for t in s]; intr = Intrinsics.from_fovy(); tiles = []
for f in sorted(glob.glob(run + "/refine_*.npz")):
    z = np.load(f); T = z["cam"]; pc = (z["cloud"].astype(float) - T[:3, 3]) @ T[:3, :3]; dep = np.zeros((intr.height, intr.width))
    u, v, w = intr.project(pc); dep[np.rint(v).astype(int), np.rint(u).astype(int)] = w
    tr = C.Track("x", "left" if "_left_" in f else "right", z["cut"], z["junction"], z["dir"], z["stem_xy"]); t0 = time.monotonic(); r, why, note = C.refine_cut_trace(dep, intr, T, tr, C.CamConfig()); dt = time.monotonic() - t0
    old, owhy, _ = C.refine_cut(z["cloud"].astype(float), tr, T[:3, 3], C.CamConfig()); xy = r["stem_xy"] if r else tr.stem_xy; zj = tr.junction[2]
    t = min(TG, key=lambda t: np.hypot(*(np.asarray(t["stem_xy_world"]) - xy)) + abs(t["stem_surface_world"][2] - zj)); off = np.append(np.asarray(t["stem_xy_world"]) - xy, 0.0)
    E, B, X = (np.asarray(t[k], float) - off for k in ("stem_surface_world", "first_branch_world", "cut_point_world")); gap = np.linalg.norm(B - E); uu = (B - E) / gap
    line = f"{os.path.basename(f)[7:-4]:26s} true leaf {t.get('id', t.get('name'))} joint dz {1e3*(E[2]-zj):6.1f} mm, shift {1e3*np.hypot(*off[:2]):5.1f} gap {1e3*gap:4.1f} dir_err0 {np.degrees(np.arccos(np.clip(uu@(tr.dir/np.linalg.norm(tr.dir)),-1,1))):4.0f} | old {'ok' if old else owhy[:9]:9s} | "
    if r: q = r["cut"] - E; a = q @ uu; line += f"trace ok cut {1e3*np.linalg.norm(r['cut']-X):5.1f} mm along {a/gap:5.2f} side {1e3*np.linalg.norm(q-a*uu):4.1f} dir {np.degrees(np.arccos(np.clip(r['dir']@uu,-1,1))):3.0f} branch {r['branch_seen']}"
    else: line += note
    print(line, f"{dt:.1f}s")
    I = np.ascontiguousarray(z["rgb"][..., ::-1]); px = lambda P: tuple(int(round(float(q))) for q in intr.project((np.asarray(P) - T[:3, 3]) @ T[:3, :3])[:2])
    for P, c in ((np.append(tr.stem_xy, zj), (0, 255, 255)), (E, (255, 120, 0)), (B, (0, 0, 255)), (tr.cut, (255, 0, 255))): cv2.circle(I, px(P), 5, c, 2)
    if r: cv2.drawMarker(I, px(r["cut"]), (255, 255, 255), cv2.MARKER_CROSS, 14, 2)
    cv2.putText(I, os.path.basename(f)[7:-4], (5, 18), 0, .5, (255, 255, 255), 1); g = np.clip((dep - .1) / .25, 0, 1); cm = cv2.applyColorMap((255 * (1 - g)).astype(np.uint8), cv2.COLORMAP_TURBO); cm[dep == 0] = 0; tiles.append(np.hstack([I, cm]))
if len(sys.argv) > 2 and tiles:
    if len(tiles) % 2: tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(sys.argv[2], cv2.resize(np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)]), None, fx=.6, fy=.6))
