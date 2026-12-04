"""Everything the video shows as a number or a measured picture is computed here from the result files, the saved camera frames and the
MuJoCo model (never typed): results.json / optionb_*.json / jaw_capture.json / RULES.md, the saved frames in /tmp/p2/frames, the model
/tmp/p2/ph/robot.xml(.mirror.xml) and best.pt (run on CUDA)."""
import glob
import json
import math
import os
import re
import sys

import numpy as np
from PIL import Image

HOME = os.path.expanduser("~")
WT = HOME + "/Assem6_urdf/.claude/worktrees/perception-d405"
MAIN = HOME + "/Assem6_urdf"
RES = WT + "/ros2_ws/sim_results/perception"
FR = "/tmp/p2/frames"
MJCF = "/tmp/p2/ph/robot.xml"
EVAL = MAIN + "/models/best_pt_evaluation"
BEST = MAIN + "/models/best.pt"
FOOTAGE = MAIN + "/ros2_ws/sim_results/mujoco_integrated/video/aisle_operation_720p.mp4"
OLD_STILLS = MAIN + "/ros2_ws/sim_results/tomato_aisle/stills"
SPIKE = WT + "/docs/rnd/2026-12-04/spike/spike_v2_detections.png"
sys.path.insert(0, WT + "/ros2_ws/src/greenhouse_perception")


def jl(p): return json.load(open(p))


def load_numbers():
    """All numbers of the result files the video quotes, plus the pass limits parsed from RULES.md."""
    r = jl(RES + "/results.json"); ob = jl(RES + "/optionb_results.json"); ms = jl(RES + "/optionb_ms_results.json"); jaw = jl(RES + "/jaw_capture.json")
    rules = open(RES + "/RULES.md").read()
    lim = {}
    lim["P3_recall"] = float(re.search(r"\| P3 \|[^|]*\|\s*recall ≥ ([0-9.]+)", rules).group(1))
    lim["P5_n"] = int(re.search(r"\| P5 \|[^|]*\|\s*≥ (\d+) of 12", rules).group(1))
    lim["B1_n"] = int(re.search(r"\| B1 \|[^|]*\|\s*≥ (\d+) of 12", rules).group(1))
    lim["B2_n"] = int(re.search(r"\| B2 \|[^|]*\|\s*petiole axis found for ≥ (\d+)", rules).group(1))
    lim["B3_mm"] = float(re.search(r"\| B3 \|[^|]*\|\s*median error ≤ ([0-9.]+) mm", rules).group(1))
    lim["B4_n"] = int(re.search(r"\| B4 \|[^|]*\|\s*≥ (\d+) of 12", rules).group(1))
    design = open(WT + "/docs/rnd/2026-12-04/PERCEPTION_DESIGN.md").read()
    sp = re.search(r"(\d)/(\d) leaves were detected", design); spike = (int(sp.group(1)), int(sp.group(2)))
    N = dict(r=r, ob=ob, ms=ms, jaw=jaw, lim=lim, spike=spike, jaw_mm=jaw["capture_half_width_mm"], petiole_d_mm=jaw["petiole_diameter_mm"])
    N["p3"] = r["best"]["P3"]; N["p5"] = r["best"]["P5"]; N["p7_look"] = r["best"]["P7_look"]; N["p7_relook"] = r["P7_relook"]
    N["ms_rows"] = ms["rows"]; N["ob_rows"] = ob["rows"]; N["ms_areas"] = ms["areas"] if ms.get("areas") else None
    n = len(ms["rows"]); N["n_targets"] = n
    N["ms_closeup_ok"] = sum(1 for x in ms["rows"] if x.get("close_up") == "ok" or x.get("closeup") == "ok")
    return N


# ------------------------------------------------------------------------------------------------------ YOLO
class Yolo:
    def __init__(self):
        from greenhouse_perception.detector_core import LeafletDetector
        self.det = LeafletDetector(BEST, conf=0.25, imgsz=640, threads=2, device=0)
        self.det.detect(np.zeros((360, 640, 3), np.uint8))                        # CUDA warm-up
        import torch
        self.device_name = torch.cuda.get_device_name(0)

    def __call__(self, rgb):
        return [dict(cls=d.cls_name, score=d.score, box=d.box, kpt=d.kpt) for d in self.det.detect(rgb)]


def photo_detections(yolo, N):
    """Real photos through best.pt: the PlantVillage set (label correctness) + the Wikimedia photos (for display)."""
    out = {}
    names = {"Early_blight": "Early Blight", "healthy": "Healthy", "Late_blight": "Late Blight", "Septoria_leaf_spot": "Septoria Leaf Spot"}
    pv = []
    for p in sorted(glob.glob(EVAL + "/real_photos/input/plantvillage/*.jpg")):
        lab = names[re.sub(r"_\d+$", "", os.path.basename(p)[:-4])]; im = np.asarray(Image.open(p).convert("RGB")); dets = yolo(im)
        top = max(dets, key=lambda d: d["score"]) if dets else None
        pv.append(dict(file=os.path.basename(p), label=lab, n=len(dets), top=top["cls"] if top else None, ok=bool(top and top["cls"] == lab)))
    out["pv"] = pv; out["pv_correct"] = sum(x["ok"] for x in pv); out["pv_n"] = len(pv)
    return out


# ------------------------------------------------------------------------------------------------------ geometry of the saved frames
H, W = 360, 640
FOVY = 58.0
FY = (H / 2) / math.tan(math.radians(FOVY) / 2); FX = FY; CX, CYY = W / 2, H / 2


def project(R, t, P):
    P = np.atleast_2d(P); pc = (R.T @ (P - t).T).T; z = pc[:, 2]
    return np.stack([FX * pc[:, 0] / z + CX, FY * pc[:, 1] / z + CYY], 1), z


def backproject(depth, R, t):
    vv, uu = np.mgrid[0:H, 0:W]; z = depth
    pc = np.stack([(uu - CX) / FX * z, (vv - CYY) / FY * z, z], -1)
    return pc @ R.T + t


def rachis_rings(m, d, x):
    """Rings of the drawn rachis mesh of leaf x: s (distance from the stem along the petiole direction), centre, vertices."""
    import mujoco
    mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MESH, f"leaf_{x['id']}_rachis")
    gid = [i for i in range(m.ngeom) if m.geom_type[i] == 7 and m.geom_dataid[i] == mid][0]
    V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    Wd = V @ d.geom_xmat[gid].reshape(3, 3).T + d.geom_xpos[gid]
    base = np.array(x["petiole_base_world"]); dr = np.array(x["petiole_dir_world"]); dr = dr / np.linalg.norm(dr)
    sc = (Wd - base) @ dr; o = np.argsort(sc); sc = sc[o]; Wd = Wd[o]; rings = []; cur = [0]
    for i in range(1, len(sc)):
        if sc[i] - sc[cur[-1]] < 0.0008: cur.append(i)
        else: rings.append(cur); cur = [i]
    rings.append(cur)
    return dict(S=np.array([sc[r].mean() for r in rings]), C=np.array([Wd[r].mean(0) for r in rings]), V=[Wd[r] for r in rings], base=base, dir=dr, gid=gid)


def gap_at(rg, s):
    """3-D distance [m] and vertical offset [m] between the drawn rachis centre line and the physical petiole axis at distance s from the stem."""
    c = np.array([np.interp(s, rg["S"], rg["C"][:, k]) for k in range(3)]); ax = rg["base"] + s * rg["dir"]
    return float(np.linalg.norm(c - ax)), float((c - ax)[2]), c, ax


DISTS_CM = (3, 4, 5, 6)


def model_findings(m, d, man):
    """Per target: drawn-vs-physical gap at 3/4/5/6 cm from the stem (recomputed from the model), plus the rachis rings."""
    rows, rings = [], {}
    for a in man["areas"]:
        for s in ("left", "right"):
            for x in a["sides"][s]:
                rg = rachis_rings(m, d, x); rings[x["id"]] = rg
                rows.append(dict(target=x["id"], **{f"gap_{c}cm_mm": gap_at(rg, c / 100.0)[0] * 1000 for c in DISTS_CM}, **{f"drop_{c}cm_mm": gap_at(rg, c / 100.0)[1] * 1000 for c in DISTS_CM}))
    return rows, rings


def frame_analysis(m, man, N, rings):
    """Per target, from the saved best look view: view angle to the petiole, petiole / stem pixels, hidden-ness of the cut point, visibility of the
    stalk at 3/4/5/6 cm from the stem; plus the arrays needed to draw the 'what the camera sees' mask."""
    import mujoco
    nm = lambda t, i: (mujoco.mj_id2name(m, t, i) or "") if i >= 0 else ""
    gbody = np.array([nm(mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[i]) for i in range(m.ngeom)], dtype=object)
    gmat = np.array([nm(mujoco.mjtObj.mjOBJ_MATERIAL, m.geom_matid[i]) for i in range(m.ngeom)], dtype=object)
    gmesh = np.array([nm(mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[i]) if m.geom_type[i] == 7 else "" for i in range(m.ngeom)], dtype=object)
    obrow = {r["target"]: r for r in N["ob_rows"]}
    ob1 = {r["target"]: r for r in N["ob"]["rows"]}
    rows, ex = [], {}
    for a in man["areas"]:
        for s in ("left", "right"):
            for x in a["sides"][s]:
                tid = x["id"]; f = f"{FR}/{tid}_best.npz"; z = np.load(f); R, t, seg, dep, rgb = z["R"], z["t"], z["seg"], z["depth"], z["rgb"]
                uv, zz = project(R, t, z["truth"])
                if np.mean(zz > 0) < 0.5: R = R.T; uv, zz = project(R, t, z["truth"])
                axis = R[:, 2]; pdir = np.array(x["petiole_dir_world"]); pdir = pdir / np.linalg.norm(pdir)
                view_deg = math.degrees(math.acos(min(1.0, abs(float(axis @ pdir)))))
                cut = np.array(x["cut_point_world"]); stem_xy = np.array(x["stem_xy_world"])
                pts = backproject(dep, R, t); valid = (dep > 0.05) & (dep < 1.5) & (seg >= 0); sid = np.clip(seg, 0, m.ngeom - 1)
                body, mat, mesh = gbody[sid], gmat[sid], gmesh[sid]
                is_rachis = valid & (mesh == f"leaf_{tid}_rachis"); near_cut = np.linalg.norm(pts - cut, axis=-1) < 0.03
                is_stem = valid & (body == x["plant"]) & (mat == "stem")
                dz = np.abs(pts[..., 2] - cut[2]) < 0.08; rxy = np.linalg.norm(pts[..., :2] - stem_xy, axis=-1) < 0.03
                is_leaflet = valid & np.char.startswith(np.array(mesh, dtype=str), f"leaf_{tid}") & ~is_rachis
                cu, cz = project(R, t, cut); cin = bool(0 <= cu[0, 0] < W and 0 <= cu[0, 1] < H and cz[0] > 0); occl = None
                if cin: u, v = int(cu[0, 0]), int(cu[0, 1]); occl = bool(dep[v, u] + 0.01 < cz[0])
                # visibility of the drawn stalk at each distance: a ring of the rachis mesh counts as seen if one of its vertices is the front-most surface at its pixel
                rg = rings[tid]; ringvis = []
                for Vr in rg["V"]:
                    p2, z2 = project(R, t, Vr); seen = False
                    for (u, v), zv in zip(p2, z2):
                        iu, iv = int(round(u)), int(round(v))
                        if 0 <= iu < W and 0 <= iv < H and zv > 0 and abs(float(dep[iv, iu]) - zv) < 0.004: seen = True; break
                    ringvis.append(seen)
                ringvis = np.array(ringvis, float)
                vis = {c: float(np.mean(ringvis[np.abs(rg["S"] - c / 100.0) <= 0.0055])) for c in DISTS_CM}
                r1 = ob1.get(tid, {})
                rows.append(dict(target=tid, view_deg=view_deg, petiole_px=int(np.sum(is_rachis & near_cut)), stem_px=int(np.sum(is_stem & dz & rxy)),
                                 cut_in_image=cin, cut_hidden=occl, cam_dist_m=float(np.linalg.norm(cut - t)), found=bool(r1.get("coarse_found")), selected=bool(r1.get("selected")),
                                 vis=vis))
                ex[tid] = dict(rgb=rgb, seg=seg, R=R, t=t, truth=z["truth"], is_rachis=is_rachis, is_stem=is_stem, is_leaflet=is_leaflet, near_cut=near_cut, x=x)
    return rows, ex


def mask_image(e):
    """The 'what the camera actually sees' picture: target leaflets / petiole near the cut / main stem / other objects (uint8 HxWx3)."""
    seg = e["seg"]; mask = np.full((H, W, 3), (225, 229, 226), np.uint8); mask[seg >= 0] = (150, 156, 152)
    mask[e["is_leaflet"]] = (46, 125, 79); mask[e["is_stem"]] = (47, 102, 144); mask[e["is_rachis"]] = (233, 162, 59); mask[e["is_rachis"] & e["near_cut"]] = (210, 69, 43)
    return mask
