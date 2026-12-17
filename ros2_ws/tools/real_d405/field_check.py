#!/usr/bin/env python3
"""F1-F5 of real_results/d405_field_2026-12-17/RULES.md on RealSense Viewer recordings (.db3, read-only).
usage: ~/venvs/yolo/bin/python -I field_check.py <out dir> <stalk weights> <best.pt> <rec.db3>..."""
import json, math, os, sys
import numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from rs_db3 import caminfo, image, open_db, rows
P = "/device_0/sensor_0/"; UNIT = 1e-4; B = 0.017855; DISP = 0.08                 # m per depth step; baseline from the recording; disparity noise of the simulation model


def to_depth_px(uv, Kc, Kd):
    """Colour pixel -> depth pixel (same lens origin; the colour distortion is ignored, below 1 pixel near the centre)."""
    x = (uv[..., 0] - Kc[2]) / Kc[0]; y = (uv[..., 1] - Kc[5]) / Kc[4]; return np.stack([Kd[0] * x + Kd[2], Kd[4] * y + Kd[5]], -1)


def plane_noise(z, step=24, n=7):
    """Spread (mm) around a fitted plane in n x n patches where all pixels are valid and the patch is smooth (no depth jump)."""
    out = []; h = n // 2; yy, xx = np.mgrid[-h:h + 1, -h:h + 1]; A = np.c_[xx.ravel(), yy.ravel(), np.ones(n * n)]
    for v in range(h, z.shape[0] - h, step):
        for u in range(h, z.shape[1] - h, step):
            p = z[v - h:v + h + 1, u - h:u + h + 1].ravel()
            if (p > 0).all() and p.max() - p.min() < 0.06 * p.mean():
                r = p - A @ np.linalg.lstsq(A, p, rcond=None)[0]; out.append((float(p.mean()), float(r.std())))
    return out


def main():
    out, w_stalk, w_best = sys.argv[1:4]; recs = sys.argv[4:]; os.makedirs(out, exist_ok=True)
    from ultralytics import YOLO
    S, Bm = YOLO(w_stalk), YOLO(w_best); res = dict(generator="tools/real_d405/field_check.py", recordings={})
    for p in recs:
        c = open_db(p); D = rows(c, P + "Depth_0/image/data"); C = rows(c, P + "Color_0/image/data"); n = min(len(D), len(C))
        Kd = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"]; Kc = caminfo(rows(c, P + "Color_0/image/camera_info", 1)[0][1])["K"]
        R = dict(frames=n, F1=[], F2=[], F3=[], F4=[], F5=[]); shots = []
        for k in range(0, n, 10):
            z = image(D[k][1])["img"].astype(float) * UNIT; rgb = image(C[k][1])["img"]; bgr = np.ascontiguousarray(rgb[..., ::-1]); v = z[z > 0]
            R["F1"].append(float(np.median(v)) if v.size else None)
            jump = cv2.dilate((cv2.dilate(z, np.ones((3, 3))) - cv2.erode(np.where(z > 0, z, 9.0), np.ones((3, 3))) > 0.01).astype(np.uint8), np.ones((5, 5)))
            R["F4"].append([float((z == 0).mean()), float((z[jump > 0] == 0).mean()) if jump.any() else None])
            R["F3"] += plane_noise(z)
            s = S.predict(bgr, imgsz=960, conf=0.25, verbose=False)[0]; b = Bm.predict(bgr, conf=0.25, verbose=False)[0]; kp = s.keypoints.xy.cpu().numpy() if s.keypoints is not None and len(s.boxes) else np.zeros((0, 5, 2))
            cl = [Bm.names[int(i)] for i in b.boxes.cls]; R["F5"].append([len(kp), sum(x != "Healthy" for x in cl)]); R.setdefault("F5c", {}); [R["F5c"].__setitem__(x, R["F5c"].get(x, 0) + 1) for x in cl]
            for q in kp:
                a, e = to_depth_px(q[3], Kc, Kd), to_depth_px(q[4], Kc, Kd); m = max(2, int(np.linalg.norm(e - a)))
                pts = np.rint(a + np.linspace(0, 1, m)[:, None] * (e - a)).astype(int); ok = (pts[:, 0] >= 0) & (pts[:, 0] < z.shape[1]) & (pts[:, 1] >= 0) & (pts[:, 1] < z.shape[0])
                if ok.sum() >= 3:
                    zz = z[pts[ok, 1], pts[ok, 0]]; R["F2"].append(dict(frame=k, valid=float((zz > 0).mean()), length_px=float(np.linalg.norm(e - a)), depth_m=float(np.median(zz[zz > 0])) if (zz > 0).any() else None))
            if k % 200 == 0 or (len(kp) and len(shots) < 6 and k % 50 == 0):
                img = bgr.copy()
                for q in kp:
                    cv2.line(img, tuple(int(x) for x in q[1]), tuple(int(x) for x in q[3]), (0, 0, 255), 2); cv2.line(img, tuple(int(x) for x in q[3]), tuple(int(x) for x in q[4]), (0, 0, 255), 3); cv2.circle(img, tuple(int(x) for x in q[1]), 5, (0, 255, 255), -1)
                for bb, cl in zip(b.boxes.xyxy.cpu().numpy().astype(int), b.boxes.cls.cpu().numpy().astype(int)):
                    cv2.rectangle(img, tuple(bb[:2]), tuple(bb[2:]), (255, 0, 255), 2); cv2.putText(img, Bm.names[cl][:14], (bb[0], bb[1] - 4), 0, 0.5, (255, 0, 255), 1)
                zc = np.clip((z - 0.06) / 0.24, 0, 1); dv = cv2.applyColorMap((255 * (1 - zc)).astype(np.uint8), cv2.COLORMAP_TURBO); dv[z == 0] = 0
                cv2.putText(img, f"{os.path.basename(p)[9:15]} frame {k}", (8, 24), 0, 0.7, (255, 255, 255), 2); shots.append(np.hstack([img, dv]))
        cv2.imwrite(os.path.join(out, f"field_{os.path.basename(p)[9:15]}.jpg"), np.vstack(shots[:6]), [cv2.IMWRITE_JPEG_QUALITY, 80])
        f2 = [r["valid"] for r in R["F2"]]; f3 = np.array(R["F3"]); bins = [(0.07, 0.10), (0.10, 0.13), (0.13, 0.17), (0.17, 0.25)]
        res["recordings"][os.path.basename(p)] = dict(frames=n, frames_checked=len(R["F1"]),
            F1_depth_m=dict(median=round(float(np.median([v for v in R["F1"] if v])), 3), p10_p90=[round(float(v), 3) for v in np.percentile([v for v in R["F1"] if v], [10, 90])]),
            F2_stalk_depth_valid=dict(stalks=len(f2), median=round(float(np.median(f2)), 2) if f2 else None, below_half=int(sum(v < 0.5 for v in f2)), fully=int(sum(v >= 0.99 for v in f2)), median_length_px=round(float(np.median([r["length_px"] for r in R["F2"]])), 1) if f2 else None),
            F3_noise=[dict(depth_m=f"{a}-{b_}", patches=int(m.sum()), measured_mm=round(1e3 * float(np.median(f3[m, 1])), 3), model_mm=round(1e3 * ((a + b_) / 2) ** 2 * DISP / (Kd[0] * B), 3)) for a, b_ in bins for m in [(f3[:, 0] >= a) & (f3[:, 0] < b_)] if m.sum() >= 20],
            F4_holes=dict(whole_picture=round(float(np.mean([a for a, _ in R["F4"]])), 3), near_depth_jumps=round(float(np.mean([b_ for _, b_ in R["F4"] if b_ is not None])), 3)),
            F5_per_frame=dict(stalks_median=float(np.median([a for a, _ in R["F5"]])), frames_without_stalk=int(sum(a == 0 for a, _ in R["F5"])), sick_leaf_boxes_median=float(np.median([b_ for _, b_ in R["F5"]])), frames_with_sick_box=int(sum(b_ > 0 for _, b_ in R["F5"])), best_pt_boxes_by_class=R.get("F5c", {})))
    json.dump(res, open(os.path.join(out, "field_check.json"), "w"), indent=1); print(json.dumps(res, indent=1))


if __name__ == "__main__": main()
