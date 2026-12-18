#!/usr/bin/env python3
"""More real training pictures from the student's marks: every marked stalk (joint, edge, first branch) is followed through the frames before and after the
marked one (pyramidal Lucas-Kanade optical flow, frame to frame). A frame is kept only if all three points pass a forward-backward check (back-tracked to within
`fb_px`) and stay inside the picture. Output: YOLO pose labels in the 5-point format (Mtop, JP, Mdown, edge, FB; Mtop/Mdown not marked = 0).
usage: python3 track_marks.py <recording.db3> <marks.json> <out dir> <split> [span=20 frames each way] [fb_px=1.5]"""
import json, os, sys
import numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "real_d405")); from rs_db3 import image, open_db, rows

rec, mk, out, split = sys.argv[1:5]; span = int(sys.argv[5]) if len(sys.argv) > 5 else 20; fbt = float(sys.argv[6]) if len(sys.argv) > 6 else 1.5
C = rows(open_db(rec), "/device_0/sensor_0/Color_0/image/data"); W, H = 848, 480; LK = dict(winSize=(31, 31), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
gray = {}; G = lambda k: gray.setdefault(k, cv2.cvtColor(np.ascontiguousarray(image(C[k][1])["img"]), cv2.COLOR_RGB2GRAY)); labels = {}; stats = dict(marked=0, kept_frames=0)
for k, stalks in json.load(open(mk)).items():
    k = int(k)
    for s in stalks:
        stats["marked"] += 1; p0 = np.array([s["joint"], s["edge"], s["branch"]], np.float32).reshape(-1, 1, 2); labels.setdefault(k, []).append(p0.reshape(-1, 2))
        for step in (1, -1):
            p, prev = p0.copy(), k
            for f in range(k + step, k + step * (span + 1), step):
                if not 0 <= f < len(C): break
                q, st, _ = cv2.calcOpticalFlowPyrLK(G(prev), G(f), p, None, **LK); b, st2, _ = cv2.calcOpticalFlowPyrLK(G(f), G(prev), q, None, **LK)
                ok = st.all() and st2.all() and np.linalg.norm((b - p).reshape(-1, 2), axis=1).max() < fbt and (q[..., 0] > 2).all() and (q[..., 0] < W - 3).all() and (q[..., 1] > 2).all() and (q[..., 1] < H - 3).all()
                if not ok: break
                labels.setdefault(f, []).append(q.reshape(-1, 2)); p, prev = q, f
for d in ("images", "labels"): os.makedirs(os.path.join(out, d, split), exist_ok=True)
name = os.path.splitext(os.path.basename(rec))[0]
for f, L in labels.items():
    lines = []
    for J, E, B in L:
        P = np.array([J, E, B]); x0, y0 = np.maximum(P.min(0) - 40, 0); x1, y1 = np.minimum(P.max(0) + 40, [W - 1, H - 1])
        kp = [(0, 0, 0), (J[0] / W, J[1] / H, 2), (0, 0, 0), (E[0] / W, E[1] / H, 2), (B[0] / W, B[1] / H, 2)]
        lines.append(" ".join(["0", f"{(x0 + x1) / 2 / W:.5f}", f"{(y0 + y1) / 2 / H:.5f}", f"{(x1 - x0) / W:.5f}", f"{(y1 - y0) / H:.5f}"] + [f"{a:.5f} {b:.5f} {c}" for a, b, c in kp]))
    cv2.imwrite(os.path.join(out, "images", split, f"{name}_{f:05d}.jpg"), np.ascontiguousarray(image(C[f][1])["img"][..., ::-1]), [cv2.IMWRITE_JPEG_QUALITY, 92])
    open(os.path.join(out, "labels", split, f"{name}_{f:05d}.txt"), "w").write("\n".join(lines)); stats["kept_frames"] += 1
stats["labels"] = sum(len(v) for v in labels.values()); print(json.dumps(stats))
