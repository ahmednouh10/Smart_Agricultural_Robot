#!/usr/bin/env python3
"""Does the real D405 measure depth where the simulated camera says "hidden from the second eye"? Field recordings (read-only).
Two rules: strict = everything left of a nearer surface whose shift in the second picture reaches this point (the simulation until 2026-12-18);
covered = a nearer surface really lies in front of the point in the second picture (exact geometry, depth buffer).
Missing depth is filled with the further of its left / right neighbours, so that invalid pixels can be sorted too. Only points nearer than 0.3 m, away from depth steps.
Decision rule (written before the first run): share of valid depth in "strict only" >= half the share in "free for both eyes" -> the strict rule is wrong.
usage: python3 -I second_eye_check.py <out.json> <rec.db3>..."""
import json, os, sys
import cv2
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from rs_db3 import caminfo, image, open_db, rows_at, rows
P, UNIT, B = "/device_0/sensor_0/", 1e-4, 0.017855


def filled(z):
    """Missing depth = the further one of the nearest values to the left and to the right."""
    h, w = z.shape; ix = np.where(z > 0, np.arange(w), -1); L = np.maximum.accumulate(ix, 1); jx = np.where(z > 0, np.arange(w), w); Rr = np.minimum.accumulate(jx[:, ::-1], 1)[:, ::-1]; r = np.arange(h)[:, None]
    a = np.where(L >= 0, z[r, np.maximum(L, 0)], 0); b = np.where(Rr < w, z[r, np.minimum(Rr, w - 1)], 0); return np.maximum(a, b)


def strict(z, fB):
    x = np.arange(z.shape[1])[None] - fB / z; near = np.minimum.accumulate(x[:, ::-1], 1)[:, ::-1]; out = np.zeros(z.shape, bool); out[:, :-1] = near[:, 1:] <= x[:, :-1] - 0.5; return out


def covered(z, fB, tol=2.0):
    h, w = z.shape; d = fB / z; xr = np.arange(w)[None] - d; buf = np.zeros((h, w + 2)); r = np.broadcast_to(np.arange(h)[:, None], z.shape)
    for k in (np.floor(xr).astype(int), np.ceil(xr).astype(int)):
        m = (k >= 0) & (k < w); np.maximum.at(buf, (r[m], k[m]), d[m])
    k = np.clip(np.rint(xr).astype(int), 0, w); return (xr >= 0) & (buf[r, k] > d + tol)


def main():
    res = dict(generator="tools/real_d405/second_eye_check.py", recordings={})
    for p in sys.argv[2:]:
        c = open_db(p); f = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"][0]; N = {k: [0, 0] for k in ("free", "covered", "strict_only")}
        for _, m in rows_at(c, P + "Depth_0/image/data", range(20, 500, 20)).items():
            z = image(m[1])["img"].astype(float) * UNIT; y = filled(z); ok = (y > 0.05) & (y < 0.30); y2 = np.where(y > 0.03, y, 9.0); s, v = strict(y2, f * B), covered(y2, f * B)
            step = cv2.dilate(((cv2.dilate(y, np.ones((3, 3))) - cv2.erode(y, np.ones((3, 3)))) > 0.01).astype(np.uint8), np.ones((5, 5))) > 0; ok &= ~step; ok[:, :45] = False
            for k, g in (("free", ~s & ~v), ("covered", v), ("strict_only", s & ~v)):
                q = ok & g; N[k][0] += int(q.sum()); N[k][1] += int((z[q] > 0).sum())
        S = {k: round(b / max(a, 1), 3) for k, (a, b) in N.items()}; res["recordings"][os.path.basename(p)] = dict(pixels={k: a for k, (a, _) in N.items()}, share_with_depth=S, strict_rule_wrong=bool(S["strict_only"] >= 0.5 * S["free"])); print(os.path.basename(p), res["recordings"][os.path.basename(p)])
    json.dump(res, open(sys.argv[1], "w"), indent=1)


if __name__ == "__main__":
    main()
