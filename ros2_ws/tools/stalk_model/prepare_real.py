#!/usr/bin/env python3
"""Tomato Greenhouse Dataset -> YOLO pose set of leaf stalks, split by recording (rules: sim_results/stalk_model/RULES.md).
usage: prepare_real.py <dataset folder> <output folder>"""
import collections, json, os, re, sys

KP = (0, 1, 2, 4, 3)          # Mtop, JP, Mdown, edge, Pd (index 5 is never labelled on leaf stalks)


def split_of(name):
    if name.startswith("test_jordy_frame-") or re.match(r"1690(535|548)\d+_", name): return "test"
    if name.startswith("col_2023-09-01") or re.match(r"1690474\d+_", name): return "val"
    return "train"


def main(src, out):
    d = json.load(open(os.path.join(src, "annotations.json"))); A = collections.defaultdict(list); n = collections.Counter()
    for a in d["annotations"]:
        if a["category_id"] == 2: A[a["image_id"]].append(a)
    for i in d["images"]:
        if not A[i["id"]]: continue
        s, w, h, L = split_of(i["file_name"]), i["width"], i["height"], []
        for a in A[i["id"]]:
            k, (x, y, bw, bh) = a["keypoints"], a["bbox"]; x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + bw, w), min(y + bh, h)
            if x1 - x0 < 4 or y1 - y0 < 4: n["dropped"] += 1; continue
            r = [0, (x0 + x1) / 2 / w, (y0 + y1) / 2 / h, (x1 - x0) / w, (y1 - y0) / h]
            for q in KP:
                v = k[3 * q + 2] if 0 <= k[3 * q] < w and 0 <= k[3 * q + 1] < h else 0; r += [k[3 * q] / w if v else 0, k[3 * q + 1] / h if v else 0, v]
            L.append(" ".join(f"{v:.5f}" if isinstance(v, float) else str(v) for v in r)); n[s + " stalks"] += 1
        for f in ("images", "labels"): os.makedirs(os.path.join(out, f, s), exist_ok=True)
        p = os.path.join(out, "images", s, i["file_name"]); n[s + " images"] += 1
        if not os.path.lexists(p): os.symlink(os.path.abspath(os.path.join(src, "images", i["file_name"])), p)
        open(os.path.join(out, "labels", s, os.path.splitext(i["file_name"])[0] + ".txt"), "w").write("\n".join(L))
    open(os.path.join(out, "data.yaml"), "w").write(f"path: {os.path.abspath(out)}\ntrain: images/train\nval: images/val\ntest: images/test\nkpt_shape: [5, 3]\nflip_idx: [0, 1, 2, 3, 4]\nnames: {{0: petiole}}\n")
    print(dict(n))


if __name__ == "__main__": main(*sys.argv[1:3])
