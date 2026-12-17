#!/usr/bin/env python3
"""Training set of the 5-point stalk model (Mtop, JP, Mdown, edge, FB): real greenhouse photos (their 5th point Pd is replaced by FB = not labelled)
plus the automatically labelled simulated pictures (sim_labels.py). usage: python3 make_fb_set.py <real set> <sim set> <out dir> [--real-only]"""
import os, sys

real, sim, out = sys.argv[1:4]; real_only = "--real-only" in sys.argv
for split in ("train", "val", "test"):
    for d in ("images", "labels"): os.makedirs(os.path.join(out, d, split), exist_ok=True)
    for f in os.listdir(os.path.join(real, "labels", split)):
        L = [l.split() for l in open(os.path.join(real, "labels", split, f)) if l.strip()]
        open(os.path.join(out, "labels", split, f), "w").write("\n".join(" ".join(v[:17] + ["0", "0", "0"]) for v in L))
        im = [x for x in os.listdir(os.path.join(real, "images", split)) if os.path.splitext(x)[0] == os.path.splitext(f)[0]][0]
        src = os.path.realpath(os.path.join(real, "images", split, im)); dst = os.path.join(out, "images", split, im)
        if not os.path.lexists(dst): os.symlink(src, dst)
    if not real_only and split != "test" and os.path.isdir(os.path.join(sim, "images", split)):
        for im in os.listdir(os.path.join(sim, "images", split)):
            for d, ext in (("images", ""), ("labels", ".txt")):
                s = os.path.join(sim, d, split, im if d == "images" else os.path.splitext(im)[0] + ext); t = os.path.join(out, d, split, os.path.basename(s))
                if not os.path.lexists(t): os.symlink(os.path.realpath(s), t)
open(os.path.join(out, "data.yaml"), "w").write(f"path: {os.path.abspath(out)}\ntrain: images/train\nval: images/val\ntest: images/test\nkpt_shape: [5, 3]\nflip_idx: [0, 1, 2, 3, 4]\nnames: {{0: petiole}}\n")
print(out, {s: len(os.listdir(os.path.join(out, "images", s))) for s in ("train", "val", "test")})
