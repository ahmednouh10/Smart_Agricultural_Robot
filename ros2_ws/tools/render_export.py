#!/usr/bin/env python3
"""Render the export at its zero pose (point-cloud projections) to sanity-check geometry.
Usage: render_export.py <urdf> <mesh_dir> <out_prefix> [link_filter_substring]
"""
import sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(__file__))
from urdf_tools import load_urdf, fk, read_stl

urdf, mesh_dir, out = sys.argv[1:4]
filt = sys.argv[4].split(",") if len(sys.argv) > 4 else None
links, joints = load_urdf(urdf)
W = fk(links, joints)
views = [("top (x right, y up)", 0, 1), ("side (x right, z up)", 0, 2), ("front (y right, z up)", 1, 2)]
fig, axs = plt.subplots(1, 3, figsize=(24, 8))
cmap = plt.get_cmap("tab20")
for k, (name, l) in enumerate(links.items()):
    if filt and not any(f in name for f in filt):
        continue
    v, _ = read_stl(os.path.join(mesh_dir, l["mesh"].split("/")[-1]))
    v = v[:: max(1, len(v) // 30000)]
    T = W[name]
    vw = (T[:3, :3] @ v.T).T + T[:3, 3]
    for ax, (t, a, b) in zip(axs, views):
        ax.scatter(vw[:, a], vw[:, b], s=0.2, color=cmap(k % 20), label=name if ax is axs[0] else None)
        ax.set_title(t); ax.set_aspect("equal"); ax.grid(True, lw=0.3)
for name, T in W.items():
    if filt and not any(f in name for f in filt):
        continue
    for ax, (t, a, b) in zip(axs, views):
        ax.plot(T[a, 3], T[b, 3], "k+", ms=10)
axs[0].legend(markerscale=20, fontsize=7, loc="upper left")
plt.tight_layout()
plt.savefig(out + ".png", dpi=70)
print("saved", out + ".png")
