"""Fit the wrist (R3) rotation axis from the NEMA11 geometry on R2's tip, in the R3 export frame."""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from urdf_tools import *
L, J = load_urdf("urdf/Assem6_urdf.urdf"); W = fk(L, J)
T = inv(W["R3 "]) @ W["R2 "]
v, _ = read_stl("meshes/R2 .STL"); v = (T[:3,:3] @ v.T).T + T[:3,3]
near = v[np.linalg.norm(v[:, [0, 2]], axis=1) < 0.03]
near = near[np.abs(near[:, 1]) < 0.06]
print("R2 verts within 30 mm of the R3 axis line (x-z):", len(near))
# histogram along y: planar faces perpendicular to the shaft show as spikes
h, e = np.histogram(near[:, 1], bins=np.arange(-0.06, 0.061, 0.002))
for c, b in zip(h, e):
    if c > 40: print(f"  y={b:+.3f}  n={c}")
# circle-like features: take a dense y-slab and fit plane (PCA) to points with radius in a ring
best = None
for b0 in e[:-1][h > 40]:
    s = near[(near[:, 1] >= b0) & (near[:, 1] < b0 + 0.002)]
    r = np.linalg.norm(s[:, [0, 2]], axis=1)
    for lo, hi in [(0.002, 0.004), (0.004, 0.012), (0.012, 0.018)]:
        ring = s[(r > lo) & (r < hi)]
        if len(ring) < 20: continue
        c = ring.mean(0); u, sv, vt = np.linalg.svd(ring - c); n = vt[2] * np.sign(vt[2][1])
        print(f"  slab y={b0:+.3f} ring r[{lo},{hi}] n={len(ring):4d} centre={np.round(c,4)} normal={np.round(n,4)} planarity={sv[2]/sv[0]:.3f}")
# bolt square: look for 4 hole centres at +/-11.5 mm
