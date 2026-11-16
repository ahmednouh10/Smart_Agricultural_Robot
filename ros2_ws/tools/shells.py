"""Split a binary STL into connected shells (one per SolidWorks body); per shell: signed volume, COM, inertia (unit density)."""
import numpy as np, struct
def read_tris(path):
    d = open(path, "rb").read(); n = struct.unpack("<I", d[80:84])[0]
    a = np.frombuffer(d[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(float)
def shells(tris, tol=1e-6):
    v = tris.reshape(-1, 3); key = np.round(v / tol).astype(np.int64)
    _, vid = np.unique(key, axis=0, return_inverse=True); vid = vid.reshape(-1, 3)
    par = np.arange(vid.max() + 1)
    def find(x):
        while par[x] != x: par[x] = par[par[x]]; x = par[x]
        return x
    # vectorised-ish union: iterate edges
    for a, b in np.concatenate([vid[:, [0, 1]], vid[:, [1, 2]]]):
        ra, rb = find(a), find(b)
        if ra != rb: par[ra] = rb
    roots = np.array([find(x) for x in vid[:, 0]])
    return roots
def mass_props(t):
    """unit-density volume, COM, inertia about COM for closed triangle soup t (n,3,3) via signed tetrahedra."""
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    v6 = np.einsum("ij,ij->i", a, np.cross(b, c)); V = v6.sum() / 6
    if abs(V) < 1e-15: return V, t.reshape(-1, 3).mean(0), np.zeros((3, 3))
    com = (v6[:, None] * (a + b + c)).sum(0) / (24 * V)
    # second moments about origin: integral of x_i x_j over tetra (0,a,b,c) = v6/120 * (sum_k p_ki p_kj + (sum p)_i (sum p)_j)
    s = a + b + c
    C = (v6[:, None, None] * (np.einsum("ni,nj->nij", a, a) + np.einsum("ni,nj->nij", b, b) + np.einsum("ni,nj->nij", c, c)
         + np.einsum("ni,nj->nij", s, s))).sum(0) / 120
    C = C - V * np.outer(com, com)          # covariance about COM (unit density)
    I = np.trace(C) * np.eye(3) - C
    if V < 0: I = -I                        # inverted normals
    return V, com, I
