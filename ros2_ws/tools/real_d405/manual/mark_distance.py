import sys, numpy as np; sys.path.insert(0, "."); from rs_db3 import caminfo, image, open_db, rows
c = open_db(sys.argv[1]); P = "/device_0/sensor_0/"; C = rows(c, P + "Color_0/image/data"); D = rows(c, P + "Depth_0/image/data")
Kd = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"]; Kc = caminfo(rows(c, P + "Color_0/image/camera_info", 1)[0][1])["K"]
def dpx(u, v): return Kd[0] * (u - Kc[2]) / Kc[0] + Kd[2], Kd[4] * (v - Kc[5]) / Kc[4] + Kd[5]
def zat(z, u, v, r=4):
    a, b = dpx(u, v); w = z[int(b) - r:int(b) + r + 1, int(a) - r:int(a) + r + 1]; w = w[w > 0]; return (float(np.median(w)), w.size) if w.size else (None, 0)
def xyz(u, v, zz): a, b = dpx(u, v); return np.array([(a - Kd[2]) * zz / Kd[0], (b - Kd[5]) * zz / Kd[4], zz])
for k, J, M, W in ((240, (482, 200), (478, 241), ((465, 241), (491, 241))), (855, (428, 313), (405, 365), ((391, 357), (419, 372)))):
    z = image(D[k][1])["img"].astype(float) * 1e-4
    zj, nj = zat(z, *J); zm, nm = zat(z, *M); zs = [zat(z, M[0] + dx, M[1] + dy, 3) for dx, dy in ((0, 30), (0, -12), (8, 25), (-8, 25))]
    print(f"frame {k}: depth at joint {zj} ({nj} px), at mark {zm} ({nm} px), stalk next to the mark {[(round(a, 4) if a else None) for a, _ in zs]}")
    zz_m = zm or np.median([a for a, _ in zs if a]); dj = xyz(*J, zj); dm = xyz(*M, zz_m); w = np.linalg.norm(xyz(*W[0], zz_m) - xyz(*W[1], zz_m))
    print(f"   joint -> middle of mark: {1e3 * np.linalg.norm(dm - dj):.1f} mm (in the picture plane {1e3 * np.linalg.norm((dm - dj)[:2]):.1f} mm); tape width across = {1e3 * w:.1f} mm; 1 px = {1e3 * zz_m / Kd[0]:.3f} mm")
