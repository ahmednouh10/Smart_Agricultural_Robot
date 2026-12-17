import sys, numpy as np; sys.path.insert(0, "."); from rs_db3 import caminfo, image, open_db, rows
c = open_db(sys.argv[1]); P = "/device_0/sensor_0/"; D = rows(c, P + "Depth_0/image/data"); Kd = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"]; Kc = caminfo(rows(c, P + "Color_0/image/camera_info", 1)[0][1])["K"]
z = image(D[240][1])["img"].astype(float) * 1e-4
def p3(u, v, r=4):
    a, b = Kd[0] * (u - Kc[2]) / Kc[0] + Kd[2], Kd[4] * (v - Kc[5]) / Kc[4] + Kd[5]; w = z[int(b) - r:int(b) + r + 1, int(a) - r:int(a) + r + 1]; zz = float(np.median(w[w > 0])); return np.array([(a - Kd[2]) * zz / Kd[0], (b - Kd[5]) * zz / Kd[4], zz])
J, edge, M, F = p3(482, 200), p3(481, 210), p3(478, 241), p3(458, 277)            # joint (stem centre), lower edge of the main stem, mark, where the side branch leaves the stalk
print(f"stem surface -> mark {1e3 * np.linalg.norm(M - edge):.1f} mm; stem surface -> side branch {1e3 * np.linalg.norm(F - edge):.1f} mm; joint centre -> side branch {1e3 * np.linalg.norm(F - J):.1f} mm")
