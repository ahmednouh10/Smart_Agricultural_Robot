#!/usr/bin/env python3
"""Recording (.db3, read-only) -> plain MP4: colour | depth side by side, file name, frame number and seconds on every frame.
usage: python3 to_video.py <rec.db3> <out.mp4>"""
import os, subprocess, sys
import numpy as np, cv2
from rs_db3 import image, open_db, rows

p, out = sys.argv[1:3]; c = open_db(p); P = "/device_0/sensor_0/"; D = rows(c, P + "Depth_0/image/data"); C = rows(c, P + "Color_0/image/data"); n = min(len(D), len(C)); t0 = image(C[0][1])["t"]
ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "1696x520", "-r", "30", "-i", "-", "-c:v", "libx264", "-crf", "23", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
for k in range(n):
    col = image(C[k][1]); z = image(D[k][1])["img"].astype(float) * 0.1                                     # mm
    zc = np.clip((z - 60) / 240, 0, 1); dv = cv2.applyColorMap((255 * (1 - zc)).astype(np.uint8), cv2.COLORMAP_TURBO); dv[z == 0] = 0
    bar = np.zeros((40, 1696, 3), np.uint8); cv2.putText(bar, f"{os.path.basename(p)}   frame {k}   {col['t'] - t0:6.2f} s        depth: red = 6 cm ... blue = 30 cm, black = none", (10, 28), 0, 0.75, (255, 255, 255), 2)
    ff.stdin.write(np.vstack([bar, np.hstack([np.ascontiguousarray(col["img"][..., ::-1]), dv])]).tobytes())
ff.stdin.close(); ff.wait(); print(out, n, "frames")
