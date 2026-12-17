import sys, numpy as np, cv2; sys.path.insert(0, "."); from rs_db3 import image, open_db, rows
C = rows(open_db(sys.argv[1]), "/device_0/sensor_0/Color_0/image/data"); T = []
for k, J, M, d, (x0, y0) in ((240, (482, 200), (478, 241), 11.9, (360, 120)), (855, (428, 313), (405, 365), 13.4, (300, 230))):
    im = np.ascontiguousarray(image(C[k][1])["img"][..., ::-1])[y0:y0 + 200, x0:x0 + 240].copy(); im = cv2.resize(im, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
    j, m = (3 * (J[0] - x0), 3 * (J[1] - y0)), (3 * (M[0] - x0), 3 * (M[1] - y0)); cv2.line(im, j, m, (0, 255, 255), 3)
    cv2.circle(im, j, 10, (0, 0, 255), 3); cv2.circle(im, m, 10, (255, 0, 255), 3)
    cv2.putText(im, "A = joint", (j[0] + 14, j[1] - 10), 0, 0.9, (0, 0, 255), 2); cv2.putText(im, "B = middle of your mark", (m[0] + 16, m[1] + 30), 0, 0.9, (255, 0, 255), 2)
    cv2.rectangle(im, (0, 0), (720, 44), (0, 0, 0), -1); cv2.putText(im, f"frame {k}:  A to B = {d} mm  (measured with depth)", (10, 32), 0, 0.95, (255, 255, 255), 2); T.append(im)
cv2.imwrite("/home/ahmednouh/.claude/jobs/1f25b3b8/tmp/d405/marks_measured.jpg", np.hstack(T), [cv2.IMWRITE_JPEG_QUALITY, 88])
