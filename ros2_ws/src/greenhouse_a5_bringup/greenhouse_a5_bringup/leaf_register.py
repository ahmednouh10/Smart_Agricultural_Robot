"""The robot's own list of infected leaves (student 2026-12-20: "find infected leaf, lock and save it, then trace its petiole, stem and cutting point").

One entry per leaf, written to <folder>/leaves.json after every change, with two pictures per leaf: <id>_1_found.jpg (the marks of best.pt) and <id>_2_cut_point.jpg
(traced stalk, main stem, cut). It only writes down what the gateway measured; nothing reads it back, so it cannot change a decision.
Stages: locked (seen from enough places, the id stays with this leaf) -> cut point -> cut (the camera saw the leaf gone) | given up (with the reason)."""
import json
import os

import numpy as np

STAGES = ("locked", "cut point", "cut", "given up")


def project(p, T, K):
    """Pixel of the odom point p for the camera pose T (optical -> odom) and K = (fx, fy, cx, cy), or None behind the camera."""
    q = (np.asarray(p, float) - T[:3, 3]) @ T[:3, :3]
    return None if q[2] < 0.03 else (int(round(K[0] * q[0] / q[2] + K[2])), int(round(K[1] * q[1] / q[2] + K[3])))


class LeafRegister:
    def __init__(self, folder=""):
        self.folder = str(folder or "")
        self.leaves = {}

    def lock(self, track, disease, t, stop):
        """True the first time this leaf is confirmed. Later calls change nothing: the leaf is locked."""
        if track.id in self.leaves:
            return False
        s = [float(x) for c, x in zip(track.classes, track.scores) if str(c).lower() != "healthy"]
        self.leaves[track.id] = dict(id=track.id, stop=int(stop), side=track.side, disease=str(disease), confidence=round(float(np.mean(s)) if s else 0.0, 3), best_confidence=round(max(s, default=0.0), 3),
                                     marks=len(s), camera_places=len(track.views), stage="locked", t_locked=round(float(t), 2), joint_odom=np.round(track.junction, 4).tolist(), angles=0, notes=[])
        self.save()
        return True

    def angle(self, lid, note=""):
        e = self.leaves.get(lid)
        if e is not None:
            e["angles"] += 1
            if note:
                e["notes"].append(str(note))
            self.save()

    def stage(self, lid, stage, t, **kw):
        assert stage in STAGES, stage
        e = self.leaves.get(lid)
        if e is None or e["stage"] == "cut":                     # a cut leaf stays cut
            return
        e.update(stage=stage, **kw)
        e["t_" + stage.replace(" ", "_")] = round(float(t), 2)
        self.save()

    def save(self):
        if self.folder:
            try:
                tmp = os.path.join(self.folder, "leaves.json.tmp")
                with open(tmp, "w") as f:
                    json.dump(list(self.leaves.values()), f, indent=1, default=float)
                os.replace(tmp, os.path.join(self.folder, "leaves.json"))
            except OSError:
                pass

    # ------------------------------------------------------------------------------------------ pictures (rgb in, jpg out)
    def _write(self, name, rgb, text):
        import cv2
        cv2.rectangle(rgb, (0, 0), (rgb.shape[1], 30), (18, 22, 28), -1)
        cv2.putText(rgb, text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        try:
            return bool(cv2.imwrite(os.path.join(self.folder, name), rgb[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88]))
        except (OSError, cv2.error):
            return False

    def picture_found(self, lid, rgb, dets, T, K):
        if not self.folder or lid not in self.leaves:
            return False
        import cv2
        e, im = self.leaves[lid], np.ascontiguousarray(rgb).copy()
        for d in dets:
            sick = str(d.cls_name).lower() != "healthy"
            x1, y1, x2, y2 = (int(v) for v in d.box)
            cv2.rectangle(im, (x1, y1), (x2, y2), (235, 60, 50) if sick else (120, 200, 120), 2 if sick else 1)
            if sick:
                cv2.circle(im, (int(d.kpt[0]), int(d.kpt[1])), 4, (255, 230, 0), -1, cv2.LINE_AA)
        j = project(e["joint_odom"], T, K)
        if j:
            cv2.drawMarker(im, j, (0, 220, 255), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
        return self._write(f"{lid}_1_found.jpg", im, f"{lid}: {e['disease']}, locked after {e['camera_places']} camera places, confidence {e['confidence']:.2f}")

    def picture_cut(self, lid, rgb, T, K, cut, direction, stem_xy, path=None):
        if not self.folder or lid not in self.leaves:
            return False
        import cv2
        e, im, cut, d = self.leaves[lid], np.ascontiguousarray(rgb).copy(), np.asarray(cut, float), np.asarray(direction, float)
        stem = [project([stem_xy[0], stem_xy[1], cut[2] + h], T, K) for h in (-0.03, 0.03)]
        if all(stem):
            cv2.line(im, *stem, (70, 140, 255), 3, cv2.LINE_AA)
        px = [project(p, T, K) for p in (path if path is not None else ())]
        for a, b in zip(px[:-1], px[1:]):
            if a and b:
                cv2.line(im, a, b, (255, 230, 0), 2, cv2.LINE_AA)
        s = np.cross(d, cut - T[:3, 3])
        s /= max(float(np.linalg.norm(s)), 1e-9)
        a, b = project(cut + 0.012 * s, T, K), project(cut - 0.012 * s, T, K)
        if a and b:
            cv2.line(im, a, b, (255, 255, 255), 7, cv2.LINE_AA)
            cv2.line(im, a, b, (235, 40, 40), 4, cv2.LINE_AA)
        return self._write(f"{lid}_2_cut_point.jpg", im, f"{lid}: {e['disease']}, cut point at angle {e['angles']} (blue main stem, yellow traced stalk, red cut)")
