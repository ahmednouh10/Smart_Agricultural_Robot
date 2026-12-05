#!/usr/bin/env python3
"""Phase 1 arithmetic for the octomap design (pure Python, no ROS): depth-image bandwidth, DDS fragments, voxel / ray counts per frame,
and the OctoMap log-odds counts (hits to fill, misses to clear).  Every input is a named constant below with its source; nothing here is
a measurement of time (the time cost per voxel update is NOT known: measured in Phase 3).
Run: python3 budget_estimates.py [--json out.json]"""
import json
import math
import sys

# --- inputs -------------------------------------------------------------------------------------------------------------------
W, H, BYTES_PX = 640, 360, 2                  # simulated D405 depth, 16UC1 (d405_sim_camera.py, camera_model.py)
HFOV, VFOV = 87.0, 58.0                       # degrees (PERCEPTION_DESIGN.md section 6, SYSTEM_OVERVIEW.md)
SKIP_V, SKIP_H = 4, 6                         # updater defaults skip_vertical_pixels / skip_horizontal_pixels (upstream humble source)
FRAG = 1344                                   # CycloneDDS default FragmentSize, bytes: ASSUMED from memory, not checked on this machine
OCTOMAP_HIT, OCTOMAP_MISS, CLAMP_MAX = 0.7, 0.4, 0.971   # OctoMap library defaults (octomap 1.9; ASSUMED, MoveIt does not change them as far as known)
RANGES_M = (0.15, 0.30, 0.50)                 # typical wall distance for a plane filling the view: pre-cut standoff camera depth 0.15, scan 0.30, far clip 0.50
RES_M = (0.0025, 0.005, 0.010, 0.020)         # candidate octomap_resolution
RATES = (1, 2, 5, 10, 15, 30)                 # Hz


def logodds(p):
    return math.log(p / (1 - p))


def main():
    out = {}
    frame_bytes = W * H * BYTES_PX
    out["frame_bytes"] = frame_bytes
    out["bandwidth_mbit_s"] = {str(r): round(frame_bytes * 8 * r / 1e6, 1) for r in RATES}
    out["dds_fragments_per_frame"] = math.ceil(frame_bytes / FRAG)
    out["p_frame_survives_BEST_EFFORT"] = {"loss_%.2f%%" % (100 * p): round((1 - p) ** math.ceil(frame_bytes / FRAG), 3) for p in (0.0001, 0.001, 0.01)}
    pix = (W - 2 * SKIP_H) * (H - 2 * SKIP_V)
    out["pixels_used_per_frame"] = pix
    rows = []
    for z in RANGES_M:
        w = 2 * z * math.tan(math.radians(HFOV / 2)); h = 2 * z * math.tan(math.radians(VFOV / 2))
        for res in RES_M:
            vox = min(pix, (w / res) * (h / res))                    # a plane normal to the optical axis, one voxel layer
            rows.append(dict(range_m=z, plane_w_m=round(w, 3), plane_h_m=round(h, 3), pixel_pitch_mm=round(1e3 * w / W, 2), res_mm=res * 1e3,
                             occupied_voxels_per_frame=int(vox), ray_voxels_per_frame=int(vox * z / res),
                             pixels_per_voxel=round(pix / max(vox, 1), 1)))
    out["plane_model"] = rows
    lh, lm = logodds(OCTOMAP_HIT), logodds(OCTOMAP_MISS)
    lmax = logodds(CLAMP_MAX)
    out["log_odds"] = dict(hit=round(lh, 3), miss=round(lm, 3), clamp_max=round(lmax, 3), occupied_after_hits=1,
                           hits_to_saturate=math.ceil(lmax / lh), misses_to_clear_saturated=math.ceil(lmax / -lm), misses_to_clear_one_hit=math.ceil(lh / -lm))
    out["notes"] = ["rays: the free-space updater traces one ray from the sensor to every occupied voxel and to every model/far-clip cell (upstream humble source)",
                    "pixels_per_voxel < 1 means the voxel is finer than the pixel pitch: the surface is then seen with holes",
                    "time per voxel update is NOT estimated here (no measurement exists): Phase 3 measures it on the laptop and on the Pi"]
    if "--json" in sys.argv:
        json.dump(out, open(sys.argv[sys.argv.index("--json") + 1], "w"), indent=1)
    print("frame %d B  |  Mbit/s at %s Hz: %s" % (frame_bytes, RATES, list(out["bandwidth_mbit_s"].values())))
    print("DDS fragments per frame (FragmentSize %d): %d   P(frame survives, best effort):" % (FRAG, out["dds_fragments_per_frame"]), out["p_frame_survives_BEST_EFFORT"])
    print("log-odds:", out["log_odds"])
    print("%6s %7s %6s %9s %14s %16s %14s" % ("z m", "pitch", "res", "voxels", "ray voxels", "px per voxel", "(per frame)"))
    for r in rows:
        print("%6.2f %6.2fmm %5.1fmm %9d %14d %16.1f" % (r["range_m"], r["pixel_pitch_mm"], r["res_mm"], r["occupied_voxels_per_frame"], r["ray_voxels_per_frame"], r["pixels_per_voxel"]))


if __name__ == "__main__":
    main()
