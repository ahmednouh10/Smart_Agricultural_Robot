# Perception step — pass rules (fixed before any run)

Approved by the student on 2026-12-04 (design note `docs/rnd/2026-12-04/PERCEPTION_DESIGN.md`, section 9).
Ground truth comes from the world generator: true leaflet bases, true petiole cut points (manifest `cut_point_world`),
and the photo class of every leaflet. Changes after a run are dated amendments below, keeping the original verdict.

| ID | Check | Rule |
|---|---|---|
| P1 | Camera geometry | projection of known points ≤ 2 px from the camera_info + TF prediction; depth at a known plane within 1 mm |
| P2 | Stream | colour + depth ≥ 2 Hz, detections ≥ 1 Hz, image-to-detection latency ≤ 1.5 s, physics RTF ≥ 0.95 while streaming |
| P3 | Leaflet detection | recall ≥ 0.80 on visible diseased target leaflets (≥ 50 % visible, 0.10–0.50 m from the camera) at conf 0.25 |
| P4 | Leaflet-base keypoint | 3-D error vs true base: median ≤ 10 mm, 90th percentile ≤ 25 mm (also reported per class) |
| P5 | Diseased-leaf decision | ≥ 10 of 12 target leaves marked *not healthy* — rule: ≥ 2 leaflets detected and more than half of the detected leaflets have a disease class with conf ≥ 0.25 |
| P6 | Healthy leaves | rate of healthy (background) leaves marked *not healthy*: reported, not gated (the model is fixed) |
| P7 | Cut point | error vs the manifest cut point: from the look pose median ≤ 15 mm; after the pre-cut re-look ≤ 5 mm, or ≤ the jaw capture region if that is smaller (computed from the MJCF and written here as an amendment BEFORE the Phase-3 runs) |
| P8 | End to end | tomato-aisle mission: ≥ 10 of 12 target leaves cut using only the camera-based cut points (the robot never reads the manifest cut points) |
| P9 | Laptop safety | CPU ≤ 85 °C (thermal guard pauses, resumes ≤ 70 °C), Mesa EGL only (never the NVIDIA GPU), one simulation at a time |
| P10 | Distractors | diseased-looking leaves out of the arm's reach: 0 cut targets issued for them (the estimator must reject unreachable cut points) |

Notes
- P10 added with the student's answer Q3 (distractors yes) on 2026-12-04, before any run.
- Failures are reported in the generated SUMMARY.md, never hidden.

## Amendments
(none)
