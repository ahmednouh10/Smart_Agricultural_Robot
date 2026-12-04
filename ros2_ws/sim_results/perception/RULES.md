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

### A-P7 (2026-12-04, after Phase 2b, BEFORE any Phase-3 run): jaw capture region
Computed from the generated MJCF (CAD blade meshes, `tools/perception_eval/jaw_capture.py`, output `sim_results/perception/jaw_capture.json`).
With both blades at their upper joint limit (0.1745 rad, jaws fully open), the cross-section of the blades in the plane through the TCP
perpendicular to the approach axis gives an open gap of **9.79 mm** (reproduces the 9.8 mm of `tomato_aisle.yaml`). For the manifest petiole
(diameter 5 mm) the petiole centre must lie within **[-1.79, +3.00] mm** of the TCP across the jaw plane: capture **half-width 2.39 mm**
(centre offset +0.61 mm). 2.39 mm < 5 mm, so the capture region replaces 5 mm: **P7 after the pre-cut re-look: 3-D error <= 2.39 mm**
(conservative isotropic reading of a lateral capture region; the lateral component is also reported). P7 from the look pose stays: median <= 15 mm.
The verdict of P7 is given for both the 5 mm and the 2.39 mm thresholds (the original text is kept above).

### A-B (2026-12-04, BEFORE any option-B run) — option B rules, approved by the student (design note section 15, Q4–Q6)
Option B: the model decides WHICH leaf (rule Q4: ≥ 1 detection covers the leaf candidate and the score-weighted majority of
its detections are disease classes, conf ≥ 0.25); depth geometry decides WHERE (stem + petiole cylinder fits, close-up,
pre-cut re-look). The robot never uses ground truth; ground truth only scores. P3–P5 and P7 keep their Phase-3 verdicts.

| ID | Check | Rule |
|---|---|---|
| B1 | Leaf selection | ≥ 10 of 12 target leaves selected as *not healthy* (rule Q4) |
| B2 | Petiole found | petiole axis found for ≥ 10 of the selected targets; axis angle error ≤ 10° vs manifest `petiole_dir_world` |
| B3 | Coarse cut point (scan) | median error ≤ 15 mm vs `cut_point_world` |
| B4 | Refined cut point (close-up + pre-cut re-look) | ≥ 10 of 12 targets within the jaw capture region 2.39 mm (A-P7); median reported |
| B5 | Healthy / distractors | healthy leaves selected: reported (as P6); distractors: 0 cut targets (P10) |
| B6 | Time | scan + close-up + re-look per leaf reported against the cut-cycle budget (look 0.5 s); not gated |
| B7 | End to end | ≥ 10 of 12 target leaves cut in the tomato-aisle mission using only the camera's `/cut_targets` (the mission runner reads them; Q6) |

### Configuration tuning for a P2 re-run (2026-12-04, before the run)
Configuration tuning for a P2 re-run (camera timer 3 Hz, physics 3 cores); rule P2 unchanged; the earlier FAIL (8f646e9) stays visible.

### A-B4 (2026-12-04, BEFORE any A4 run) — B4 reference point and stem safety (student-approved with design amendment A4)
- B4 threshold unchanged (≥ 10 of 12 targets within the jaw capture region 2.39 mm). The **reference** changes with the cut-point
  rule (A4.3): the error is measured from the final cut point to the **physical petiole axis (capsule) at the distance from the
  stem the robot chose** (3–5 cm), instead of the fixed 6 cm manifest point. Reason: the robot now chooses where on the petiole
  to cut. The earlier B4 FAILs (single stop, A3 multi-stop) stay visible.
- **B8 (new, safety, gated):** 0 cut points closer to the main stem than the jaw–stem clearance computed from the MJCF before the
  runs (written below as a dated note by the implementer, committed alone before any A4 run).

### B8 clearance (2026-12-04, before any A4 run)
B8 clearance = 26 mm, computed by `tools/perception_eval/jaw_stem_clearance.py` (output `sim_results/perception/jaw_stem_clearance.json`) from the generated MJCF:
with the arm at the analytic-IK solution that puts the TCP on the petiole axis at distance d from the stem axis and the jaws fully open, the smallest horizontal
distance between the blade meshes and the stem axis, minus the conservative stem radius 8.8 mm (node bulge), is >= 1 mm only when the cut point is at least
26 mm (horizontal) from the stem axis (per target 24-26 mm on the left, 21 mm on the right; the maximum is taken). A cut point closer than 26 mm to the main-stem axis violates B8.
