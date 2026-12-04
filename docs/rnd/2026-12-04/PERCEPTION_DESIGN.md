# Perception step: D405 camera, realistic leaves, leaf detection and petiole cut point (design note)

Date 2026-12-04 · Branch `perception-d405` (from `main` 89ce269) · Status: **APPROVED by the student 2026-12-04 (Q1 yes, Q2 thresholds OK, Q3 distractors yes) — Phase 2 started**
Phase 1 = this note + the pass rules (section 9). Nothing is built or run until the student approves.

## 1. Goal

The wrist camera (Intel RealSense D405, the cube above the shear) streams colour + depth. The AI team's model
(`models/best.pt`) runs on the laptop, finds diseased leaves, and the robot gets a **3-D petiole cut point** for each
diseased tomato leaf. First sub-goal: **realistic leaves** in the MuJoCo tomato aisle that the model detects reliably,
so the whole chain can be tested in simulation with a known ground truth.

## 2. Decisions already made by the student (2026-12-04)

| # | Decision |
|---|---|
| D1 | The model is final (`best.pt`, YOLO26-L pose, 5 classes, 1 keypoint). No retraining. |
| D2 | Cut **only leaves the model marks not healthy** (Early Blight, Late Blight, Powdery Mildew, Septoria Leaf Spot). |
| D3 | Cut the **whole leaf at the petiole** next to the main stem (not leaflet by leaflet). |
| D4 | The model runs on a **laptop**, CPU (≈ 0.42 s per 640-px image measured on this laptop), not on the Pi 4. |
| D5 | GO for this step (perception integration). |

Facts from the evaluation (`models/best_pt_evaluation/README.md`): the keypoint marks the **base of each leaflet**; the
model detects each **leaflet** separately; disease labels are unreliable (≈ 7/12 on PlantVillage; in the Phase-0 spike
4/4 leaves were detected but all labelled Late Blight, one of them healthy).

## 3. Phase-0 spike (done, evidence for this design)

Four PlantVillage *segmented* tomato-leaf photos were turned into leaf meshes (shape from the photo's mask, photo as
texture), rendered by MuJoCo 4.0.1 offscreen with **Mesa EGL (CPU, no NVIDIA)** from a D405-like camera
(848 × 480, vertical FOV 58°) at ≈ 0.2 m, and passed to `best.pt` (conf 0.25):
- first try (0.33 m, black mask fringes, dim light): 1 / 4 detected;
- second try (0.20 m, background-colour bleed into the texture, finer outline grid, brighter light): **4 / 4 detected**
  (conf 0.32–0.69); all labelled Late Blight (one is healthy); keypoint on the leaf base for 2 / 4.
Conclusion: photo-textured leaflets work; the procedural textures used today do not (1 detection on 4 aisle stills).

## 4. Architecture

```
mujoco_ros2_control (physics, unchanged)
   │ /joint_states  /ground_truth (base)  /leaf_states (target leaves)  /clock
   ▼
d405_sim_camera  (NEW, Python, ~/venvs/yolo + mujoco 4.0.1, Mesa EGL)
   loads the SAME generated MJCF, sets qpos from the topics (kinematics only, no stepping),
   renders the camera → publishes like realsense2_camera:
   /camera/color/image_raw (rgb8)  /camera/aligned_depth_to_color/image_raw (16UC1, mm)  /camera/color/camera_info
   ▼
leaf_detector  (NEW, Python, ~/venvs/yolo, best.pt on CPU, 4 threads)
   /detections            vision_msgs/Detection2DArray (class, score, box, keypoint as an extra result)
   /leaflet_bases          3-D leaflet-base points in base_footprint (depth at the keypoint + TF at the image stamp)
   ▼
petiole_estimator  (NEW, Python)
   groups leaflets of one compound leaf → fits the rachis → finds the main stem in the depth → petiole cut point
   /cut_targets           one pose per diseased leaf (base_footprint), with confidence and the leaf's leaflet labels
```
- **Why a separate "mirror" renderer:** rendering on the CPU (Mesa) is slow; doing it inside the physics process would
  break real time (RTF). The mirror sees exactly the same model and poses; it renders at its own rate (target ≥ 2 Hz).
- **Same interface as the real camera:** the topic names, encodings and frames are those of `realsense2_camera`, so the
  detector and estimator run unchanged on the robot.
- The real D405 driver is not needed in simulation; the hardware path stays as in the architecture diagram
  (perception on the laptop, not the Jetson, per D4).

## 5. Realistic leaves (sub-goal 1)

### 5.1 Leaf photo library
- Source: PlantVillage **segmented** tomato set (background already removed): Early Blight, Late Blight, Septoria Leaf
  Spot, healthy (Powdery Mildew has no tomato images there). About **12 photos per class, 48 in total**, fixed list
  (file names recorded), downloaded once by a script into `ros2_ws/src/greenhouse_robot_mujoco/meshes/leaf_photos/`.
- Licence: to be checked and recorded in a `SOURCES.md` beside the photos **before** they are committed.
- Processing (script, deterministic): clean mask (fill holes, open), bleed leaf colour into the background (no black
  fringe, spike v2), outline grid 128 × 128 (eroded), and the **true leaflet base** = junction of the stalk and the
  blade, found automatically (thin part of the mask = stalk; the junction = stalk pixel next to the blade). A contact
  sheet with the found bases is generated for the student to check by eye.

### 5.2 Leaflets in the aisle
- Each leaflet of `compound_leaf()` becomes one **photo leaflet mesh**: the photo outline, bent with the same droop /
  cup / curl as today, placed so the photo's base point sits on the rachis attachment point.
- **Target leaves** (the 12 the robot cuts) get **diseased** photos; **background leaves** get **healthy** photos, so the
  test can count healthy leaves the model would wrongly mark (D2). A few out-of-reach background leaves get diseased
  photos as distractors (reported, never cut).
- Physics unchanged: petiole collision capsules, weld + `greenhouse.leaf_cut` plugin, falling leaves. Only the visual
  meshes and materials change. The manifest gains, per target, the **true leaflet bases** (world frame) and each
  leaflet's photo class (ground truth for the evaluation).
- Rendering cost on Mesa is measured; if too slow, background leaves far from the robot keep the old meshes
  (they are out of the camera's 0.07–0.5 m range anyway).

## 6. The camera (D405 model)
- MJCF `<camera name="d405_color">` on the existing `camera_color_optical_frame` site of the wrist (CAD position,
  25.5 / −59.2 / 61.5 mm in wrist_link); MuJoCo camera axes = optical frame rotated 180° about x.
- 848 × 480, vertical FOV 58° (87° × 58°), intrinsics in camera_info from the FOV; depth valid 0.07–0.50 m
  (outside → 0, like the real D405). Ideal images now (no noise); a noise model is roadmap step 6.
- Verification: a known world point projects within 2 px of where camera_info + TF predict (pass rule P1).

## 7. From leaflet keypoints to the petiole cut point (D3)
1. **3-D leaflet bases:** depth (median of a 5 × 5 window) at the keypoint; if the keypoint is off the leaf (no depth or
   far behind), use the nearest leaf pixel inside the box. Transform to base_footprint with TF at the image stamp.
2. **Group leaflets into compound leaves:** leaflet bases of one leaf lie along its rachis (pairs at 38 / 57 / 76 % of
   the leaf length + the tip). Clustering: connected components with a 6 cm link distance, then check that the points
   fit one smooth curve.
3. **Main stem:** in the depth point cloud near the cluster, the stem is a near-vertical cylinder (ø ≈ 8–13 mm) along
   the support string. RANSAC vertical line, radius check.
4. **Rachis line → petiole:** fit a line (2 points) or a quadratic in the leaf's vertical plane (≥ 3 points) through the
   bases; extend it to the stem axis → stem junction. **Cut point** = on the segment from the junction toward the
   nearest leaflet pair, **6 cm from the stem axis** (the manifest's cut convention). Approach direction and wrist
   pitch from the existing analytic IK design.
5. **Healthy or not (D2):** a leaf is marked *not healthy* if at least 2 leaflets are detected and **more than half of its
   detected leaflets** have a disease class with conf ≥ 0.25 *(proposed default — decision Q1)*.
6. Leaves with only 1 detected leaflet: no cut point (reported as "not enough evidence"), the robot moves to the next.
7. Look-then-move: the estimate from the look pose (≈ 0.25–0.40 m) is refined at the pre-cut standoff before the 30 mm
   approach (existing plan); both are measured.

## 8. Scan strategy and timing
- One **look pose per height band and aisle side** (camera ≈ 0.3 m from the plant row, chosen with the analytic IK),
  detection + estimation there, all targets of the band stored; then the cut cycle per leaf; a re-look at the pre-cut
  standoff for the final correction. Detection runs on the laptop (D4): ≈ 0.4–0.6 s per image incl. transfer.
- The 4 s per-leaf budget keeps 0.5 s for the look; the band-level scan is reported as repositioning time
  (cut-cycle design, 2026-11-30).

## 9. Pass rules (APPROVED 2026-12-04 → `ros2_ws/sim_results/perception/RULES.md`, committed before any run)

Ground truth comes from the generator (true leaflet bases, true cut points, photo classes).

| ID | Check | Rule |
|---|---|---|
| P1 | Camera geometry | projection of known points (stem markers, cut points) ≤ 2 px from the camera_info + TF prediction; depth at a known plane within 1 mm |
| P2 | Stream | colour + depth ≥ 2 Hz, detections ≥ 1 Hz, image-to-detection latency ≤ 1.5 s, physics RTF ≥ 0.95 while streaming |
| P3 | Leaflet detection | recall ≥ 0.80 on visible diseased target leaflets (≥ 50 % visible, 0.10–0.50 m) at conf 0.25 |
| P4 | Leaflet-base keypoint | 3-D error vs true base: median ≤ 10 mm, 90th percentile ≤ 25 mm (reported per class) |
| P5 | Diseased-leaf decision | ≥ 10 of 12 target leaves marked *not healthy* (rule of section 7.5) |
| P6 | Healthy leaves | rate of healthy (background) leaves marked *not healthy*: **reported, not gated** (D1: model fixed) |
| P7 | Cut point | error vs the manifest cut point: from the look pose median ≤ 15 mm; after the pre-cut re-look ≤ 5 mm (the jaw capture region is computed from the MJCF before the runs and replaces 5 mm if smaller) |
| P8 | End to end | in the tomato aisle mission, ≥ 10 of 12 target leaves cut using **only** the camera-based cut points (no manifest cut point used by the robot) |
| P9 | Laptop safety | CPU ≤ 85 °C (thermal guard pauses), Mesa only (no NVIDIA), one simulation at a time |

Failures are reported, never hidden; changing a rule after a run needs a dated amendment that keeps the original verdict.

## 10. Phases
1. **Phase 1 (this note):** design + pass rules → STOP, student review.
2. **Phase 2:** photo library + processing + contact sheet; photo leaflets in `tomato_aisle.py`; manifest ground truth;
   MJCF camera; `d405_sim_camera`, `leaf_detector`, `petiole_estimator` nodes; unit tests (projection, depth, leaflet
   grouping, line fit, decision rule). STOP after unit tests.
3. **Phase 3:** runs (look poses per area; P1–P7), then the mission with camera-based targets (P8); generated
   SUMMARY.md → STOP, student review.

Implementer: background agent (Sonnet, high effort) on this branch; the main session reviews each phase.

## 11. Risks
- **Domain gap stays:** PlantVillage photos are single leaves under lab light; leaves inside a plant (occlusion, side
  view) may be detected less often. P3 measures it.
- **Disease labels** are unreliable (D1): healthy leaves will sometimes be marked; P6 reports how often.
- **Petiole extrapolation:** the cut point lies 5–6 cm beyond the first leaflet pair along a drooping rachis; the stem
  finding may fail behind leaves. P7 measures it; the pre-cut re-look is the safety net.
- **Render speed** with Mesa at 848 × 480 and many textured leaves; mitigation in section 5.2.
- **Python environments:** the nodes need rclpy (system Python 3.10) + mujoco + ultralytics → `~/venvs/yolo`
  (system site packages) gets `mujoco==4.0.1`; the system Python stays untouched.

## 12. Questions for the student (answered 2026-12-04: Q1 yes · Q2 OK as proposed · Q3 yes, include distractors)
- **Q1** Leaf decision rule (section 7.5): "more than half of its detected leaflets diseased, at least 2 leaflets" — OK?
- **Q2** Pass-rule thresholds of section 9 — OK as proposed, or stricter / looser?
- **Q3** Distractors: diseased-looking leaves **out of reach** in the background — include them (tests that the robot
  ignores what it cannot reach) or not?

Spike evidence: `spike/spike_v2_detections.png` (4 / 4 detected), script `spike/build_render.py` (Phase-0 only, not production code).

## 13. Amendment A1 (2026-12-04, after Phase 2, BEFORE any Phase-3 run) — approved by the student
Reason: Phase-2 review (crash root cause, smoke frame, render speed). Pass rules P1–P10 are unchanged.
1. **Licence:** photos used under **CC BY-SA 3.0** (attribution, share-alike), as declared by the dataset mirror; recorded in `SOURCES.md`.
2. **Rendering:** CPU rasteriser **llvmpipe only** (the AMD iGPU locked up under memory pressure and crashed the laptop; the NVIDIA GPU stays unused). The simulated D405 streams colour at **640 × 360** (same 87° × 58° field of view; the model resizes to 640 anyway); **depth is rendered only when the detector asks for it** (at a look pose). P1 is checked at 640 × 360.
3. **Look poses:** one **close side view per target leaf** (camera ≈ 0.15–0.25 m from the leaf, viewing the leaflets from the side, not end-on along the petiole), chosen by a search over arm poses with the base parked at the area's stop pose (base-stays-still rule); several candidate views per leaf, best by visible leaflet area. Replaces the single look per band at ≈ 0.3 m (section 8).
4. **Photo library:** the 4 photos with a doubtful leaflet base are removed (Early_blight_06, Early_blight_09, Late_blight_06, healthy_05) → 44 photos.
5. **Thermal / memory rules** (laptop crash 2026-12-04): start heavy steps at CPU ≤ 65 °C, poll every 2–3 s, stop ≥ 78 °C; ≥ 2.5 GB free RAM before starting the simulation + perception chain; torch 2 threads; one heavy job at a time.

## 14. Amendment A2 (2026-12-04, after Phase 3, BEFORE any new run) — approved by the student ("Use the NVIDIA GPU")
Reason: Phase 3 showed the CPU-only laptop cannot run physics + camera + detector (P2 not run, 78 °C). A step-by-step test
(controller, 2026-12-04 10:55) showed the RTX 3050 is stable: YOLO 57 ms/frame, MuJoCo colour+depth 8.8 ms at 640 × 360,
both together for 60 s at 25.6 + 14.5 FPS with CPU ≤ 67 °C, GPU ≤ 55 °C, 746 MB VRAM, no driver (Xid) errors.
1. **Perception rendering** (mirror camera, evaluation renders) uses **NVIDIA EGL** (`MUJOCO_GL=egl`,
   `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json`, `__GLX_VENDOR_LIBRARY_NAME=nvidia`,
   `LIBGL_ALWAYS_SOFTWARE=0`); llvmpipe stays available as a fallback option. The AMD iGPU is never used.
2. **YOLO** runs on **CUDA** (`device=0`), torch 2.14.1+cu130 in `~/venvs/yolo`.
3. Physics (mujoco_ros2_control) is unchanged (CPU). Camera stream 640 × 360; depth on request stays.
4. Safety: the controller's watchdog pauses heavy processes at CPU ≥ 80 °C or GPU ≥ 85 °C and kills them on any GPU driver fault (Xid) in the kernel log; ≥ 2.5 GB free RAM before starting the chain.
Pass rules P1–P10 unchanged.
