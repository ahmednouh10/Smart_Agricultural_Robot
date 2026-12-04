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

## 15. Option B — "model decides WHICH leaf, depth geometry decides WHERE" (APPROVED by the student 2026-12-04: Q4 yes, Q5 yes, Q6 yes)
Reason: Phase 3 showed the fixed model gives mostly whole-leaf boxes in the plant view (P3 8/83, P5 3/12, P7 2/12): the
leaflet keypoints are too few to trace the rachis, and the shear's capture region is only 2.39 mm (A-P7). The student chose
option B (2026-12-04). The model is kept as it is (D1); only the way its output is used changes.

### 15.1 Pipeline (per parked area, per aisle side)
1. **Scan (which leaf):** at each look pose (close side views, A1), run `best.pt` (CUDA). Every detection whose class is a
   disease (not Healthy, conf ≥ 0.25) is lifted to 3-D with the depth inside its box (robust median of the leaf pixels).
   Detections are grouped into **leaf candidates** by 3-D proximity (boxes of one compound leaf overlap / lie within 6 cm).
2. **Leaf decision (replaces Q1 for option B):** a leaf candidate is *not healthy* if **at least one detection** covers it
   and the **score-weighted majority** of the detections covering it are disease classes *(proposed — decision Q4)*.
   Rationale: with whole-leaf boxes there is usually only 1 detection per leaf, so "≥ 2 leaflets" (Q1) cannot be met.
3. **Main stem:** in the depth point cloud around the candidate, RANSAC for a near-vertical cylinder (ø 8–13 mm, the stem
   runs along the support string); the nearest stem to the leaf candidate's centre is its plant.
4. **Petiole:** the points between the stem surface and the leaf candidate; RANSAC for a thin cylinder (ø 3–7 mm) whose
   axis starts on the stem and points toward the leaf candidate → petiole axis. Coarse cut point = 6 cm from the stem
   axis along it (the manifest convention); reachability check with the analytic IK (P10 unchanged).
5. **Close-up (where, precisely):** move the camera to a **petiole close-up** (camera ≈ 0.10–0.15 m from the coarse cut
   point, looking roughly perpendicular to the petiole axis, base parked), render/capture colour + depth, re-fit stem and
   petiole with the dense close-range depth → **refined cut point** and petiole direction.
6. **Pre-cut re-look (final correction):** at the pre-cut standoff, one more depth look at the petiole; correct the cut pose
   with the analytic IK (look-then-move), then the 30 mm straight approach and the cut (existing cycle).
The model's keypoints are no longer needed for the cut point; they are still logged.

### 15.2 What the robot uses / does not use
Uses: stop pose, arm kinematics, colour + depth images, the model's boxes/classes. Does NOT use: manifest cut points,
true leaflet bases or any ground truth (used only to score). Look and close-up views are planned from the coarse estimates,
not from ground truth (the ground-truth-ranked "best views" of Phase 3 are not used in option B).

### 15.3 Pass rules for option B (APPROVED 2026-12-04 → RULES.md amendment A-B, committed before any option-B run)
| ID | Check | Rule |
|---|---|---|
| B1 | Leaf selection | ≥ 10 of 12 target leaves selected as *not healthy* (rule 15.1-2) |
| B2 | Petiole found | petiole axis found for ≥ 10 of the selected targets; axis angle error ≤ 10° vs manifest `petiole_dir_world` |
| B3 | Coarse cut point (scan) | median error ≤ 15 mm vs `cut_point_world` (same limit as P7 look pose) |
| B4 | Refined cut point (close-up + pre-cut re-look) | ≥ 10 of 12 targets within the jaw capture region 2.39 mm (A-P7); median reported |
| B5 | Healthy / distractors | healthy leaves selected: reported (as P6); distractors: 0 cut targets (P10) |
| B6 | Time | scan + close-up + re-look per leaf reported against the cut-cycle budget (look 0.5 s); not gated |
| B7 | End to end | P8 with option B: ≥ 10 of 12 target leaves cut using only camera-based cut points (needs the mission runner to read `/cut_targets`) |
P1, P2, P9, P10 stay as they are. P3–P5 and P7 (leaflet-keypoint method) keep their Phase-3 FAIL verdicts as history.

### 15.4 Risks
- In simulation the petiole is a clean cylinder and depth is ideal: B4 is an upper bound; a real D405 has depth noise
  (≈ 0.1–0.5 mm at 10–15 cm) and real petioles bend and hide behind leaflets → bench check later.
- Leaves of neighbouring plants overlapping: grouping by 3-D proximity may merge leaves; the stem/petiole fit decides.
- The whole-leaf box may include healthy leaflets / neighbours: Q4 decides how strict the selection is.

### 15.5 Decisions for the student
- **Q4** leaf decision for option B: "≥ 1 detection and score-weighted majority disease" — OK?
- **Q5** pass rules B1–B7 as proposed — OK?
- **Q6** P8/B7 needs the mission runner to take the camera's `/cut_targets` (a change to `tools/mujoco_mission/mission.py`) — OK to implement it in this step?

## 16. Amendment A3 (2026-12-04, after option-B results, BEFORE any new run) — approved by the student
Decision: **more parking positions per area** (no second camera; the CAD-only rule stays). Option B showed the wrist camera
sees most leaves end-on from one stop pose (B1 8/12, B2 5/12, B4 0/12).
1. Each work area gets **2–3 stop poses along the aisle** (e.g. the current stop pose and ± 0.15–0.25 m along x, same y and
   yaw), chosen before the runs from the arm's reach and the aisle clearance only (no ground truth). The base stays still
   while the arm scans/cuts at a stop (base-stays-still rule: choosing parking positions per area is allowed).
2. At each stop pose the scan (section 15.1) runs; leaf candidates, stem and petiole estimates from all stops of an area are
   **fused in the odom/world frame** using the stop poses the robot knows (in simulation from its odometry/stop pose; the
   evaluation never feeds ground truth to the estimator). The close-up and the cut are done from the stop pose that gives
   the best feasible close-up for each leaf.
3. Rules B1–B7 unchanged; the single-stop option-B verdicts stay visible as history. Time per area (extra drives + scans)
   is reported (B6).

## 17. Amendment A4 (2026-12-04, after the A3 results and the controller's height/tilt feasibility study, BEFORE any new run) — approved by the student ("include all of them and go ahead")
Evidence: from the ORIGINAL single stop, letting the camera look straight down from ≈ 0.12 m above the cut point gives near
side-on petiole views (79–90°) with 1,278–1,491 petiole pixels near the cut for 5 of the 6 right-side targets (0–494 px before,
incl. 2 that were completely hidden); left-side targets: no valid pose in that quick search (to be searched properly).
The base-stays-still rule still applies at each stop; the A3 multi-stop scheme stays available.
1. **View search over height and tilt:** candidate views over lift height × wrist pitch (full range −90…+90°, looking up,
   level and straight down) × standoff (0.10–0.25 m) × azimuth, both aisle sides, with a FULL collision check of the arm
   against all plant geometry (not only the target stem) and the stem clearance; candidates planned from the robot's own
   coarse estimate (no ground truth).
2. **Next-best view (active perception):** look → estimate stem/petiole → choose the next candidate view that maximises the
   expected visible petiole near the coarse cut point → repeat until confident (petiole-fit inliers, length visible, two
   consistent views) or a view budget is spent (default 4 views per leaf); time per leaf reported.
3. **Cut point:** the clearest visible point of the petiole **3–5 cm from the main-stem axis**, subject to a **jaw–stem
   clearance check** (minimum distance between the open jaws and the main stem, computed from the shear geometry in the MJCF
   and written into the rules before the runs).
4. **Visual servoing on the final approach:** during the last 30 mm the camera watches the petiole and the jaws; the cut
   pose is corrected with the analytic IK at every new depth frame until the petiole is between the jaws, then the shear closes.
5. **Simulator fix:** the drawn petiole (visual rachis mesh) from the stem to the first leaflet pair follows the physical
   petiole capsule axis, so what the camera sees there is what the shear cuts (measured gap today: 3.6–4.8 mm at 6 cm).
   Physics, manifest and target design unchanged; the old visual stays reproducible with a flag.
6. **Orchestration:** a perception mission node (scan → next-best view → close-up → visual-servo approach → cut) driving the
   arm through the existing controllers, so the end-to-end rule B7 can be run.
Rules B1–B7 unchanged except the B4 scoring reference (RULES amendment A-B4); all earlier verdicts stay visible as history.

**Note (2026-12-04, student decision):** cut window 4-5 cm from the stem axis (not 3-5 cm), because the physical capsule starts 3.8 cm from the stem; approved by the student 2026-12-04.
