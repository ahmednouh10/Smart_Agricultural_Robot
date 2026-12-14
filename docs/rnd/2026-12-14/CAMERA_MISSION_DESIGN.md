# Camera-guided mission: the BT mission cuts the leaves `best.pt` finds (roadmap step 6, perception half) - design note, Phase 1

Date 2026-12-14. Student go: "I want the simulation to be mission guided using the model (best.pt) ... then begin".
Status: **DRAFT for the student's review. No code, no run yet.** Decisions D1-D5 (section 7) are needed before Phase 2.

## 1. Goal
The BT mission of Phase 3 (A5) cuts the 12 target leaves of the tomato aisle, but its cut targets come from the
`gt_perception_gateway` (GROUND TRUTH STAND-IN: aisle manifest + `/ground_truth` + `/leaf_states`). Replace it with a
**camera perception gateway** that answers the same perception services from the wrist D405 images, `best.pt` and depth
geometry, so that the robot cuts only what it sees. This is rule **B7** of the perception step ("≥ 10 of 12 target leaves cut
using only camera-based cut points"), the one perception rule that was never run.

## 2. What already exists (evidence, all generated)
| Piece | Where | Status |
|---|---|---|
| D405 mirror renderer (colour stream, depth on request, NVIDIA EGL) | `greenhouse_perception/d405_sim_camera.py` | used live (view only) in A5 runs |
| YOLO wrapper for `best.pt` (CUDA) | `greenhouse_perception/detector_core.py`, `leaf_detector.py` | measured 0.149 s per scan frame (A4) |
| Option B geometry: leaf candidates (Q4), stem / petiole cylinder fits, cut window 4-5 cm, B8 jaw-stem clearance | `greenhouse_perception/optionb_core.py` | offline A4: B1 12/12, B2 12/12, B3 6.1 mm, **B4 10/12 within 2.39 mm**, B8 0 violations (`sim_results/perception/SUMMARY.md`) |
| View search over lift x pitch x standoff x azimuth with full arm-vs-plant collision check, next-best view | `greenhouse_perception/viewsearch.py`, `tools/perception_eval/optionb_a4.py` | offline only |
| Perception service contracts the BT calls | `greenhouse_interfaces` `InspectWindow`, `NextTarget`, `GetLookPose`, `RefineCutPoint`, `Blacklist`, `RequeueBlacklisted`, topic `/perception/petiole_target` | served today by the ground-truth gateway |
| BT, arm commander, aligner, safety | `greenhouse_bt`, `greenhouse_arm_commander` | p3_valid3 VALID, 12/12 with ground-truth targets |

**Offline A4 time per leaf (median, `optionb_a4_estimates.json`):** render 0.057 s, YOLO 0.149 s, scan geometry fits
**5.33 s**, view search per planned view **8.71 s**, whole target **27.75 s** (max 79.9 s). The cost is our Python geometry, not
the model or the renderer.

## 3. Architecture (proposed)
One new node `cam_perception_gateway` (package `greenhouse_perception`) replaces `gt_perception_gateway` behind a launch switch
`perception:=gt|camera` (default `gt`, so every earlier result stays reproducible). Same service names and types: **no change to
the interfaces and none to the arm commander or the safety logic.**

| Service the BT calls | Ground-truth stand-in today | Camera gateway (proposed) |
|---|---|---|
| `InspectWindow(side, z_level)` | manifest leaves in the band | the side's fused leaf candidates (section 4) in this band, N-of-M consensus over K frames kept |
| `NextTarget` | nearest manifest leaf | nearest unblacklisted candidate; `coarse_cut` = stem/petiole fit, `classes` = YOLO classes |
| `GetLookPose(PRIMARY / BACKUP)` | fixed pull-back rule | best / second-best collision-free view of the A4 view search, computed BEFORE CutLeaf (section 5) |
| `RefineCutPoint(CLOSEUP / BACKUP)` | ground truth | one depth frame -> `refit_local` -> cut point 4-5 cm from the stem axis, B8 clearance; reasons PETIOLE_NOT_FOUND, LOW_CONFIDENCE, WINDOW_OR_B8_VIOLATION used as defined |
| `/perception/petiole_target` (aligner) | ground truth + 0.3 mm noise | petiole point from depth frames at the pre-cut pose (depth on request) |
| `RefineCutPoint(VERIFY_DETACHED)` | `/leaf_states` (truth) | depth at the cut point: petiole points gone -> detached |
| base pose | `/ground_truth` | **`/odom`** (wheel odometry; the base is parked, its stop error is what the real robot would have) |

**Guard against ground truth:** the camera gateway gets no manifest path and does not subscribe to `/ground_truth` or
`/leaf_states`; a unit test fails if it does (positive control). Ground truth is read only by the evaluator, after the run.

## 4. Scan: where the camera looks (decision D1)
Today the BT inspects a band from the band's safe pose; the camera was never aimed for that. A3 showed one look per stop sees most
leaves end-on (B1 8/12, B4 0/12). Options:
- **(a) ScanSide (recommended):** after `OrientArmToRow`, a new BT step moves the arm through a short list of scan views for the
  whole side (lift x pitch, from the row geometry only, ~4-6 views), the gateway fuses candidates, stems and petioles in the odom
  frame once, and the band loop then only reads them. One tree change (a new subtree before `MoveToLevel`, A5-CV2 chart edge
  needed, written as a dated amendment before any run).
- (b) No tree change: scan only from the band safe pose (expected weak: A3 single-look numbers).
- (c) A3 multi-stop (2-3 parking positions per area): best offline coverage, but changes the station loop (more drives, more
  stops); keep as fallback if (a) misses B1/B2.

## 5. Time (decision D2: the 15 s CutLeaf timeout)
With ground-truth targets CutLeaf already takes median 13.6 s, max 14.9 s (p3_valid3). Real perception adds the close-up refit
and, if done inside CutLeaf, the view search. Proposal: **all heavy work outside CutLeaf**: candidates, stem/petiole fits and the
view search for every leaf of the side run once during ScanSide; inside CutLeaf only one-frame refits (target <= 1.0 s each,
to be met by cropping the cloud to the coarse cut point and reusing the scan fit as the RANSAC seed: Phase 2 measures it).
Even so, 15 s will probably be exceeded for some leaves. Choices: (i) keep 15 s and report misses by name (A5-T), (ii) a dated
amendment raising the camera-mode CutLeaf timeout (e.g. 20 s), (iii) first validate the pending speed-ups A + B (~1.6 s, already
coded, CANDIDATE).

## 6. Rendering and real time
The renderer and YOLO run in their own processes on the NVIDIA GPU (laptop rule). With the MuJoCo viewer on screen RTF fell to
0.64 (demo_rec1), so camera runs are headless and the colour stream is rendered **on request only** (scan views, close-ups,
pre-cut frames), not continuously. Validity gate unchanged: RTF >= 0.9 per run, else repeat.

## 7. Decisions for the student
- **D1** scan strategy: (a) ScanSide [recommended], (b) band safe pose only, (c) multi-stop?
- **D2** time: (i) keep 15 s, (ii) raise for camera mode, (iii) validate speed-ups A+B first [recommended: (iii) then decide (i)/(ii) on numbers]?
- **D3** base pose from `/odom` instead of `/ground_truth` in this step [recommended yes]; stopping on filtered odometry (EKF) stays for later?
- **D4** pass rules section 8 as drafted?
- **D5** Phase 3 items not yet done (OctoMap P3-b, Servo c3, same-band scene) wait until this step's Phase 3, or run them first?

## 8. Pass rules (DRAFT, to be committed to `ros2_ws/sim_results/a5_camera/RULES.md` after approval, before any run)
| ID | Check | Rule | Label |
|---|---|---|---|
| K1 | No ground truth in the loop | the gateway process holds no manifest and no `/ground_truth`, `/leaf_states` subscription (unit test with positive control) | by construction |
| K2 | Leaf selection | >= 10 of 12 target leaves become cut targets; distractors 0 | [REC] B1, B5 |
| K3 | Coarse cut point | median error <= 15 mm (scored after the run) | [REC] B3 |
| K4 | Refined cut point | >= 10 of 12 within the jaw capture region 2.39 mm of the capsule axis | [REC] B4 / A-B4 |
| K5 | End to end | >= 10 of 12 target leaves cut, 0 collateral, 0 cut points closer than 26 mm to the stem | [REC] B7, B8, A5-P3 c1 |
| K6 | Mission integrity | a2, a3 and A5-CV2 chart conformance of A5-P3 unchanged (amended for ScanSide if D1 = a) | [REC] A5-P3 |
| K7 | Time | per leaf: perception time and CutLeaf window reported; gate per D2 | per D2 |
| K8 | Validity | RTF >= 0.9, no thermal stop, no process died; stand-ins left (sim_hw_status) labelled | [REC] A5-P3 |
Expected weak points (stated now): K4 in simulation is an upper bound (ideal depth, cylinder petioles); K7 likely over 15 s for
some leaves; K2 for left-side leaves (A4 found no good left views in its quick search before the full view search).

## 9. Phases
- **Phase 2** (after D1-D5): the gateway + one-frame refit speed-up + ScanSide node (if D1 = a) + unit tests (incl. K1 positive
  control) + an offline replay test on recorded frames. Branch `step6-camera-mission`.
- **Phase 3**: rules committed, then live headless runs, generated SUMMARY, then a side-by-side video of a camera-guided run.
