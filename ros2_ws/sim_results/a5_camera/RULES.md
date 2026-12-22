# Camera-guided mission (roadmap step 6, perception half): pass rules

Written 2026-12-14, BEFORE any code or run of this campaign. Design: `docs/rnd/2026-12-14/CAMERA_MISSION_DESIGN.md`.
Student decisions 2026-12-14: **D1 (a)** ScanSide (scan the whole side once after OrientArmToRow); **D2** "bypass the cutting time now,
don't turn failure for time limit, just let the robot take as much time as it wants to perform the action successfully and report
the time it takes for each target to be improved later"; **D3** base pose from `/odom`, not `/ground_truth`; **D4** rules K1-K8
approved; **D5** the open A5 Phase 3 items (OctoMap P3-b, Servo c3, same-band scene) come after this step.
Later changes are dated amendments at the end; original verdicts stay visible.

## Platform
A5 stack of Phase 3 (`a5_sim.launch.py`), headless, every safety guard active (`safety_bypass=false`, `align_verify=true`), aligner
oneshot, OctoMap off, `perception:=camera` (the new camera perception gateway instead of `gt_perception_gateway`). Approved gains,
joint limits and tolerances unchanged. Remaining stand-in, labelled in every result: `sim_hw_status` (no ESP32 in Track A).
The D405 renderer (`d405_sim_camera`) is the camera model; it is the only process of the loop that reads the simulator state (as a
real camera sees the real scene).

## Time (D2)
*Changed on 2026-12-22 by amendment 5: K7 is a rule now. That no time limit ends a cut in camera mode stays.*

In camera mode the CutLeaf `Timeout` does not end a cut: `cut_timeout_ms` is set to 600000 (10 min, a hang guard only, not a time
rule). Per-goal motion timeouts of the arm commander, the aligner and the service timeouts are safety / hang guards and are
unchanged. **No time gate in this campaign**: every leaf's times are reported (scan time per side, CutLeaf window, perception
time inside it, A5-T1 T_leaf/T_cam/T_motor) for later improvement. A5-T stays the rule of record for the ground-truth campaign.

## Rules
| ID | Check | Rule | Label |
|---|---|---|---|
| K1 | No ground truth in the loop | the camera gateway gets no manifest path and has no `/ground_truth` or `/leaf_states` subscription; a unit test fails when it does (positive control: a gateway built with a manifest path is flagged) | by construction |
| K2 | Leaf selection | >= 10 of 12 target leaves become cut targets (`NextTarget` returns them, matched after the run to the manifest within 5 cm); 0 cut targets on distractor leaves | [REC] B1, B5 |
| K3 | Coarse cut point | median error of the scan cut points <= 15 mm vs `cut_point_world` (matched targets) | [REC] B3 |
| K4 | Refined cut point | >= 10 of 12 refined cut points within 2.39 mm of the physical petiole capsule axis (A-B4 reference) | [REC] B4 |
| K5 | End to end | >= 10 of 12 target leaves cut; 0 collateral cuts; 0 cut points closer than 26 mm (horizontal) to the true stem axis | [REC] B7, B8, A5-P3 c1 |
| K6 | Mission integrity | A5-P3 a2 (no SafeStop, row finished), a3 (arm ownership, Servo paused) and A5-CV2 chart conformance; ScanSide nodes are transparent to the chart (no chart state) | [REC] A5-P3 |
| K7 | Time | reported only (D2): per side scan time; per leaf CutLeaf window, perception time in it, A5-T1 times | reported |
| K8 | Validity | RTF >= 0.9 over the run, no thermal stop (105 C mean), no process died; else the run is INVALID and repeated | [REC] A5-P3 |

Scoring against ground truth (K2-K5) is done only by the evaluator after the run, never by a process of the loop.
**Expected weak points (stated now, not rule changes):** K4 in simulation is an upper bound (ideal depth, cylinder petioles);
K2 on the left side (A4 found no good left views in its quick search); view planning without ground-truth plant geometry (the
offline A4 view search also used the true plant geometry for collision checks; the live gateway may use only the depth-built
occupancy) may find fewer close-up views than A4; RTF with the renderer and YOLO running.

## Amendments
**Amendment 1, 2026-12-16 (before any graded run; no K rule changed).**
1. *Fit.* Offline study of the close-ups of `cam_smoke3`: both refinements reported as successful were wrong (3.2 and 6.5 mm from the true petiole axis, direction 37-39 degrees off),
   because the fit took the line with the most points, often a leaf blade. Fitted from the right start, the same clouds give the petiole within 0.9-1.3 mm and 1 degree.
   New: `greenhouse_perception/petiole_finder.py` (thin, isolated, straight, starts at the stem). Its limits come from simulated depth: CANDIDATE for the real D405.
2. *Target stream.* The gateway repeated the old cut point as a fresh measurement when the fit of a frame failed. The alignment check could then pass without evidence. Now such a frame is not published.
3. *Alignment time.* In camera mode the alignment timeout is 15 s instead of 3 s, as a hang guard (D2: no time limit fails a cut). The accuracy check stays 1.2 mm on 4 frames in a row.
   The ground-truth mode keeps 3 s. Decided by the implementer under the student's instruction of 2026-12-16 ("just do what you recommend ... and report back"); open to the student's correction.
4. *Development and test data.* Offline, areas 1 and 2 are for development, area 3 is held out and scored once per version of the fit.
5. *Waiting times of the tree in camera mode*, same reason as 3: one scan view 60 s (was 10 s), one close-up fit 30 s (was 3 s). Both are hang guards.

**Log, diagnostic live runs (not graded; no rule changed).**
- `cam_smoke4` INVALID (launch bug), `cam_smoke5` INVALID (started without the simulated operator).
- `cam_smoke6` (2026-12-16; other calculations ran on the laptop at the same time): first camera-guided cut, 1 of 12 (a2_L2; tool point 1.77 mm from the petiole axis, 55.6 mm from the stem).
  Found: (a) cut line refused, 1.14 and 1.01 mm against the 1.0 mm line rule: now retried slower, same rule, same damping (`m3d_cal.dls_line_checked`);
  (b) leaves given up after one lost image: now a new pair is requested; (c) scan views took up to 40 s: the fits now run in their own process.
- `cam_smoke7` (2026-12-16, nothing else running): 2 of 12 cut (a1_L2, a1_L1: tool point 0.58 and 0.74 mm from the petiole axis). Found: (a) leaf ids
  restarted at every stop, so a leaf cut at stop 1 hid the leaf with the same id at stops 2 and 3; (b) a leaf first seen after its height band was
  passed was never offered; (c) on the right side MoveIt refused the one kept view of the target plant (camera bracket against the lift) and no
  other pose was tried, so the camera only saw healthy neighbours. Fixed: ids carry the stop number, late leaves are offered, the next best pose is used.
- `cam_smoke8` (2026-12-16): 9 of 12 cut, 0 collateral, row finished, no safe stop, 18 min. Missed a2_R1, a2_R2, a3_R1: best.pt did not mark them from the
  camera pose used. Offline on areas 1 and 2 it does mark them from a steeper, closer pose.

- `cam_smoke9` (2026-12-16): 8 of 8 cut at stops 1 and 2 (also a2_R1 and a2_R2, missed before), then a safe stop at stop 3. Found: (a) after a leaf was given up the camera
  node went on measuring it in overlapping loops, until a request got no answer for 5 s; the mission then stopped safely, as designed; (b) its cut had failed because the
  alignment check got only 2 of the 4 measurements in a row: image pairs were lost. Measured on an idle stack (`cam_probe1`, 120 requests): 12 lost colour images, 7 depth
  images stamped about 2 ms before the request. Fixed: reliable delivery, a new request for an early frame, one measuring loop at a time, none for a given-up leaf.
  After the fix (`cam_probe2`): 0 lost, 2 early (asked again). No accuracy limit changed.

- `cam_smoke10` (2026-12-16, diagnostic, report in `cam_smoke10/`): 11 of 12 cut, missed a3_R1; K2-K6 pass, valid. Found: at the lowest bands the steep view is the normal view; the
  second request gave an empty trajectory, the controller refused it, and the rest of that band was not scanned (3 scan moves failed, one of them a MoveGroup -17, cause not
  known). Fixed: a repeated view is dropped, "already there" is a success, and a failed scan move skips only its own view.

**Amendment 2, 2026-12-16 (before any graded run; no limit changed; decided by the implementer, open to the student's correction).**
1. *Frame of K2-K4.* The gateway's points are in `/odom`, which was 5, 12 and 19 mm away from the true position at stops 1, 2 and 3 of `cam_smoke8`. Compared directly with true
   positions, K4 measured this drift (5-18 mm) and not the fit. From now on the point relative to the robot (`cut_bl`) is logged and placed with the robot's TRUE pose. The cut is not
   affected by the drift: camera and arm work relative to the parked robot. **This was noticed after seeing the numbers of a diagnostic run**; the limits stay as written on 2026-12-14.
2. *Second, steep view* (40 degrees down, 30 cm) of each plant the arm can cut at, and every height band is scanned (before: every second one). Chosen on areas 1 and 2 only.
3. *Slower retry of a refused cut line* (0.7, 0.5, 0.35 of the speed): same 1.0 mm line rule, same damping.
4. *A lost image pair* is requested again, up to 4 times. *Late leaves*, first seen after their band was passed, are offered for cutting.
5. *Grading* is done by `tools/a5_sim/camera_report.py`; K6 and K8 use the checks of `p3_report.py` unchanged.

**Amendment 3, 2026-12-16, written BEFORE the graded runs.**
1. Graded runs: `cam_g1`, `cam_g2`, `cam_g3`, one after the other, same code (the commit that adds this amendment), nothing else running on the laptop.
2. Every VALID run counts, also a bad one. Only a run that is INVALID under K8 is repeated (as `cam_g<n>b`), and it stays listed.
3. The campaign passes when K2-K6 pass in all three runs. K7 is reported.
4. A safe stop ends a run (no operator is there to reset it) and is a K6 fail.
5. Limits of the evidence: one greenhouse scene, one lighting, ideal simulated depth. The steep view was chosen on stops 1 and 2; `cam_smoke7`-`cam_smoke10` also showed stop 3, so
   stop 3 is no longer fully unseen. Three runs show repeatability in this scene, not performance in other scenes (step 8) or on the robot (step 10).

**Log of the graded campaign.**
- `cam_g1` (2026-12-16): NOT COMPLETE. Stopped at 1100 s because the student asked for a pause, not because of its results; it is neither a pass nor a fail and must be listed in the
  campaign report. State when stopped: 5 leaves cut (a1_L2, a1_L1, a1_R2, a1_R1, a2_L2), no safe stop. The first attempt on a2_L1 had failed: the alignment check got 2 of 4
  measurements in a row within 15 s (aligner error 0.144 mm). Its retry had not come yet. So the image-pair fix of `cam_smoke9` did not fully remove this failure; cause not known.
- `cam_g2`, `cam_g3`: not started.
- `cam_diag1` (2026-12-16, DIAGNOSTIC, declared before the run): the code of `cam_g1` plus logging of every alignment measurement, to find why the check sometimes gets 2 of 4.
  Offline replay of three failed windows: the fit accepts every image, and the arm was still. Not graded, whatever it shows.
- `cam_diag1`: ended after about 2 minutes, before the first leaf, because the terminal session closed; no data on the question. Repeated as `cam_diag2` (same purpose, same code,
  DIAGNOSTIC).
- `cam_diag2` (2026-12-16, DIAGNOSTIC): row finished in about 34 min, no safe stop, 12 of 12 leaves cut, two of them on a second attempt. (1) a3_R2: the alignment check timed out, reason
  below. (2) a3_R1: the arm controller aborted the move to pre-cut (goal time tolerance exceeded by 2 s); cause not looked at yet.

**Cause of the alignment time-outs.** The fit of the stalk has to match a cylinder within 0.35 mm. For some leaves the residual is right at that limit (0.342-0.357 mm in the replay of a3_R2).
The arm stands still, so every image is nearly the same and all are refused: 37 in a row. The limit is right: in 915 replayed images a larger residual went with a larger true error (median
0.26 mm at 0.25-0.30, 0.43 mm at 0.30-0.35, 0.77 mm at 0.35-0.40). So the limit stays and the fit was replaced (`stalk_tracker.refit_known`): one robust cylinder over all points, thickness
held within 0.3 mm (radius) of the close-up, refusal when more than 20% of the points around the stalk are not explained. With the robot's own functions on 960 images: 957 accepted, true
error median 0.09 mm, largest 0.39 mm. With a synthetic leaflet touching the stalk (160 images each): light 99% accepted, largest error 0.66 mm (old: 39%, 1.39 mm); heavy 8% accepted,
largest 0.97 mm. An unguarded version of the new fit was rejected because it accepted up to 42% wrong positions (> 1.2 mm) there. Open: with 0.5 mm depth noise and 30% missing points the
old fit accepted 3% of the images and the unguarded new one 6%; the guarded one was not tested there. This matters for the real camera.

**Amendment 4, 2026-12-16, written BEFORE the graded runs.** The code changed, so the campaign of amendment 3 starts again: `cam_r1`, `cam_r2`, `cam_r3`, same code (the commit that adds this
amendment). Points 2-5 of amendment 3 apply unchanged. `cam_g1` stays listed as not complete; it does not count for or against.

**Result of the campaign (2026-12-16).** `cam_r1`, `cam_r2`, `cam_r3` are all valid and pass K2-K6: the campaign PASSES (table: `CAMPAIGN.md`). a3_R1 was missed in all three: in the six steep
views of bands 3 and 2 that were checked, best.pt gave no box on that leaf, also with the confidence threshold lowered from 0.25 to 0.03. In `cam_r3` two leaves of stop 1 failed their first
attempt with "petiole not found in the close-up" and were cut later. The straight-cylinder method is the BASELINE from now on: the student asked for another approach on 2026-12-16, because real
stalks are bent, not round and often hidden.

**Amendment 5, 2026-12-22 (student: "forget about the 15s limit I've set before for cutting a leaf", then "write the new rules accordingly"): K7 becomes a rule.**
Written after all missions so far (up to `real_c17`) and before the next one. It replaces "No time gate in this campaign" (section Time) and "reported only" in K7.

| ID | Check | Rule | Label |
|---|---|---|---|
| K7 | Time per cut leaf | median at most **30 s** and no leaf over **60 s** | [P] approved by the student 2026-12-22 |

1. **What is timed:** one `CutLeaf` attempt, from the start of the move to the close look until the look after the cut is done and the arm is back at its safe pose. Scanning, going to the next leaf and driving are not in it.
2. **Which attempts count:** every attempt in which a sick leaf really came off, also when the robot did not notice it. In simulation the simulator says so, on the real robot a person does. Counting only the
   cuts the robot confirmed would leave out the slowest ones (`CUT_TIMES.md`, column "Not noticed").
3. **Reported next to it, without a limit:** attempts without a cut and the time lost in them, all attempts together per cut leaf, the time from one cut to the next, scan times. An earlier failed attempt on the same leaf
   shows up there and not in the 30 s / 60 s, so K7 must never be quoted without these numbers.
4. **Wrong cuts stay in K5.** A fast wrong cut is worse than a slow right one; K7 does not make up for a failed K5.
5. **Verdict:** PASS, FAIL, or NOT EVALUATED when no sick leaf was cut or a cut lies outside every attempt. From the next mission on K7 counts like K2 to K6; a campaign passes when K2 to K7 pass. Verdicts of earlier missions do not change.
6. **It grades, it does not stop the robot.** In camera mode `cut_timeout_ms` stays 600000 (hang guard, D2): stopping at 60 s would turn slow right cuts into missed leaves. Without the camera (ground-truth cut points) the tree's limit goes from 15 s to 60 s.
7. **Unchanged:** the 4 s limit on the motor-only part (`sim_results/a5/RULES.md`), all accuracy limits, all safety limits.

*Basis:* published times of comparable robots, abstracts and reports only, not measured by us: [review of 50 harvesting robot projects](https://edepot.wur.nl/327202) 33 s on average;
[sweet pepper](https://cordis.europa.eu/project/id/644313/reporting) 24 s per fruit; [tomato trusses](https://arxiv.org/abs/2405.06959) 32.46 s; [cherry tree pruning](https://arxiv.org/abs/2206.07201) 35.1 s per cut;
[cucumber de-leafing robot, 2006](https://research.wur.nl/en/publications/an-autonomous-robot-for-de-leafing-cumcumber-plants-grown-in-a-hi/) 140 s per two leaves. They do not all time the same steps, so they give the size of the number, not an exact limit.
*Limits of this rule, said now:* it was chosen with our earlier times known (`CUT_TIMES.md`, generated by `tools/a5_sim/camera_report.py --table`), so those missions do not test it.
*Expected weak point:* the clean scene should pass; the realistic scene is expected to FAIL, no mission there met the limits so far.
