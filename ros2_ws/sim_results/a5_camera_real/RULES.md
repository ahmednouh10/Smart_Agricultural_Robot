# Realistic greenhouse scene: pass rules

**Written 2026-12-16, before the scene was generated or any run was made.** Simulation only. Source of the request: student, 2026-12-16 ("making it more realistic and cluttered").

**What is tested:** whether the new scene (`scene:=real`) is a valid, harder test for the camera-guided cutting, and how the present method (straight cylinder fit, the baseline) does in it.
**What is NOT changed:** the clean scene, the robot, the gains, the joint limits, the cutter plugin, the safety rules.

## Scene rules

| Rule | What | Pass | Label |
|---|---|---|---|
| S1 | The clean scene is untouched | the generated model and manifest of the default scene are byte-identical before and after this work | independent |
| S2 | Reproducible and different | the same seed gives the same model; another seed gives another one | independent |
| S3 | Possible for the arm | all 12 sick leaves pass the same reach and stop-error check as in the clean scene | by construction |
| S4 | Physically cuttable | 12 of 12 leaves are cut with the true positions (`cut_test.py` controls N0, N1, N2, P) | independent |
| S5 | Stalks are really bent | median bend between joint and 10 cm out is at least 13.7 degrees. That is the median angle between the first labelled piece (stem to stalk edge) and the next one on 1480 real stalks (Tomato Greenhouse Dataset); it is a 2D and rough stand-in, because the labels do not follow the whole stalk | [P] |
| S6 | Stalks are partly hidden | reported: share of the 2 to 6 cm part of each target stalk that the best look pose sees | reported |
| S7 | Depth noise does what the model says | the measured noise on a flat wall is within 20 % of the model at 0.15, 0.25 and 0.40 m, and zero with the noise switched off | independent |
| S8 | Real time | real-time factor at least 0.95 in the complete mission | [REC] V4 |

## Baseline run in this scene
Rules K1 to K8 of `sim_results/a5_camera/RULES.md` with one change: K4 is the distance to the true CURVED centre line of the stalk (there is no straight axis any more).
The student's wish is an acceptable share of cut leaves; 80 % is proposed and NOT confirmed. The baseline has no pass rule: it is the number the new method has to beat.

## Assumed values (no measurement behind them)
- Depth noise: standard stereo model, sigma = z^2 * d / (f * B), baseline B = 18 mm, disparity noise d = 0.08 pixel. Holes and smeared edges as in passive stereo. To be replaced by recordings of the real D405.
- Shape ranges (bend, thickness, leaf density, hidden share) and the lighting.

## Expected weak points (stated now)
- Leaves are only drawn: the arm moves through background leaves and stalks without touching them. A real arm pushes them.
- The touchable part of a stalk is a short straight piece fitted to the bent stalk at the cut. Largest allowed gap between the two: 1 mm.
- The baseline is expected to do much worse than in the clean scene.
- Leaf pictures come from PlantVillage (single leaves on grey paper), and best.pt was trained on similar pictures.
- Camera scale: one constant depth error per seed, standard deviation 0.5 % (at 20 cm: 1 mm). Added on 2026-12-16 before any result.

## Amendment 1 (2026-12-16, before any result): soft, touchable leaves within the arm's reach
Student, 2026-12-16: "we can make only the leaves that the arm can reach soft and touchabele". Switch: `real: soft: enabled` in tomato_aisle_real.yaml.

**What is built:** every leaf with any part inside the space the arm can sweep from a stop pose gets two spring hinges (at the stem and at 45 % of its length) and simple contact shapes
(a thin ellipsoid per large leaflet, capsules along the stalk). They touch the robot only, not each other. The sick leaves keep their bodies and weld; their leaflets and outer stalk now touch the robot too.
**Stiffness:** bending stiffness of a round, tapering beam, E * pi * r^4 / 4. E = 100 MPa is ASSUMED: no measured value for tomato leaf stalks was found. Sensitivity: E / 2 and E * 2.
Also ASSUMED: damping ratio 0.25, 0.04 g leaf per cm^2 (as for the sick leaves), friction 0.5. The drawn shape is the resting shape (weight is balanced in it).

| Rule | What | Pass | Label |
|---|---|---|---|
| L1 | Nothing else changed | clean scene byte-identical; with `soft` switched off the realistic scene is byte-identical to commit 7c34020 | independent |
| L2 | Bends like a stalk | force of 0.02 N sideways at 90 % of the stalk length: displacement within 25 % of the beam formula, median over all soft leaves. The two springs are sized to match the beam at this point, so this checks the implementation, not the choice of E | by construction |
| L3 | Rests and springs back | untouched leaves move less than 1 mm in 5 s; after a push of 3 cm and release the leaf is within 2 mm of its place after 5 s | independent |
| L4 | The arm really touches them | the arm swept through leaves: contacts > 0 and leaves move more than 1 cm; the same sweep with `soft` off: 0 contacts with leaves (control) | independent |
| L5 | Still cuttable | `cut_test.py` 12 of 12 with seeds 1 and 2; with E / 2 and E * 2 at seed 1 | independent |
| L6 | The camera sees what the physics does | a pushed leaf is drawn within 1 mm of its place in the physics | independent |
| L7 | Real time | S8: at least 0.95 in the complete mission | [REC] V4 |

Reported without a pass rule: force of the leaves on the arm, number of leaves bent more than 45 degrees (a real one might break), leaves pushed out of the camera's view.
**Still not touchable, stated now:** main stems, fruit, twine, stubs and side shoots. A run in which the arm passes through a main stem would look fine in the physics; the arm's distance to the stems is therefore reported separately.

## Amendment 2 (2026-12-16, AFTER results): model of the soft leaves corrected, rules unchanged
First version (results kept in `v1/`): **L5 FAIL**: 11 of 12 at seed 1, 12 of 12 at seed 2, 12 of 12 at E / 2, **7 of 12 at E * 2**. The arm was held back up to 45 mm before the cut. L3 first FAILED with 3.0 mm
(sleep limit froze slow leaves); the next result, 1.2 mm, was measured with the sleep function switched off by mistake and does not count.
Found by listing the contact forces at the blocked pose (`leaf_a1_L2` on `wrist_link` 2.9 N, shoulder at its torque limit):
1. The stalk of a sick leaf held with 300 N/m (value of the clean scene), several times the value of the beam used for all other leaves. Now: the same beam, at the cut point; along the stalk 300 N/m stays.
   The weight of the leaf is balanced by the spring's rest position, so the stalk stays where the manifest says. The clean scene keeps its 300 N/m.
2. Leaflets were rigid plates. A leaf blade (about 0.3 mm thick, 5 cm long) folds at far below 1 N/m. Now: very soft contact, the plate sinks into the arm instead of carrying force. Stalks keep the normal contact.
3. Sleep limit 1e-6 instead of 1e-4, now really switched on.
New reported value: largest force of a single leaflet contact (expected below 0.1 N). If L5 still fails, that is a finding about the arm, not a reason for a softer leaf.

## Log
- 2026-12-16, after amendment 2: L1 L2 L3 L4 L6 PASS (`soft_leaf_seed1.json`). L5: 12 of 12 at seeds 1 and 2 and at E / 2; **11 of 12 at E * 2 = FAIL, kept as a finding**: several stiff leaves together hold the wrist back
  (a1_L1, 24 mm short). The shoulder motor's limit (1.48 N m) is about 3.5 N at the wrist. Not cured by softer leaves.
- Leaflet contacts still reach 0.9 N when a plate is 4 cm deep in the wrist (expected below 0.1 N): the model is harder on the arm than a real leaf blade. Left as it is.
- The wrist touches with one box around the whole CAD part (13 x 8 x 13 cm), which is larger than the part itself: also on the hard side.

## Amendment 3 (2026-12-17, before the new plants are built): plants and camera like the real field recordings
Student, 2026-12-17: "update the tree and leaves model with something similar to what you saw in the recordings, same level of complexity and clutter". Reference: the student's D405 recordings
(`real_results/d405_field_2026-12-17`, clutter numbers in `clutter_real.json`, computed by `greenhouse_perception/clutter_metrics.py`). The greenhouse layout (rows, plant heights, robot path) stays, so the arm can still reach.
First measurement, scene as of commit 551c44d, same views and the same code (`tools/perception_eval/clutter_sim.py`): depth steps 0.378 (real 0.035), separate surfaces 28 (real 52.5), holes 0.17 (real 0.43), close plant cover 0.44 (real 0.44).

| Rule | What | Pass | Label |
|---|---|---|---|
| C1 | Depth noise like the real camera | spread around a plane in 7 x 7 patches (method of F3) within 25 % of the real value at 0.085, 0.115, 0.15 and 0.21 m | fitted to recording 112735, checked on 112103 |
| C2 | Clutter like the field | median per view of depth steps, separate surfaces and holes inside the real 25-75 % range; close plant cover as well | independent for the plants; the far-depth fade is fitted |
| C3 | Field leaves | first side branch of every leaf stalk 15-30 mm from the main-stem surface (student's plant: 19.4 mm), more and larger leaflets, crinkled | by construction |
| C4 | Nothing else broken | clean scene byte-identical; S3-S8 and L1-L7 repeated on the new plants | independent |
- 2026-12-17, amendment 3 results (views rendered at the real camera size 848 x 480; real numbers from `real_results/d405_field_2026-12-17/clutter_real.json`):
  C1 PASS: noise of smooth surfaces fitted to recording 112735 (within 7 %), checked on 112103 (within 9 %): `d405_noise.FIELD_2026_12_17`.
  C2 (median per view; real 25-75 % range in brackets), seed 1: close cover 0.456 (0.345-0.504) in, holes 0.444 (0.361-0.547) in, edge holes 0.333 (0.225-0.351) in,
  separate surfaces 46 (46-64) in, depth steps 0.097 (0.013-0.084) OUT. Seed 2: 0.471 in, 0.422 in, 0.322 in, 41 OUT, 0.100 OUT.
  The two real recordings differ a lot in depth steps (0.087 and 0.019); 0.097 is close to the first. Not tuned further. Before the change (old plants, old noise): 0.436, 0.187, 0.176, 30.5, 0.324.
  C3 by construction (field_specs). C4: clean scene byte-identical; S3-S8 and L1-L7 still to repeat with the new cut rule (amendment 4).

## Amendment 4 (2026-12-17, before the cut tests): cut between the main stem and the first side branch
Student, 2026-12-17 (final): "cut between the stem and the first branch"; the final gripper is much thinner, the current CAD stays the test platform (blade thickness and stem clearance are not limits).
**Model:** every sick leaf's first side branch sits 15-30 mm from the main-stem surface (student's plant: 19.4 mm); the true cut point is the middle of that gap (manifest `cut_point_world`,
also `stem_surface_world`, `first_branch_world`, `gap_mm`); the touchable piece of the stalk spans the gap minus 2 mm at each end; the stalk spring is the beam at the cut point.
**Reach (finding, not a choice):** with the plant rows at 0.50 m from the aisle centre no cut point close to the stem can be reached (analytic IK, same stop-error margins). The rows of the realistic
scene move to 0.46 m (`layout: line_from_edge: 0.11`); 0.44 m works as well. For the real robot: drive about 4 cm closer to the plants, or a final arm with about 5 cm more reach.

| Rule | What | Pass | Label |
|---|---|---|---|
| G1 | The rule is built | for every sick leaf: gap 15-30 mm, cut point in the middle, touchable piece inside the gap | by construction |
| G2 | Still cuttable | `cut_test.py` 12 of 12 at seeds 1 and 2, true positions; E / 2 and E * 2 at seed 1 | independent |
| G3 | Soft leaves still behave | L2, L3, L4, L6 repeated | independent |
| G4 | Clean scene untouched | byte-identical | independent |
Reported: distance of the closed jaws to the main stem at each cut (the current CAD's jaws are expected to pass into the stem; the stems cannot be touched in the simulation).

## Amendment 5 (2026-12-17, AFTER results): leaf blades no longer push the arm
G2 first result (kept in `v2_cutrule/`): **FAIL**, 4 of 12 (seed 1), 2 of 12 (seed 2), 4 of 12 (E / 2), 1 of 12 (E * 2); the arm stops 15-75 mm short. Contacts at the blocked pose
(a1_R2, seed 1): five soft leaves on the wrist box, stalks 0.4-1.15 N each, leaf blades 0.3-0.66 N each at 15-20 mm depth; sum above the shoulder's ~3.5 N at the wrist.
The blade force contradicts the model's own premise (amendment 2: a 0.3 mm blade folds at far below 1 N/m, ~0.01 N). Change: leaf blades (ellipsoids) of soft and sick leaves are no longer
touchable; stalks keep their contact. This removes an error of the model; it is not tuned to a pass. If G2 still fails, the stalks block the arm: a finding about the current wrist and arm.
- Amendment 5 result: G2 still FAIL (seed 1: 4/12, seed 2: 4/12, E/2: 4/12, E*2: 1/12). Control: the same seed with soft leaves off reaches a1_R2 within 0.17 mm. Contact forces at the blocked
  pose act sideways on stalks (|cos| 0.06-0.22 to the stalk axis); the largest, 2.5 N, on a leaf of a SIDE SHOOT whose hinge sat at the shoot tip, 2-6 cm out, with a rigid shoot.

## Amendment 6 (2026-12-17, AFTER results): side-shoot leaves bend from the shoot's base
A side shoot is a thin flexible stem that bends where it leaves the main stem; the model had its hinge at the shoot tip, so the arm pushed right next to the hinge. Now the hinge of a
side-shoot leaf sits at the shoot's base (same springs). Model error, not tuning. If G2 still fails, the remaining stalks are the finding.
- Amendment 6 result: G2 still FAIL: 3/12 (seed 1), 4/12 (seed 2), 5/12 (E / 2), 1/12 (E * 2) (`cut_test_soft_seed*.json`).
- Diagnostic (not a rule, `tools/tomato_aisle/diag_no_wrist_contact.py`): the same seed-1 model, only the wrist's collision box (one box 13 x 8 x 13 cm around the whole CAD part)
  made unable to touch plants: **12 of 12 cut, TCP error at the cut 0.18-0.2 mm**. FINDING: to cut about 1 cm from the main stem the wrist must go into the plant, and the bulky wrist
  then presses on several stalks at once; their sum exceeds what the shoulder motor (1.48 N m) can push. The blades and the forearm alone get through. G2 stays FAIL for the current CAD;
  the student's final design (much thinner gripper) has to be tested with its own collision shapes.

## Amendment 7 (2026-12-17, before the run): the arm touches plants with its real outer shape; realistic scene = default
Student, 2026-12-17: "use the latest greenhouse model as the default one and test the robot inside it from now. continue testing the cutting approach and goal estimation and improving
the model". The wrist decision was left open; my recommendation is taken (reversible): in the realistic scene the wrist and both arm links touch plants with the tight convex wrap of their
CAD part instead of the one box of the robot description. Measured: wrap / box volume = wrist 0.51, arm_link1 0.25, arm_link2 0.30 (the wrist part itself fills 0.14 of its box: thin walls).
A leaf cannot pass through the middle of the part, so the wrap is the honest outer shape. Blades keep their boxes (the leaf cutter is calibrated on them). Clean scene unchanged.
`scene:=real` becomes the default of the launch files and of `cut_test.py` (`--clean` for the old scene). G2 is repeated unchanged.
- Amendment 7 result (kept in `v3_hull/`): G2 seed 1 12/12, E / 2 12/12, **seed 2 9/12, E * 2 4/12 = FAIL**. All failures: the simulation went numerically unstable (MuJoCo "NaN in QACC" at the
  stalk slide of a sick leaf, then a reset that throws the robot back to the start of the row: "wrong" leaves fall, IK finds no solution 5 m away).

## Amendment 8 (2026-12-17, AFTER results): the stalk near the stem moves with its whole leaf
Cause: near the stem the beam spring of a sick leaf's stalk is 10 000-25 000 N/m; with only the 2 g stalk piece (+1 g armature) moving, omega * dt = 1.8-2.9, above the limit 2 of an explicit
spring at dt = 1 ms. Physically the leaf (15 g) is fixed to that piece and moves with it; the model joined them by a soft weld, so at high frequency only 3 g moved. Change: the stalk slides carry
the leaf's mass as armature (omega * dt <= 1.3 at 25 000 N/m). Numerical fix of a physical fact, not tuning; G2 repeated unchanged.
- Amendment 8 result: G2 seed 1 12/12, seed 2 12/12, E / 2 12/12, **E * 2 11/12 (FAIL, kept as a finding)**: with stalks twice as stiff, several stalks hold the wrist 26 mm short of one cut.
  TCP error at the cut in all cut leaves at most 1.4 mm. G3: L2 PASS (ratio 0.80), L3 PASS (0.51 mm), L4 PASS (17 leaves touched; control 0), L6 PASS; 267 soft leaves, physics alone 2.9 x real time.
  G4: clean scene byte-identical.

## Amendment 9 (2026-12-17, after the first mission, before the next): speed
Mission `real_b1` (old cut-point method, realistic scene): **INVALID, real-time factor 0.78** (K8, below 0.95); no leaf selected (best.pt found no sick leaf in the wide views; 0 cuts).
Physics alone with the arm parked among the plants: 3.1 x real time without soft leaves, 1.57 x with 267; while sweeping 1.2-1.4 x. Soft leaves cost time even asleep.
Change: a leaf is soft only if it is also within 0.35 m along the row from the shoulder at a stop pose (the arm works sideways; reach circle unchanged). Result: 207 soft leaves,
parked 2.99 x, sweeping 1.8-2.3 x. G2 and G3 repeated below, the mission after them.

## Amendment 10 (2026-12-17, before the next mission): scan where the rows are, and close enough
Two causes of 0 selected leaves in `real_b1`, found after the run: (1) the camera gateway looks for stems at 0.50 m +- 0.02 m from the aisle centre (row layout setting), the realistic rows
are at 0.46 m (amendment 4), so no stem was found and no aimed view planned (one side by chance); (2) best.pt finds the sick leaves of the realistic scene only close up
(`detect_vs_distance_seed1.json`: 8/12 at 0.20 m, 1/12 at 0.28 and 0.36 m, 0/12 at 0.45 m; the previous realistic plants 7, 3, 1, 2 of 12). The real recordings were taken at 0.09-0.20 m.
Change, realistic scene only (launch file, gateway setting `cam_config`, a row-layout setting the operator enters on the real robot; the gateway still reads no manifest, K1):
stem_line_y 0.46, aimed views at 0.20 / 0.18 / 0.24 m (was 0.30 / 0.26 / 0.34), steep view at 40 degrees from 0.20 m (was 0.30). The cut point method is unchanged (old 4.5 cm rule):
this run measures detection and speed; K4 against the new cut point is expected to fail until the new stalk model is in.

## Amendment 11 (2026-12-17, before the training pictures): gap size from the student's marks
The student marked 14 stalks on 21 frames of recording 112735 (`real_results/d405_field_2026-12-17/student_marks_112735.json`); measured with depth (`student_marks_gaps.json`,
`tools/real_d405/gap_from_marks.py`): stem surface -> first branch, 11 stalks: median 25.2 mm, range 22.1-62.1 mm (one plant before: 19.4 mm). The simulated range 15-30 mm was too narrow.
Change: first_branch_m 0.018-0.045 m. Cut tests (G2) repeated after this change.
- 2026-12-18, mission `real_b2` (amendment 10: rows at 0.46 m, scan views at 0.20 m; old cut-point method; stopped by me after 869 s, 3 stations): **K8 VALID, real-time factor 1.0**
  (the speed change of amendment 9 works). K2 FAIL: 3 sick leaves selected (+1 that is not one); 12 close-up refinements, 9 failed (reason 5: stalk not found in the close-up,
  the old method looks for a straight stalk 4-5 cm out), 1 within 1.94 mm; K5: 0 cut. Expected with the old cut-point method under the new cut rule; the new method needs the
  stalk model, which does not yet work on unseen real plants (stalk_model RULES amendment 5).

## Amendment 12 (2026-12-18, before the change and before any run with it): gap size corrected, new cut-point method in the mission
**Correction of amendment 11:** the student's "joint" and "edge" marks were exchanged in 37 of 38 stalks, so the 25.2 mm median and the 22.1-62.1 mm range there are WRONG. With the order taken from
the geometry (`tools/real_d405/marks.py`), gap main-stem surface -> first side branch: recording 112735 median 20.6 mm (11 marked stalks, 18.7-65.2), recording 112103 median 14.2 mm (24, 8.4-31.3);
together 35, median 16.6 mm, 32 of them 8.4-31.3 mm (`student_marks_gaps.json`, `student_marks_112103_gaps.json`). Several marks show the same stalk in another picture, one field only.
**Change:** `first_branch_m` 0.008-0.031 m (was 0.018-0.045), evenly spread; real gaps lean to the small side. Three large gaps (41.6, 41.6, 65.2 mm) are left out: they are the easy ones.
**Also new in the mission** (both committed before this amendment, no mission has run with them): cut point from the stalk tracer (`cut_method: trace`, 5 fused frames), close-up view with a free line of sight.
**Runs:** cut tests G2 (true positions, seeds as before) repeated, then mission `real_c1` (scene seed 1). Same limits K1-K8, L1-L7 as before.
**Expected weak points, stated before the runs:** (1) at an 8 mm gap the cut point lies 4 mm from the stem: the present test gripper is thicker than that (student 2026-12-17: the final gripper is
much thinner, so this is no limit for the design), so stem contact or a missed cut at the smallest gaps is expected and counted as it is; results are also reported by gap size.
(2) 11 of the 12 close-ups of mission `real_b2` gave "look again" offline, mostly because a leaf hid the stalk; whether the new viewpoint choice helps is what `real_c1` shows.
- **Amendment 12 result, cut tests (2026-12-18):** G2 seed 1 12/12, seed 2 12/12, E / 2 12/12, **E * 2 9/12 (FAIL, kept as a finding)**: the arm is held 26 to 30 mm short at three leaves of area 3 by stiff
  stalks (11/12 with the wider gaps before, `v4_gap18_45/`). By gap size: `GAP_REPORT.md`.
  **Correction of the expected weak point above:** it said stem contact would be "counted as it is". It cannot be: the main stem is only drawn in this scene and the jaws pass through it. Measured from the
  geometry instead (`tools/tomato_aisle/gap_report.py`, no pass rule): the closed jaws of the present CAD overlap the stem at 13 of 24 leaves (all gaps up to 20.0 mm), worst 5.9 mm; none from 23.8 mm on.
  The mission has the same limit: a cut there does not show that the present gripper fits beside the stem.
- **Mission `real_c1` (2026-12-18, seed 1, amendment 12): VALID, FAIL.** Row finished without SafeStop in 18 min, real-time factor 1.0, **0 of 12 leaves cut** (`../a5_camera/real_c1/`). Where the leaves were lost
  (replay of the saved pictures, truth used only for this analysis): best.pt showed 7 of 12 sick leaves as sick in at least one scan picture (`real_b2`: 6 of 12); the scan step made 2 of them a leaf
  to cut; 8 of 8 close-ups said "look again".
  1. **Scan step:** it still used the old straight-tube search, 12 to 65 mm from the stem (`find_petioles`); amendment 12 changed only the close-up. With 8-31 mm gaps the first branch lies inside that range.
  2. **Close-ups:** 7 of 8 were taken from 20-26 cm (first choice 13 cm), in 3 of 8 a leaf covered the cut point (`close_ups.jpg`). In the other 5 the stalk is visible and the tracer still refused: not yet explained.
  3. 48 of 154 planned scan views could not be taken.
  First try of a replacement for 1, no training (`tools/a5_sim/prototypes/follow_leaf_to_stem.py`): shortest path through the fused depth points from the leaflet base of best.pt to the stem. Start point within
  20 mm and 35 deg for 4 of the 7 seen leaves here and 5 of 6 in `real_b2`. Not a graded result: limits chosen together with the try, same scene seed; at stops 2 and 3 the number also contains the robot's
  own position error. Too slow on some leaves (up to several seconds).

## Amendment 13 (2026-12-18, before any run with it): the leaf is followed back to the stem, real picture size, more close-up views
Causes found in `real_c1` (above). Changes, realistic scene and robot program only; best.pt, the graded cut-point method (`stalk_tracer.py`) and all limits stay as they are:
1. **Scan step:** `leaf_follow.py` instead of the straight-tube search: cheapest way through the measured depth points from the leaflet base of best.pt to the stem, bent stalks and short holes allowed.
2. **Camera size 848 x 480** (was 640 x 360): the size in `real.launch.py` and of the student's D405 recordings (fx 427 depth, 435 colour; simulated now 433). At 20-26 cm the old size gave 1.2-1.6 pixels per mm
   and the stalk was lost even from the true start point (replay of the 8 close-ups).
3. **Close-up views:** about 100 reachable poses per leaf are compared (were 4-5). In the replay a completely free view exists for 10 of 12 leaves (8 before; 3 had none at all). 6 of the 8 close-ups of `real_c1`
   had fallen back to the old look pose because the short list was used up.
**Replay of the saved pictures (tuning data, not a result):** right start (20 mm, 35 deg) for 3 leaves in `real_c1` and 5 in `real_b2`; 4 and 2 of the 7 proposed leaves in each are elsewhere, some of them sick leaves no
stop can reach (the scene has 21).
**Runs:** mission `real_c2` (scene seed 1, the tuning scene), then `real_d1` (scene seed 2, never used for the camera part). Same limits K1-K8.
**Expected weak points, stated before the runs:** (1) best.pt saw only 7 of 12 sick leaves with the old picture size, so K5 (all cut) is not expected; (2) the new search can end at a wrong stalk: a healthy leaf
cut by mistake counts as collateral in K5; (3) the main stem is only drawn, see the amendment 12 result.

### Result of `real_c2` (2026-12-18, scene seed 1, simulation): VALID, FAIL, 0 of 12 cut, ended in a safe stop after 14 min at stop 2
Full table: `../a5_camera/real_c2/SUMMARY.md`. What happened:
- **Blade closed on a healthy stalk** (cam1_left_1), and the robot reported that leaf as detached. The first report said "0 collateral", because healthy stalks are only drawn in the simulation and never fall.
  The report now counts every blade closing on a stalk that is not a target.
- **Wrong stalks come from best.pt, not from the new search.** Replay of the 74 pictures: when the marked leaf is a target, the search ended on the right stalk in 13 of 14 answers. The other choices began with a
  mark on a leaf that is not a target, most of them from one or two camera places only.
- **Moves given up:** soft leaves push the wrist and the jaws with 1-3 N (measured by replaying the recorded motion), the arm stays 4-48 mrad off and misses the 2 mm arrival tolerance, also when it only wants to take a picture.
  The safe stop came from such a retract.
- **Visible stalk refused** (a1_L2): a leaf about 5 cm in front of the lens covered the stalk for the second eye of the stereo camera, so it had no depth there. The viewpoint choice only checked the first eye.

## Amendment 14 (2026-12-18, before any run with it)
1. A leaf is cut only after best.pt marked it from **3 camera places** at least 3 cm apart. Chosen on the saved pictures of `real_b2`, `real_c1`, `real_c2` (tuning data): 8 right and 2 wrong leaves stay, with 1 place 11 right and 13 wrong,
   with 2 places 10 right and 5 wrong. best.pt is unchanged.
2. Close-up views must be free for **both eyes** (18 mm apart), prefer poses where the gripper pushes fewer leaves, and a second try must be at least 4 cm away from the first.
3. **Arrival tolerance of looking / backing-away moves: 10 mm and 3 deg** (CANDIDATE, for the student to confirm; `cut_tolerances.yaml`, `view`). The cut, the pre-cut pose and the folded arm keep 2 mm and 1 deg. No controller gain changed.
4. **"Detached" must be seen:** at least 30 % of the place beyond the cut is measured, and the stalk is gone from it. No depth there = not confirmed.
5. The robot's own gripper is removed from the depth pictures (it was stored as about 750 leaf points per picture; small effect in the replay).
6. Report: a blade closing on a stalk that is not a target = wrong cut, K5 FAIL.
**Runs:** `real_c3` (scene seed 1, tuning scene), then `real_d1` (scene seed 2, unseen). Limits K1-K8 unchanged.
**Expected weak points:** in the replay only 2 to 5 leaves per mission reach 3 places, so K2, K4 and K5 (10 of 12 leaves) are **expected to fail**; the aim of `real_c3` is correct cuts without a wrong one. Looking from above at 11 cm
pushes the wrist through the leaves; many of these leaves are only drawn in the simulation, so on a real plant the contact would be stronger than measured here.

### Result of `real_c3` (2026-12-18, scene seed 1, simulation): VALID, FAIL, 0 of 12 cut, row finished, no safe stop, no blade on a healthy stalk
Full table: `../a5_camera/real_c3/SUMMARY.md`. 5 target leaves chosen and 2 wrong ones (`real_c2`: 2 and 6). Two leaves got a confirmed cut point, 0.49 and 0.39 mm from the true stalk axis; both were given up in the fine alignment,
because a leaf held the arm beside its goal (controller time-out) or kept it moving (wrist 5 to 30 mrad/s for 1 s). Other close-ups: 15 of 23 used the old look pose, none of them was usable.

## Amendment 15 (2026-12-18, before any run with it)
1. **Simulated D405, second eye: the rule was too strict; corrected with REAL data.** Until now everything left of a nearer surface could lose its depth. Decision rule written before looking (in `tools/real_d405/second_eye_check.py`):
   if the field recordings have depth in "hidden only by the strict rule" at least half as often as in free places, the strict rule is wrong. Result (`real_results/second_eye_2026-12-18/`), recordings 112103 / 112735: free 0.834 / 0.757,
   really covered 0.035 / 0.024, strict rule only **0.496 / 0.492**. New rule: no depth where a nearer surface really covers the point in the second picture, and 38 % extra loss where the order of near and far swaps.
   This makes the simulated picture better, so results before and after are not directly comparable.
2. **Position correction against contact (CANDIDATE):** when a move ends beside its goal, the command is shifted by the error the joint encoders measure (at most 4 times, at most 3 mm / 0.03 rad, about 3 N at the TCP), until the joints are
   within the **same** 2 mm tolerance; otherwise the move fails as before. No gain is changed. Reason: the simulated arm is softer than the real one (stepper 50 x 0.52 N m x 3^2 = 234 N m/rad at the joint, calculated, without belt stretch;
   approved simulation gains 60 shoulder, 30 elbow), but a real leaf pushes too.
3. **Waiting for the arm to stand still before the next move: 2.5 s instead of 1.0 s** (CANDIDATE). The speed limits stay.
4. **Close-ups:** the old look pose is not used any more on real plants; free views first (>= 40 % of the stalk), then partly free ones (>= 15 %); the second round may use all views again.
**Runs:** `real_c4` (scene seed 1), then `real_d1` (scene seed 2, unseen). Limits K1-K8 unchanged; K2, K4, K5 are still expected to fail on the number of leaves.

### Result of `real_c4` (2026-12-18, scene seed 1, simulation): VALID, FAIL, 0 of 12 cut, row finished in 21 min, no safe stop, no blade on a healthy stalk
Full table: `../a5_camera/real_c4/SUMMARY.md`. 4 target leaves chosen and 2 wrong ones. One leaf (a2_R2) got a confirmed cut point, 0.19 mm from the true stalk axis, and the arm stood 0.23 and 0.26 mm from it.
It was still refused twice, because the last check wants 4 fresh measurements of the stalk and none came. Pictures of this pose (replayed): a neighbouring leaf and the present jaws cover the cut point. At the four alignments of
`real_c3` and `real_c4` the true stalk was 0.0 to 0.3 mm from where it was at the close-up. In the replayed close-ups the tracer also depended on its start point: shifted by up to 2 cm or turned by 30 deg, at most 3 of 15 starts gave an answer.

## Amendment 16 (2026-12-18, before any run with it)
1. **Stalk hidden at the pre-cut pose (CANDIDATE, the student decides; this is a relaxed check).** Default everywhere: off, the 1.2 mm x 4 fresh frames rule stays. With `align_unseen:=true`: when NO fresh measurement arrives in the whole
   waiting time, the arm is held against the close-up's cut point instead, with the same 1.2 mm, the same speed limit and 4 samples. One fresh measurement that disagrees still refuses the cut. What is lost: a stalk that moved after the
   close-up, while hidden, is not noticed. The report counts these alignments; a result with them must be given together with that number.
2. **Close-up from five start points:** the tracer starts at 5 places 4 mm apart across the stalk, 6 mm from the stem's axis, and answers only when at least 2 lead to the same cut point (4 mm). The tracer itself (graded on real photos) is
   unchanged. The grading on real photos did not include this start rule.
3. **Close-up views** that show the stalk beside the main stem are preferred to views where it lies in front of it.
Points 2 and 3 were chosen on the replayed plants of `real_c4` (`tools/a5_sim/close_up_bench.py`, 12 leaves, 3 views each): 15 of 28 views answered instead of 13, 1 of them wrong (about 25 mm, a2_L2) in both. This is tuning data and a small difference.
**Runs:** `real_c5` (scene seed 1) with `align_unseen:=true`, then `real_d1` (scene seed 2, unseen). Limits K1-K8 unchanged; K2, K4, K5 are still expected to fail on the number of leaves.
**Expected weak point:** the wrong point on a2_L2 could lead to a cut 25 mm too far out on the right leaf.

### Result of `real_c5` (2026-12-18, scene seed 1, simulation, `align_unseen:=true`): VALID, FAIL, 2 of 12 cut, 1 wrong blade closing, row finished in 27 min, no safe stop
Full table: `../a5_camera/real_c5/SUMMARY.md`. First camera-guided cuts in the realistic scene (a1_L2, a2_R2), both between the main stem and the first side branch.
- **Both correct cuts used the relaxed check** (stalk hidden at the pre-cut pose). The wrong one passed the normal check with 4 fresh frames.
- **Wrong blade closing (cam2_left_0):** 9.5 mm from the true axis of the main stem, whose radius is about 6.5 mm, so about 3 mm from its surface. The present jaws would overlap the stem there. The simulation does not show this damage, because the
  main stem is only drawn. Cause 1: best.pt marked a leaf that is not a target from 3 places (scores 0.50, 0.33, 0.39). Cause 2: the stem fitted again in the close-up was tilted and gave 15.0 mm of room; the stem from the scan gave 5.7 mm.
- **The robot did not recognise its own two cuts:** it looked from the cut pose, where 0 % of the place was visible, reported "not confirmed" and tried to cut the same leaves again.
- K6 chart: 7 state changes are not in the allowed list (for example RetractToSafe to Blacklist). They follow from the unconfirmed cuts and the refused look poses. Not changed here.

## Amendment 17 (2026-12-18, before any run with it)
1. **Room to the main stem = the smaller of two estimates** (stem from the scan, stem fitted in the close-up), and a fitted stem radius below 5 mm counts as 5 mm. Less than radius + 4 mm = no cut. Replay of the three close-ups of `real_c5`, 7 repeats
   with new noise each: both correct leaves pass 7 of 7; the wrong one is refused 5 of 7, and the 2 accepted points are 17 to 18 mm from the true stem axis. This protects the stem, it does not stop a healthy leaf from being cut.
2. **Detachment is checked a second time from the close-up view** when the cut pose cannot confirm it. The rule itself (30 % judged, stalk gone) is unchanged. Replay of `real_c5`: the two cut leaves are seen as gone, the wrong one as still there.
3. best.pt and the 3-places rule are unchanged.
**Runs:** `real_c6` (scene seed 1, tuning scene), `align_unseen:=true`. `real_d1` (seed 2, unseen) was not run after `real_c5`, because a blade beside the main stem had to be fixed first; it follows when this version is frozen.
**Expected weak points:** K2, K4, K5 on the number of leaves; healthy leaves marked by best.pt can still be cut.

### Result of `real_c6` (2026-12-18, scene seed 1, simulation, `align_unseen:=true`): VALID, FAIL, 3 of 12 cut, no wrong blade closing, row finished in 27 min, no safe stop
Full table: `../a5_camera/real_c6/SUMMARY.md`. 6 target leaves chosen, 0 wrong ones. Cut: a1_L2, a2_R2 (both with the relaxed check), a2_R1 (normal check). The second look confirmed all three as detached; the first look from the cut pose confirmed none.
The other 9 targets:
- **6 never chosen.** Stop 3 left (a3_L1, a3_L2) was skipped without a warning, in `real_c5` too: leaves hid the main stem from both wide pictures, only a stem out of reach was found, so no close scan was made.
  Of the others, a1_L1 and a3_R2 were marked by best.pt in 1 picture, a3_R1 in 2, a1_R1 in none; 3 camera places are needed.
- **3 chosen, not cut.** a1_R2 and a2_L1: no usable close-up or the look pose was not reached. a2_L2: refined 2.69 mm from the true axis (limit 2.39), and the final check with fresh frames refused it twice (1.14 and 1.96 mm, not steady enough).

## Amendment 18 (2026-12-18, before any run with it)
1. **Hidden stem:** when no measured stem is within reach at a height, the camera looks where the next plant should stand (found stems plus the planting distance, 0.45 m, a number the grower knows). The stem must then be measured in these nearer
   pictures; a guessed position is never used as a stem. Replay of stop 3 left of `real_c6`: the stem is found in the 3rd picture and a3_L2 is followed to 2 mm from its true cut point, marked from 1 place.
2. Nothing else is changed. **Run:** `real_c7` (scene seed 1, tuning scene), `align_unseen:=true`; then `real_d1` (seed 2, unseen) when this version is frozen. Limits K1-K8 unchanged; K2, K4, K5 are still expected to fail.

### Result of `real_c7` (2026-12-18, scene seed 1, simulation, `align_unseen:=true`): VALID, FAIL, 1 of 12 cut, no wrong blade closing, row finished in 29 min, no safe stop
Full table: `../a5_camera/real_c7/SUMMARY.md`. Worse than `real_c6` with almost the same program. Three of the six sides had no usable stem (2 left, 3 left, 3 right):
- **Cause, older than amendment 18:** a stem counted only within 2 cm of the expected row line in odom. The wheel odometry had turned by 0.74 deg at stop 2 and 0.87 deg at stop 3 (`real_c6`: 0.45 and 0.07), so the row stood 3 to 6 cm beside that line
  and clear stems (2433 depth points at stop 3 right) were thrown away. The drift differs from run to run, so part of the difference between earlier missions was chance.
- Amendment 18 did not help there: without any found stem, its expected places were out of the arm's reach on the left, and the repeated search over a growing point cloud cost about 10 min at stop 3 right.

## Amendment 19 (2026-12-18, before any run with it)
1. **The row line is measured, not assumed:** the strips that stand one planting distance (0.45 m) apart on one line give the line (up to 8 cm beside the expected one); the shift is kept for the other side and the next stop.
   The 2 cm rule then holds around the measured line. Replay of the wide pictures: the working plant is found on 23 of 24 sides (`real_c3`, `c5`, `c6`, `c7`). The limit on how much one strip counts (2500 points) was set on these same pictures.
2. Amendment 18 corrected: expected places within the arm's reach also when no stem was found, and the search uses only points near them.
**Run:** `real_c8` (scene seed 1, tuning scene), `align_unseen:=true`. Limits K1-K8 unchanged; K2, K4, K5 are still expected to fail.
**Note for the real robot:** the same drift will exist there. The rule needs an evenly planted row, and the planting distance must be entered.

### Result of `real_c8` (2026-12-19, scene seed 1, simulation, `align_unseen:=true`): VALID, FAIL, 2 of 12 cut, 1 healthy leaf cut, row finished in 33 min, no safe stop
Full table: `../a5_camera/real_c8/SUMMARY.md`. Cut: a2_R2 and a2_R1, both confirmed by the robot.
- **Amendment 19 worked live:** all six sides were scanned (17 to 41 views each); `real_c5` to `real_c7` lost 1 to 3 sides.
- **Wrong cut:** the blade closed on a leaf that is not a target (nearest plant data: healthy_085, as in `real_c5`), 17.5 mm from the axis of the main stem, so clear of the stem. The room rule does not stop this: best.pt marked the leaf from 3 places.
  The robot saw afterwards that the leaf was still there.
- **Chosen but not cut:** a1_L2 and a3_L2 were refused at the last check (the arm did not hold within 1.2 mm, or the second look move failed), a2_L2 and a1_R2 got no usable close-up.

**Student decision (2026-12-19):** the trial setting of amendment 16 (`align_unseen:=true`) stays on for the SIMULATION missions. Not decided for the real robot; the default stays off.

### Amendment 20 (2026-12-19, after `real_c8`, before `real_c9`; simulation)
Pass rules K1 to K8 are unchanged. best.pt, the stalk tracer and every gain are unchanged. Three changes:
1. **Strong marks (tightens the leaf choice).** A leaf may be cut only if best.pt marked it from 3 camera places (as before) AND at least 2 of the marks score 0.47 or more.
   Source: the marks of `real_c5` to `real_c8`. The same healthy leaf passed the old rule twice, with scores 0.50 0.33 0.39 and 0.30 0.45 0.61 0.31 (one strong mark each).
   The 0.47 was chosen ON these four missions, so they cannot prove it: only new missions and unseen plants can. Known cost: a2_L2 had weak marks in `real_c6` and `real_c8` and would be refused.
2. **Extra pictures.** A leaf marked from exactly 2 places gets up to 4 pictures of the leaf itself, once, at the end of the scan of that side. Aim: leaves lost for one mark. They can also confirm a wrong leaf; rule 1 applies to them too.
   Replay on the plants of `real_c5` and `real_c8`: up to 7 new views of each marked place. The healthy leaf that was cut was called sick in 0 of 7 new views (both missions);
   true sick leaves got between 0 and 4 sick answers. A majority vote would lose most true leaves, so it is NOT used.
3. **One more correction before the check without fresh pictures (only with `align_unseen`).** In `real_c8` the arm slid 2.7 mm (a1_L2) and 3.7 mm (a3_L2) beside its point during the 15 s wait: against a leaf the shifted command of the
   move server and the integral part of the approved controller add up. The aligner now sends one more correction to the SAME point and repeats the SAME check (1.2 mm, speed limit, 4 samples). The check itself is not relaxed. Tests N16c (still refused after the second correction) and N16d.
   N16c now expects 2 moves instead of 1; its refusal is unchanged.
Expected weak points, stated before the run: fewer leaves may pass rule 1; leaves without a usable close-up (a2_L2, a1_R2) are not helped; the scan gets longer.

### `real_c9` (2026-12-19): STOPPED by request after 803 s, no result
The student rejected the stricter leaf rule of amendment 20 while it ran. In its first station no leaf was cut; one sick leaf was dropped twice because one arm move to one viewing angle failed.

### Amendment 21 (2026-12-19, before `real_c10`; student decision)
Student, 2026-12-19: no strict rules that lose real leaves; go to an angle, cut if the stalk and the way to it are clear, otherwise go to the next angle; wrong marks of best.pt are normal and about 70 % correct is a good range for now. Changes, camera mode only:
1. **Leaf choice looser:** marked from 2 camera places (was 3). The strong-mark rule and the extra pictures of amendment 20 are OFF. Marks of `real_c5` to `real_c8` (the same data chose the number, so it is not a proof):
   1 place 36 % right, 2 places 76 % right (22 sick, 7 healthy), 3 places 90 % right (19 sick, 2 healthy).
2. **Next angle:** up to 6 viewing angles per attempt (was 2). A failed move, close-up, pre-cut move or alignment ends only that angle. The first angle that works leads to the cut. Bench on the plants of `real_c8`: a cut point within 6 mm on 6 of 12 leaves
   (5 with 2 angles), wrong on 1 leaf in both.
3. **Arm position check looser:** 2.0 mm and 2 samples (was 1.2 mm and 4). The present jaws catch a stalk within about 2.4 mm sideways, so it is not opened further.
4. Kept: the room to the main stem (protects the plant), the safety stops, the single extra correction of amendment 20, all approved gains, best.pt, the stalk tracer.
The mission with true leaf positions (`perception:=gt`) is unchanged (1.2 mm, 4 samples, 2 angles).

**New success measure, next to K1 to K8 (which stay as written and keep their verdicts), fixed before `real_c10`:**
- **S1 cut correctness:** at least 70 % of the blade closings that detach or close on a leaf are on true sick leaves.
- **S2 yield:** at least 70 % of the sick leaves that the robot CHOSE are cut. Reported too, without a rule: cut leaves out of all 12.
- **S3 plant and robot safe:** no blade closing on a main stem, no safe stop.

### Result of `real_c10` (2026-12-19, scene seed 1, simulation, amendment 21, `align_unseen:=true`): VALID, FAIL, 0 of 12 cut, 1 healthy leaf: blade closed, still attached; row finished in 30 min, no safe stop
Full table: `../a5_camera/real_c10/SUMMARY.md`. Verdicts: S1 not met (0 of 1), S2 not met (0 of 6 chosen), S3 met. This run says little about the looser rules, because of a software fault:
- **24 of 30 viewing angles were lost without a picture.** The mission program waited 2 s for the next angle; planning one took about 3 s. It gave up, and the angle counted as used. Missions `real_c4` to `real_c9` lost 1 to 3 angles each the same way.
- For five leaves the arm could reach 6 to 12 angles, but the forecast said "stalk hidden" for all of them and the robot never looked.
- Odometry heading drift 1.2 deg: at stop 3 the robot stood about 7 cm beside the middle of the aisle. Left row line 2.4 cm off, the working plant was missed; no leaf was tried at stop 3.

### Amendment 22 (2026-12-19, after `real_c10`, before `real_c11`; simulation)
1. The mission program waits up to 30 s (hang guard) for a viewing angle in camera mode (parameter `look_timeout_ms`, was 2 s). Unit test `SlowLookPoseAnswerIsAwaitedWhenTheLimitAllowsIt`.
2. Angles forecast as hidden are tried too, after the free and the partly free ones: the picture decides, not the forecast (student 2026-12-19).
Nothing else changes; pass rules K1 to K8 and S1 to S3 stay. Expected weak points: more pictures per leaf, so a longer mission; the heading drift is not fixed by this.

### Result of `real_c11` (2026-12-19, scene seed 1, simulation, amendments 21 and 22, `align_unseen:=true`): VALID, FAIL, 4 of 12 cut, SAFE STOP at stop 3
Full table: `../a5_camera/real_c11/SUMMARY.md`. Cut and confirmed by the robot: a1_L2, a1_R2, a2_R2, a2_R1 (two with `align_unseen`).
- **S1 not met:** 4 of 6 blade closings on sick leaves (67 %, rule 70 %). **S2 not met:** 4 of the 6 chosen sick leaves cut (67 %, rule 70 %; not cut: a2_L2, a3_L2). **S3 not met:** see the next two points.
- **Blade on a main stem, twice, same healthy leaf (cam2_left_0, plant_L06):** tool point 4.8 and 6.7 mm from the stem's axis (stem radius about 6.5 mm). Three angles had refused the cut as too near the stem; the next-angle loop of amendment 21
  went on until one angle measured it wrongly. The loop went around the stem protection: a fault of amendment 21.
- **Safe stop at 2440 s:** the arm shook at a viewing angle with the wrist at 1.567 rad, its 90 deg end stop, so the standstill check before the next move failed. Still moments with the wrist above 1.5 rad shook in 16 of 25 cases, elsewhere in 0 of 545.
- a2_L2 (12 angles, no cut point): the scan put the main stem 13 to 20 mm beside the true one and the stalk direction 26 to 30 deg off; the stalk is visible in several pictures. Starting the trace higher or lower was tried on the recordings: no gain, not used.

### Amendment 23 (2026-12-19, before `real_c12`; simulation)
1. A leaf is skipped once 2 pictures put its cut too near the main stem; remembered for the retry. One warning still leads to the next angle (a2_R1 was cut correctly after one).
2. No viewing angle with the wrist beyond 1.50 rad (4 deg from its end stop).
Nothing else changes; K1 to K8 and S1 to S3 stay. Not covered: a wrong leaf whose cut is never measured as too near the stem can still be cut.

### `real_c12` (2026-12-19): STOPPED by request of the student after 1024 s, no result
Stop 1 only: a1_L2 and a1_R2 were chosen; no cut point from 6 and 12 angles, no blade closing up to then. Both leaves were cut at the first angle in `real_c11`, so one mission is not enough to judge a version.
Frequent reason on the first picture of each leaf: only 1 of the 5 starting points gave an answer (rule: 2 must agree).
**Open, to test next on the recorded pictures before any new mission:** accept a single answer when no angle gets two; a better measurement of the main stem's position (a2_L2 in `real_c11`).

### Findings on the recordings of `real_c8`, `real_c11`, `real_c12` (2026-12-19, before `real_c13`)
- **Accepting a single tracer answer: rejected.** It changed 5 of 75 close-ups: 1 right (2.6 mm), 1 still refused (too near the stem), 3 wrong by 10 to 24 mm.
- **The parked robot turned in the simulator.** True heading of the parked base changed by 1.7 deg in 48 s (`real_c12`), 0.6 deg in 14 s (`real_c11`), 1.0 deg in 32 s (`real_c8`) while the arm only leaned on soft leaves with about 1 to 6 N. The wheels do not roll,
  so `/odom` does not see it, and stored leaf positions became wrong: 4 mm at the first picture of a1_R2, 21 to 25 mm later in the same attempt and in the retry.
- **Cause: a simulator artefact, not the robot.** MuJoCo's soft friction lets a contact creep under any steady load. Test on the mission model (robot 35.6 kg, joints held): 5 N sideways at the wrist turns the parked robot 2.73 deg/min; the tyre friction limit is about 175 N.

### Amendment 24 (2026-12-19, before `real_c13`; simulation only, scene `real` only)
The four tyre contacts get a stiffer friction (`--tyre-grip`: solreffriction 0.002 1, solimp 0.99 0.999). Friction limit, plants, arm, gains and the robot's software are unchanged. Measured: 5 N at the wrist 0.05 deg/min (before 2.73); 100 N on the body 0.1 mm
sideways (before 10.2 mm); 250 N still slides. Without the option the generated model is identical to before.
**Check added for `real_c13`:** true heading change while parked, reported per stop (by `turns.py`; before: up to 1.7 deg). Earlier missions are not corrected; results from `real_b1` to `real_c12` contain this artefact. K1 to K8 and S1 to S3 stay.

### CORRECTION (2026-12-19, during `real_c13`): no main stem was hit in `real_c11`
The check script behind "blade on a main stem, twice" compared the blade with stem positions up to 12 cm higher or lower, and the stems curve. With the stem's axis at the blade's own height the two closings of `real_c11` were **17.5 and 24.1 mm** from the axis
(not 4.8 and 6.7 mm); stem radius about 6.5 mm. Corrected values of the sick-leaf cuts: 18.2, 16.7, 23.3, 13.3 mm; healthy-leaf cut of `real_c8`: 16.5 mm (written before as 17.5 mm).
What stays true: both closings were on a healthy leaf (S1 unchanged), and S3 stays NOT met because of the safe stop. What falls: the stated reason of amendment 23, rule 1 (skip a leaf after two too-near warnings).
The rule stays in force for `real_c13`, which had already started with it, and is decided again afterwards.

### Result of `real_c13` (2026-12-19, scene seed 1, simulation, amendments 21 to 24, `align_unseen:=true`): VALID, FAIL, 4 of 12 cut, row finished, no safe stop
Full table: `../a5_camera/real_c13/SUMMARY.md`. Cut and confirmed by the robot: a1_L2, a1_L1, a2_R2, a2_R1.
- **S1 met:** 4 of 5 blade closings on the right place of a sick leaf (80 %, rule 70 %). **S2 not met:** 4 of 6 chosen sick leaves cut (67 %, rule 70 %; not cut: a1_R2, a2_L2). **S3 not met:** the blade closed once on a main stem (attempt 6, for a2_L2, 0.5 mm from the stem's axis).
- **Check of amendment 24:** true heading change while parked 0.03 deg at most (before: up to 2.1 deg); at stop 3 the robot stood 2 mm from the centre line, heading 0.05 deg.
- **Cause of the stem hit:** the stem leans (about 4 cm between 20 and 72 cm of height); the scan's single position was 14 mm beside it at the leaf's height, in `real_c8` and `real_c11` too.
- **Stop 3, no attempt:** left, a leaf stalk was taken for a main stem, the row line moved by 26 mm and the working plant was rejected; right, 7 leaves were marked, each from one camera place only (2 needed).

### Amendment 25 (2026-12-19, before `real_c14`; simulation)
1. **A main stem is tall:** a strip counts as a stem only when it fills at least 15 cm of height; height, not the number of points, chooses the row line; 30 mm beside the line allowed (was 20). Recordings of `real_c8`, `c11`, `c12`, `c13` (20 sides; the same data chose the
   number, so it is not a proof): false stems 25 -> 1, true stems 38 -> 40, working plant found 18 of 20 in both.
2. **The stem is measured again in each close-up** at the leaf's height, when at least 64 mm of it is seen; otherwise the scan's value is used as before.
3. **The stalk's direction is also tried turned by 25 deg to both sides**, and a cut more than 22.5 mm from the stem's axis is refused (half of the longest gap in the field photos, 31 mm, plus the stem radius). Hang guard of one close-up 30 s -> 60 s.
   85 recorded close-ups: good cut points (within 8 mm) 12 -> 13 with point 2 alone, wrong 5 -> 1; with point 3 and before its distance limit, good 17, wrong 5 (four of them beyond the limit).
4. **One extra picture** of each leaf marked from a single camera place (`check_views` 1). The rule of two places stays.
   **Final settings of points 2 and 3 on the same 85 close-ups: good 13, wrong 1, nearer than 9 mm to the stem's axis 0** (old settings: good 12, wrong 5, at the stem 5).
K1 to K8 and S1 to S3 stay. Not covered: a wrong leaf marked from two places is still cut.

### Result of `real_c14` (2026-12-19, scene seed 1, simulation, amendments 21 to 25, `align_unseen:=true`): VALID, FAIL, 3 of 12 cut, row finished, no safe stop
Full table: `../a5_camera/real_c14/SUMMARY.md`. Cut (cut log of the simulator): a1_L2, a1_R2, a2_R2; the robot itself could not confirm a1_R2.
- **S1 not met:** 3 of 6 blade closings on the right place of a sick leaf (50 %, rule 70 %); two closings on one healthy leaf (marked from two places), one on a main stem. **S2 not met:** 3 of 5 chosen sick leaves cut (60 %, rule 70 %; not cut: a2_L1, a2_L2).
  **S3 not met:** the blade closed 2.2 mm from the axis of the leaning main stem (attempt 5, for a2_L2), as in `real_c13`.
- **Cause of the stem hit:** amendment 25 rule 2 did find the right stem in the close-up, but measured its radius as 4.4 mm; my limit was 4.5 mm, so it was thrown away and the scan's wrong position was used.
- **Why a2_L1 was given up:** its stalk is hidden. Of 11 close-up angles the arm can reach, none shows 80 % of it (true render). In 18 close-ups of a2_L1 and a2_L2 the true stem position and direction, given to the cut finder, would have helped in one.
- **Stop 3 left, no attempt:** the working plant stood hidden behind leaves and the robot did not look for it, because another plant was within reach.
- **The second closing on the healthy leaf is partly a simulator effect:** healthy leaves cannot come off in the simulator, so the robot sees "still attached" and tries again. Both closings are counted.
- Heading change while parked: 0.06 deg at most.
- The two-warnings rule (amendment 23, rule 1) skipped nothing here. In `real_c13` it skipped this same healthy leaf; that was luck.

### Amendment 26 (2026-12-19, before `real_c15`; simulation)
1. **Main stem in the close-up:** accepted from 3.8 mm radius (was 4.5) when at least 180 depth points lie on it; of two equally tall candidates the one that fits more points closely. Measured on 23 close-ups of `real_c13`/`c14` with 4 noise draws each: wrong stems rested mostly on 60 to 140
   points, right ones typically on 275 to 490. Same data chose the numbers, so this is not a proof.
2. **Main stem not visible: two angles must agree.** A cut point is then used only when a second camera place (more than 3 cm away) gives the same point within 6 mm; otherwise the next angle is tried. With the stem visible one picture is enough, as before.
   Reason: 34 close-ups (4 missions), 3 noise draws each, 47 answers with the stem seen and 31 without: with the stem seen every cut lay at least 9 mm from its axis; the one dangerous answer of the replay (1 mm from the axis, `real_c13`, a2_L2) came from the other group.
3. **A plant missing in front of the parked arm is looked for** even when another plant is within reach (planting distance 0.45 m); a stem counts as that plant only within 8 cm of its expected place. Reason: stop 3 left of `real_c14`.
**Replay of 120 recorded close-ups with rule 1, without rule 2:** 19 answers on sick leaves, 17 good (within 8 mm), one 8.1 mm off at a safe place, one on the main stem.
**Tried and dropped:** measuring the stem at several heights during the scan (leaves hide it there: no leaf improved, one got worse, 4 -> 9 mm).
K1 to K8 and S1 to S3 stay. Expected weak points: the healthy leaf at stop 2 left is still cut; a2_L1 and a3_R1 show their stalk from no reachable angle.

### `real_c15` (2026-12-19, scene seed 1, simulation, amendment 26): INVALID, the computer was suspended, no result
The laptop lid was closed at 18:19:41 and the computer slept for 371 s (system log) during the scan of stop 2 right. At wake-up the safety status was 1.03 s old and the robot went into its safe stop, as designed. The mission is not scored and is repeated as `real_c16` with the same settings.
Seen before that (not a result): a1_L2 cut 3 mm from the ideal point; a1_R2 given up after 12 angles; the healthy leaf at stop 2 left refused twice (too near the stem); a2_L2 not cut, one angle refused at 3.6 mm from the main stem.
Rule 2 of amendment 26 held back two cut points of a1_R2 measured without seeing the main stem: one 12 mm and one 2 mm from the ideal point. They were 10 mm apart, so neither was used. One leaf is not enough to change the rule.

### Trial "trace from the leaf back to the stem" (2026-12-19, written BEFORE the trial; saved pictures, no mission)
Design: `docs/superpowers/specs/2026-12-19-trace-from-the-leaf-design.md` (approved by the student). New: `leaf_to_stem.py`, setting `from_leaf`.
**Pictures:** saved close-ups, re-rendered from the recorded scene with 3 new draws of camera noise. Set up on `real_c11` + `real_c13`; `real_c14` + `real_c15` are judged once, with settings frozen in a commit. The stalk pieces are rebuilt from the saved scan
pictures up to the time of each close-up. All missions show the same 12 sick leaves, so this is a check, not a proof.
**Counted:** one answer = one picture and one noise draw. **Good** = within 8 mm of the ideal cut point and between the stem surface and the first side branch along the stalk.
"Acted on" = an answer the robot would use from one picture (the new method, or the present one with the main stem seen). The present method is compared with ALL its answers, which favours it.
| | Rule on `c14` + `c15` | Limit |
|---|---|---|
| T1 | good answers, new against present method | at least 1.5 times |
| T2 | share of good answers among those acted on, sick leaves | at least 80 % |
| T3 | answers acted on nearer than 9 mm to a true main stem axis, all leaves | 0 |
| T4 | sick leaves with a good answer in at least 2 of 3 draws of one picture | at least one more than the present method |
| T5 | real recording `112103`, start 3 cm out with up to 6 mm error | at least 18 of 24 answers, median error at most 4 mm |
All five are needed. If one fails: stop, report, no mission. `112103` was already used to grade the present tracer, so T5 can only show that nothing got worse.

**Frozen 2026-12-19, before `c14` and `c15` were looked at with this method.** Set-up on `c11` + `c13` (1 draw, the walk alone) led to: the main stem found as a tall cylinder with 1 mm thinning (`tall_stem(voxel=, min_on=700)`), the bend onto the stem, depth change up to 2.5 mm per mm.
The limits T1 to T5 are unchanged. Where the walk refuses a cut as too near the stem, the present method is not asked. `leaf_trace_judge.py` computes the verdicts.

**Result (judged once, commit `d8549b8`; numbers from `leaf_trace/verdict_c14_c15.json` and `real_results/leaf_to_stem/T5_112103.json`): FAILED, no mission.**
| | Result | Verdict |
|---|---|---|
| T1 (simulation) | 22 good answers, present method 14 | PASS |
| T2 (simulation) | 22 of 29 = 76 % good | FAIL |
| T3 (simulation) | 0 nearer than 9 mm | PASS |
| T4 (simulation) | leaves a1_L2, a1_R2, a2_L2, a2_R2; present a1_L2, a1_R2 | PASS |
| T5 (real recording) | 5 of 24 answered, median 10.9 mm, 3 over 10 mm | FAIL |
`from_leaf` is switched off again. T5 is harder than the robot's case (no up direction, stems lying sideways, a straight line as the piece), but it stands; `112103` is not used for tuning.

### Amendment 27 (2026-12-19, student): "no path" is not a failure
The student: if a leaf hides the stalk, try another angle; if an angle sees the stalk but there is no possible path, do not mark it as a failure, it is out of our control.
- **Hidden stalk:** already so since amendment 21 (up to 6 angles per attempt, two attempts, never the same angle twice).
- **No path:** a chosen sick leaf is taken out of the count of S2 when a measured cut point was right (within 4 mm of the true stalk), every right one ended with a refusal of the arm's planner (no joint angles or no path), and the blade never closed on it.
  An arm that does not follow its path, a planner that did not run and a wrong cut point stay failures. S2 = cut leaves / (chosen sick leaves - no path). The number out of all 12 is always reported too. `camera_report.py` writes the table, `test_camera_report.py` holds the controls.
- Old missions: no leaf of `real_c11`, `real_c13` or `real_c14` changes to "no path"; their verdicts stay.

### Trial "option D" (2026-12-19, written BEFORE the judged pictures were drawn; no mission)
The graded tracer is unchanged; it gets a better start and two checks (settings `stem_thin`, `piece_start`, `start_gap`, `max_out` of `CamConfig`, all off until the trial is passed):
1. the main stem is looked for with 1 mm thinning; 2. the trace starts where the known piece of the stalk points back to the stem, and also at the scan's joint: starts that agree decide;
3. a trace that begins more than 6 mm outside the main stem is refused (the stalk is hidden there: next angle); 4. the cut is never farther than 9 mm from the stem's surface (the middle of the student's tape marks; 34 of 35 measured real gaps are longer).
**Set-up:** saved close-ups of `real_c11`, `real_c13` and new greenhouses with scene seeds 2, 3 (and 4 if needed). **Judged once: scene seeds 5, 6, 7** (36 sick leaves, never drawn before this text), settings frozen in a commit.
**Pictures:** `new_plants_pictures.py`: the robot parked at the stop, its own scan views, joint search and close-up angles (up to 12 = two attempts). Differences from a mission: the visible leaflets of sick leaves are marked from the truth instead of by best.pt (the detector is not
under test; it misses many sick leaves of other seeds), no leaf is cut away before the next one, no plant movement, no arm or odometry error, MoveIt's collision check is not asked. So this grades the cut point, not the mission.
**Right** = between the stem surface and the first side branch, at most 8 mm from the ideal point and at most 4 mm beside the true stalk. Both methods get the same pictures in the same order and stop at the first cut point the robot would accept.
| | Rule on seeds 5 to 7 | Limit |
|---|---|---|
| D1 | right cut points among the accepted ones on sick leaves | at least 80 % |
| D2 | sick leaves with a right cut point | more than with the present method |
| D3 | accepted points nearer than 9 mm to a true main stem axis, all leaves | 0 |
| D4 | right cut points among the sick leaves that were looked at, have a path, and whose cut place (80 % of it) was shown by at least one angle | at least 70 % (the student's number) |
| D5 | real recordings: the point 9 mm out (or the middle, if nearer) lies between the stem and the first branch | at least 90 % of the measured stalks; traced on `112103`: no smaller share than without the limit |
All five are needed to recommend a mission. D5 checks the 9 mm rule only: a hand-held recording has no scan, so points 1 to 3 cannot be tested on real data yet.
**Change before the judged pictures were drawn (2026-12-20, from the set-up pictures only):** "right" no longer asks for 8 mm from the ideal point: the student's rule is *between* the stem and the first branch, and on a 31 mm gap the 9 mm limit puts a correct cut 9 mm from the middle
(leaf a1_L2 of seed 1). Right = between the stem surface and the first side branch, and at most 4 mm beside the true stalk; D3 guards the stem. Same definition for both methods.
**D5 result (real data, done before the judged pictures):** 34 of 35 measured stalks (97 %) are longer than 9 mm; on `112103` the limit changed none of the 18 answers (all were nearer already; a control with 4 mm did change them): inside the gap 88.9 % with and without. PASS.
**Second change before the judged pictures were drawn (2026-12-20, from the set-up pictures):**
- Point 4 uses **7 mm** instead of 9 mm. Reason: the three wrong answers on greenhouses 2 and 3 (40 answers on pictures that show the whole cut place, 37 right) were all on gaps of 8 to 9 mm. 7 mm is the middle of the typical gap of recording `112103` (median 14.2 mm) and all 35 measured real gaps are longer. D5 is repeated with 7 mm.
- D2 becomes: right cut points minus wrong ones, on sick leaves, higher than with the present method. Reason: on the set-up greenhouses both methods find about the same number of leaves; a method that closes on fewer wrong places is also better. This is a looser rule than the first text, written down before any judged picture exists.
**Third change before the judged pictures were drawn (2026-12-20, from the set-up pictures):** option D answers only when **3** of its 10 starting points lead to the same cut point (the present method: 2 of 5). Over all pictures of greenhouses 2 and 3 that gave an answer, the only wrong one left had 2 agreeing starts.
Final settings of option D: `stem_thin`, `piece_start`, `start_gap` 6 mm, `max_out` 7 mm, `seed_min` 3. **Nothing is changed after this line; greenhouses 5, 6 and 7 are drawn after the commit that holds it.**
D1 to D5 as above, with "right" of the first change, D2 of the second change and 7 mm in D5 (7 mm result on `112103`: 16 of 18 inside the gap, median 2.2 mm, the same as without the limit; 35 of 35 measured gaps longer than 7 mm: PASS).
**Fourth change before the judged pictures were drawn (2026-12-20; it replaces "nothing is changed" above, nothing had been drawn or committed):** on the old close-ups the 7 mm limit put 5 answers on healthy leaves nearer than 9 mm to a stem axis (7 mm along a steep stalk is only 3 to 4 mm away from the stem, and the room is measured up to 2.9 mm too large).
New setting `max_out_room` 12 mm: the cut moves on along the stalk until the measured room to the stem's axis is 12 mm, never past the tracer's own cut. D5 stays as it is: such a cut lies between the 7 mm cut and the cut without a limit, and both gave 16 of 18 on `112103`.
Set-up result with the final settings: greenhouses 2 and 3: 12 of 16 right, 0 wrong, 4 not found (present method 11, 2, 3); old close-ups: 10 of 10 answers on sick leaves right; 2 of 20 answers still nearer than 9 mm, both on healthy leaves (8.8 mm; 4.0 mm with the stem not seen, where the robot asks for a second angle). So D3 may fail.
16 = the sick leaves whose stalk the scan could follow; the two greenhouses have 24.
The student accepted this ratio for now (2026-12-20, then 11 of 16). The judged test below still runs: it is the only one on greenhouses that were not used for adjusting.
**Final settings: `stem_thin`, `piece_start`, `start_gap` 6 mm, `max_out` 7 mm, `max_out_room` 12 mm, `seed_min` 3. Frozen by the commit that holds this line.**

**Result of the judged test (seeds 5, 6, 7; one run, 2026-12-20; `new_plants/verdict.json`): option D NOT passed.** 23 leaf tracks near sick leaves (the scan did not follow the stalks of the others): option D 14 right, 3 wrong, 6 not found; present method 14, 3, 6, on the same leaves.
D1 82 % (limit 80 %): pass. D2 11 against 11, not higher: **fail**. D3 one accepted point at 8.3 mm on a healthy leaf: **fail**. D4 14 of 23 = 61 % (limit 70 %): **fail**. D5: pass.
So the gain on the set-up greenhouses (12 right, 0 wrong against 11, 2) did not repeat on unseen ones. Option D stays off by default. All three wrong points lie 21 to 48 mm beside the stalk of the named leaf, for both methods (in two cases the same leaf also has a track with a right point), so the start from the scan, not the tracer, is the suspect; not investigated yet.

### Amendment 28 (2026-12-20, student): full mission `real_c16` (written BEFORE the run)
The student: best.pt finds the infected leaf, the robot locks and saves it, then traces its stalk, the stem and the cut point; a full mission in an aisle with physics, collision check and cut. This is the go for a mission with option D, also if the picture test on greenhouses 5 to 7 is not passed (its verdict is reported beside the mission).
- **Same as `real_c14`:** scene seed 1, the approved arm gains, MoveIt, guards on, `align_unseen:=true` (simulation trial setting), best.pt unchanged, no ground truth for the perception node.
- **New:** `cut_start:=piece` (option D, settings of commit 2c0f813); `stem_obstacles:=true`: the main stems measured by the camera are obstacles for the lift and both arm links (the gripper, the camera and the parked base are exempt; leaves are soft and no obstacles). Before, MoveIt checked the robot only against itself;
  `leaves.json` + two pictures per leaf: the robot's own list of infected leaves (written only, no decision uses it).
- **Graded** by `camera_report.py` as before, with "no path" (amendment 27). Reported besides: leaves cut of 12, healthy leaves cut, blade closed at a wrong place, safe stops, contacts of the arm with main stems if the recording shows them.
- Two things change at once (cut point, obstacles). If more leaves end with "no path" than in `real_c14` (0), the obstacles are the first suspect. One mission is not a campaign: seed 1 was also used to set option D up.

### Amendment 29 (2026-12-20, AFTER `real_c16`, before the next run): `real_c16` is not a graded mission; it is repeated as `real_c17`
- **What happened:** safe stop after 5 minutes, before the first cut. One leaf was locked (a1_L2) and its cut point was found; 0 cuts. The result stays visible here: 0 of 12, one safe stop.
- **Cause (proven):** a software fault of the new obstacle function, not of the cut point. Servo keeps its own planning scene and offered it under the same service name as `move_group` (`/get_planning_scene`). In a test with both programs 28 of 30 answers came from Servo, which does not know the stems. The BT read that list before the stroke and wrote it into `move_group`; this deleted the rule "the gripper may work beside a stem", the stroke and the retract were refused, and the failed retract is a safe stop.
- **Repair:** the service of Servo has its own name (`/servo_node/get_planning_scene`, launch file only); 30 of 30 answers then come from `move_group`. Regression test in `test_launch_modes.py`. No rule, gain, angle or cut setting changed.
- **`real_c17`:** same arguments and same rules as amendment 28.
- **Earlier missions:** the two lists were equal then (no obstacles), so their results do not change.

### Result of `real_c17` (2026-12-20, simulation): 4 of 12 sick leaves cut; not better than before in a way one mission can show
- **Graded** (`sim_results/a5_camera/real_c17/`): cut a1_R2, a2_L2, a2_R2, a2_R1; 0 healthy leaves cut; the blade closed twice on nothing (the same wrong spot, cam2_left_0); no safe stop; all three stops worked through in 56 minutes. `real_c14`: 3 of 12, `real_c11`: 4 of 12.
- **Where the other 8 went:** 5 never locked by the scan (a1_L1, a1_R1, a3_L1, a3_R1, a3_R2); 2 locked, stalk never traced (a1_L2, a2_L1); 1 traced within 2 mm but the arm left its line in the last move (a3_L2).
- **Looks that gave no cut point:** 38 on leaves still hanging: 17 lost the stalk, 9 no depth at the start point, 5 only 1 or 2 of 10 starts agree, 7 other. Another 12 looks went to the two leaves that were already cut but not confirmed.
- **a3_L2:** the elbow already stood 0.011 rad beside its target before the last move and four soft leaves touched the wrist. The 5 mm path limit then stopped the arm. Contact as the cause is likely, not proven.
- **Obstacle function:** no leaf ended with "no path"; no stroke or retract was refused because of a stem.
- **Label error:** the live attempt log said "no path" for attempt 14; the report (`arm not in place`) is right.

### Trial G "route check" (2026-12-20, written BEFORE the judged pictures were drawn; no mission; student: "continue development on the cutting point estimation")
**Finding behind it (saved pictures of greenhouses 2, 3, 5, 6, 7, all already used before):** the three wrong cut points of the option D judgment did not come from the tracer. In each case the scan made a second record of the same leaf
whose joint was 28 to 47 mm off (the leaf also had a good record, cut right). The scan's route from the marked leaflet to the stem (`leaf_follow`, the cheapest walk on 3 mm cubes) was expensive on those records:
over 49 records, route cost <= 0.30: 34 good starts, 2 bad (> 20 mm off), 0 records stuck to a healthy leaf; > 0.30: 1 good start, 4 bad, 8 records stuck to a healthy leaf.
**Change (setting `route_cost_max` of `CamConfig`, off = inf by default):** a record whose best route costs more than **0.30** is not cut (it is listed "route unclear"); a record already measured in a close-up and a record without any route are not affected.
0.30 lies between the highest good value 0.21 and the next bad value 0.37 of the set-up data. **Nothing is changed after this line; the judged greenhouses are drawn after the commit that holds it.**
**Judged once: NEW scene seeds 8, 9, 10, 11** (never drawn before this text), all three stops each, pictures made as for option D (`new_plants_pictures.py`, truth marks, up to 12 angles). Methods on the same pictures in the same order:
`present` (default), `G` = present + route check, `D6` (option D), `D6G` = D6 + route check, `G0` = control with 0 (no route trusted).
| | Rule on seeds 8 to 11 | Limit |
|---|---|---|
| G1 | wrong cut points on sick leaves, `G` against `present` | fewer; if `present` has 0 wrong: 0 (then G1 is "not shown", not a pass) |
| G2 | cuts on records of healthy leaves, `G` against `present` | not more |
| G3 | right cut points on sick leaves, `G` against `present` | at most 1 fewer |
| G4 | control `G0` | no record cut at all; `present` must not change between the runs (it is the default) |
| G5 | the same rules G1 to G3 for `D6G` against `D6` | reported, not needed for the verdict |
G1 to G4 together are needed to recommend switching the check on (the student decides). Real data: the field recordings are close-ups by hand without a scan, so this check cannot be tested on real data yet; it uses only depth geometry and runs on real D405 pictures unchanged.
Expected weak point, said before the run: when the only record of a leaf has a costly route the leaf is lost (seed 6, stop 2: both records of `a2_R2` above 0.30, not found anyway).

**Result of trial G (seeds 8, 9, 10, 11; one run, 2026-12-21; `new_plants/verdict_G.json`, per stop `m<seed>_<stop>_present_G_G0.json`, `..._D6_D6G.json`): PASSED, G1 to G4.**
28 records on sick leaves, 5 records on healthy leaves. `present` 19 right, 7 wrong, 2 not found, 2 cuts on healthy leaves; `G` 18 right, 6 wrong, 2 not found, 2 route unclear, 0 cuts on healthy leaves.
G1 6 against 7 wrong: fewer, pass. G2 0 against 2 healthy cuts: pass. G3 18 against 19 right (the lost one: seed 8 `a3_L2`, good start, route 0.89): pass. G4 `G0` cut nothing (28 route unclear); `present` ran once, with the default settings: pass.
G5 (reported): `D6G` 22 right, 3 wrong, 0 healthy cuts against `D6` 22, 3, 3.
What the check removed: all 5 records stuck to healthy leaves (route 0.46 to 0.83) and one wrong record (seed 11 `a1_R1`, 0.53). It did NOT catch the ghost record of seed 10 `a2_R2` (joint 46 mm off, route only 0.18; cut 53 mm beside the stalk with every method).
Over greenhouses 2, 3, 5 to 11 every record stuck to a healthy leaf (13 of 13) had a route above 0.30.
Reported, not a rule of this trial: on these new greenhouses option D (`D6`) did better than `present` (22 right, 3 wrong against 19, 7); on seeds 5 to 7 they were equal (14, 3 each). Most wrong points of `present` here lie past the first branch on short gaps (9 to 10 mm); option D's 7 mm limit stops them.
Recommendation (the student decides): switch the route check on (`route_cost_max` 0.30). Not tested on real data (no scan in the hand recordings).

### Amendment 30 (2026-12-22, student: "do the recommendations in order"; written BEFORE the code and before any run with it; simulation)
Basis: `waits/SUMMARY.md` (generated by `tools/a5_sim/mission_waits.py` from all recorded runs). The limits below were chosen on these runs, so these runs do not test them; the next mission does.
1. **Empty close.** The time from the close command to "closed" is measured. Shorter than **0.5 s** (`shear_empty_close_s`) = nothing was between the jaws: after the straight retract the attempt ends as "not cut", without a look.
   A longer close proves only that something was cut, not that it was the right stalk; the look after the cut stays. SIMULATION ONLY: the real shear reports the commanded angle, so the value there is 0 (= not known, no decision).
2. **One look after a cut** (camera mode). The look from the cut pose is left out; the arm goes to the close-up view that showed the stalk and looks once. What counts as "detached" is not changed.
3. **Limit on the first sight** (camera mode). When no picture shows the stalk within **5 s** after the arm has stopped (`first_sight_s`), the alignment ends as it did after 15 s: with `align_unseen` it holds the close-up's cut point, without it the next angle follows.
   A stalk that was seen keeps the full 15 s. Tolerance, number of pictures and speed limit are not changed.
| | Rule for the next mission | Limit |
|---|---|---|
| W1 | every close: "empty" or "cut something" against the simulator's list of cut leaves (independent) | 0 wrong; one wrong = the check goes off again |
| W2 | looks after a cut | at most 1 per cut |
| W3 | time in alignments that never saw the stalk | at most 8 s each |
| W4 | leaves cut, wrong cuts, healthy leaves cut | reported, no limit: 12 leaves cannot show a difference |
Expected weak point, said before the run: a stalk that becomes visible only after 5 s is now cut on the close-up's point (1 of 16 good alignments in the logs).

**Correction to amendment 30 (2026-12-22, before any run with it): rule 1 is switched OFF, also in simulation; W1 is not graded.**
- **Why:** the healthy stalks of the scene are only drawn, they have no resistance and never fall. The wrong blade closings recorded in `results.json` (real_c2, c8, c10, c11, c14, c17: nine closings) lie 0.5 to 1.7 mm from the centre line of a
  healthy stalk, eight of them on the same one. They closed "fast" only because of the simulator. On a real plant each of them is a slow, normal cut of a healthy leaf.
- **So** a fast close would tell the simulated robot "wrong stalk", which the real robot cannot know: graded missions with it would look better than the robot is. "Empty" can be used when the simulator gives healthy stalks a resistance,
  and on the real robot when the shear has a current sensor. There it still means only "something was cut", never "the right stalk".
- **Kept:** the time of every closing is logged (`shear_load`, "unknown 0.10 s"). `shear_empty_close_s:=0.5` switches the decision on for diagnosis.
- **Consequence for all earlier missions:** a wrong closing left the healthy leaf hanging, so the look after it said "still there". On a real plant a healthy leaf would be gone and the look could confirm a wrong cut. `a5_camera/CUTS.md` counts these closings as wrong cuts.
- Rules 2 and 3 (one look, limit on the first sight) are not affected.

### Amendment 31 (2026-12-22, student; before the next mission): time rule
K7 of `sim_results/a5_camera/RULES.md` is a rule from the next mission on (its amendment 5): median at most 30 s per cut leaf, no leaf over 60 s, every really cut sick leaf counts, also one the robot did not notice.
Earlier missions keep their verdicts; their times are in `sim_results/a5_camera/CUT_TIMES.md`. None of them met the limits in this scene, so a FAIL is expected until fewer attempts are lost.
