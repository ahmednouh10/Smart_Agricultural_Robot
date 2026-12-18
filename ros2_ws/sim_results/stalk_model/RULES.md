# Stalk finder (second model): rules

**Written 2026-12-16, before the first training.** Approved by the student on 2026-12-16 ("begin training"). best.pt is not changed: it still decides which leaf is sick. This model answers one question:
where are the joint and the stalk of a leaf.

**Data:** Tomato Greenhouse Dataset (github.com/akshaykburusa/tomato_greenhouse_dataset, CC BY 4.0, must be credited). Only the 550 images with labelled leaf stalks. The other 206 are left out,
because nothing says whether they have no stalks or were only not labelled.
**Keypoints:** Mtop, JP (joint on the stem axis), Mdown, edge (stalk leaves the stem), Pd (next labelled point on the stalk).

**Split by recording, not by image** (neighbouring frames are nearly the same picture):
- exam (test): `test_jordy_frame-*` and the recordings 1690535*, 1690548*;
- val (chooses the best training pass): the recordings of 2023-09-01 and 1690474*;
- train: all others.
The exam images are used once per finished model. No setting is chosen with them. Assumption: different file name groups are different recordings.

| Rule | What (exam images, confidence 0.25) | Pass | Source |
|---|---|---|---|
| T1 | Labelled stalks that are found (joint within 10 % of the labelled box diagonal) | at least 70 % | [P] |
| T2 | Of the found ones: joint within 5 % of the box diagonal | at least 80 % | [P]; Ci et al. 2023 report 89 % for fruit stalks |
| T3 | Of the found ones: direction of the first stalk piece in the image (edge to Pd), median error | at most 10 degrees | [P]; Ci et al. report 10 to 11 degrees in 3D |
| T4 | Found stalks without a label | reported | many background stalks are not labelled, so this is no error rate |

**What these rules do not show:** distance accuracy in mm (the photos have no depth), and how the model does on the student's plants and camera.

## Amendment 1 (2026-12-16, before any exam result): real data decides
The student: "I am not designing for the simulation I'm designing for the real world".
- The exam stays on real photos only. Simulated pictures are an extra for training, and they are kept only if the score on the REAL val photos rises compared with training on real photos alone.
- Points further along the stalk (needed for the bend and for the cut 4 to 5 cm out) must be labelled on real photos too. The dataset's outlines end at the point Pd (median reach 1.08 times the distance edge to Pd),
  so they give thickness and the first part of the bend, not the cut region.
- A result from the simulated scene is reported as "simulation only". It never counts as proof for real plants.
- Accuracy in mm on real plants stays unproven until there are recordings of the real D405 with a hand-measured cut point.

## Log
- 2026-12-16: `real_s960` (real photos only, yolo26s-pose, 960 px, stopped by itself). Exam run once: `exam_real_s960_test.json`, T1 T2 T3 PASS. Split by size (description only): `exam_real_s960_test_by_size.json`.
  The exam photos are other recordings than the training photos, but from the same public dataset, so this does not prove the score for the student's plants.

## Amendment 2 (2026-12-17, before training): second model for the cut rule "between the main stem and the first side branch"
Student, 2026-12-17: cut between the main stem and the first side branch; retraining approved. Points (5): Mtop, JP, Mdown, edge, **FB** (first side branch, new). The real greenhouse photos
teach the first four (their Pd is dropped); FB comes from automatically labelled pictures of the realistic scene (`tools/stalk_model/sim_labels.py`, exact points from the scene file).
**Exam on REAL pictures only:** frames of the student's field recording 112735 (not used for training), JP / edge / FB marked by hand by me, a sample shown to the student.
| Rule | What | Pass | Label |
|---|---|---|---|
| T5 | Stalks found on the real field frames | at least 60 % of the marked stalks (joint within 10 % of the box diagonal) | [P] |
| T6 | First branch point (FB) on the real frames, where found | median error at most 4 mm in 3D (depth of the frame), 80 % within 6 mm. Reason: the gap is 15-30 mm and the closed blades are about 10 mm wide, so the cut point may be off by about 4-5 mm | [P] |
| T7 | Cut point (middle of edge and FB) in the realistic scene | median 3D error at most 3 mm against the scene file, 12 target leaves x several views | [P], simulation only |
| T8 | The greenhouse-photo exam of T1-T3 | no more than 5 points worse than `real_s960` on T1, T2 | [P] |
Simulated pictures stay in the training only if T5/T6 on the real frames are better than with the real photos alone (amendment 1).

## Amendment 3 (2026-12-17, AFTER the first exam result): T5 box as the rule says
The exam script first measured the joint distance against the box of the three marks + 40 px; T1-T3 and the training labels use a box that includes 2 cm of main stem above and below the
joint. With the small box the present model (`real_s960`) found 0 of 14 (`exam_marks_real_s960.json`, kept); its nearest joints were 20-45 px away with confidence 0.84-0.96 on 5 stalks.
The script now uses the box the rule describes. T5 and T6 thresholds unchanged.
- 2026-12-17/18, `fb_mix_s960` (real greenhouse photos + 750 simulated pictures 0.10-0.30 m, started from `real_s960`, 100 passes): greenhouse-photo exam T1 0.899, T2 0.946 (better than
  `real_s960`: 0.843, 0.960 -> T8 PASS); **student's marks: T5 FAIL, 0 of 14 found (also at confidence 0.10), T6 not measurable**. Picture check: it finds few, small, distant stalks; the
  marked stalks are close (7-14 cm) and their main stem often lies sideways, unlike all training pictures (upright stems, 10-60 cm).

## Amendment 4 (2026-12-18, AFTER that result): closer simulated pictures, any stem direction
Change: simulated pictures at 0.06-0.18 m from the joint (was 0.10-0.30), training with random rotation up to 180 degrees and vertical flips. The second exam on the SAME marked frames
is no longer independent (the change was chosen after looking at them): it is reported as "informed". An independent exam needs marks on recording 112103 (other camera angles), asked
from the student; until then T5/T6 verdicts are provisional.
- 2026-12-18, `fb_mix2_rot` (+ 750 close-up simulated pictures, rotation 180, 60 passes from `fb_mix_s960`): greenhouse photos T1 0.866, T2 0.944 (T8 PASS). Student's marks, INFORMED exam:
  **T5 FAIL 6 of 14 (0.43), T6 FAIL: first branch 33-73 mm off (median 37)**; edge point 2-4.5 mm off. Picture check: at the marked junctions two stalks leave the main stem (up and down);
  the model finds the upper one and puts its first branch there; it never detects the marked lower stalk, which carries the black tape exactly between edge and branch. Letting
  overlapping detections through (iou 0.9) changes nothing. Two gaps to the real plants: (1) simulated junctions have one stalk, real ones often two; (2) the taped exam stalks hide
  the part the model must see. A fair exam needs marks on recording 112103 (no tape), asked from the student.
- 2026-12-18, **independent exam** on the student's marks of recording 112103 (no tape; 24 stalks on 13 frames, `real_results/d405_field_2026-12-17/student_marks_112103.json`;
  gap stem surface -> first branch median 18.7 mm, 6.8-23.5 mm): **T5 FAIL for all three models, 0 of 24 found** (`exam_marks112103_*.json`). Their nearest joints are 64-426 px from
  the marked ones; they detect other, small, distant stalks. Conclusion: neither the greenhouse photos nor the simulated pictures teach the model what close field stalks look like.
  Real close-up field pictures with marks are needed for TRAINING, not only for the exam.

## Amendment 5 (2026-12-18, before training): train on the student's real frames, exam on the other recording
Student, 2026-12-18: no new recordings possible; "How about training on real photos and images if this data is not enough?". Public 2D sets with stalk / joint marks beyond the Tomato
Greenhouse Dataset were not found (searched; TomatoWUR / TomatoPGT are 3D point clouds). The student's marks are multiplied by following each marked stalk through +-20 neighbouring frames
(optical flow with forward-backward check, `tools/stalk_model/track_marks.py`): recording 112735 -> 502 frames, 112103 -> 472 frames (918 stalks). Checked by eye on frames 20 away.
**Model A**: greenhouse photos + tracked frames of 112735 -> exam T5/T6 on the marks of 112103. **Model B**: greenhouse photos + tracked 112103 -> exam on the marks of 112735 (taped stalks).
Selection only on the greenhouse-photo val split; the exam recording is never seen in training. Same thresholds (T5 >= 60 % found; T6 median <= 4 mm, 80 % within 6 mm).
Known limit: about 38 different stalks of one field; a pass shows the method works on these plants, not that it generalises to every greenhouse.
- 2026-12-18, amendment 5 results. **Model A** (greenhouse photos + tracked 112735): exam on 112103 **T5 FAIL 0/24**; on its own training recording 14/14, first branch median 1.1 mm,
  90 % within 6 mm; greenhouse photos T1 0.873, T2 0.953. **Model B** (greenhouse photos + tracked 112103): exam on 112735 **T5 FAIL 1/14**; on its own training recording 24/24,
  first branch median 0.5 mm, 96 % within 6 mm; greenhouse photos T1 0.836, T2 0.933.
  Conclusion: the method learns the stalks it is shown to about 1 mm (well inside the 4 mm rule), but 14-24 stalks of one recording do not carry over to other plants of the same field.
  The amount and variety of real close-up field data is the limit, not the model. No verdict PASS for T5/T6 on unseen plants.
