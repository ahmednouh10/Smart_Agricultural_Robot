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
