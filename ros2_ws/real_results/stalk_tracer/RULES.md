# Cut point and blade direction from depth, without training (step 6): pass rules

**Written 2026-12-18, before any code.** Student, 2026-12-18: "go in order from step 6. We need to find a solution to the cutting point and pose estimation. There is no edits
on the model best.pt". The learned stalk model does not find unseen real plants (`sim_results/stalk_model/RULES.md` amendment 5). This method needs no training:
it follows the stalk in the D405 depth image from the main stem (cross-sections along the stalk: the stalk is a thin run of pixels at its own depth), finds where it
leaves the stem surface (edge) and where its width jumps or it splits (first side branch). Cut point = middle of edge and branch in 3D; blade normal = the stalk
direction between them (the blades cut straight across the stalk).

**What the method is given** (stand-ins for what the robot knows before the close-up view; stated, not hidden):
- a seed point near the joint: the student's joint mark moved by a random offset of up to 5 mm in the image plane (seeded) - the robot's coarse estimate from the
  stem finder and the height band;
- a direction hint: the 2D direction from the joint to the student's branch mark, turned by a random angle of up to 25 degrees - the robot knows where the sick leaf
  (best.pt) is, and the stalk leads toward it.
It is NOT given the edge, the branch or the distance to the branch.

**Data:** the student's real D405 recordings and marks (`real_results/d405_field_2026-12-17`). **Tuning: recording 112735 only** (14 marked stalks, tape on the stalk).
**Grading: recording 112103** (24 marked stalks, no tape), run once with frozen settings; the commit of the frozen method is recorded before the grading run.
Truth: the marks lifted with the frame's depth (median of 7 x 7 valid pixels). Simulation is not used.

| Rule | What | Pass | Label |
|---|---|---|---|
| G1 | Answers | an answer (or an honest "look again") for every stalk; answers for at least 60 % of the marked stalks | [P] |
| G2 | Cut point | median 3D distance to the marked cut point (middle of edge and branch marks) at most 4 mm, 80 % within 6 mm | [P] same as stalk model T6 |
| G3 | Inside the gap | the cut point lies between the marked edge and branch (projection on the marked stalk at 15-85 % of the gap, and within 4 mm of it sideways) for at least 80 % of the answers | [P]: what the blades need |
| G4 | Blade direction | median angle between the found and the marked stalk direction at most 15 degrees | [P] |
| G5 | Wrong confident answers | answers more than 10 mm from the marked cut point: at most 10 % of the answers | [P]: a wrong cut is worse than "look again" |

Reported: run time per stalk, the same numbers on the tuning recording, failures by cause (no depth, lost the stalk, no branch found).
**What this cannot show:** finding the joint without the seed; the leaf chosen by best.pt; plants other than this one field; accuracy of the robot's motion to the point.

## Progress log (2026-12-18, tuning recording 112735 only; grading recording 112103 NOT run yet)
Method in development (`greenhouse_perception/stalk_tracer.py`). Tuning results: single frame 7 of 14 answers, cut point median 6.4 mm, 71 % inside the gap;
fusing frames k-2..k+2 (robot holds the camera still): 7 answers, median 3.4 mm, 57 % within 6 mm, 71 % inside; k-4..k+4: 9 answers, 3.7 mm, 56 % inside.
Main failure: long depth holes along the stalk (tape, shadows) -> "lost the stalk". Drawn-scene positive control: clean scene PASS, scene with a depth hole FAIL (open).
Not frozen; the grading run waits until the method is frozen and its commit recorded here.
