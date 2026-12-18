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

## Amendment 1 (2026-12-18, BEFORE the grading run; nothing of the method has been run on recording 112103)
1. **Order of the marks corrected.** In 37 of the 38 marked stalks the point named "edge" is farther from the branch than "joint", and the student said two stalks share one
   "edge" with different joints: the two names were clicked the other way round ("edge" = stem centre, "joint" = where the stalk leaves the stem). The surface point lies between
   stem centre and branch by definition, so the order now comes from the geometry (`tools/real_d405/marks.py`); the mark files are unchanged. This moves the true cut points by
   about 2-3 mm. Earlier gap sizes are replaced (`student_marks_gaps.json`, `student_marks_112103_gaps.json`): 112735 median 20.6 mm (was 25.2), 112103 median 14.2 mm, 8.4-31.3 (was 18.7).
   The seed is the stem-centre mark moved by up to 5 mm, as the rule intended.
2. **Frame fusion:** the depth given to the method is the median of 5 frames (k-2..k+2); the robot holds the camera still.
3. **Hidden branch:** a stalk followed clearly for 12 mm without a visible branch is answered with a cut point 9 mm past the stem surface (the student's own tape: 11.9 and 13.4 mm from
   the stem centre, minus a stem radius of about 3.6 mm). It counts as an answer and is graded by G2-G5 like any other.
4. **Vote:** 9 shifted starts; an answer needs 4 that agree within 4 mm.
5. **Direction limit:** an answer more than 35 degrees away from the hint is refused (tuning frame 930: the trace followed the main stem, a cut into the stem).
6. Disclosure: the gap sizes of the grading marks were known to me (they were measured for the simulated plants) when the 9 mm and the 8 mm smallest believed gap were set; both
   numbers come from the tuning recording and the student's tape, not from the grading marks, but the knowledge cannot be undone.
**Expected weak point, stated before the run:** G1. On the tuning recording 3 of 14 stalks are closer than the camera can measure (under 7 cm) and 3 are covered by a leaf.

**Frozen method: commit `e9ad471`.** Grading command: `eval_tracer.py 20261217_112103.db3 student_marks_112103.json grading_112103.json --fuse 2 --seed 1`, once.

(The line above was saved only after the run, because the commit command failed on a flag; the frozen code itself, `e9ad471`, was committed before the run.)

## Grading result (2026-12-18, recording 112103, one run, `grading_112103.json`): **G1-G5 PASS**
| Rule | Result | Verdict |
|---|---|---|
| G1 answers | 18 of 24 (75%) | PASS |
| G2 cut point | median 2.21 mm, 94% within 6 mm | PASS |
| G3 inside the gap | 89% | PASS |
| G4 blade direction | median 5.8 deg | PASS |
| G5 more than 10 mm off | 5.6% | PASS |

Reported only (after the grading, nothing changed): two other random seeds also pass G1-G5. Run time 1.6-1.9 s per stalk on the loaded laptop at low priority, not measured on the robot computer.
**Limits:** the 24 marks are repeated views of a handful of different stalks (mostly one junction seen from frame 150 to 430), one field, one day: the sample of plants is small.
The one answer more than 10 mm off (frame 190) starts the stalk 13 mm too late. Early frames (30-110) and frame 510 give "look again". The seed point and the leaf direction were
taken from the student's marks with added error, not from best.pt and the stem finder; that chain is tested next, in the gateway. Recording 112103 is now used: it cannot serve as an unseen exam again.
