# Finding the cut point: trace from the leaf back to the stem

**Date:** 2026-12-19. **Status:** approved by the student (2026-12-19). **Size:** a small change (one new way to start the trace, one change in how angles are ranked).

## Why
The camera mission cuts 3 to 4 of 12 sick leaves (simulation, `real_c11`, `c13`, `c14`). Of 17 chosen leaves 11 were cut; only 22 of 109 close-up pictures gave a cut point.
The trace starts at the joint on the main stem, which the scan knows up to 15 mm wrong when the stem leans. The same scan knows a point on the stalk 3 cm from the stem to 1 to 6 mm
(sick leaves found in `real_c13` and `c14`). On the student's real recordings the same tracer, started within 5 mm of the stem centre, answered on 18 of 24 stalks with a median error of 2.2 mm.

## Goal
More chosen leaves cut correctly, without blade closings on a main stem. The student's target: about 70 % correct is enough for now, something that works in practice (read as: of the leaves the robot picks).

## Not in this change
- Choosing leaves (a leaf marked only once, a healthy leaf marked twice). This is the next topic and has its own design.
- `best.pt`, controller gains, robot hardware, the cut rule, the base position.
- Leaves whose stalk shows from no reachable angle (a2_L1, a3_R1).

## Approaches considered
| | Approach | Gives up | |
|---|---|---|---|
| A | Trace from the leaf back to the stem | does not help when leaves cover the stalk | **picked by the student, 2026-12-19** |
| B | Combine all angles into one small 3D model | more work; blending the scan pictures failed for the stem on 2026-12-19 | |
| C | Train our own stalk model | needs many more marked real close-ups; no new recordings possible now | |

## How it works
1. **Keep the known piece.** The scan already follows each sick leaf back to the stem. The part of that path between 15 and 45 mm from the stem is stored with the leaf. Today it is thrown away.
2. **Start there.** In the close-up, look for a thin run (stalk width 2.5 to 12 mm) within 10 mm of the stored piece, at about the same depth.
3. **Walk toward the stem** with the existing method (strips, best chain of narrow runs, nine shifted starts that must agree).
4. **Stop at the stem:** where the thin run meets something wider that also continues up and down. No stored stem position is used. If the walk ends without meeting a stem, there is no cut and the next angle is tried.
5. **Cut point:** halfway between the stem and the first side branch, the student's rule. The first side branch is the last one passed before the stem.
6. **Angles:** prefer the ones that show the stored piece long and beside the stem, not in front of it (a2_L2 pointed straight at the camera in most pictures).

The present tracer stays unchanged (it passed its test on real photos) and is used when the new one gives no answer, with the present rules. A setting switches the new one off.

## Trial before any mission (saved pictures only)
Pictures: 130 saved close-ups. `real_c11` and `c13` (74) to set it up; `c14` and `c15` (56) are used once, at the end. All four show the same plants, so this is a check, not a proof. Three draws of camera noise per picture.
Then the student's marked real recordings. `112103` was already used for grading the present tracer, so there it can only show that nothing got worse.
A cut point is **good** when it is within 8 mm of the ideal point and on the piece between the stem and the first side branch.

**Continue only if all four hold on `c14` and `c15`:**
1. at least 1.5 times as many pictures with a good cut point as the present method on the same pictures;
2. at least 80 % of the answers on sick leaves are good;
3. no answer nearer than 9 mm to a main stem's axis;
4. at least one more sick leaf with a good answer than now.

**And on the real recordings:** started 3 cm out with an error of up to 6 mm, at least as many answers as the present tracer on `112103` (18 of 24) and a median error of at most 4 mm.

If one fails: stop, report, no mission, and back to choosing between B and C. These limits go into `RULES.md` before the trial.

Step 6 of "How it works" (the angles) cannot be judged on saved pictures. It is checked by rendering the new angles on the recorded plants, and then by one mission.

## Weak points I expect
- A leaf covering the last centimetres before the stem stops the walk. Then the next angle has to show it.
- Another stalk crossing in front can lead the walk away. The nine starts and the "must meet a stem" rule are there for that.
- On the real robot the stored point will be less exact than in simulation (leaves move, the arm has its own error). The 10 mm search is meant to cover that; it is not yet measured on hardware.

## Left to the builder
Names, file layout, the exact strip length, how "wider and continues up and down" is measured, unit tests.
