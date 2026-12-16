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
