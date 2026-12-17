# First real D405 recordings (tomato field, 2026-12-17): what is measured

**Written 2026-12-17, before any measurement on these recordings.** Real data, not simulation. Recorded by the student with RealSense Viewer.
Files (not in git, 7.5 GB): `~/datasets/d405_tomato_field/20261217_112103.db3` (544 frame pairs) and `20261217_112735.db3` (1285). D405, firmware 5.17.0.10, 848 x 480 at 30 Hz,
depth unit 0.1 mm, auto exposure, Visual Preset 0, no post-processing in the recording. The last part of each file is damaged (not closed cleanly); everything before it is used.
The colour image comes from the left imager: 0.01 mm from the depth origin, rotation below 0.3 degree. Colour pixels are matched to depth pixels with the two calibrations only.

| Rule | What | How | Label |
|---|---|---|---|
| F1 | How far the plants were | median depth of all valid pixels, per frame | reported |
| F2 | Depth on the stalks | stalk model (real_s960, confidence 0.25) on every 10th frame; share of valid depth pixels along the first stalk piece (joint edge to Pd) | reported |
| F3 | Depth noise against the camera model | spread around a fitted plane in 7 x 7 pixel patches on smooth surfaces (leaf blades), compared with the stereo model of the simulation (0.08 pixel) at the same distance | reported; replaces an ASSUMED value |
| F4 | Holes | share of pixels without depth, whole picture and within 3 pixels of a depth jump | reported; replaces an ASSUMED value |
| F5 | Models on real field pictures | number of stalks (stalk model) and sick-leaf boxes (best.pt) per frame; pictures for a visual check | reported. No labels: no accuracy number |
| F6 | Cut point against the black marks | waits for the student's notes (which leaf, distance of the mark from the joint) | pending |

**What this cannot show:** accuracy in mm of the stalk model (no true positions), whether the robot can reach these stalks, how the plants look in a greenhouse (this is an open field).

## Amendment 1 (2026-12-17, after the first results): what the marks are, F6 measured by hand
Student: the leaves were picked at random (healthy or sick not known), so F5 is not a false-alarm count. The black mark = the point where the student would cut (no fixed distance);
recording 112735 is the one with marks, 112103 without (other angles). Marks shown by the student at frames 0, 240, 427, 855, 1283 of 112735.
F6 is now: distance from the joint to the middle of the mark, measured in 3D with the depth. The two points were picked by hand in the colour picture (`tools/real_d405/manual/`),
so the result depends on where the joint is put (here: the centre of the crossing stalk). Picking error about 2 px = 0.4 mm per point, depth error below 0.2 mm.
Result: frame 240: 11.9 mm, frame 855: 13.4 mm (`marks_measured.jpg`). Frames 427 (same mark as 240) and 1283 not measured yet.
- 2026-12-17, the student's annotated picture (`~/Assem6_urdf/marks_measured.png`, red = main stem, green = leaf stalk with the mark, blue = a side branch on that stalk): the mark is put
  BETWEEN the main stem and the first side branch, so that one cut removes the stalk with its branch. Frame 240, measured with depth (points by hand):
  main-stem surface -> middle of mark 9.4 mm; main-stem surface -> side branch 19.4 mm. The gap available for the blades is about 19 mm, the mark is in its middle.
