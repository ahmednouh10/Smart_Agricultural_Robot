# Work report, 2026-12-16 (steps 3 and following)

Everything here is **proved in software only** (MuJoCo and the simulated ESP32s). No real ESP32 or motor has run it.

## Step 3: honest actuators, two ESP32s, wrist encoder

**In one sentence:** the arm now reaches and cuts accurately through the real two-board software; the base drives but surges and rolls back, and the cause is the command, not the motor gains.

**Why we needed it.** The older simulation moved the joints with ideal motors. Real steppers can lose steps, servos sag and the link has a delay. We had to know if the robot still works with those.

**Results** (full tables: `ros2_ws/sim_results/mujoco_two_boards/SUMMARY.md`)

| Question | Answer |
|---|---|
| Does it cut? | Yes, 2 of 2 leaves in the first test cut, tip error 0.34 and 0.26 mm (limit 2 mm). Here the simulator's true position replaced the camera |
| How accurate is the arm? | 12 of 12 test targets pass, largest error 0.56 mm. Approaches without the path check: 54 of 54 within 0.6 mm. With the open-loop wrist it was 26 of 54 within 2 mm |
| Does the normal 5 mm path check pass? | No, 0 of 54. The arm follows 30 ms late by design and the controller calls that an error. Step 5 |
| Are steps lost? | No, none in any valid run |
| Does the base steer? | Yes: turn radius, steering angles and dead-point margin pass. Motor load peaks at 55 % of the limit curve, the rule is 50 % |
| Does the base drive? | Steady speed, ramp and odometry pass. Starting and stopping do not: at 0.2 m/s it peaks near 0.34 m/s, and after "stop" it rolls back about 4 cm |
| What if the Pi freezes for 0.5 s? | The robot stops by itself in 0.47 s. When the Pi is back, it rolls backwards at up to 0.14 m/s. Not safe enough, step 5 |

**Why the base surges and rolls back.** The speed command jumps in one step. The ESP32 limits the acceleration, so the wheels fall behind the planned position and then run too fast to catch up. On a stop they pass the planned position and return to it.

**Predictions written before the runs:** (a) path check still fails: right. (b) Wrist error at rest below 0.365 deg: right, 0.29 deg at most. (c) The targets that failed on the wrist now pass: right.
(d) The base is unchanged by the second board: cannot be judged, the one-board base campaign was never analysed.

**Bugs found and fixed:** a simulator error that made the steering motor lose steps and the physics diverge (A11); three faults in the test tools, so the freeze test and the test cut ran for the first time (A13); a counter that rolled over in the report.

**Limits.** 7 of 17 sensitivity cases flip a verdict, mostly the motor load of one target (25), which sits at its limit. 0.10 mm of belt play alone pushes that target over 2 mm, so belt tension matters on the real arm.

**For the student**
1. Drive gains (CANDIDATE): I recommend **not** approving them yet. Smooth the command first (step 5), then judge them.
2. Accept amendments A8, A9, A11, A12 and A13? I recommend yes. None of them relaxes a pass limit.
3. From the electrical team: which axis is on which board, the encoder model, and how it is read (several AS5600 chips share one I2C address).

## Step 4: the IMU

**In one sentence:** the Pi now receives tilt and rotation data on `/imu/data`, with the errors a cheap sensor has, through the same serial path as on the real robot.

**Why we needed it.** Wheel encoders cannot tell when a wheel slips, so step 6 needs a second source for the heading.

**Results** (`ros2_ws/sim_results/imu_model/SUMMARY.md`): all rules I0 to I10 and both deliberate-error controls pass.
- 100 samples per second, longest gap 28 ms. The values arrive 3 ms late, 10.5 ms with the sensor's own filter.
- If the base ESP32 goes silent, the values become "invalid" instead of repeating the last ones.
- All other models and robot descriptions are unchanged.

**What it teaches for step 6**
- The raw sensor drifts by 60 deg in one minute while the robot stands still, with the assumed offset of 1 deg/s. Measuring the offset for 5 s at rest and subtracting it leaves 0.4 deg. So the robot should measure the offset at every stop.
- In the test, the robot drove half off the ramp edge (my route, not a fault). One rear wheel spun and the robot stood still, because one motor drives both wheels through an open differential. The wheel encoders report that as driving.

**Choices made while the student was away (change any of them):** IMU at the centre of the base with its axes along the robot; error values of an MPU-6050-class sensor, from memory; no filtering or offset removal before step 6.
**Needed:** the IMU part, its place and the direction of its axes.

## Step 5: smooth motion

**In one sentence:** the arm now passes every motion rule on all 54 cut approaches, and the base no longer surges or rolls back; two base rules still fail, with known causes.

**Why we needed it.** In step 3 the base overshot its speed by up to 70 %, rolled back after every stop, and the normal path check aborted every cut approach.

**What was built** (no approved gain and no joint limit changed)
- **Base:** the Pi ramps the speed instead of sending it in one step. After a stop or a Pi freeze the robot continues from where it *is*, not from where an old command wanted it.
- **Arm:** the same paths with a new timing that has no jerks. Cost: about 0.1 s per free move; cut approaches are 0.1 s faster on average.
- **Path check:** it now knows that the arm is 35 ms late on purpose. The 5 mm tolerance is the same.

**Results** (`ros2_ws/sim_results/motion_quality/SUMMARY.md`)

| | Step 3 | Step 5 |
|---|---|---|
| Cut approaches that finish with the path check on | 0 of 54 | 54 of 54 |
| Largest tool error at the cut point | 0.59 mm | 0.48 mm |
| Furthest from the straight cut line | 5.5 mm | 1.5 mm |
| Highest motor load (limit 50 %) | 69 % | 42 % |
| Transits passing every rule | 0 of 23 | 23 of 23 |
| Steering motor load (limit 50 %) | 55 % | 32 % |
| Backward speed after a 0.5 s Pi freeze | 0.14 m/s | 0.001 m/s |
| Test cut | 2 of 2 | 2 of 2 |

| Rule | Verdict |
|---|---|
| M2 Pi freeze, M4 approaches, M5 deliberate error, M6 transits, M7 test cut | PASS |
| M1 base drive | **FAIL, full tanks only.** It speeds up at 0.44-0.48 m/s2 (limit 0.44) and the hill start asks for slightly more torque than the motor has. Empty tanks pass |
| M3 base steering | **FAIL by 18 ms**, only on a full 30 degree step (3.99 s, limit 3.97 s). Everything else passes |

**Four hidden faults found on the way, all fixed. They would have been on the real robot too:**
1. Commands were stamped with a slightly wrong time. 5 millionths of a second of scatter already looks like too much acceleration to the ESP32.
2. Every new arm move started with a tiny jump, from the last command to the measured position.
3. The estimate of the ESP32 clock could be wrong by up to 5 ms, because messages wait in the Pi's serial buffer.
4. Linux could interrupt the Pi between two clock readings, about once a minute.

The campaign ran twice. The first attempt failed four rules; its results are kept in `iteration1/`, and no rule was changed in between.

**For the student**
1. **Drive gains:** they suit an empty robot. With full tanks they let it fall behind and then catch up. Options: accept it, or tune them again for both loads. I recommend tuning again, after the electrical team confirms the motor driver.
2. **Steering limit (M3):** the 3.97 s was calculated with the ESP32's emergency speed. With the planning speed it would be about 4.3 s. I recommend correcting the limit.
3. **Smoothing of 0.10 s:** a longer one is gentler on the belts but costs the same time again on every move, out of your 4 s per leaf.

**Limits**
- The new arm timing is switched off in the mission simulation, so the accepted mission results do not change. It is on only with `real_robot.yaml`. No launch file starts the complete mission on the real robot yet.
- One test still fails on purpose: it replays the planner's *old* timing. The same test with the new timing passes.
- Not done: finishing moves from one side against belt play, and two-pass homing. Both need the real belts and limit switches (step 10).

## Step 6: cutting with the camera only

**In one sentence:** with only the camera (best.pt and depth) and no ground truth, the robot cut 33 of 36 sick leaves in three graded runs, with no wrong cut and no safe stop; this is proved for the clean simulated scene only.

**Why we needed it.** Until now the simulator told the robot where the leaves were. A real robot has to find them itself.

**What was built**
- **Scan:** wide views find the main stems, then aimed and steep views per height band let best.pt mark the sick leaves.
- **Close-up:** a camera view from nearby measures the stalk and chooses the cut point, 4 to 5 cm from the stem.
- **Alignment check:** 4 measurements in a row must agree before the blade moves in.

**Results** (generated: `ros2_ws/sim_results/a5_camera/CAMPAIGN.md`)

| | Run 1 | Run 2 | Run 3 |
|---|---|---|---|
| Sick leaves cut | 11 of 12 | 11 of 12 | 11 of 12 |
| Wrong cuts, safe stops | 0, 0 | 0, 0 | 0, 0 |
| Close-up error, median | 1.35 mm | 1.34 mm | 1.36 mm |
| Close-up error, largest | 2.43 mm | 2.21 mm | 1.65 mm |
| Rules K2-K6 | PASS | PASS | PASS |

Other runs, for completeness: `cam_g1` was stopped for a pause (not complete), `cam_diag2` was a diagnostic run (12 of 12). Neither counts.

**What failed**
- **Leaf a3_R1 was missed in all three runs.** best.pt does not mark it in the steep views that were checked, so this is a recognition miss, not a stalk or arm problem.
- **Two first attempts in run 3** failed because the stalk was not found in the close-up. Both leaves were cut later.
- **It is slow:** about 30 minutes for a row of 12 sick leaves. One cut takes about 20 s; most of the time goes to the scan.

**Limits**
- The stalk is measured as a straight, round, visible cylinder. Real stalks are bent, not round and often hidden. The student rejected this as a basis for the real robot; it is now the baseline to beat.
- Ideal depth, one scene, one lighting. Nothing ran on the real robot.

**Next: a learned stalk finder.** Idea from Ci et al. 2023 (arXiv 2311.04699): a network marks the joint and the stalk in the colour image, depth makes it 3D. Ours keeps best.pt for the sick
leaves, and uses a bent 3D curve and a precise close-up of the 2 cm around the cut. Training data found: Tomato Greenhouse Dataset (github.com/akshaykburusa/tomato_greenhouse_dataset,
CC BY 4.0), 756 real greenhouse images, 550 of them with leaf stalks, 1484 stalks labelled with keypoints.
