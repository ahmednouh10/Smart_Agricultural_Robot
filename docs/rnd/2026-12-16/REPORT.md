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
