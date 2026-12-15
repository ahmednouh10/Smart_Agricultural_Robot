# Autonomous Greenhouse Leaf-Trimming Robot: ABET presentation script

Technical talk, 15 slides, about 15 minutes spoken. For a 10-minute slot, drop the slides marked *(optional)*.
Each slide gives **On the slide** (what to show) and **Say** (the spoken text). Diagram numbers refer to the
architecture page `docs/architecture/proposed_a5/index.html`.
Every number in this script is traced to its evidence file in the table at the end. Do not change a number without changing its source.

---

## Slide 1. The problem (45 s)

**On the slide:** a tomato row with diseased lower leaves; the robot render; one line: *"Find, localise and cut diseased tomato leaves autonomously, safely, within a fixed time per leaf."*

**Say:**
> Fungal diseases such as early blight, late blight and septoria spread from infected leaves to the rest of the plant.
> Growers control them by removing those leaves by hand, plant after plant, which is slow, repetitive work.
> Our project is a mobile manipulator that does this task: it drives along a greenhouse row, detects diseased leaves with a camera,
> computes a cut point on the leaf stalk in 3D, cuts it with a shear, verifies the leaf has fallen, and moves on.
> In this talk we go through the requirements, the design of each subsystem, the control system from the mission logic down
> to the motor pulses, and how we verified each part.

## Slide 2. Requirements and constraints (1 min)

**On the slide:** two columns.

| Requirements | Constraints |
|---|---|
| Accuracy at the tool: 2 mm at every goal | Mechanical design fixed by the CAD: no added joints or parts |
| Path accuracy on the cut approach: 5 mm | Compute: Raspberry Pi 4 on the robot; AI on an NVIDIA GPU computer |
| Time per leaf: motors ≤ 4 s; with camera checks 10 s target, 15 s hard limit | Parts sourced locally (Egyptian suppliers), cost-driven motor choice |
| Contact force on the approach ≤ 1 N | Base must stay parked while the arm works |
| Safe stop on any fault; hard-wired emergency stop | Total mass about 35.6 kg; reach 0.557 m sideways, 0.858 m high |

**Say:**
> We fixed the requirements before designing. Accuracy: the tool must reach its goal within 2 mm, and stay within 5 mm of
> the straight line during the cut approach. Time: the motors alone must complete a leaf in 4 seconds; with the camera
> checks, we target 10 seconds and never exceed 15. Contact force on the approach is limited to 1 newton.
> The constraints shaped every decision: the mechanical design was frozen in CAD, so problems had to be solved in
> software and control, not by adding hardware. The robot computer is a Raspberry Pi 4, parts are sourced locally,
> and the base stays parked while the arm works, so moving the base is never used to fix an arm problem.

## Slide 3. System architecture (1 min)

**On the slide:** Diagram 1, the five layers.

**Say:**
> The system has five layers, and each one runs at the rate its job needs.
> At the top, the operator station starts, confirms and resets the mission.
> The perception computer runs the neural network on an NVIDIA GPU and produces cut targets in 3D.
> The main controller, a Raspberry Pi 4 running ROS 2, holds the mission manager, the motion planner and a 100 Hz
> real-time control loop.
> Below it, two ESP32 microcontrollers, one for the arm and one for the base, run the motor-level loops at 1 kHz, and at the bottom are the motors and sensors.
> The key design choice is the split between the Pi and the ESP32s: the Pi decides *what* to do, and the ESP32s guarantee
> *how* the motors move, with hard timing that does not depend on a busy Linux computer.

## Slide 4. Mechanical design and actuator sizing (1 min 15 s)

**On the slide:** robot render with labels; actuator table (lift, shoulder, elbow: NEMA 17 steppers through 3:1 belts and a T8 lead screw; wrist pitch MG995 servo; shear FT5835M servo; drive SG775 DC motor through a 2:1 open differential; steering NEMA 17 on a nut-driven linkage).

**Say:**
> The base is a car-like Ackermann platform with one DC drive motor and a 2:1 open differential to the rear wheels.
> The arm has four degrees of freedom: a prismatic lift, shoulder and elbow rotations in the horizontal plane, and a wrist
> pitch, with the camera and shear on the wrist.
> We sized every actuator from a model of the loads. For the drive, the model gave 2.85 N·m rated torque at 37 rpm.
> We validated that model in 52 simulation runs: all 26 independent comparisons agreed within 3.1 percent.
> The bevel gears and differential pass an ISO 10300 strength check with a safety factor of at least 2.8.
> For the arm, the steppers are loaded to 41 percent (shoulder) and 22 percent (elbow) of holding torque at the speed and
> acceleration limits we set, 1.5 rad/s and 2 rad/s². These limits are the envelope the motors were sized for.

## Slide 5. Kinematics, singularities and motion generation (1 min 30 s)

**On the slide:** arm schematic (P-R-R-R); the singularity map with det J = a·b·sin φ; the damped least-squares formula
q̇ = Jᵀ(JJᵀ + λ²I)⁻¹(ẋ + K·e).

**Say:**
> A 4-DOF arm cannot reach an arbitrary 6-DOF pose, so we control the four task coordinates it can: x, y, z and the
> cutting pitch. We derived the inverse kinematics in closed form. It returns both elbow branches, solves in about
> 36 microseconds, and its round-trip error over 20,000 poses is at machine precision. We packaged it as a plug-in for the
> MoveIt motion planner, and it matched the reference solver exactly on 29,790 of 29,790 test poses.
> The Jacobian determinant reduces to a·b·sin φ: the arm is singular when fully stretched, at 0.559 m reach, and when
> folded, at 0.164 m. It is best conditioned near 0.41 m. The weak direction is radial, which is exactly the direction
> of the cut approach. So near full reach, a straight-line cut demands elbow speeds above the limit.
> We handle this with damped least squares: the joint velocities follow the tool path, and a variable damping term
> bounds them near the singularity. We calibrated the damping on 300 independent approaches at 40 settings.
> We compared four motion-generation strategies on 30 benchmark targets. The planner-only approach achieved 14 of 30,
> because a generic planner cannot hold the cutting pitch on a 4-DOF arm. Our final method uses closed-form IK for
> the goals, a sampling-based planner only for the collision-free path, and damped least squares for the timing. It
> achieved 27 of 30 including the speed and acceleration limits; the failures are concentrated near full reach.

## Slide 6. Dynamics analysis *(optional)* (1 min)

**On the slide:** inertia-ratio and coupling numbers; tool-force sensitivity bar (1 N vs 2 N).

**Say:**
> We computed the arm dynamics with the recursive Newton–Euler, articulated-body and composite rigid-body algorithms,
> built from the same physics model the simulator runs. We cross-checked them against the simulator: they agreed to
> about 10⁻¹⁴, and a deliberate 1 percent mass error was detected, which shows the check is sensitive.
> Two findings changed the control design. First, the textbook assumption that high gearing gives constant inertia and
> independent joints does not hold here: the gear ratio is only 3, the load-to-rotor inertia ratio is about 1,900 to 1
> at the shoulder, and the joint coupling reaches 0.96. Second, the stepper and belt form a spring with its lowest mode
> between 7 and 21 Hz, so the control bandwidth must stay below half of that. Both point to the same answer: smooth,
> low-acceleration trajectories. Finally, the shoulder load is 91 percent of holding torque with 1 N at the tool and 167
> percent with 2 N, which is why the approach is designed for at most 1 N of contact.

## Slide 7. The control hierarchy (1 min 30 s)

**On the slide:** Diagram 5 (one cut, message by message), with the rates written on the left: mission (event-driven) →
planner → 100 Hz joint control → 100 Hz serial link → 1 kHz firmware.

**Say:**
> Control is layered by time scale.
> The mission manager is a behaviour tree, ticked at about 50 Hz, that decides the next action.
> The motion layer turns a decision into a time-parameterised joint trajectory that respects the joint limits.
> On the Pi, the joint trajectory controller samples that trajectory at 100 Hz and sends position and velocity
> set-points to our hardware interface.
> Each set-point crosses the USB link at 100 Hz in a framed, CRC-16-checked packet, time-stamped to execute 30 ms in the
> future. The Pi and both ESP32 clocks are synchronised continuously, so jitter on the Linux side does not reach the motors.
> On each ESP32, a 1 kHz loop interpolates between set-points with Hermite splines, limits velocity and acceleration so
> it never overshoots, and compares the commanded steps with the encoders. If a stepper loses steps, the firmware
> re-bases the position in whole step cycles. If no valid command arrives for 200 ms, the watchdog brings every axis
> to a controlled stop on its own.
> One more rule protects the arm: only one source may command it at a time. The planned motion and the fine-alignment
> correction never overlap (Diagram 6).

## Slide 8. Joint controller tuning (45 s)

**On the slide:** step responses before and after; table: shoulder overshoot 29.7 % → 0.2 %, settling 1.07 s → 0.21 s; large steps FAIL → PASS; 5° slope 7/24 → 24/24.

**Say:**
> In the physics simulation, the arm joints are driven by PID controllers. The first campaign showed about 30 percent
> overshoot at the shoulder, and large steps rang past their deadline. A second-order estimate gave a damping ratio of
> only 0.36.
> We traced part of the overshoot to integral windup: the installed controller clamps the integral term but not the
> accumulated error. We retuned the gains against fixed pass criteria, using an offline emulator that reproduced the
> simulator within 0.6 percentage points. Shoulder overshoot fell from 29.7 to 0.2 percent and settling from 1.07 to
> 0.21 s. All 16 step tests pass, and the slope test went from 7 of 24 to 24 of 24.

## Slide 9. Base drive and steering control *(optional)* (45 s)

**On the slide:** Diagram 9; the steering linkage with the dead point marked.

**Say:**
> The base uses car-like Ackermann control. The two rear-wheel speeds are merged into one drive-motor speed through the
> 2:1 differential, and the two front-wheel angles become one position of the steering nut through a lookup table of
> the real CAD linkage. The ESP32 closes a speed loop on the drive motor and runs a trapezoidal profile with PD control
> on the steering nut.
> Modelling the closed-loop linkage revealed a dead point on right turns, 16.1 mm of nut travel from straight ahead.
> Driving into it would flip the linkage. We set a software limit at 17.8 degrees, giving a minimum turning radius of
> 1.21 m.

## Slide 10. Perception pipeline (1 min)

**On the slide:** Diagram 4 (one leaf); camera image with detections; geometry table (cut point never closer than 120 mm to the camera).

**Say:**
> A wrist-mounted depth camera feeds a neural network that classifies leaflets into five classes, four of them diseases,
> and marks the base of each leaflet. Depth geometry then fits the stem and the leaf stalk as cylinders and places the cut
> point on the stalk.
> In simulation, this selected 12 of 12 diseased target leaves, issued no cut targets on unreachable distractor leaves,
> and placed the coarse cut point with a median error of 5.2 mm.
> 5 mm is not enough for a shear with a capture gap of a few millimetres, so the robot looks again at a pre-cut point
> 30 mm in front of the cut and corrects until it is within 1.2 mm for 4 consecutive frames.
> The geometry of the wrist sets the last design choice: the cut point is never closer than 120 mm to the camera, and in
> the final centimetre it slides to the edge of the image. So the final 30 mm stroke runs on the measured position, not on
> live video.

## Slide 11. Mission logic and safety (1 min)

**On the slide:** Diagram 3 (decision tree), and Diagram 8 (safe stop).

**Say:**
> The mission is a behaviour tree. The base parks and locks its wheels, a fresh obstacle map is built, and the arm works
> one side at a time, in 5 cm height bands from the top down. We changed from bottom-up to top-down after simulation runs
> showed the wrist hitting an upper leaf that was still attached.
> Each cut has a 15 s limit. If it fails, the arm backs off, the leaf is marked, and it is retried once after the leaves
> above it are gone.
> Safety sits above the mission, not inside it. The safety check is re-evaluated on every tick, and when it fails the
> mission branch is halted and the safe-stop branch runs. Safe stop never starts a motion: it cancels the arm commands,
> removes the shear's contact exception from the obstacle map, locks the wheels, reports the reason, and waits for the
> operator. Below the software, the microcontroller watchdog and the hard-wired emergency stop each stop the robot
> independently. On emergency stop, the lift keeps its holding current, because its lead screw is not self-locking.

## Slide 12. Verification and validation method (45 s)

**On the slide:** the V&V loop: requirement → pass rule written first → test → generated report → dated amendment.

**Say:**
> Our verification follows one rule: the pass criteria are written and committed before any test is run.
> If we change a criterion after seeing results, it is added as a dated amendment, and the original verdict stays visible.
> Reports are generated by scripts from the raw logs, so no number is typed by hand. Where possible we include a
> positive control: a deliberately wrong input that the test must catch.
> The simulation runs the same software that runs on the robot, in MuJoCo physics, and in a second setup the same
> firmware core runs behind the real serial protocol with stepper, servo and DC-motor models.

## Slide 13. Results (1 min)

**On the slide:** results table.

| Test | Result |
|---|---|
| Integrated mission, tomato aisle, 3 areas | 12/12 leaves cut, 0 collateral cuts, 3/3 areas |
| Full software stack, latest run | 12/12 cuts, 0 safe stops; time per cut median 13.54 s, max 14.07 s (limit 15 s) |
| Motion method, 30 benchmark targets | 27/30 including joint speed and acceleration limits |
| Arm tuning | overshoot 29.7 % → 0.2 %; 16/16 step tests |
| Dynamics cross-check | agreement to ~10⁻¹⁴; positive control caught |
| Motors-only time per leaf (random targets) | 21 of 24 cycles ≤ 4 s; slowest clean cycle 3.98 s |

**Say:**
> The integrated mission cut all 12 target leaves across three areas with no collateral cuts. In the latest run of the
> complete software stack, all 12 cuts succeeded with no safe stops, and every cut finished within the 15 s limit, with a
> median of 13.5 s.
> That median is above our 10 s target, and we report it as such. Most of the time is spent in deliberate pauses: the
> arm must be still before each camera measurement and before each straight stroke. We are reducing those waits one at a
> time, each against its own pass rule. For example, the last change cut the pause before each retract from up to
> 1 s to at most 0.25 s.

## Slide 14. Limitations and next steps (45 s)

**On the slide:** two lists: *verified* / *not yet verified*.

**Say:**
> We distinguish clearly between what is proven and what is not.
> Proven in simulation: the mission logic, motion planning, control loops, safety behaviour, and the firmware and serial
> protocol against simulated motors.
> Not yet proven: first, the complete missions used the simulator's knowledge of the cut points in place of the live
> detector. The detector working alone found only a small fraction of the leaflets in simulated images, which is a
> domain gap between real photos and rendered leaves, so the detector-in-the-loop mission is the next step.
> Second, the lift speed of 0.04 m/s makes height-band changes take 6 to 8 s, outside the 4 s motor budget.
> Third, no test has run on the physical hardware yet. The next phase is bench testing of the ESP32 with the real motors,
> calibration, and measuring contact force, cut time and soil rolling resistance.

## Slide 15. Standards, impact and what we learned (45 s)

**On the slide:** standards and practices used; impact; lessons.

**Say:**
> We applied ISO 10300 to the gear design, used the ROS 2 and ros2_control standard interfaces so that the same software
> runs in simulation and on hardware, and followed textbook methods from Modern Robotics, Craig, and Spong for kinematics,
> dynamics and control.
> The impact we aim for is less manual labour and earlier removal of infected tissue, and with the planned sprayer,
> targeted treatment instead of blanket spraying.
> Our main lesson is that simulation is only as useful as it is honest. Our first simulation validated control loops the
> real robot could not run, such as a torque-controlled arm on what are really position-controlled steppers. Moving
> the simulation to models of the real actuators running the real firmware was the most important correction we made.
> Thank you. We are happy to take questions.

---

## Q&A preparation

| Likely question | Answer |
|---|---|
| Why a behaviour tree and not a state machine? | Every failure has an explicit, readable answer (retry, skip and mark, safe stop), and the safety check can halt any branch on any tick without adding transitions everywhere. |
| Why not just use MoveIt for everything? | A generic planner cannot hold the cutting pitch on a 4-DOF arm: 14 of 30 targets. Closed-form IK plus planning for the path only plus damped least squares for timing gave 27 of 30. |
| What happens if a stepper loses steps? | The arm encoders let the firmware detect it and re-base the position in whole step cycles; the correction band is 2 full steps to avoid false corrections under normal load. |
| What if the Pi freezes? | Each ESP32's own watchdog stops its axes after 200 ms without a valid command; the emergency stop cuts motor power independently of all software. |
| Why does the lift keep power on emergency stop? | Its T8 lead screw is not self-locking; without holding current the arm would fall. |
| Why is the cut done without the camera? | The cut point is never closer than 120 mm to the camera, and it reaches the image edge in the last centimetre; aligning at 30 mm and then cutting on the measured position is more reliable. |
| How accurate is the alignment? | Within 1.2 mm for 4 consecutive frames before the stroke; the planned path is checked to 5 mm during the approach. |
| Why is the cut time 13.5 s and not 10 s? | Most of it is deliberate settling before measurements and strokes; each reduction is tested separately. The 15 s hard limit is never exceeded (max 14.07 s). |
| Has it been tested on the real robot? | Not yet. All results are simulation and software-in-the-loop; bench testing with the real ESP32 and motors is the next phase. |
| How was the AI model trained? | It was provided by the project's AI team (5 classes, pose model). Our work adapted the pipeline to it: depth geometry decides where to cut, the network decides which leaf. |

## Evidence for every number

| Number in the script | Source |
|---|---|
| 2 mm goal, 5 mm path, 1.5 rad/s, 2 rad/s², 41 % / 22 % holding torque | memory: controller gates; `src/greenhouse_robot_bringup/config/cut_tolerances.yaml`; `tools/arm_model.py` |
| 4 s / 10 s / 15 s, ≤ 1 N | `sim_results/a5/RULES.md` (A5 decisions 2026-12-05); cut-cycle design 2026-11-30 |
| 35.6 kg, reach 0.557 m / 0.858 m | robot design decisions; greenhouse world notes |
| 2.85 N·m at 37.1 rpm, 52 runs, 3.1 %, ISO 10300 S_F ≥ 2.8 | `ros2_ws/VALIDATION.md`, `sim_results/single_motor/` |
| IK 36 µs, 20k poses, 29,790/29,790 | `tools/stage_a/a0_ik_check.py`; `sim_results/m2b/verify.json` |
| 0.559 m / 0.164 m / 0.41 m singularity | `docs/Arm_Singularity_Manipulability.pdf`, `sim_results/singularity/` |
| 300 approaches × 40 settings; 14/30 and 27/30 | `docs/Arm_Motion_Methods_Comparison.pdf`, `ros2_ws/COMPARISON_PLAN.md` §7, §10 |
| 10⁻¹⁴ agreement, positive control, 91 % / 167 % | `sim_results/pinocchio_dynamics/SUMMARY.md` |
| 1,900:1 inertia ratio, coupling 0.96, 7–21 Hz | `tools/arm_model.py`; Craig/Spong dynamics notes |
| 100 Hz, CRC-16, 30 ms, 1 kHz, 200 ms, 2 full steps | `ros2_ws/src/greenhouse_robot_hardware/PROTOCOL.md`, `hw_config.hpp` |
| 29.7 % → 0.2 %, 1.07 → 0.21 s, 16/16, 7/24 → 24/24, ζ 0.36, 0.6 points | `sim_results/mujoco_arm_tuning/SUMMARY.md`, `RULES.md` |
| 16.1 mm dead point, 17.8°, 1.21 m | `tools/steering_linkage/README.md`; roadmap answers 2026-11-26 |
| 12/12 selected, 5.2 mm, 0 distractor targets, detector recall | `sim_results/perception/SUMMARY.md` |
| 120 mm camera-to-cut distance | `docs/architecture/proposed_a5/d405_geometry.py` (119.8 mm) |
| 1.2 mm × 4 frames, 15 s, 5 cm bands, top-down | `ros2_ws/src/greenhouse_bt/trees/main_tree.xml`, `config/bt_executor.yaml` |
| Integrated mission 12/12, 3/3 areas, 0 collateral | `sim_results/mujoco_integrated/SUMMARY.md` |
| 12/12, 0 safe stops, 13.54 / 14.07 s, retract pause 0.25 s | `sim_results/a5/amendment3_check_p3a_try21.txt` |
| 21 of 24 ≤ 4 s, 3.98 s, band change 6–8 s | cut-cycle results, branch `cut-cycle-dls` (RULES A5–A9) |
