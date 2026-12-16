# R&D synthesis — 2026-11-26

Three researchers worked on this:
- A: arm control and optimisation
- B: base, navigation and estimation
- C: autonomy, perception and deployment

They worked in two rounds. In round 1 each wrote an independent report (`A_*.md`, `B_*.md`, `C_*.md`). In round 2 each cross-reviewed the other two (`review_by_A/B/C.md`). This file merges both rounds. The scope is software only, with the design frozen.

## 1. The headline finding (all three agree)

**The simulation validates control loops the real robot cannot run.**

| Actuator | Simulated as | Real hardware | Consequence |
|---|---|---|---|
| Lift, shoulder, elbow (NEMA 17, TB6600, no encoders) | Effort PID in a JTC (`controllers_effort.yaml`) | Open-loop step commands. The "state" is the command echoed back. | Approved gains, the windup finding and the overshoot results describe a loop that does not exist on the robot. |
| Wrist pitch (MG995), shear (FT5835M) | Effort / position actuator with stall flag | PWM hobby servo with no feedback | The `allow_stalling` cut check can never fire on hardware. Cut confirmation must be visual. |
| Drive (one DC motor, differential 2:1) | Torque-output PI per wheel | ESP32 PWM duty | The approved gains would need a torque-to-duty map to transfer. |
| Steering (NEMA 17 on nut) | PD on nut with true kingpin angles in odometry | Step count, no kingpin encoder | A steering-zero error goes straight into heading: 1° gives about 72 mm of lateral drift per 1.8 m segment. |

The thesis claim that "only the hardware plugin changes" is not true for the arm or for the steering. The fix is not to tune more in sim. The fix is to **simulate the deployable controllers**: position-mode JTC with `open_loop_control: true`, plus honest MuJoCo actuator models for each axis.
- **Stepper:** torque that falls with speed, slip by whole step cycles, belt stiffness and backlash.
- **Servo:** 50 Hz update, deadband and stall.
- **Drive:** PWM to torque.

## 2. Verified defects found by the team (checked in the files)

1. **Loose goal tolerances in the real-robot config.** `greenhouse_robot_bringup/config/controllers.yaml` l.76–79 has goal tolerances of 0.02 rad (shoulder/elbow/pitch) and 5 mm (lift). The approved gates are 0.00358 / 0.00554 / 0.01276 rad and 2 mm. `launch/real.launch.py:44` loads this file, so the real-robot bringup is 5–6× looser than the approved gates.
2. **Stale differential ratio.** The comment at `controllers.yaml:26` says the differential is `i = 3`. `motors.yaml` and the decision say 2:1. Firmware written from the comment would scale speed 1.5× wrong.
3. **The lift drops on E-stop.** `motors.yaml:91` says the T8 lift is "not self-locking, drops with power off". The thesis (`main.tex` ≈ l.768/801) says it cannot be back-driven. The hard-wired E-stop cuts motor power, so the arm falls. This needs a decision from you (park low, or keep the hold current on the lift through the E-stop), and the thesis text must be corrected.
4. **Thesis contradictions on the hardware.** The text mentions encoder-equipped steppers (≈ l.2438), a 5.18:1 planetary gearbox on J2, a direct stepper on J4 (≈ l.768), and an MG996R (l.854/867). These do not match `motors.yaml` and the confirmed design. Whether the arm has encoders changes the whole architecture.
5. **Reversing is unstable.** The mission's drive law is unstable in reverse: the yaw damping term changes sign (B).
6. **YOLO metrics are probably inflated.** Augmentation was applied before the train/val split, there is no held-out test result, and latency was measured on a laptop GPU (C).
7. **The keypoint definition is inconsistent.** It is labelled at the petiole–stem node, but described in the results as the lesion centre. A single point has no cut direction, so the shear could be aimed at the main stem (C).

## 3. Agreed architecture decisions (resolved in round 2)

**One serial firmware contract.** It replaces micro-ROS in the control path. The Pi runs a custom `hardware_interface::SystemInterface` (COBS + CRC16, about 100 Hz, timestamped setpoints, about 30 ms fixed-latency jitter buffer).

| Axis mode | Axes | ESP32 does | Pi does |
|---|---|---|---|
| `STEP_STREAM` | lift, shoulder, elbow, steering nut | Interpolates (t, q, q̇), generates steps in hardware (RMT/timers), clamps speed and acceleration, reports executed steps | Plans jerk-limited profiles |
| `VEL_LOOP` | drive motor | Runs the speed loop on encoder counts | Runs the stop-position loop |
| `SERVO_PWM` | wrist pitch, shear | Outputs 50 Hz PWM | — |

- **Firmware safety:** on command timeout the firmware decelerates and then holds. It handles the E-stop and keeps a `position_valid` flag that forces re-homing.
- **Steering guards in firmware:** a right-turn soft limit and no steering while standing still.
- **Testing:** the same firmware core is compiled into the MuJoCo actuator models and a fake ESP32 for CI.

**Step-loss responsibility.** The firmware owns the immediate safe stop, homing and the `position_valid` flag. The BT owns detection through camera checkpoints:
- a large correction at the look step;
- a re-look after each cut;
- a step count checked against the limit switch at each stow.

The BT also owns recovery: reverse out along the stored path, re-home, look again. StallGuard is not usable below about 1–2 rev/s, and these motors run at 0.7 rev/s or less.

**Sharing the D405.** The BT schedules the camera, so there is no contention. Priority:
1. cut refinement (look-then-move);
2. leaf inspection;
3. row/stem offset fix.

The row fix reuses settled inspection frames and costs about 0 s of camera time.

## 4. Joint roadmap (merged from the three round-2 roadmaps)

| # | Work package | Owner area | Depends on | Effort |
|---|---|---|---|---|
| 0 | **Decisions from you** (§6) | — | — | — |
| 1 | Fix the verified defects in §2: tolerances, ratio comment, thesis contradictions, E-stop/lift behaviour | all | 0 | S |
| 2 | **Interface spec plus a single config source** (`motors.yaml` → URDF limits, firmware header, sim actuator params); serial `SystemInterface` skeleton | C | 0 | M |
| 3 | **Honest actuators in MuJoCo** (stepper, servo, PWM drive) running the deployable position/velocity controllers; re-run Track A | A + B | 2 | M–L |
| 4 | **Sensor models**: IMU (massless, measurement-only) and the D405 `<camera>` on the real RealSense topics (needs your ruling: CAD-only rule) | B + C | 0 | S–M |
| 5 | **Motion quality**: Ruckig jerk limits (about 16 / 30 rad/s³); IK along the line plus TOPP-RA for the 30 mm cut approach; backlash-aware single-direction finish; two-pass homing with step-phase snap; steering soft limit about −13 mm (−17.8°) | A + B | 3 | M |
| 6 | **Remove both ground-truth stand-ins**: stop on `/odometry/filtered` (robot_localization, IMU yaw, zero-velocity gyro-bias updates at every stop, encoder stop loop, learned stop lead); a noisy synthetic detector from the aisle manifest instead of manifest targets | B + C | 3, 4 | M |
| 7 | **BT.CPP v4 executive** (apt 4.11.1 for Humble + BehaviorTree.ROS2 from source): skill servers refactored from `mission.py`, Groot2, one fault table with one injection test per fault | C | 6 | M–L |
| 8 | **Monte Carlo + CI + MCAP**: one harness with accumulated (not independent) base errors along a row, a domain-randomised model, the same analysis scripts for sim and real bags | all | 6, 7 | M |
| 9 | **Perception** (start labelling now, in parallel): two-keypoint petiole labels, a depth line-fit refinement at stand-off, a confidence gate against the ±2.4 mm jaw margin, an honest test split, TensorRT FP16 built on the Jetson | C | — | L |
| 10 | **Bench HIL, then calibration**: real ESP32 on the same interface; system identification from bags into MuJoCo; camera-to-blade first, then hand-eye (AX = XB + LM), backlash, steering zero (forward/reverse runs); then the field ladder | all | 2, 3, 8 | L |

**Critical path:** 0 → 1 → 2 → 3 → 6 → 7 → 8 → 10. Perception (9) runs alongside.

## 5. Interior-point method (IPM): final verdict

**What it is.** Primal-dual IPM replaces inequality constraints with a log-barrier and follows the "central path" to the optimum with Newton steps. It takes a near-constant 10–50 iterations regardless of problem size, so it handles large, structured or nonlinear problems robustly. Its weakness is warm-starting, where active-set (qpOASES) and ADMM (OSQP) solvers win for fast MPC loops.

The main solvers:
- **IPOPT** (general NLP, via CasADi);
- **HPIPM** (structure-exploiting QP, the engine inside acados);
- **Clarabel** (convex cone problems);
- **PIQP**.

**Where it pays off in this project. Offline or at plan time only,** with one CasADi + IPOPT + Clarabel toolchain in `~/venvs/mujoco4`, never in system Python:
1. **Time-optimal, stepper-safe arm timing** (the Verscheure et al. convex reformulation, DOI 10.1109/TAC.2009.2028959). It gives the thesis an "optimal envelope with the frozen motors" result. B's correction applies: the speed-dependent stepper torque term (√b) is concave, so use its tangent and iterate.
2. **Row-change manoeuvre** with the unequal left and right steering limits (B).
3. **Bounded or coupled calibration fits** where plain `scipy least_squares` is not enough.

**Where it does not pay off:**
- MPC or any optimiser in a 100 Hz loop on the Pi. Open-loop steppers give nothing to feed back. At 0.2 m/s on straight rows the base constraints are almost never active, and the real errors (steering zero, gyro bias, slip, step loss) are not things MPC fixes.
- The 4-variable IK: enumeration with the analytic IK is faster and global.
- Leaf ordering: 1–4 targets, so 24 permutations by brute force is exact.
- Spray dose: a lookup table.
- The ESP32.

**Proposed experiment E-IPM-1** (pass rules fixed in A's report). On the 30 cut approaches, compare TOPP-RA, the Clarabel cone formulation, Ruckig and the current MoveIt timing:
- duration;
- torque margin;
- path deviation;
- solve time on the laptop, then on the Pi.

A second part benchmarks HPIPM / OSQP / qpOASES / PIQP / ProxQP / Clarabel, cold and warm started. No published Pi 4/5 timings were found, so they must be measured.

## 6. Decisions needed from you

1. **Do the arm steppers have encoders or not?** The thesis says yes; `motors.yaml` and the design say no.
2. **Lift on E-stop:** accept that it drops (park low and correct the thesis), or keep the hold current on the lift through the E-stop?
3. **Simulate the deployable controllers (§1)?** This changes the Track A results and the approved effort gains.
4. **Measurement-only IMU and D405 camera in MuJoCo?** Both are real sensors on the robot, but this needs a ruling under the CAD-only rule.
5. **Right steering lock of about −17.8°** (soft limit −13 mm): acceptable? What sideways shift does the row change need?
6. **Re-parking:** may the base re-park after the row fix but before the chassis hold?
7. **Hardware facts:**
   - Pi 4 or Pi 5;
   - TB6600 alarm output (yes/no);
   - wheel encoder resolution and position;
   - IMU position;
   - steering limit switch;
   - real petiole diameters;
   - what the YOLO keypoint actually marks;
   - whether a printed ArUco/ChArUco target is acceptable;
   - a GitHub remote for CI.

## Needs hardware (out of scope, listed only)
- Joint encoders, or drivers with an alarm or StallGuard output, would turn step-loss detection from checkpoint-based into continuous.
- A brake or self-locking lift for the E-stop case.
- A forward obstacle sensor (B-1 in `docs/system_architecture_review.md`).

## 7. Student answers (2026-11-26) and what they change

| # | Question | Answer | Effect on the roadmap |
|---|---|---|---|
| 1 | Arm stepper encoders? | **Encoders will be added** | The arm becomes closed loop. Step-loss detection becomes continuous (encoder vs step count), not checkpoint-only. Feedback is real, so the ESP32 runs a position-correction loop on the encoder (closed-loop stepper). JTC `open_loop_control: false` with real state. The MuJoCo stepper model gains encoder quantisation and the firmware correction loop. Joint-side encoders also cover belt backlash; motor-shaft encoders do not (A's 2.9 mm per 0.1 mm finding). **Placement not decided yet (student, 2026-11-26): model and interface take either; default motor shaft, 4096 counts/rev, ASSUMED.** |
| 2 | Lift on E-stop | **Keep holding current** | The E-stop stops step pulses but leaves the lift driver enabled. The firmware and the wiring spec state this. The thesis text "lift cannot be back-driven" still needs correcting: it is held electrically, not by self-locking. |
| 3 | Simulate the deployable controllers | **Yes** | Roadmap item 3 is approved. The Track A arm and base results will be re-run. The effort-PID results stay as the earlier record. |
| 4 | Measurement-only IMU and D405 camera in MuJoCo | **Yes** | Roadmap item 4 is approved. |
| 5 | Right steering lock about 17.8° (nut ≥ −13 mm) | **Acceptable** | Implement in item 5: a soft limit, steer-hold while stationary, and re-running D3/D5/D7/D8. |
| 6 | Pi 4 or Pi 5 | **Pi 4** | Ubuntu 22.04 + Humble supported. Solver timings in E-IPM-1 are measured on a Pi 4. Keep MoveIt without octomap on the Pi. |

Done on 2026-11-26 (roadmap item 1, partial):
- `config/controllers.yaml` goal tolerances now equal the approved gates;
- the differential comment is fixed (i = 2).

Still open in item 1: the thesis corrections in non-R&D chapters (lift back-driving, encoder/gearbox/MG996R mentions).

## 8. Progress

**Roadmap step 2 is done (2026-11-26).** The new package is `ros2_ws/src/greenhouse_robot_hardware`, and the spec is its `PROTOCOL.md`.

**What it contains**
- **Serial protocol:** COBS framing, CRC-16, timestamped (q, q̇) setpoints, a jitter buffer and an NTP-style clock offset.
- **Portable firmware core:** a setpoint queue with Hermite interpolation, a limiter that never overshoots, the watchdog, the E-stop rules and closed-loop step-loss handling on the new arm encoders. The core is shared by the ESP32 firmware, the fake ESP32 and (step 3) the MuJoCo actuators.
- **Pi-side `GreenhouseRobotSystem` plugin:**
  - the arm stream;
  - steering through the CAD linkage table with the −13 mm soft limit;
  - drive carrier integration;
  - GPIO for status, homing and enable.
- **Fake ESP32:** in-process (`transport:=fake`) and behind a pty (`fake_esp32_pty`).
- **Single config source:** `motors.yaml`, with its new `hardware:` block, generates `hw_config.hpp`. A config hash is checked at connection, and `colcon test` fails if the header is stale or inconsistent.

**Verified at software level (L1–L2): no ESP32 or motor has run yet.**
- 15 tests pass.
- With `real.launch.py transport:=fake`, all controllers are active, a JTC goal SUCCEEDED and `/cmd_vel` moved the odometry.
- The same goal also SUCCEEDED through the real serial code path, with the fake ESP32 behind a pty.

**Design bugs found and fixed by the tests**
- The firmware follower over-asked for acceleration at every acceleration jump. It now samples the reference at the end of each tick.
- Setpoints were stamped at send time. They are now stamped at the measured cycle start.
- The clock offset could jump. It now slews by at most 5 µs per cycle.
- The step-loss correction band was 0.5 full step, which is less than the normal load angle and would have caused runaway resyncs. It is now 2 full steps and corrects in whole 4-step cycles.

**Next:** step 3, the MuJoCo actuator models running `firmware_core.hpp`.

**Interface update (2026-12-16): two ESP32s and an encoder on every arm motor** (student, 2026-12-15). Protocol version 2: one link per board, swapped ports refused, one stops = both stop, wrist sag corrected from its encoder (values approved 2026-12-16). Design: `docs/rnd/2026-12-15/TWO_ESP32_DESIGN.md`; rules and results: `ros2_ws/sim_results/two_esp32/RULES.md`. Software level only.

**Step 4 (2026-12-16): the IMU is simulated with sensor errors and reaches `/imu/data` through the base ESP32.** Rules I0 to I10 pass in software. Design: `docs/rnd/2026-12-16/STEP4_IMU_DESIGN.md`, results: `ros2_ws/sim_results/imu_model/SUMMARY.md`. The D405 half was done earlier.
