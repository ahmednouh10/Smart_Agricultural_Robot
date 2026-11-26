# Cross-review by B (base, navigation, state estimation) of reports A and C

**Date:** 2026-11-26.
**Reviewed:**
- `docs/rnd/2026-11-26/A_arm_control_optimization.md` (A)
- `docs/rnd/2026-11-26/C_autonomy_perception_deployment.md` (C)

**Reference:** my report, `docs/rnd/2026-11-26/B_base_navigation_estimation.md` (B).

**Rules:** research only. I changed no files except this one and ran no simulations.

**Labels:**
- **[V]** verified in the repo or in a source;
- **[I]** my inference.

---

## 1. Agreements and where they reinforce B

| Topic | A / C finding | How it reinforces B |
|---|---|---|
| The sim validates loops that will not run on the robot | A a.1 (effort-PID arm vs open-loop steppers); C G7 | Same root cause as my G10: the base sim outputs axle torque and nut force, while the ESP32 outputs a PWM duty and step pulses. The thesis sentence "the same chain will run on the robot" (`main.tex` ≈ l.1657, l.239–241) is false for **both** subsystems. One fix pattern covers both: emulate the firmware loop in the sim (§3.1). |
| Look-then-move cancels the absolute errors | A R8, A R7 "key insight"; C R5.1 | This is my R4.1. The base pose does not affect cut accuracy, only reach, coverage and clearance. All three reports therefore agree that a **cm-level, row-relative** base requirement is enough. RULES §4 (20 mm) already says so. |
| Step loss is silent; detect it at checkpoints | A R4; C R4 (`position_valid`), R9 | The steering nut is the same failure on the base: one burst of missed steps becomes a permanent steering-zero error δ0. My R2 (soft limit, no stationary steering, left-side homing) and R7.5 (gyro vs steering yaw-rate disagreement) belong in the same `position_valid` / re-home logic. |
| Jitter-tolerant, timestamped setpoints with interpolation on the ESP32 | A R2; C R4.2 | Compatible with my R3 (speed loop on the ESP32). §3.1 merges the three. |
| Monte Carlo in Track B, off this laptop, with pass rules fixed first | A R7.4; C R6 | Same as my R6. One campaign, with the base error model supplied by B (§3.3). |
| Supervised autonomy; person detection needs hardware | C R9, C (e); A n/a | Same as my R7.8 and §6. |
| One serial `SystemInterface`, no micro-ROS in the control path | C R4.1 | I agree. The base IMU and the per-wheel encoder counts should travel in the **same** frame and timestamp base (answers C's question 3 to B). |
| No IPM or MPC in the fast loops | A c.5; C (c) | Same verdict as my §3 (detail in §5 below). |

---

## 2. Disagreements and errors, with evidence

### 2.1 A: "For the base this is close to true"
- **Location:** A a.1, l.27.
- **Finding:** only half right. [V]
- **What the real config does:** `controllers.yaml` (the real/mock chain) uses `ackermann_steering_controller` with:
  - **velocity** commands on the two rear wheels;
  - **position** commands on the two kingpins (`greenhouse_robot.ros2_control.xacro` l.34–35: `wheel_cmd` is velocity unless `gazebo_effort`).
- **What the robot actually has:**
  - **one** DC motor, which needs a PWM duty from a speed loop;
  - **one** nut stepper, which needs a single nut position through the CAD linkage table.
  - It has **no kingpin encoders**. The kingpin "position" state that the odometry uses (`front_wheels_state_names`) must be synthesised from step counts, so δ0 goes straight into the odometry yaw (B G4).
- **Conclusion:** neither the sim chain (`DifferentialEffortController`, effort) nor the real chain (velocity + 2 kingpin positions) matches the hardware without a mapping layer. That layer is part of the contract in §3.1.

### 2.2 Stale drivetrain comment in the real controller config [V]
- **The file says:** `controllers.yaml` l.26–28 reads "open bevel differential (i = 3) … command ONE motor at mean(wheel speeds) × 3 × gearmotor ratio".
- **The current design is:**
  - final drive 2:1 (`motors.yaml` `ratio: 2.0`, student 2026-11-11);
  - a gearmotor ratio of 60.2, which is already inside the 83 rpm output speed.
- **Why it matters:** if firmware is written from that comment, the speed scaling is wrong by 1.5×.
- **Fix:** this supports C's "one source of parameters" rule (C R4.1), which pushes the parameters from `motors.yaml` at configure. Delete or correct the comment.

### 2.3 A: the speed-dependent pull-out limit is called convex
- **Location:** A c.3 #1, l.407.
- **Finding:** overstated. [V source + algebra]
- **The algebra:** in Verscheure's variables (a, b = ṡ²), the motor speed is ∝ √b, so the pull-out constraint reads
  τ(a, b) + T_h·k·|q′(s)|·√b ≤ T_h.
  - √b is **concave**, so the left-hand side is concave, and its sublevel set is generally **not** convex.
- **The cited paper agrees:** Ardeshiri et al. (IFAC 2011), whom A cites, propose a *conservative convex approximation* for linear speed-dependent constraints. Later work uses sequential convex programming because such terms "destroy convexity".
- **Fix (cheap, and still an IPM use):**
  1. Replace √b by its tangent at a reference b₀. A concave function lies below its tangents, so this is a conservative **linear** constraint.
  2. Solve the SOCP with Clarabel.
  3. Update b₀ and repeat 2–3 times (an SCP loop).
  4. Report the gap to the exact curve.
- This does not change A's verdict that the time-optimal SOCP is the one real IPM use on the arm. Only the claim of global optimality must be weakened to "optimal for a conservative inner approximation".
- **Sources:**
  - Ardeshiri et al. 2011: https://people.isy.liu.se/en/rt/tohid.ardeshiri/Publications/ArdeshiriNLH2011.pdf
  - Verscheure et al. 2009: https://doi.org/10.1109/TAC.2009.2024569

### 2.4 C R6: the stop error is sampled as i.i.d. "±2 cm / ±2°" per trial
- **Location:** C R6, l.401.
- **Finding:** acceptable for the per-cut Monte Carlo, wrong for the full-row Monte Carlo. [I]
- **Why:** base errors are **correlated along a row**:
  - the heading drift from gyro bias and δ0 accumulates over segments (B §1.3 b–c);
  - the along-track error scales with the distance driven.
- **The yaw range:**
  - ±2° is pessimistic if the IMU is fused with zero-velocity updates (expected ≈ 0.3°, [I]);
  - it is optimistic if it is not (the heading error grows with mission time, up to 2.8° after three areas).
- **Proposal:** C's Track A row-level Monte Carlo should draw the base error from B's estimator model, run through the segments, not per stop (§3.3).

### 2.5 A R4.1: the look-residual threshold
- **The claim:** A R4.1 says "parked base and registry predict < 3 mm".
- **Within one area:** this is right. Both looks are taken from the same parked pose, and the base moved 0.93 mm while parked in the sim (`sim_results/mujoco_integrated/results.json`, C1 `base_parked`) [V], so the base pose error cancels.
- **Across areas:** a registry built in the odom frame carries the base error, which is 10–30 mm per segment before the B R4 row fix ([I], B §1.3). It would trigger false "position suspect" alarms.
- **Fix:** compare residuals only within an area, or express the registry in B's `row` frame after the at-stop row fix.

### 2.6 PREEMPT_RT
- **The positions:** A R2 says "use PREEMPT_RT if available"; C R8 says it is not needed.
- **My view:** I side with C for the base. With the speed loop and the terminal position loop on the ESP32 (B R3), and timestamped setpoints, Linux jitter only shifts *when* a setpoint is applied, not the motion.
- **Gate:** measure the Pi `ros2_control` cycle jitter (C R8). Revisit only if p99 is above about 5 ms. [I]

### 2.7 Minor
- **Pi-side MPC on the base:** A asks whether B will run an MPC on the Pi (A d, question 3). The answer is **no** (B §3), so no shared acados build or CPU budget is needed now.
- **The IMU signal:** A R4.5 notes that the base IMU is a weak trigger for arm impacts. I agree.
  - A consumer MEMS accelerometer has a noise density of roughly 0.004 m/s²/√Hz. At a 50 Hz bandwidth that is about 0.03 m/s² rms, so a 0.05 m/s² event is marginal [I].
  - The gyro yaw-rate spike while parked is a better trigger than the accelerometer. Use it only to request a re-look, never as a fault.

---

## 3. Conflicts with B and how to resolve them

### 3.1 One ESP32 contract for A (timestamped queue), B (speed and stop loops on the ESP32) and C (custom serial `SystemInterface`)

**Principle:** every actuated axis receives the **same frame type**, a timestamped setpoint (t, q_ref, q̇_ref). Only the firmware *executor* differs per axis type. C's `SystemInterface` is the host side. It is the only place that maps ros2_control interfaces to this contract, and the same code runs against MuJoCo through a firmware-emulation layer.

**Pi → ESP32 at 100 Hz** (COBS + CRC-16 + sequence number, per C R4):

| Axis | Setpoint | Lead time | Firmware executor |
|---|---|---|---|
| lift, shoulder, elbow (steppers) | (t, q, q̇), joint units | 30–50 ms (A R2) | Hermite interpolation, then step generation (RMT/MCPWM, FastAccelStepper class), with the v/a/j limits of `joint_limits.yaml` enforced again |
| wrist MG995, shear | (t, q) | 30–50 ms | decimated to the 50 Hz PWM frame through the angle→µs table (A R2) |
| **steering nut** (stepper) | (t, s_nut, ṡ_nut) | 30–50 ms | Same as the arm steppers, **plus base guards:** soft limit from the measured dead point (≥ 3 mm margin); a stroke clamp; "no motion while the carrier speed is below ε" unless flagged HOMING. The kingpin-pair → single-track → nut table mapping runs **on the Pi** in the `SystemInterface` (a shared header with the sim controller); the table itself comes from `steering_linkage.yaml` at configure. |
| **drive carrier** (DC) | (t, q_c, q̇_c), with q_c the carrier angle in rad | 30–50 ms | A cascaded position → speed PI → PWM loop at 0.5–1 kHz, with feed-forward, dead-band compensation and battery-voltage scaling (B R3). The `SystemInterface` builds q_c by **integrating** the controller's velocity command (the mean of the two rear-wheel references). The firmware therefore tracks the integrated distance, so a profile that integrates to the goal stops at the goal count. This is B's terminal position loop without a special message. |
| Mode word per axis | ENABLE / HOLD (position hold on counts) / COAST / BRAKE / HOMING | — | HOLD is HoldChassis (B R3). HOMING allows stationary steering toward the **left** end only (B R2). |

**ESP32 → Pi at 100 Hz**, one timestamp base for all fields:
- the **executed** step counts per stepper axis (A R2, C R4);
- the raw encoder counts per wheel, and per-wheel period timing for low speed (B R1, R3);
- the IMU (gyro, accelerometer, temperature), sampled on the ESP32 clock;
- the PWM duty and the estimated motor current (or the IS-pin current, if it is wired);
- `position_valid` per axis group, limit switches, E-stop, the watchdog cause, and the queue depth.

**State interfaces exported to ros2_control:**
- arm joint positions = executed steps (A R2);
- wheel velocities = encoder;
- kingpin positions = f_L,R(executed nut steps − δ0 offset), using the linkage table. The odometry needs them, and **they are the only place δ0 is applied**;
- the IMU through `imu_sensor_broadcaster` (arch. review H-5).

**Safety, independent of the queue:**
- **Link watchdog.** No valid frame for 200 ms means: decelerate every axis at its maximum deceleration; HOLD the lift; BRAKE the drive; freeze the nut; open the shear; close the valves (A R2, C R4.2, review H-4).
- **Queue underrun.** An empty queue with the link alive means: decelerate to the last q along the last q̇ (A R2).
- **Torque budget clamp on the drive PWM** (B R7.3) and the effort residual flag.

**Sim emulation:**
- C's portable firmware library (C R4.3) is compiled for the host.
- In MuJoCo, A's stepper/servo actuator plugin (A R1) executes the stepper axes.
- For the base, the existing `DifferentialEffortController` becomes the **emulation of the ESP32 drive and nut executors**: it receives the same (t, q, q̇) setpoints instead of raw Ackermann references.

**Ownership:**
- C owns the frame format, the firmware and the `SystemInterface`.
- A owns the arm executor parameters and the interpolation rule.
- B owns the drive and nut executors, the guards, the table mapping and the δ0 parameter.

### 3.2 Time-sharing the wrist D405

**Facts:**
- One camera, owned by `realsense2_camera` on the Jetson (C R8).
- Per arch. review BT-7, perception is disabled between windows. C R2 renders the sim camera only at look time.

**Rules:**
1. **Priority:** A's `RefineTargetAtStandoff` > C's `InspectWindow` > B's row fix. B never commands an arm pose of its own except the `OrientArmToRow` pose, which the BT already visits.
2. **The B row fix piggybacks on existing frames.**
   - The InspectWindow frames at the **lowest level** of each side already show the stems and the bed edge (stems at 0.50 m from the aisle centre; the D405 works best at 7–50 cm).
   - C's world-model node on the Jetson (C R8a) adds one output, `/row/observation`. It contains the lateral offset and heading relative to the stem or bed-edge line, the visible stem x positions, and a covariance.
   - The B estimator applies it as a discrete `row → odom` correction (B R4).
   - **Cost: zero camera time and one extra RANSAC line fit.**
3. **Fallback:** if a side yields no stem, take one 0.5 s look at `OrientArmToRow`. That is about 1 s per area, under 1.5 % of the ≈ 80 s area time.
4. **While driving**, nobody else uses the camera.
   - The optional B creep-phase stem tracking (stow view, 5 Hz) may run then.
   - It is the lowest priority. It needs the arm stowed (compatible with C R9 "drive only with the arm stowed").
   - In the sim, run it in offline Track B renders, not in live Track A, because of the laptop GPU hang.
   - It is optional. The at-stop fix alone bounds the drift.
5. **A's step-loss residual (A R4.1)** consumes the same InspectWindow and Refine pair. No extra frames are needed.

### 3.3 Other interfaces between the teams
- **Base error model for C's Monte Carlo** (answers C's question 1 to B):
  - B supplies a segment-propagated model: gyro bias, δ0, scale and quantization, run through the R1 estimator, with and without the R4 fix.
  - Placeholder until it exists [I]: per-stop along σ ≈ 10 mm, lateral σ ≈ 7 mm, yaw σ ≈ 0.3° (IMU + zero-velocity update), correlated along the row; after the R4 fix, σ ≈ 3–5 mm.
- **Parked-pose accuracy for A** (answers A's question 1 to B):
  - **within an area:** ≤ 1 mm, the parked drift [V sim];
  - **row-relative after the R4 fix:** ≈ 5 mm and 0.3° [I];
  - **odometry only:** 10–30 mm per segment [I].
- **Parking-pose selection** (A's question 4): B's side. The nominal station is set by the coverage spacing, so that the stem line stays at r ≤ 0.51 m. Targets are unknown before InspectWindow, so a target-based choice would need a pre-scan. That is not worth it while the stems sit at 0.50 m. A single re-park *before* HoldChassis remains possible if a whole area is out of reach (base-stays-still rule).
- **DriveSegment / HoldChassis action servers** in C's BT (C R3):
  - B provides `row_drive` (R5) as the `DriveSegment` server, with an absolute `target_x_row_m` (arch. review B-2).
  - B also provides `HoldChassis` = HOLD mode, plus "no encoder count change for 300 ms".

---

## 4. Joint top-10 roadmap (in order, with dependencies)

| # | Work item | Owner(s) | Depends on | Exit gate |
|---|---|---|---|---|
| 1 | **Fact freeze with the student.** Covers: Pi 4 or 5; the IMU (present? mount? part?); the wheel encoders (shaft, CPR); the stepper drivers (TB6600, ALM pin, microstep setting); limit switches (joint or motor side); the J2 gearbox and J4 MG995 question (A d.1); the keypoint definition (C G3); permission for a massless IMU site and a wrist `<camera>` in MuJoCo. | all → student | — | written answers in memory and in the thesis TODOs |
| 2 | **Pi↔ESP32 contract v1** (§3.1), the portable firmware library, the host fake on a pty, and the `SystemInterface` skeleton with the parameters from `motors.yaml` and `steering_linkage.yaml`. | C (lead), A, B | 1 | L1/L2 tests pass (C R4); codec fuzzing; watchdog timing |
| 3 | **The sim runs the deployable interfaces:**<br>• the stepper/servo actuator plugin with position-mode JTC (A R1);<br>• the drive and nut executors as firmware emulation, with the steering soft limit and steer-hold (B R2);<br>• sensor error injection, including the IMU, δ0, quantization and latency (B R6);<br>• the load-following rolling resistance (B R6);<br>• the wrist D405 `<camera>` (C R2). | A, B, C | 1, 2 | positive controls: plugin slip test (A); D7 ≤ 0.26 N·m and D3 ≤ 0.5° (B); oracle vs synthetic cut point < 0.1 mm (C) |
| 4 | **Base estimation and motion stack:**<br>• the EKF, zero-velocity bias updates and δ0 calibration (B R1);<br>• `row_drive` with sign-scheduled reverse and the row-change path (B R5);<br>• stop by encoder distance, learned stop lead and feed-forward (B R3);<br>• the mission stops on `/odometry/filtered`. | B | 3 | C3 gates on ground truth with injected errors; reverse and row-change segment pass |
| 5 | **Perception loop in the sim:**<br>• synthetic backend and the uncertainty gate (C R1, R2);<br>• look-then-move with injected errors (A R8);<br>• the `/row/observation` output (B R4). | C, A, B | 3 | error-injection test removes 5–20 mm of coarse error; the row fix bounds the lateral error |
| 6 | **BT.CPP v4 executive and skill servers** (`DriveSegment` = `row_drive`, `HoldChassis`, `CutLeaf`), the fault table, MCAP logging and the `analyze.py` refactor (C R3, R7). `mission.py` stays as a fallback. | C (lead), A, B | 4, 5 (it can start in parallel with stubs) | `aisle3` C1–C5 PASS through the BT; fault-injection suite |
| 7 | **Monte Carlo error-budget campaign and CI:**<br>• Track B per-cut runs (A, C);<br>• base tiers (a) and (b) (B);<br>• Track A full-row runs with correlated base errors;<br>• nightly CI, off this laptop. | C (infra), A, B | 3, 4, 5 | P95 / Wilson CIs reported against pre-fixed rules |
| 8 | **Trajectory quality and the offline optimisation:**<br>• Ruckig jerk limits (A R3);<br>• the path-exact cut approach with TOPP-RA (A R3);<br>• the unidirectional approach (A R5);<br>• the A SOCP with the conservative pull-out approximation (§2.3);<br>• the B row-change OCP (CasADi + IPOPT). | A, B | 3 | 0 slips and ≤ 1 mm line deviation on the stepper plugin; the row-change path is feasible with the asymmetric lock |
| 9 | **Hardware bring-up ladder:**<br>• bench HIL of the firmware;<br>• drive motor ID and a static IMU log;<br>• steering homing and step-loss test, then δ0 calibration;<br>• arm homing, backlash, hand-eye and camera→TCP calibration (A R6, R7; C R5).<br>The D405 greenhouse dataset capture and the 2-keypoint relabelling **start at week 1** in parallel (long lead, C R1). | all | 2 (+ hardware) | measured parameters replace the sim placeholders; the same MCAP metrics |
| 10 | **Integrated field trials:**<br>• repeated 1.8 m stops;<br>• full rows with the reverse and the row change;<br>• potted-plant, then greenhouse, cuts.<br>Compare with the Monte Carlo predictions using the same analysis code. | all | 4–9 | sim-vs-real table in the thesis (stop error, lateral error, cut success with CIs) |

**Critical path:** 1 → 2 → 3 → 4/5 → 7 → 9 → 10.
**Parallel tracks:**
- item 6 (BT) runs alongside 4/5;
- item 8 runs alongside 7;
- the dataset part of item 9 runs from week 1.

---

## 5. Final IPM verdict (reconciling A, B and C)

All three reports reach the same structural conclusion.

**No interior-point solver belongs in any real-time loop of this robot:**
- **Arm:** with open-loop steppers there is no measured state to feed back. Ruckig and TOPP-RA give deterministic µs–ms constraint satisfaction.
- **Base:** at 0.2 m/s on straight rows, the constraints are almost never active. The error budget is set by δ0, gyro bias, slip and step loss, which MPC does not remove. A geometric tracker with limits, plus ESP32 speed and position loops, is the deployable choice.
- **Perception, scheduling and calibration:** the problems are small, discrete or unconstrained in practice. LM/TRF, RANSAC or enumeration are faster and deterministic on the Pi.

**IPM earns its place only at plan time or offline, with one shared toolchain** (`~/venvs/mujoco4`, Py 3.12, never system Python; CasADi + IPOPT and CVXPY + Clarabel):
1. **A's stepper-safe time-optimal path parameterisation.** A SOCP with Clarabel, but with the speed-dependent pull-out limit handled by a conservative convex approximation or a short sequential-convex loop. It is not exactly convex (§2.3).
2. **B's offline row-change optimal control problem.** IPOPT, with asymmetric steering limits, nut-rate limits and the corridor. It is solved once per greenhouse layout.
3. **Bounded calibration,** only when LM/TRF fails (A and C).

**Benchmarks:** every timing quoted for the Pi is still an estimate and must be measured on the actual Pi model (A's E-IPM-1).

**If joint encoders or an online MPC are ever added:** acados + HPIPM is the agreed first choice. Drive-train sizing by optimisation is out, because the design is frozen.
