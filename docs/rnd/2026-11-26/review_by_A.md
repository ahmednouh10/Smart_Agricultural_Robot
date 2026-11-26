# Cross-review by A (arm control, planning, optimisation) of reports B and C

Date: 2026-11-26. Reviewed:
- `docs/rnd/2026-11-26/B_base_navigation_estimation.md` (B);
- `docs/rnd/2026-11-26/C_autonomy_perception_deployment.md` (C);
- checked against my own report `A_arm_control_optimization.md` (A).

Labels:
- **[V]** = verified in the repo or in a source during this review;
- **[I]** = inference.

No other file was changed and nothing was run except grep and one web lookup.

---

## 1. Agreements, and where B and C reinforce my findings

1. **The sim validates controllers that will not run on the hardware. All three of us found it independently.**
   - C G7: the arm runs effort JTC with approved PIDs; the real arm runs position interfaces where state = command.
   - B G10: the base outputs axle torque and nut force; the ESP32 outputs PWM duty and steps.
   - A a.1: the effort PID ≈ 4 Hz with ζ≈1, versus the stepper magnetic spring ≈ 8/15 Hz, lightly damped.
   - Together this is the main sim-to-real finding of the round. It applies to **every** actuator, not only the arm:
     - the arm steppers;
     - the steering stepper (B: "the PD is a stand-in for the step generator");
     - the DC drive (torque vs duty);
     - the servos.
2. **Look-then-move makes absolute errors irrelevant to the cut. Calibration should target the relative chain.**
   - C R5.1 ("camera→TCP dominates, not arm kinematics or base pose") and B R4.1 ("the absolute base pose does not affect cut accuracy") reach the same conclusion as my R7 key insight.
   - The three reports therefore agree on the calibration priority, in this order:
     1. T_cam_tcp;
     2. hand-eye;
     3. backlash;
     4. global DH / odometry last.
3. **C's lateral capture budget (2.4 mm half-width, C a.3) is the right top-level requirement.** It sharpens my backlash finding.
   - With a 2.4 mm lateral budget, 0.1 mm of GT2 lost motion (2.9 mm at the TCP via the shoulder, A a.3) would by itself exceed it.
   - C independently recommends "approach every pose from the same direction (belt backlash)" during calibration (C R5.2). That is my R5 rule applied to calibration.
   - **Refinement [I]:** the jaw capture direction lies in the blade plane, perpendicular to the approach. The blade plane contains the horizontal pitch axis (review M-3), so the capture direction is ≈ the pitch-axis direction (sideways).
     - Errors of the **yaw** joints (shoulder/elbow backlash, step loss, lag) project almost fully into the capture direction.
     - An MG995 pitch error moves the TCP mostly in the vertical heading plane, i.e. along the petiole, which is tolerant.
     - So I **downgrade** my MG995 deadband concern for the cut, while keeping it for the 1° pitch requirement. I **upgrade** the yaw-joint backlash rule (A R5) to a must-have. C should confirm the jaw geometry from the CAD.
4. **Timestamped (q, q̇) setpoints buffered and interpolated on the ESP32, and executed step counts reported as the state.**
   - C R4.2 and my R2 propose the same design. C correctly labels the reported position "commanded truth, not a measurement".
5. **Home-switch re-check at every stow, and `position_valid` cleared on any fault → re-home.**
   - C R4/R3 fault table and my R4.3 match.
   - C's portable firmware library + pty FIL test (C R4.3 L1–L2) is the right way to make the firmware testable. I adopt it for the arm interpolator.
6. **Steering step loss is B's biggest risk, and it is the same physics as my arm step loss.**
   - B R2 ("one missed step burst becomes a permanent δ0 error") is the base analogue of my R4.
   - B's measures (no stationary steering, a soft limit away from the dead point, jerk-limited profiles) are "prevention by margin", exactly as in my R3/R4.
7. **No online IPM/MPC in thesis scope** (B §3.4, C §c, A c.5). Offline IPOPT is acceptable for constrained problems (B §3.3, A c.3). See §5.
8. **Supervised autonomy and the hardware-only gaps** (obstacle sensing, servo power on E-stop, joint encoders) are listed identically by all three.

---

## 2. Disagreements and errors (with evidence)

### 2.1 Corrections to my own report
- **Retracted (partly):** my diagnosis table implied that no position-mode arm configuration exists.
  - **Correction [V]:** `ros2_ws/src/greenhouse_robot_bringup/config/controllers.yaml` exists. It is used by `mock.launch.py`, `real.launch.py` and the old Gazebo position mode (`sim.launch.py` l.117), with `command_interfaces: [position]` and `open_loop_control: false`. C G7 cites it correctly.
  - **New finding from this, a deployment bug [V]:** its tolerances are stale and **5–6× looser than the student-approved gates**:
    - `controllers.yaml`: goal 0.02 rad on shoulder/elbow/pitch, 0.005 m lift, path 0.2 rad, `goal_time: 0.5`;
    - `controllers_effort.yaml`: goal 0.00358 / 0.00554 / 0.01276 rad, 0.002 m, path not checked, `goal_time: 2.0`.
  - `real.launch.py` would load the loose set on the robot. The tolerance values must come from one source (`cut_tolerances.yaml` plus a generated block). `open_loop_control` should be `true` for the open-loop arm.
  - My R1 conclusion stands: no **MuJoCo** mode exercises `controllers.yaml`.

### 2.2 Report B
1. **Wrong DOI [V].** Verscheure et al. 2009 is `10.1109/TAC.2009.2028959`, not `10.1109/TAC.2009.2024569` (B §8). It is cited in both B and A, so fix it before it reaches the thesis bibliography.
2. **R2.5 steering homing "by stall detection at reduced current".**
   - The review lists TB6600 drivers [V] (`system_architecture_review.md` H-3 area). They have no stall detection.
   - StallGuard (if a TMC part is ever used) is unreliable below ~1–2 rev/s (Analog AN-002).
   - What *is* possible open loop is **crash homing**: drive into the hard stop at reduced current and let the rotor slip. The error is quantised to 4 full steps = 0.025 mm at the nut, which is negligible.
   - The force needs a check. Through the self-locking M8×1.25 screw, F = T·2π·η/ℓ = 0.52 × 2π × 0.30 / 0.00125 ≈ **780 N at full current** [I, from `motors.yaml` values]. Even 30 % current gives ≈ 230 N into the left kingpin stop and linkage.
   - Recommendation: a limit switch at the left end if one exists. Otherwise crash homing only at a computed current that keeps the stop force under the linkage's rated load, at a very low step rate, with the step count logged.
3. **R3 parked hold with an I-term on encoder counts while the arm works.**
   - On a geared DC motor with backlash, an integral position hold risks a limit cycle that shakes the parked base during the 1 s window between the look and the cut. That is the only window in which base motion matters (look-then-move re-measures the target before it).
   - Recommend:
     - **driver brake mode** (both low-side switches on: passive and silent) as the default while parked on the flat;
     - an encoder-creep monitor: abort the cut if counts change between the look and the shear close;
     - active hold only when the IMU pitch says slope.
   - B already lists brake mode as an option. I am asking that it be the default.
4. **R3 "keep `DifferentialEffortController` as the sim emulation".** This has the same flaw as the arm.
   - The approved PI gains output torque. The firmware PI outputs **duty**, with a PWM dead band and a battery-voltage dependence.
   - The sim should drive a voltage-input DC motor model, τ = K_t(d·V_bat − K_e ω)/R, with the dead band, and run the **firmware's own PI code** (C's portable library) in the loop. Then the duty-gains that are tuned and approved in the sim are the ones flashed.
   - This is the base counterpart of my R1.
5. Minor: B §1.3(c) assumes a 0.01 °/s gyro bias (labelled [I]). That is an optimistic figure for consumer MEMS after calibration. Ask for the IMU part and run the Allan log first (B already plans it).

### 2.3 Report C
1. **R5.4 "accept look frames after |q̇| = 0 for ≥ 300 ms".**
   - With open-loop steppers, q̇ is the **commanded** velocity, so it says nothing about physical settling.
   - The arm's load mode is ≈ 8 Hz and lightly damped [I, A appendix]. With ζ = 0.05 the decay time constant is 1/(ζω) ≈ 0.4 s, so after 300 ms the ringing has decayed by only ≈ 50 %.
   - Two fixes:
     1. jerk-limited profiles (A R3) make the residual small;
     2. an **image-based settle check**: the keypoint or ChArUco corner moves < 0.3 px between consecutive frames.
   - The dwell should come from the identified ζ (≥ 3 time constants), not a fixed 300 ms.
2. **R4 L3 "high-gain position actuators + optional step-loss injection" as the stepper mode.**
   - Useful as a quick first tier, but it never produces slip *from physics*: overload, contact with stems, a lateral reaction in the cut. It is also stiffer and better damped than the real stepper, so it hides ringing.
   - Proposed two tiers:
     - **L3a** = C's version, for pipeline and fault-path testing;
     - **L3b** = my sin-law stepper plugin (A R1), for the error budget and the Monte Carlo.
3. **R4.2 buffer "1–2 cycles".** 10–20 ms is likely too short. USB-CDC latency plus non-RT Linux p99.9 jitter can reach several ms.
   - Arm moves are pre-planned, so extra lead time costs nothing (PBVS is deferred).
   - Make the lead time a parameter, default 30 ms, and size it from the measured jitter histogram (C R8 already plans that measurement).
4. **Fault table "Step loss suspected → StowArm, re-home".** A fresh stow move from an unknown pose may sweep through the plants.
   - C's own R9 rule ("retreat along the stored approach path in reverse") should come first.
   - Corrected sequence: stop → reverse the stored path at reduced speed → stow → home → re-look.
5. **§c "an IPM on the Pi adds runtime variability".** This is the weak argument.
   - IPMs have the *most* predictable iteration counts of the QP classes. Active-set methods are the variable ones.
   - The correct argument is that there is no feedback for an optimiser to use, and that Ruckig/TOPP-RA are deterministic and faster. The verdict is unchanged.
6. **R8 "PREEMPT_RT not needed".** I agree, *given* timestamped buffered streaming. I wrote "use it if available". Let us converge on: measure the Pi cycle-jitter histogram first, and adopt RT only if p99.9 exceeds the buffer lead time.

---

## 3. Conflicts between recommendations, and how to resolve them

| # | Conflict | Resolution (proposed) |
|---|---|---|
| K1 | **Who owns step-loss recovery: the BT or the firmware?** | Split by information and by time scale. **Firmware:** immediate safe state (decel-to-hold on a timeout, outputs off on E-stop); the homing routine itself (deterministic switch timing, endstop phase); executed step counts; clearing `position_valid`. Firmware never starts a motion on its own except a decel-to-stop. **Pi / `safety_supervisor` (C R9):** aggregates `position_valid`, the switch mismatch at stow and the heartbeats into graded levels. **BT:** every detection that needs perception (the look residual, the post-cut re-look: A R4.1/R4.2) and the whole recovery *sequence*: retract along the reversed path → stow → `HomeArm` action (which triggers the firmware homing routine) → re-look → resume or blacklist. |
| K2 | **ESP32 trajectory queue (A R2, C R4) vs ESP32 speed loop (B R3).** | No real conflict: different actuator classes. One contract with three **axis modes** sharing one frame header (seq, Pi timestamp, CRC16, COBS, watchdog, limits pushed at configure from `motors.yaml`/`steering_linkage.yaml`, `position_valid`): **STEP_STREAM** (lift, shoulder, elbow, steering nut): timestamped (t, q, q̇), Hermite interpolation, v/a limiter; state = executed steps. **VEL_LOOP** (SG775 carrier): timestamped carrier-velocity setpoint, 1 kHz PI on encoder counts with dead-band and V_bat compensation, plus a TERMINAL_POS sub-mode for the stop (B R3); state = counts and speed. **SERVO_PWM** (MG995, FT5835M): angle at 50 Hz through a calibration table; state = modelled response. |
| K3 | **Where the motion profile lives: B R2.3 wants one S-curve header shared by the controller and the firmware; A R3 uses Ruckig in MoveIt/JTC.** | **Profiles are generated on the Pi** (in MoveIt/Ruckig/TOPP-RA for the arm; the steering S-curve in the base controller). Then sim and real run the *same* profile code without the firmware in the loop. The firmware only interpolates and *limits*. Its limiter comes from C's portable library, which is also compiled into the MuJoCo hardware path (L3), so any clipping shows up in the sim too. During normal operation the limiter should never clip; a clip is reported as a fault counter. The only firmware-generated motions are homing, decel-to-stop and B's terminal stop loop. |
| K4 | **Sim actuator fidelity:** A's sin-law plugin, C's high-gain + injection, B's PD + pull-out clamp for steering. | One package of MuJoCo actuator plugins (next to `leaf_cut.cpp`): `stepper` (sin-law, pull-out vs speed, microstep quantisation, belt deadband/compliance; used by the arm **and the steering nut**, so B's δ0-from-step-loss is simulated physically), `dc_motor_voltage` (B, with the firmware PI in the loop), `hobby_servo` (50 Hz, deadband, slew, stall). C's L3a stays as the fast tier. |
| K5 | **New sensor models in MuJoCo vs the CAD-only rule:** B wants an IMU site, C wants a wrist `<camera>`. A adds no sensor. | Ask the student for **one** ruling: "measurement-only models of sensors that physically exist on the robot (D405, IMU) are allowed; no new parts, joints or actuators". This matches the existing exception for "measurement-only plugins" in memory. |
| K6 | **Three Monte Carlo proposals** (A R7.4, B R6, C R6). | One Track B harness (Python MuJoCo, no ROS) with pluggable error models: B owns the base stop/heading errors, C owns perception/calibration/stalk, A owns the arm plant (backlash, k_mag, slips, MG995). Common output: success probability with a Wilson CI, plus the error-budget boundary. It runs off the laptop (C's CI runners) because of the overheating and the hung GPU driver. |
| K7 | **Calibration order:** C R5 (camera→TCP first) vs A R7 (one bundle adjustment of joint offsets + hand-eye). | Adopt C's order. (1) T_cam_tcp (blade tips in view or the needle test). (2) A single ChArUco session solved as a bundle adjustment for hand-eye + joint zero offsets + lift scale, with pitch and lift variation (C's observability point: pure yaw rotations leave z unobservable). (3) Backlash from the same data (reversal poses). One script, one board, one procedure. |
| K8 | **Base during arm work:** B's active position hold vs passive. | Brake mode by default + an encoder-creep abort between the look and the cut (§2.2.3). Active hold only on slopes. |

**Answers to questions addressed to A:**
- **B Q2 (base reaction ≤ 5 mm?)**
  - With jerk-limited arm motion the reaction torques are small: the peak shoulder joint torque is ≈ 0.18 N·m at 2 rad/s² [I].
  - The sim already shows 0.93 mm (B's figure).
  - What matters is no creep *between the look and the cut*: hence K8's creep abort.
- **B Q3 (IK takes the estimated pose?)**
  - Yes. The analytic IK takes the target in `base_footprint`. At the look step the target comes from the camera through FK only, so the base estimate enters only the coarse pre-cut selection.
  - It must come from `row → base_footprint`, never from ground truth (B G1 applies to the arm targets too).
- **C Q1 (stepper mode owner).** Yes, A owns L3b and the plugin package. C supplies the portable interpolator/limiter library for L3a and the firmware.
- **C Q2 (use û; arm lateral contribution).**
  - Yes. û from the 2 keypoints should set the pitch and the elbow branch: choose the branch whose blade-plane normal is closest to û.
  - The arm's worst-case lateral contribution over the 30 mm, with jerk limits and the unidirectional rule [I]: ≈ 0.4 mm of ringing/lag + 0.37 mm of microstep quantisation (1/16 at 0.559 m) + ~0 backlash ≈ **0.5–0.8 mm**.
  - Without the unidirectional rule, add up to 2.9 mm per 0.1 mm of lost motion.
  - To be confirmed with L3b in the Monte Carlo.
- **C Q3 (`tcp_joint` re-identification).** Yes. It is the first calibration item (K7).

---

## 4. Proposed JOINT top-10 roadmap

Ordered by the critical path. Owners in brackets.

| # | Item | Owner | Depends on | Content |
|---|---|---|---|---|
| 1 | **Student decision batch** | student (A, B and C prepare) | — | Open loop vs encoder steppers and the mechanical facts (J2 gearbox, J4 MG995 vs stepper; `main.tex` l.768/2438 vs `motors.yaml`); Pi 4 vs 5; driver models (TB6600? alarm pin?); IMU part and encoder shafts; the K5 sensor-model ruling; the keypoint definition (C G3); a GitHub remote for CI. |
| 2 | **Interface contract v1 + single config source** | C (A, B) | 1 | K2 axis modes and frame spec. Joint names/interfaces identical in sim and real. Generate the tolerances in `controllers.yaml` from the approved gates (§2.1 bug). `open_loop_control: true`. Limits pushed from `motors.yaml`. |
| 3 | **Perception data track (long lead, in parallel)** | C + student | 1 | Group-split re-evaluation, D405-on-wrist test set, 2-keypoint relabel (C R1). It runs in parallel with 4–9 because it is the longest item and only needs the student. |
| 4 | **Actuator-honest MuJoCo mode** | A (B, C) | 2 | K4 plugin package (stepper for the arm and the steering nut, DC voltage motor with the firmware PI, hobby servo) + position-mode JTC + base velocity/position interfaces. Positive controls (overload → slip; 30 % load → none). Re-run T1–T7 and the base D-scenarios. |
| 5 | **Sensor models + synthetic perception** | C (B) | 1 (K5), 2 | Wrist `<camera>` with the real topic names, a synthetic keypoint backend with segmentation visibility (C R2), IMU site (B R1). |
| 6 | **Motion-quality layer** | A, B | 4 | Arm: Ruckig + jerk limits, TOPP-RA path-exact cut approach, RNEA torque gate, unidirectional final approach (A R3, R5). Steering: soft limit, steer-hold, S-curve (B R2). Validated on L3b. |
| 7 | **Estimation and stopping** | B | 4, 5 | EKF + ZUPT + δ0 calibration, stop-by-encoder with the terminal loop and a learned lead (B R1, R3). Stops no longer read ground truth (B G1). Brake-mode hold + creep abort (K8). |
| 8 | **BT.CPP v4 executive with one fault/recovery table** | C (A, B) | 2, 5 | C R3 with K1 ownership: the step-loss, perception-gate (C R1.4) and look-residual (A R4) rows. Recovery = reverse the stored path → stow → home → re-look. |
| 9 | **One Monte Carlo + CI + MCAP logging** | C (A, B) | 4, 5, 8 | K6 harness, nightly headless runs off the laptop, MCAP in the same schema in sim and real, and look snapshots (C R6, R7). Output: the error-budget boundary that sets the C R1 gate and the A R4 thresholds. |
| 10 | **Firmware + SystemInterface, FIL → HIL, then hardware calibration and the sim-real loop** | C, A, B | 2 (FIL can start right after 2); hardware for HIL | C R4 L1–L4. Bench: homing with endstop phase (A R6), step-loss and steering tests (A R4, B R2), motor ID (B R8). Then K7 calibration, bag replay into the L3b model, and a parameter fit (A R7). Then potted-plant cuts. |

**Critical path:** 1 → 2 → 4 → 6/7 → 9 → 10. Items 3 and 10-FIL run in parallel from week 1.
**Gate between sim and hardware:** item 9 must show P(cut success) with a CI on L3b *before* the first field cut, so the hardware campaign tests a prediction rather than exploring blind.

---

## 5. Final IPM verdict (reconciling A, B and C)

All three reports converge: **no interior-point solver (and no MPC) runs online on the Raspberry Pi in the thesis scope.**
- The arm is open loop, so it has no state to feed back. Ruckig/TOPP-RA give the same constraint satisfaction deterministically in µs–ms.
- The base runs at 0.2 m/s on straight rows, where the constraints are almost never active. Its errors come from estimation (δ0, gyro bias, slip), which MPC does not fix (B §3.2).
- The perception, calibration and scheduling problems are small, so LM, RANSAC or enumeration solve them faster and more transparently (C §c).

IPM earns its place **offline / at plan time, in one shared toolchain** (CasADi + IPOPT and CVXPY + Clarabel in `~/venvs/mujoco4`, never system Python):
1. A: the convex (SOCP) time-optimal cut-approach and transit profiles with the stepper's speed-dependent pull-out limit, as the benchmark for, and the source of, the Ruckig/TOPP-RA limits (experiment E-IPM-1).
2. B: the constrained row-change manoeuvre with the asymmetric steering limits, solved once per greenhouse geometry.
3. A and B: bounded or coupled calibration fits, only where scipy's bounded least squares is not enough.

Online use (acados + HPIPM, benchmarked on the actual Pi first, with a fallback controller) becomes worth reconsidering only if the arm gains joint feedback (encoders, out of scope) or PBVS with real feedback is adopted, or if the base speed rises above ≈ 0.5 m/s.
