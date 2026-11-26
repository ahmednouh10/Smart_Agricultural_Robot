# R&D B: Base, navigation and state estimation (sim-to-real)

**Author:** researcher B (base, navigation, state estimation). **Date:** 2026-11-26.
**Scope:** software only. The design is frozen. Anything that needs hardware is listed separately in §6.
**Method:**
- read the repo: controller source, configs, mission script, sim results, linkage model, thesis text;
- ran a few light offline Python checks on the linkage model (no simulation, no build);
- web research (sources in §8).

**Evidence labels used below:**
- **[V]** verified in the repo or by a calculation in this report;
- **[I]** my inference or engineering judgement;
- **[L]** from the literature or documentation.

---

## 0. Summary of the verdicts

| # | Recommendation | Effort | Deployment value |
|---|---|---|---|
| R1 | Heading from the IMU with zero-velocity gyro-bias updates while parked, plus steering-zero (δ0) calibration and online estimation. Never use steering-derived yaw alone on hardware. | S–M | **Highest.** Without it, the robot drifts sideways into the plants within one or two segments. |
| R2 | A steering software envelope: a right-turn soft limit ≥ 3 mm from the dead point, no steering while stationary, rate limits, homing only toward the left end, and a one-profile implementation shared by the sim and the ESP32. | S | High: protects the stepper (step loss = lost steering zero) and the linkage. |
| R3 | Stop by encoder distance. Speed loop and terminal position loop on the ESP32, a jerk-limited profile, a learned stop lead, and model feed-forward (mass, slope, C_rr). Close the "stops use ground truth" gap in the sim. | M | High: makes the 20 mm stop gate reachable on hardware and removes the ramp sag without retuning the approved PI. |
| R4 | Fixes relative to the row, using the existing wrist D405: stem-line and bed-edge lateral and heading fix at each stop; stems as along-track landmarks; compensation in the IK (already the mission's pattern). No base re-move unless a target set is out of reach, and then only before HoldChassis. | M | High: bounds the drift for whole rows, not only per segment. |
| R5 | A small custom `row_drive` (Stanley or pure pursuit on the row line) with integral/δ0 compensation, asymmetric curvature limits and **sign-scheduled gains for reversing**. The current P-law is unstable in reverse, shown below. | S–M | High for the row-end reverse. |
| R6 | Sim fidelity and Monte Carlo: sensor and actuator error injection, a smooth load-following rolling-resistance model (removes the false static hold), domain randomisation, and a fast non-ROS Monte Carlo with Track A spot checks. | M–L | Medium-high: turns "works in MuJoCo" into a claim with error bars. |
| R7 | Software safety: watchdog, a torque budget clamp (limits the push force), effort residual for stall/collision, wheel/IMU/steering disagreement checks, I²t thermal estimate, tilt check, speed limits at three layers. | S–M | High (people work in the aisle). Real obstacle detection needs hardware (§6). |
| R8 | Calibration and system ID from bags: PWM dead band, motor constants, C_rr from steady duty (no load cell), odometry scale, δ0, gyro bias. Bounded least squares. | S–M | Medium-high: feeds R1, R3 and R6. |

**IPM verdict for the base (§3):**
- **Online:** do not use an IPM-based MPC on the Pi for row tracking or stopping. MPPI and OSQP-MPC are not needed either.
- **Offline:** use CasADi + IPOPT, in the Py 3.12 venv, never in system Python, for:
  - the constrained row-change manoeuvre (asymmetric steering limits);
  - the bounded calibration problems that have coupled constraints.

---

## 1. Diagnosis of the current state (with evidence)

### 1.1 What is solid
- **The drive model is consistent.** It has one motor, an open differential (equal torque split, mean-speed PI) and the DC torque-speed line, applied before the split.
  - Evidence: `ros2_ws/src/greenhouse_robot_controllers/src/differential_effort_controller.cpp` l. 204–223.
  - The MuJoCo base validation passes 230 of 242 checks (`ros2_ws/sim_results/mujoco_base/SUMMARY.md`). [V]
- **The steering linkage is modelled from the CAD,** with a table inverse (angle → nut) and a trapezoidal nut reference (`.cpp` l. 241–259; `tools/steering_linkage/README.md`). [V]
- **The integrated mission passes C1–C5** (`sim_results/mujoco_integrated/SUMMARY.md`):
  - stop error along / lateral is 5.52 / 0.15, 5.49 / 0.18 and 5.45 / 0.19 mm;
  - odometry minus ground truth is [5.3, −1.0], [12.4, −5.0] and [19.4, −12.0] mm at the three stops. [V]

### 1.2 Gaps that matter on hardware

| # | Finding | Evidence | Why it matters on the real robot |
|---|---|---|---|
| G1 | **Driving and stopping use ground truth.** `drive_to()` reads `R.base()` from `/ground_truth`; `hold_chassis()` uses the ground-truth speed; the IK targets use the ground-truth stop pose. | `tools/mujoco_mission/mission.py` l. 122, 266–293, 320 (`to_base`); RULES §4 "Stopping uses ground truth" | The 5.5 mm stop error is a control-only number. It says nothing about estimation error, which dominates on hardware. [V] |
| G2 | **The stop error is a constant +5.5 mm overshoot** (std ≈ 0.03 mm over 3 stops). The command is zeroed 2 mm early, at the 0.02 m/s creep. | results.json C3; `mission.yaml` `stop_window: 0.002`, `v_min: 0.02` | The error is systematic, so it can be learned (R3). On hardware, friction and battery spread will add to it. [V] |
| G3 | **No IMU in the model, and no EKF config.** `robot_localization` is not installed. `ekf_odom_tf_off.yaml` only turns the controller TF off. `real.launch.py` refers to a hardware plugin that does not exist yet. | `grep imu` in `greenhouse_robot_description/urdf` and `generate_mjcf.py`: none; `dpkg -l`: no `ros-humble-robot-localization`; `real.launch.py` l. 1 "TEMPLATE" | Heading on hardware will come from the steering angle unless the IMU is fused, and the steering angle is **not measured** on hardware (see G4). [V] |
| G4 | **In the sim, odometry yaw uses the true kingpin angles. On hardware there is no kingpin encoder.** The steer angle will be the step count mapped through the linkage table, so any steering-zero error δ0 goes straight into the odometry yaw. | `controllers_effort.yaml` `front_wheels_state_names` = kingpin joints (MuJoCo measures them); arch. review H-3 "open-loop steppers" | See §1.3: a 1° δ0 gives a 72 mm lateral error after one 1.8 m segment if the IMU is not fused. [V calc] |
| G5 | **The stroke end is only 1 mm before the coupler–crank dead point** (−15.1 vs −16.1 mm). The coupler–crank transmission angle there is ≈ 13°. A ±0.5 mm error in a link length moves the dead point by 0.4–0.6 mm. | `linkage_analysis.json`; my sweep with `steering_linkage.py` (§1.3) | Build tolerance plus zero error can use up the 1 mm margin. D7 in the sim already shows a 0.49 N·m (94 % of holding) stepper spike when leaving the stroke end while reversing. [V] |
| G6 | **The wheels steer while stationary.** At v = 0 the Ackermann controller commands δ = 0, so the wheels steer back to straight at every stop. | `mujoco_base/SUMMARY.md` "Steering at a stop" | Stationary scrub is the highest steering load: 0.09 N·m straight, 0.25 N·m at −15 mm, versus 0.52 N·m holding. Steering at every stop risks missed steps, and each missed step is a permanent δ0 error. [V] |
| G7 | **The ramp speed sag** is 0.18 m/s for about 2.3 s, because the PI has no feed-forward. | `mujoco_base/SUMMARY.md` observations | It moves the arrival time and the stop, and it gets worse with C_rr > 0.10, which is likely on soil (VALIDATION: Bekker 0.12–0.18). [V] |
| G8 | **Rolling resistance is a Coulomb torque on the wheel joints,** from the static loads. It also holds the robot still on a 5° slope (F3 roll-back 0 mm), which a real rolling resistance does not do. | thesis `main.tex` l. 1548–1559; VALIDATION l. 274 | F3 cannot be claimed for hardware. The parked-hold behaviour on a slope is untested. [V] |
| G9 | **The mission has no reverse.** The forward drive law, κ = −(k_lat e_lat + k_yaw e_yaw), becomes unstable for v < 0 (§1.3). | `mission.py` l. 266–280; `grep reverse`: none | The row-end reverse is part of the real mission. [V calc] |
| G10 | **On hardware, the base command interfaces are not torque.** The ESP32 outputs a PWM duty to the DC motor and step pulses to the stepper. `DifferentialEffortController` outputs axle torque and nut force. | `.cpp` l. 151–157; thesis l. 1524 and 1657 "The same chain will run on the robot" | The torque → PWM and force → steps mapping is undefined. That claim in the thesis is not yet true. [V/I] |
| G11 | **The odometry covariances are not set.** The Humble `steering_controllers_library` declares `pose_covariance_diagonal` and `twist_covariance_diagonal`; `controllers_effort.yaml` does not set them. | `/opt/ros/humble/include/steering_controllers_library/...` params (l. 305–310); `grep covariance` in the bringup config: none | An EKF needs realistic covariances on `/odom`. [V] |
| G12 | **`rear_wheel_track` is 0.28 m (the kingpin track), but the physical rear track is 0.44 m.** | `controllers_effort.yaml` l. 46; arch. review §3 | Any yaw computed from the rear wheel-speed difference must use 0.44 m, or a calibrated effective value, not the controller parameter. [V] |
| G13 | **No obstacle or person detection** (B-1). | `docs/system_architecture_review.md` B-1 | Software can reduce harm (R7) but cannot replace a detector (§6). [V] |

### 1.3 Supporting calculations (light Python and algebra, no simulation)

**(a) Steering zero error, odometry-only heading** [V calc]
- Odometry yaw rate = v tan(δ_cmd)/L, but the true yaw rate = v tan(δ_cmd + δ0)/L.
- The tracker drives the odometry error to zero, so the real robot keeps turning with curvature κ0 = tan δ0 / L.
- The lateral error after d metres is ≈ d² κ0 / 2.
- With δ0 = 1° (κ0 = 0.0448 1/m):
  - 72 mm after one 1.8 m segment (the aisle clearance is 105 mm each side: 0.70/2 − 0.245);
  - 0.8 m after a 6 m row.

**(b) Steering zero error with the IMU heading fused** [V calc]
- The mission's P-law settles at e_lat = κ0 / k_lat, with k_lat = 4 1/m².
- δ0 = 1° gives 11 mm; δ0 = 2° gives 22 mm, which is above the 20 mm lateral gate of RULES §4.
- So δ0 must be calibrated to well under 1°, or the law needs integral action.

**(c) Gyro bias** [I, assumed bias]
- Assume a well-calibrated consumer MEMS gyro with b = 0.01 °/s.
- **Without a zero-velocity update while parked:** the heading error grows over the whole mission (about 272 s for 3 areas, most of it parked). It reaches about 1°, 1.9° and 2.8° at the three drives. The lateral error then adds up to about 30 + 60 + 90 ≈ 180 mm over three 1.8 m segments.
- **With a zero-velocity update** (bias re-estimated and yaw rate clamped while held): only the driving time counts, about 10 s per segment. The lateral error is about 3 + 6 + 9 ≈ 18 mm.

**(d) Reverse stability of the current drive law** [V algebra]
- ė_lat ≈ v e_yaw and ė_yaw = v κ, which gives ë_lat = −v² k_lat e_lat − v k_yaw ė_lat.
- For v > 0 the damping term is positive. For v < 0 it is negative, so the law is unstable.
- The yaw gain must be scheduled as k_yaw·sign(v), or the controller must use a reverse-specific law (R5).

**(e) Right-turn margin of the linkage** (`steering_linkage.py`, offline sweep) [V]
- Values are relative to straight ahead. μ_A is the coupler–crank transmission angle (90° = ideal, 0° = dead point). The stepper torques are the analysis's scrub loads, with the 0.30 screw efficiency.

| nut [mm] | single-track δ [°] | μ_A [°] | stepper torque, soil stationary [N·m] | stepper torque, rolling [N·m] |
|---|---|---|---|---|
| 0 | 0 | 46.4 | 0.091 | 0.027 |
| −10 | −12.7 | 30.4 | 0.125 | 0.037 |
| −12 | −15.9 | 25.2 | 0.145 | 0.043 |
| −13 | −17.8 | 21.9 | 0.163 | 0.049 |
| −14 | −19.9 | 18.2 | 0.191 | 0.057 |
| −15 | −22.4 | 13.2 | 0.253 | 0.075 |
| −15.8 | (stroke end is −15.1) | — | 0.475 | 0.142 |

- The dead point is at −16.11 mm nominal.
- With the coupler ±0.5 mm it moves to −16.49 / −15.71 mm; with the crank arm ±0.5 mm, to −16.71 / −15.50 mm.

### 1.4 What the MuJoCo results can and cannot claim

**Can claim [V]:**
- the mission logic and its flow-chart conformance;
- the controller chain wiring and limits: the motor line, the stepper pull-out, the timeouts (F2);
- the linkage geometry, dead point and Ackermann error;
- reach and IK feasibility from a given stop pose;
- that a stop controller *can* reach ≤ 6 mm when the pose is perfectly known;
- relative comparisons between control laws **under identical model assumptions**.

**Cannot claim [V/I]:**
- **Absolute odometry drift.** Slip in the sim is 0.3–0.8 %. The tyres are spheres, and there is no soil deformation, rut or plastic film.
- **Heading drift.** There is no IMU and no steering-zero error, and the kingpins are measured exactly.
- **Stop accuracy on hardware.** The sim has no PWM dead band, gearbox or differential backlash, encoder quantization, battery sag or ros2_control/micro-ROS latency.
- **Stepper step loss.** The PD is a stand-in for the step generator.
- **Parked hold on a slope** (G8).
- **Motor thermal behaviour.**
- **Behaviour with C_rr or μ outside the single assumed value.**

**Consequence:** every base number in the thesis should carry the label "under nominal model, perfect state". R6 adds the error bars.

---

## 2. Ranked recommendations

### R1. Heading and odometry: fuse IMU yaw rate, add zero-velocity bias updates, calibrate and estimate δ0 (effort S–M)

**What:**
1. **Standard odometry frame (REP-105).**
   - Run `robot_localization` `ekf_node` in `two_d_mode`, publishing `odom → base_footprint`. The controller TF is already switchable off (`use_ekf`).
   - Fuse from `/odom` (the Ackermann controller):
     - `vx`;
     - `vy = 0` as a non-holonomic pseudo-measurement;
     - `vyaw` with a **large** variance, because it is corrupted by δ0.
   - Fuse from the IMU: `vyaw` only.
   - Do **not** fuse an absolute magnetometer yaw. The frame is steel and aluminium, and there are greenhouse steel structures.
   - Set `pose_covariance_diagonal` and `twist_covariance_diagonal` on the controller (G11).
2. **A small IMU pre-filter node: zero-velocity update (ZUPT) plus bias.**
   - It removes the gyro bias, re-estimated by averaging during every `HoldChassis`. The robot is known to be still then: encoder counts are constant and the arm reaction is a zero-mean vibration.
   - While held, it publishes a yaw rate of 0 with a small variance.
   - It also keeps the static start-up calibration and checks temperature drift by comparing successive parked estimates.
3. **A second yaw-rate source that does not depend on steering:**
   - ψ̇_w = r(ω_R − ω_L)/t_r, using the **physical** rear track t_r = 0.44 m or a calibrated value (G12), not the controller's 0.28;
   - it needs per-wheel encoders (question for the student, §5);
   - fuse it as a third yaw-rate input with a moderate variance, or use it only for monitoring (R7).
4. **Calibrate the steering zero δ0** (software only):
   - drive 3–5 m straight forward, then the same distance in reverse, at 0.1–0.2 m/s;
   - with the gyro bias known from standstill, δ0 ≈ atan(L ψ̇ / v);
   - forward and reverse runs separate δ0 (the yaw-rate sign flips with v) from the residual gyro bias (it does not);
   - store δ0 as a step offset;
   - online, keep δ0 as a slow random-walk state in the row estimator (R4), or add integral action in `row_drive` (R5).

**Why for this robot:** this is the dominant sim-to-real failure mode (§1.3 a–c).
- The steering is open-loop.
- The aisle clearance is only 105 mm per side.
- The robot spends about 85 % of a mission parked, so unmodelled gyro bias would integrate mostly while the robot is not moving.

**Sim-to-real impact:** very high. It turns the lateral error from tens of cm per row into about 1–2 cm per segment, which R4 then bounds.

**Risks:**
- The IMU mount is unknown, so the frame and the lever arm are unknown.
- `robot_localization` is in maintenance mode, with a proposed sunset in favour of `fuse` but no date [L]. That is acceptable for a thesis; it is stable on Humble.
- `fuse` is more extensible (custom bias and δ0 states) but heavier; its Humble release status needs checking [L].

**Validate:**
- **MuJoCo.** First, the student must approve adding the IMU as a **measurement-only, massless** site and gyro sensor, because the CAD-only rule applies (§5). Then:
  - inject a gyro bias of ±0.05 °/s plus noise, δ0 of ±2°, and encoder quantization;
  - run the mission with stops on `/odometry/filtered`;
  - score against ground truth with the existing C3 rules (lateral ≤ 20 mm, yaw ≤ 2°).
- **Hardware:**
  - a static gyro Allan-variance log (30 min);
  - the δ0 forward/reverse procedure;
  - a 10 m straight run with a chalk line, measuring the lateral offset with a tape every 2 m.

**Sources:** `robot_localization` docs and the sunset thread; `fuse`; odometry calibration for car-like robots (Kelly/CMU 2012, arXiv 2204.12818, arXiv 2005.08284); the yaw-rate steering-bias method (tractor patent US 12018945). Links in §8.

### R2. Steering software envelope and the stepper (effort S)

**What:**
1. **Right-turn soft limit at ≥ 3 mm from the measured dead point.**
   - Nominal: nut ≥ −13 mm, so μ_A ≥ 22°, δ ≥ −17.8° and R_min ≈ 1.21 m.
   - The rest of the current stroke, down to −15.1 mm, becomes a "manoeuvre-only" band. It is allowed only while rolling (v ≥ 0.05 m/s), only at a reduced step rate, and only when the row-change planner asks for it.
   - Keep the hard clamp at the table end.
   - Re-derive both limits from the **measured** dead point at commissioning (G5). Approach it slowly at reduced driver current and watch the kingpin angle with the IMU on a wheel or a protractor. Never pass the dead point.
2. **No stationary steering.**
   - Hold the last steering command when |v_cmd| < ε. Today the Ackermann controller recentres to 0 at v = 0 (G6).
   - Apply steering changes only while the carrier is rolling, and limit the steer rate to k·|v|.
   - Implement this as a small "steer-hold" gate in `DifferentialEffortController` (nut mode) or in `row_drive`.
   - It removes the worst scrub load and the recentring at every stop.
3. **One profile implementation.**
   - The sim's profile ends with a velocity step: the torque peaks occur within 4 ms of the profile end (`mujoco_base/SUMMARY.md`), because the reference snaps to zero when |e| ≤ |v|dt (`.cpp` l. 252).
   - Replace it with a jerk-limited (S-curve) profile, or a discrete-exact trapezoid that reaches v = 0 at the target.
   - Put it in a header shared by the controller and the ESP32 step generator, so the sim runs exactly the profile the real driver uses.
   - On hardware, the PD is replaced by the step generator. Only the profile carries over.
4. **Lookup-table inverse.**
   - Keep the monotonic table angle → nut. Check monotonicity at load time; the controller already validates that the angles are strictly increasing.
   - Add the measured δ0 and the measured dead point as parameters.
   - Use a rate limit expressed in nut mm/s, not in degrees/s: the gain varies from 0.75 to 3 °/mm (§1.3 e).
5. **Homing.**
   - Home toward the **left** end only (kingpin limit 40°, far from the dead point), with a limit switch if one exists, otherwise by stall detection at reduced current.
   - Then move to straight using the calibrated count, and re-check δ0 on the first straight drive (R1.4).
   - Never home or "find the end" toward the right.

**Why:** with the steering open-loop, one missed step burst becomes a permanent δ0 error. That couples R2 directly to R1.

**Sim-to-real impact:** high, and it costs nothing at runtime.

**Risks:**
- A reduced right lock may make a right row change longer. Quantify it with the offline planner (§3.3).
- The "steer only while rolling" rule needs a small rolling start before a turn.

**Validate:**
- **MuJoCo:** re-run the steer scenarios (D3, D5, D7, D8) with the soft limit and the steer-hold gate. Expect D7 ≤ 0.26 N·m and the D3 kingpin error ≤ 0.5°.
- **Hardware:** a step-loss test. Command N cycles left/right, return to the left home, and compare step counts. Run it at the soft limit and in the manoeuvre band, on soil, stationary and rolling.

**Sources:** the linkage analysis in the repo; transmission angle ≥ 40–45° as the usual design guideline [L]. If the driver is a TMC2209-class part, StallGuard can be used for homing and stall detection [L, needs the driver type].

### R3. Stop-by-distance on a DC motor with an open differential (effort M)

**What:**

*Architecture (hardware deployment):*
- Run the carrier-speed PI on the **ESP32** at 0.5–1 kHz with PWM output. Expose a `velocity` command interface (carrier speed) and `position`/`velocity` states (counts) to ros2_control.
- Keep `DifferentialEffortController` as the **sim emulation** of that loop (G10).
- This removes micro-ROS jitter from the speed loop and gives one obvious place for the PWM dead-band compensation and the battery-voltage scaling.
- This is coordinated with C (§5).

*Motion profile:*
- Distance-to-go from the **encoder carrier distance** projected on the row line (the EKF heading).
- A jerk-limited deceleration, followed by a short **terminal position loop on encoder counts** (PI on position, with a dead band of a few counts).
- This replaces the "creep at v_min and cut at the 2 mm window" approach. The creep and window design produces the constant +5.5 mm overshoot (G2), and at 0.02 m/s a 12 V gearmotor sits in its stiction and dead-band region [I].

*Learned stop lead:*
- d_lead,k+1 = d_lead,k + γ·e_k, with γ ≈ 0.3–0.5. This is a scalar iterative-learning update.
- It removes the systematic part (5.5 mm in the sim) per surface and tank level.

*Feed-forward (no PI retune):*
- τ_ff = r/(nη)·(C_rr M g cos θ + M g sin θ + M a_ref).
- θ is the pitch from the IMU accelerometer, low-passed while the speed is constant. M is from the tank level, known from the dosing log. C_rr comes from R8.
- This removes the ramp sag (G7). The approved PI gains stay; adding the feed-forward path still needs **student approval**.

*Parked hold:*
- Active position hold, using the ESP32 PI on counts with an integral clamp, or the driver's brake mode.
- Verify on the 5° ramp on hardware, because the sim's F3 hold is an artefact (G8).

*Stationarity test:*
- "No encoder count change for 300 ms", instead of a speed threshold of 1 mm/s.
- A speed estimate at 1 mm/s is below the encoder's resolution at typical CPR [I].

*Close the ground-truth gap in the sim:*
- `drive_to()` and `hold_chassis()` should read `/odometry/filtered`. Ground truth is only for scoring.
- Report C3 against ground truth, as now.

**Why:** the 20 mm stop gate is achievable on hardware only if the control error is small and repeatable. The estimation error (R1/R4) then sets the remainder.

**Sim-to-real impact:** high.

**Risks:**
- Gearbox backlash: if the encoders sit on the motor shaft, wheel-side backlash adds 1–3 mm [I].
- The I-term of the position hold can fight the arm's reaction loads. Use a dead band.

**Validate:**
- **MuJoCo:** stops on `/odometry/filtered` with injected encoder quantization, a 10–20 ms command latency and a PWM dead-band model (R6). Use the same C3 gates.
- **Hardware:** 20 repeated 1.8 m stops on concrete and on soil, at both tank levels. Measure with a tape or a floor mark; report the mean and 2σ.

**Sources:** Ohnishi's disturbance-observer approach (feed-forward plus robust loop), CasADi/IPOPT for offline profile checks (§3); Nav2 RPP's approach-velocity scaling as an off-the-shelf reference [L].

### R4. Fixes relative to the row with the existing wrist D405 (effort M; perception co-owned with C)

**What:**
1. **What the stop really needs** [I]. Look-then-move already re-detects every target in the camera frame and corrects it with the analytic IK (memory: look-then-move plan; `mission.py` `RefineTargetAtStandoff`). So the **absolute** base pose does not affect cut accuracy. The base pose matters only for:
   - (i) keeping every target of the area inside the reach margin; the lateral margin is tight (stems at 0.50 m, reach 0.557 m);
   - (ii) coverage: consecutive windows must overlap with no gaps;
   - (iii) not hitting the beds.
   The requirement is therefore centimetre-level, *relative to the plant line*, not millimetre-level absolute. RULES §4 already reflects this with 20 mm.
2. **Fix at the stop (no new hardware).**
   - At HoldChassis, the arm already moves to the OrientArmToRow and InspectWindow poses and the D405 already sees the stems and the bed edge (range 7–50 cm [L]).
   - Fit:
     - the bed-edge line or the stem line, which gives the lateral offset y and the heading ψ relative to the row;
     - the stem x positions, which give the along-track offset modulo the plant spacing. That ambiguity is resolved by odometry, whose per-segment error is much smaller than the 0.225 m half-spacing.
   - Publish this as a discrete correction of a `row → odom` transform: the `row` frame plays the role of `map` in REP-105, and `odom` stays continuous.
   - Persist the row origin as in arch. review B-2.
3. **Fix while driving (optional).**
   - In `stow` the TCP approach axis points forward-right, (0.60, −0.80, 0), at about 0.44 m above the floor (my FK with `tools/arm_ik.py`).
   - So the D405 (global shutter, 87° × 58° [L]) probably sees the right bed edge and stems 0.4–0.6 m away while the arm is stowed. That is stow-compliant (C1.4) and needs no arm motion.
   - This allows a creep-phase "stop at the stem" correction. It needs a check with the MuJoCo camera, and perception from C.
4. **Compensate, do not re-move.**
   - Use the measured stop pose for target selection and IK, as the mission already does with ground truth.
   - Re-park only if the planned target set of the area is out of reach from the measured pose, and only **before** HoldChassis. That respects the "base stays still" rule: it is still the parking choice for the whole area.

**Why:** odometry plus IMU bounds the error per segment. Only an external reference bounds it per row. The stems and the bed are the only reference available without new sensors.

**Sim-to-real impact:** high. It converts an unbounded row drift into a bounded per-stop error.

**Risks:**
- Occlusion by leaves; bed edges are irregular (plastic mulch).
- Stem detection is a new perception task (C).
- Misassociation if the odometry error exceeds half the plant spacing (unlikely per segment, but check after a reboot).

**Validate:**
- **MuJoCo:** the tomato aisle already has stems at known positions (`tomato_aisle.yaml`).
  - Render D405 images at the stop poses with injected base errors of ±30 mm and ±3°.
  - Measure the residual after the fix. A ground-truth stand-in for detection is allowed first, then the real detector.
- **Hardware:** a measured stem map (tape) in one aisle, and the correction residual at 20 stops.

**Sources:** greenhouse rail and row localization with low-cost 3D cameras (Grimstad et al.; MDPI Robotics 12(6):146; PATHoBot); the D405 specification. Links in §8.

### R5. Row-following and reversing controller (effort S–M)

**Comparison for this robot** (0.2 m/s, straight rows, small corrections, a Pi CPU, no costmap sensor):

| Controller | Fit | Notes |
|---|---|---|
| Pure pursuit / RPP | **Good** | Geometric and robust at low speed. RPP adds curvature and proximity velocity scaling and supports reversing at path cusps [L]. Nav2 RPP needs the controller server and costmap. That is fine on a Pi, but it is extra machinery for a straight line. |
| Stanley | **Good** | Its cross-track term suits a known straight row line. Use the rear-axle reference point for the reverse variant [L]. Watch out: Stanley's front-axle law assumes a front-axle reference, so pick one convention. |
| Current P-law on curvature (`mission.py`) | Adequate forward | Needs (i) sign-scheduled k_yaw for reverse (§1.3 d), (ii) integral action or a δ0 estimate (§1.3 b) and (iii) asymmetric curvature limits (right ≥ −0.83 1/m at −13 mm). |
| LQR on the linearised bicycle | Good | Equivalent to the P-law with optimal gains. Trivial cost. |
| QP-MPC (OSQP) / NMPC (acados) | Not justified | Constraints are rarely active in a straight row. See §3. |
| MPPI (Nav2) | Not justified | Sampling-based and CPU-heavy. It needs a costmap, but there is no LiDAR. A SIGILL on Pi 4 binaries has been reported [L]. |

**What:**
- A small `row_drive` node (C++ or Python) tracks y_row = 0 in the row frame, from the EKF plus the R4 fix.
- Control law: Stanley or pure pursuit with:
  - lookahead ≥ 0.4 m;
  - asymmetric κ limits from R2;
  - steer-rate limits proportional to |v|;
  - an integral or δ0 compensation;
  - gain scheduling on sign(v).
- Reverse at the row end: the same row line with the rear-axle reference, v ≤ 0.15 m/s.
- The row-change entry follows a pre-planned path from §3.3, tracked with the same law.
- Output `/cmd_vel` through `twist_mux` (arch. review B-5).
- Every new gain needs **student approval**.

**Validate:**
- **MuJoCo:** add a "reverse to row start" segment and a row-change entry to the mission.
- Inject δ0 = ±2°, a gyro bias, and an initial lateral offset of 50 mm and 3°.
- Gate: lateral ≤ 20 mm and no bed contact.

**Sources:** Coulter 1992; Snider 2009; Hoffmann et al. 2007 (Stanley); the RPP paper (arXiv 2305.20026); the Nav2 RPP and MPPI docs; the MPPI Pi 4 issue (#4380). Links in §8.

### R6. Sim fidelity, domain randomisation and Monte Carlo (effort M–L)

**What:**

*Error injection* (a ROS node between MuJoCo and the controller, or in the hardware-interface mock):
- encoder CPR quantization;
- a 10–30 ms latency plus jitter;
- a steering zero δ0 and backlash;
- gyro bias, random walk and scale factor;
- a wheel-radius error and a left/right mismatch;
- a PWM dead band.

*Rolling resistance:* replace the static Coulomb wheel torque with a **load-following, smooth** model:
- τ = C_rr N_i(t) r tanh(ω/ω_ε), with N_i read from the contact forces each step;
- a MuJoCo engine plugin in the existing `greenhouse_mujoco_plugins`, or `mjcb_passive` in Track B;
- this fixes G8 (the false static hold) and gives load transfer on the ramp.

*Domain randomisation ranges* (initial proposal, for the student to approve):

| Parameter | Range |
|---|---|
| C_rr | 0.05–0.18 (VALIDATION Brixius and Bekker) |
| μ | 0.3–0.6, plus a one-wheel low-μ event at 0.1–0.2 (open differential) |
| Mass | 35.6–47.9 kg, with the CoM shift |
| Stall torque | ±15 % (it is *estimated*, `motors.yaml`) |
| Battery | 11–13 V |
| δ0 | ±2° |
| Linkage lengths | ±0.5 mm |
| Wheel radius | ±2 % |
| Slope | 0–5° along, 0–2° across |

*Monte Carlo in three tiers:*
- **(a)** A pure-Python kinematic + longitudinal base model with the sensor models, 1000+ runs. It runs in seconds per run on the CPU.
- **(b)** MuJoCo Track B (venv), headless, base only, about 100 runs.
- **(c)** Track A full mission, 3–5 spot checks.
- Report P95 stop and lateral errors. Fix the pass rules before the runs, as the project already does.

*Laptop constraint:* the CPU only, one core, at reduced priority. Or run tiers (b) and (c) on another machine. No GPU is needed.

**Why:** today's mission is one nominal run. The thesis needs distributions to claim robustness.

**Risks:**
- Too-wide ranges can hide design problems.
- Keep the nominal-model results as the baseline.

**Sources:** Tobin et al. 2017 (domain randomization); Peng et al. 2018 (dynamics randomization); MuJoCo docs (contact, plugins). Links in §8.

### R7. Safety without new hardware (effort S–M)

**What (software layers):**

1. **ESP32 command watchdog.** 200 ms to brake and stop the steps (arch. review H-4). Keep the existing 0.5 s `reference_timeout` as a second layer. F2 already passes in the sim.
2. **Speed limits at three layers:** `twist_mux` input, `row_drive` (≤ 0.2 m/s forward, ≤ 0.15 m/s reverse), and an ESP32 clamp.
3. **Torque budget clamp.**
   - Today the PI may use the full motor line: 11.6 × 2 × 0.85 ≈ 19.7 N·m axle, about 190 N of push at the tyre [V calc].
   - Clamp to τ_ff + margin, for example τ_ff + 30 % of the peak need. The hill-start need is 11.4 N·m axle (`mujoco_base`), so the clamp should depend on the slope from IMU pitch.
   - This limits the push force on a foot or a plant to tens of N on the flat.
4. **Effort residual (stall / collision cue).**
   - r = τ_cmd − τ_ff − J_eff a_ref. If r stays above a threshold, or the speed error stays above a threshold, for 200–300 ms, stop and report.
   - On hardware, τ_cmd comes from the PWM duty and speed through the identified motor model (R8). If the BTS7960 IS current-sense pin is wired, use the measured current [L, wiring is a question].
5. **Disagreement checks:**
   - rear-wheel speed difference vs the gyro yaw rate vs v tan δ / L;
   - |ω_R − ω_L| beyond the kinematic value means one-wheel spin (the open-differential failure, VALIDATION §6);
   - gyro vs steering means steering step loss or a δ0 change;
   - action: stop, then re-home the steering.
6. **I²t thermal estimate** of the drive motor from the estimated current.
   - The motor runs at 102 % of rated torque while cruising, but only about 10 % duty (10 s of driving per 90 s area), so RMS ≈ 35 % of rated [I].
   - The estimate protects against a stuck-wheel scenario.
7. **Tilt check:** IMU roll and pitch beyond the M-1 margins (33° lateral static tip) reduced by a safety factor means no drive and no arm extension.
8. **Operating rule** while B-1 is open: supervised autonomy, with the operator within reach of the hardwired E-stop. Reverse only over a path that was just driven forward.

**Validate:**
- **MuJoCo:** add a box obstacle and a "foot" (a small compliant body) in the aisle; measure the detection latency and the peak contact force. Add a one-wheel low-μ patch.
- **Hardware:** push against a padded load cell or a bathroom scale. This is a test tool, not a robot part.

**Sources:** the Nav2 collision monitor (needs a sensor, so out of scope now); arch. review B-1, B-5, H-4; the Infineon BTS7960 datasheet (IS pin). Links in §8.

### R8. Calibration and system identification from bags (effort S–M)

**Procedures (software only, using the robot itself):**
1. **Motor bench ID, wheels lifted.** PWM duty steps of 5–100 % to get the dead band and the static map, then a PRBS/chirp for J_eff and viscous plus Coulomb friction. Fit Ke and R from the steady points.
2. **C_rr without a load cell.**
   - Steady speed on soil at several speeds and tank levels.
   - The load torque is the duty-based motor torque from the bench model minus the drivetrain friction from step 1.
   - A coast-down test with the PWM in coast mode gives a second estimate.
   - This answers the VALIDATION open item "towing test" partly in software. A towing test remains the reference.
3. **Odometry scale and wheel radius:** a 10 m tape run, forward and reverse, at both tank levels.
4. **δ0 and gyro bias:** R1.4.
5. **Steering table check:** a constant-radius circle at several nut positions; R from the gyro and speed, compared with the table.
6. **Solver:**
   - `scipy.optimize.least_squares` (trust-region reflective, which handles bounds) in the venv covers 1–5;
   - use IPOPT only if coupled nonlinear constraints appear (§3.4).

**Sources:** the car-like calibration literature (§8); rosbag2 (ros2 skill guidance: record `/joint_states`, `/odom`, `/imu/data`, `/cmd_vel` and the ESP32 diagnostics with the same clock).

---

## 3. Interior-point methods for the base

### 3.1 Candidates

| Method | Solver class | Typical use here | Cost on a Pi (estimate) | Verdict for the base |
|---|---|---|---|---|
| Pure pursuit / Stanley / LQR | Closed form | Row tracking, reverse | µs | **Use.** |
| QP-MPC, OSQP | ADMM (first order), warm start | Linear-bicycle tracking with box limits on δ and δ̇ | ~0.1–1 ms for nx = 3–4, N = 20 [I] | Feasible, but there is no benefit at 0.2 m/s on straight rows. |
| QP-MPC, HPIPM | IPM, Riccati-structured | Same | Similar or faster; robust iteration count [L/I] | Same. |
| NMPC, acados (SQP-RTI + HPIPM) | IPM inside the QP | Nonlinear bicycle, curvature and rate limits, corridor | Sub-ms to ms. An A72 engine MPC solved in 1.4 ms [L]; a 4-state bicycle should be lower [I] | Overkill online. It adds code generation and cross-compile for aarch64, and a new verification burden. |
| NMPC, CasADi + IPOPT | General IPM, NLP | Same | 10–100 ms, variable iteration count [I] | **Not real-time-safe.** Offline only. |
| MPPI (Nav2) | Sampling | Ackermann with min_turning_r | Heavy CPU; costmap; Pi 4 SIGILL report [L] | Not justified without a LiDAR costmap. |

### 3.2 Why no online IPM-MPC for the base
- **The plant is easy at the operating point** [I]:
  - kinematic bicycle at 0.2 m/s;
  - steering bandwidth about 9 °/s (8.34 mm/s nut);
  - 105 mm clearance per side.
  The constraints that MPC handles well (curvature, steer rate, corridor) are almost never active on a straight row. Clipping plus rate limits inside a geometric law gives the same behaviour.
- **The error budget is dominated by estimation and actuation non-idealities, not by optimality:** δ0, gyro bias, slip, dead band, step loss (§1.3). MPC does not fix any of them. Its model would carry the same δ0.
- **Stop control is a 1-D double integrator with a bound.** The optimal solution is the analytic jerk-limited profile. MPC would re-derive it with more parameters to tune and to approve.
- **Deployment cost.** acados needs code generation, cross-compilation and a solver-failure fallback. That is a second controller to verify on hardware, under a "tuned gains need approval" process.

**When MPC would become worth it:**
- the steering-rate constraint becomes binding during the row change in a tight headland; or
- speeds rise above about 0.5 m/s.
Even then, plan offline (§3.3) and track with the geometric law first.

### 3.3 Where IPM is worth it: offline (CasADi + IPOPT in `~/venvs/mujoco4`, never system Python)

1. **Row-change manoeuvre (recommended).** A direct-collocation optimal-control problem:
   - bicycle kinematics, with the steering state on the nut coordinate through the linkage table;
   - asymmetric δ bounds (R2), nut-rate and acceleration bounds, and an aisle and headland corridor;
   - minimise time plus the integral of δ̇²;
   - solve once per greenhouse geometry and store the path in the mission YAML; `row_drive` tracks it.
   - This is where the constraints are active and where the asymmetric right lock matters. IPOPT handles the many inequality constraints robustly.
2. **Bounded calibration and system ID** with coupled constraints, for example the linkage table correction together with δ0 and the wheel radius, with monotonicity constraints on the table. If there are only box bounds, scipy TRF is enough.
3. **Velocity profiles.** Minimum-time, jerk-limited profiles along a fixed path form a convex problem (Verscheure et al. 2009) that any IPM solves. For a 1-D stop the analytic S-curve is enough, so use the optimiser only to validate it.
4. **Drive-train sizing: no.** The design is frozen; a parameter sweep is clearer for the thesis.

### 3.4 Concrete verdict
- **Online on the Pi:** no IPM, no MPPI, no OSQP-MPC for the base in the thesis scope. Use Stanley or pure pursuit with limits and δ0 compensation, plus profile + feed-forward + PI + terminal position loop on the ESP32.
- **Offline:** CasADi + IPOPT for the row-change path and for constrained calibration; scipy least_squares for the box-bounded fits.
- **If an online MPC is ever wanted:**
  - choose acados (SQP-RTI + HPIPM) over IPOPT;
  - benchmark on the actual Pi model first: N = 20, a 4-state bicycle, and a fallback to pure pursuit on solver failure;
  - this is consistent with A's general IPM write-up, which A leads.

---

## 4. Validation plan summary (MuJoCo first, then hardware)

1. **R1 + R3 + R6 error injection, Track A:**
   - the mission with stops on `/odometry/filtered`;
   - injected δ0 = ±1°/±2°, a gyro bias of 0.01/0.05 °/s with and without the zero-velocity update, and encoder quantization;
   - the same C1–C5 rules, scored on ground truth.
2. **R2:** the steer scenarios with the soft limit and the steer-hold gate. Gates: D7 ≤ 0.26 N·m, D3 ≤ 0.5°, and no stationary steering events.
3. **R5:** a reverse segment and a row-change entry, with an initial offset of 50 mm and 3°.
4. **R4:** stop-pose correction from rendered D405 frames, with a ground-truth stand-in first.
5. **R6:** the tier (a) Monte Carlo, 1000 runs, reporting the P95 stop and lateral errors.
6. **Hardware order:**
   - bench motor ID (R8);
   - static IMU log;
   - steering homing and step-loss test (R2);
   - δ0 calibration (R1);
   - 10 m straight runs;
   - repeated 1.8 m stops;
   - reverse and row change;
   - force-cap test (R7).

---

## 5. Open questions

### For the student
1. **The IMU:**
   - Is it physically on the robot, and where?
   - Which part (gyro bias and temperature specs)?
   - May I add it to the MuJoCo model as a **measurement-only massless site plus gyro/accelerometer**? The CAD-only rule currently removed `imu_link`.
2. **Wheel encoders:**
   - On which shaft: the motor before the gearbox, each rear wheel, or the front (passive) wheels?
   - What CPR?
   - Encoders on the passive front wheels would give slip-free distance; encoders on both rear wheels give a yaw rate. Both are software-relevant.
3. **The steering stepper:**
   - Which driver (A4988, TB6600, TMC2209)? It decides whether stall detection or StallGuard homing is possible.
   - Is there a limit switch on the nut, and on which end?
4. **Row change:**
   - What lateral offset is needed between rows, which direction, and how long is the headland?
   - Is a right-lock limit of about 17.8° (R ≈ 1.21 m) acceptable?
5. **Station spacing for full coverage** (not the 1.8 m of the test aisle): what along-row window does one stop cover? That sets the stop tolerance and the overlap.
6. **Approvals needed:**
   - the speed feed-forward path (R3);
   - integral or δ0 compensation in the row law (R5);
   - the steering soft limit and steer-hold (R2);
   - the domain-randomisation ranges (R6).
7. **Driver wiring:** is the BTS7960 IS (current-sense) pin wired to an ESP32 ADC? Is the battery voltage measured?

### For teammate A (arm, IPM)
1. Can the arm-side IPM write-up share the CasADi/IPOPT setup in the venv for the offline row-change OCP, so there is one toolchain and one version pin?
2. Base reaction while parked: the mission shows 0.93 mm of base drift during cutting. Do your arm trajectories plus the R3 position hold keep it ≤ 5 mm on soil?
3. R4 relies on the measured stop pose entering target selection and the IK. Please confirm the analytic IK path accepts the pose from `row → base_footprint` (an estimate with covariance), not ground truth.

### For teammate C (autonomy, perception, embedded)
1. **ESP32 interface (G10):**
   - Do you agree with carrier **velocity** plus nut **position (steps)** as the hardware command interfaces, with the PI and the step profile in the firmware and `DifferentialEffortController` as the sim emulation only?
   - What ros2_control and micro-ROS update rates and latencies do you expect?
2. Can the Jetson pipeline add a **stem / bed-edge line fit** at stops (R4) and, optionally, while creeping in the stow view? What latency?
3. Should the firmware share one S-curve profile header (R2.3) with the controller, for both the steering steps and the drive?
4. **Monte Carlo infrastructure:** can your sim-to-real tooling host the tier (a) and (b) runners, off this laptop?

---

## 6. Needs hardware (out of scope; listed so it is not lost)
- **Obstacle and person detection while driving** (B-1): a 2D LiDAR or ToF sensors, a bumper on the ESP32 stop line, `nav2_collision_monitor`. Software R7 only reduces harm.
- **Steering absolute feedback** (an encoder on the nut, the crank or a kingpin): it would remove the open-loop δ0 risk (arch. review H-3).
- Current sensing and a battery-voltage divider, if they are not already wired (needed by R7.4 and the R3 voltage compensation).
- A limited-slip or lockable differential for one-wheel low-μ (VALIDATION §6).
- Rear-facing perception for reversing.
- A towing load cell for the reference C_rr (R8 gives a software estimate only).

---

## 7. Verified vs inferred (index)
- **[V] repo facts:**
  - G1–G12;
  - the linkage numbers (computed with `steering_linkage.py`);
  - the stow camera direction (computed with `tools/arm_ik.py` FK);
  - the absence of `robot_localization` and of IMU elements.
- **[V] algebra:** §1.3 a, b, d; the torque clamp arithmetic.
- **[I] inferences:**
  - the gyro bias magnitude (§1.3 c);
  - Pi solver timings;
  - low-speed stiction behaviour of the gearmotor;
  - backlash magnitude;
  - the D405 seeing the stems in stow (needs a render check);
  - the RMS motor load.

---

## 8. Sources
- **Repo:**
  - `ros2_ws/src/greenhouse_robot_controllers/src/differential_effort_controller.cpp`
  - `ros2_ws/src/greenhouse_robot_bringup/config/{controllers_effort.yaml, ekf_odom_tf_off.yaml, motors.yaml}`
  - `ros2_ws/src/greenhouse_robot_bringup/launch/real.launch.py`
  - `ros2_ws/tools/mujoco_mission/{mission.py, mission.yaml}`
  - `ros2_ws/sim_results/mujoco_integrated/{SUMMARY.md, RULES.md, results.json}`
  - `ros2_ws/sim_results/mujoco_base/SUMMARY.md`
  - `ros2_ws/tools/steering_linkage/{README.md, linkage_analysis.json, analyse_linkage.py}`
  - `ros2_ws/src/greenhouse_robot_mujoco/scripts/steering_linkage.py`
  - `ros2_ws/src/greenhouse_robot_mujoco/config/tomato_aisle.yaml`
  - `ros2_ws/VALIDATION.md`
  - `docs/system_architecture_review.md` (B-1..B-6, H-3, H-4)
  - `docs/overleaf/main.tex` (§ simulation model, mobile base)
- **State estimation:**
  - robot_localization: https://index.ros.org/p/robot_localization/
  - Sunset discussion: https://discourse.openrobotics.org/t/concerns-regarding-robot-localization-deprecation/33512
  - fuse: https://index.ros.org/r/fuse/ , https://github.com/locusrobotics/fuse
  - 2026 comparison (author's opinion): https://dev.to/manankharwar/ros-2-sensor-fusion-in-2026-robotlocalization-vs-fuse-vs-fusioncore-306c
  - ros2_controllers steering library (Humble): https://control.ros.org/humble/doc/ros2_controllers/steering_controllers_library/doc/userdoc.html
- **Odometry and calibration:**
  - Kelly et al., CMU, ICRA 2012: https://www.cs.cmu.edu/~alonzo/pubs/papers/icra2012.pdf
  - arXiv 2204.12818: https://arxiv.org/abs/2204.12818
  - arXiv 2005.08284: https://arxiv.org/abs/2005.08284
  - arXiv 2001.01555: https://arxiv.org/abs/2001.01555
  - Steering-bias-from-yaw-rate patent: https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12018945
- **Greenhouse localization:**
  - Grimstad et al. (rail detection, 3D camera): https://core.ac.uk/download/286355614.pdf
  - MDPI Robotics 12(6):146: https://www.mdpi.com/2218-6581/12/6/146
  - PATHoBot: https://arxiv.org/abs/2010.16272
  - Review (PMC8960995): https://pmc.ncbi.nlm.nih.gov/articles/PMC8960995
- **D405:** https://intelrealsense.com/depth-camera-d405/
- **Path tracking:**
  - Coulter 1992 (pure pursuit): https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf
  - Snider 2009 (CMU-RI-TR-09-08): https://www.ri.cmu.edu/pub_files/2009/2/Automatic_Steering_Methods_for_Autonomous_Automobile_Path_Tracking.pdf
  - Hoffmann et al., ACC 2007 (Stanley): https://doi.org/10.1109/ACC.2007.4282788
  - RPP: https://arxiv.org/abs/2305.20026 , https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html
  - MPPI: https://docs.nav2.org/configuration/packages/configuring-mppic.html
  - MPPI Pi 4 issue: https://github.com/ros-navigation/navigation2/issues/4380
  - MPPI speed-up post: https://discourse.openrobotics.org/t/nav2-speedups-in-mppi-smac-planner/41667
  - Kong et al., IV 2015 (kinematic vs dynamic models): https://doi.org/10.1109/IVS.2015.7225830
- **Optimization:**
  - acados: https://arxiv.org/abs/1910.13753
  - HPIPM: https://arxiv.org/abs/2003.02547
  - OSQP: https://arxiv.org/abs/1711.08013
  - IPOPT, Wächter & Biegler 2006: https://doi.org/10.1007/s10107-004-0559-y
  - CasADi: https://doi.org/10.1007/s12532-018-0139-4
  - Convex time-optimal path tracking, Verscheure et al., IEEE TAC 2009: https://doi.org/10.1109/TAC.2009.2024569
  - acados on ARM A72 (engine MPC, 1.4 ms) is cited in the search results of arXiv 2507.21259: https://arxiv.org/abs/2507.21259
- **Sim-to-real:**
  - Tobin et al. 2017: https://arxiv.org/abs/1703.06907
  - Peng et al. 2018: https://arxiv.org/abs/1710.06537
  - MuJoCo docs (contact, plugins): https://mujoco.readthedocs.io/
- **Hardware data (for the cues in R7):**
  - Infineon BTS7960 datasheet (IS current-sense output): https://www.infineon.com/
  - TMC2209 (StallGuard), if used: https://www.analog.com/en/products/tmc2209.html
