# R&D report A: arm control, motion planning and optimisation (sim-to-real)

Author: researcher A (arm control, motion planning, optimisation). Date: 2026-11-26.
Scope: software-only recommendations so that what is validated in MuJoCo is what runs on the real arm
(open-loop NEMA 17 steppers through TB6600 drivers, a hobby MG995 wrist servo, ESP32 step generation, Raspberry Pi ROS 2).
Nothing in the repo was changed except this file. No simulation, build or GPU work was run.

**Evidence labels.** **[V]** = verified by me in the repo, the installed packages or a cited source.
**[I]** = my inference or estimate (numbers derived below, to be measured). **[S]** = needs a student decision.

---

## (a) Diagnosis of the current state

### a.1 The simulated arm loop is not the loop that will run on the robot

| Item | Simulation (today) | Real robot (planned) | Evidence |
|---|---|---|---|
| Arm command interface | `effort` (JTC with PID) | position or step commands to TB6600 drivers via the ESP32 | [V] `ros2_ws/src/greenhouse_robot_bringup/config/controllers_effort.yaml` (`arm_controller.command_interfaces: [effort]`); [V] `docs/system_architecture_review.md` §H-1..H-3 (3× TB6600, ESP32 step timers) |
| Feedback | MuJoCo joint position/velocity (perfect) | none on the arm joints: the state is the command echo | [V] review M-11: "with open-loop steppers the state equals the command, so JTC path tolerances say nothing" |
| What gives stiffness | PID: shoulder p60 d4.63, elbow p30 d1.72 → ~4 Hz, ζ≈1 | stepper magnetic spring: ≈234 N·m/rad at the joint → ≈8 Hz (shoulder) / ≈15 Hz (elbow), lightly damped | [I] derivation in Appendix A; [V] gains in `controllers_effort.yaml` |
| Torque limit | `actuatorfrcrange ±1.482` = holding torque × 3 × 0.95 at any speed | pull-out torque falling with speed; beyond it the motor **slips by whole electrical cycles** and never recovers | [V] `ros2_ws/src/greenhouse_robot_mujoco/models/robot_A.xml` l.51–55 |
| Wrist pitch | effort PID p8 i20 d0.15 | MG995: internal pot loop, 50 Hz PWM frame, deadband, gear backlash, no feedback to the Pi | [V] `controllers_effort.yaml`; [V] `motors.yaml` (`wrist_pitch_joint`) |
| Reflected rotor inertia | not modelled (no `armature` on arm joints) | 5.4e-6 kg m² × 9 ≈ 4.9e-5 kg m² per joint | [V] `grep armature robot_A.xml` (only steering nut and blades); negligible against the 0.027–0.092 kg m² load [I] |

The thesis states that "the same controller stack" runs on the simulator or the ESP32 "by exchanging only the
`ros2_control` hardware plugin" [V] (`docs/overleaf/main.tex` ≈ l.239–241). For the base this is close to true. For the
arm it is not: the effort JTC with PID gains cannot be deployed. The approved gains (`memory: controller-gates-and-limits`)
do not exist on the hardware, and the tuning campaign (`ros2_ws/sim_results/mujoco_arm_tuning/SUMMARY.md`) validates a loop
that will be replaced. This is the central sim-to-real gap for the arm.

The project already knows parts of this:
- `ros2_ws/STAGE_A_PLAN.md` l.39–41 [V] uses the stepper load-angle proxy asin(τ_m/T_h)/p and says "the sim's PID lag
  is NOT used for this check: the gains are softer than a real stepper".
- The steering stepper **is** modelled more honestly [V] (`main.tex` ≈ l.1628–1645): pull-out force limit vs speed,
  rotor inertia as armature, and a trapezoidal step-rate reference. The arm should get the same treatment, plus slip.

### a.2 What the existing results still tell us (and what they do not)
- **Useful for hardware:**
  - planning success, IK correctness and collision results (M1/M3/M2b.2, analytic IK 5e-16 m);
  - the required joint rates and accelerations (R6);
  - the peak motor torque from RNE: 16.6 % of holding with the tuned gains [V] SUMMARY.md;
  - the fact that smoother profiles help: T2 peak tracking error 0.061° (trapezoid) vs 0.015° (quintic) [V] SUMMARY.md.
- **Not transferable:**
  - the executed TCP deviations (0.65 mm M2b.2, 1.50 mm M3d-cal) and the overshoot/settling numbers. They are
    properties of the PID plant, not of a stepper.
  - The DLS conclusion "the lag is inertial, JTC has no acceleration FF" (memory `dls-reference`) is a PID-plant
    effect. On steppers the commanded position *is* the reference, and the physical lag is J·q̈/k_mag ≈ 0.78 mrad at the
    shoulder at 2 rad/s² [I]. That is ≈ 0.44 mm at the TCP at full stretch, plus ringing if the profile is not jerk-limited.

### a.3 Numbers that drive the recommendations (Appendix A has the derivations, all [I])

| Quantity | Value | Consequence |
|---|---|---|
| Full step at the joint (1.8°/3) | 10.5 mrad | larger than the shoulder goal tolerance of 3.58 mrad → microstepping is mandatory; 1/16 gives 0.65 mrad |
| Motor speed at 1.5 rad/s joint | 43 rpm, 143 full steps/s, 2.3 k µsteps/s at 1/16 | far below the corner speed (≈ 6 rps at 12 V) → pull-out ≈ holding; the ESP32 load is trivial |
| Load mode on the magnetic spring | shoulder ≈ 8 Hz (5.7 Hz at half standstill current), elbow ≈ 15 Hz | trapezoid accel steps excite it; set the jerk so the accel ramp ≈ 1 period (≈ 0.12 s → j ≈ 16 rad/s³ for the shoulder) |
| Lost motion at the 60T pulley | 0.1 mm → 2.9 mm (shoulder) / 1.9 mm (elbow) at the TCP | a GT2 backlash of only ~0.07 mm uses the whole 2 mm budget; the yaw joints have **no gravity preload**, so they float inside their backlash |
| Holding force at the tool | ≈ 0.9 N (shoulder), 1.7 N (elbow) [V] memory `robot-design-decisions` | contact with stems or wires, or a lateral reaction during the cut, can make the arm **skip steps** → the most likely step-loss cause |
| MG995 deadband | ≈ 5 µs ≈ 0.6° (store-level spec) | about equal to the whole 0.73° pitch tolerance |
| MG995 update rate | 50 Hz PWM frame | a 100 Hz command stream is decimated to 50 Hz at the servo |

### a.4 Other findings
- **Time parameterisation.**
  - All MoveIt pipelines use only `AddTimeOptimalParameterization` (TOTG) [V] `greenhouse_robot_moveit_config/config/{ompl,chomp,ompl_chomp}_planning.yaml`.
  - TOTG has no jerk limit. The installed MoveIt 2.5.10 also ships `AddRuckigTrajectorySmoothing`, and Ruckig 0.9.2 is installed [V] (`planning_request_adapters_plugin_description.xml`, `dpkg`).
- **JTC.**
  - JTC 2.54.1 has `open_loop_control` and `cmd_timeout` [V] (`joint_trajectory_controller_parameters.hpp`).
  - control_toolbox 3.7.1 `Pid::Gains` has an `antiwindup` flag, but the JTC does not expose it [V] (`pid.hpp`). This matches the windup diagnosis in memory.
- **mujoco_ros2_control supports plugin actuators.** A position command interface is written straight into a MuJoCo actuator plugin's `ctrl` [V] (`~/mujoco_ws/src/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.rst`, "Plugin Actuators"). The repo already builds a MuJoCo plugin (`greenhouse_mujoco_plugins/src/leaf_cut.cpp`), so the know-how exists.
- **Thesis inconsistencies that affect control [V], to be resolved by the student [S]:**
  - `main.tex` l.768 says J2 has a 5.18:1 planetary gearbox and J4 is a direct-coupled stepper. `motors.yaml` says 3:1 belts and an MG995.
  - l.768 also calls the lead screw "non-back-drivable". `motors.yaml` says the T8 drops with the power off.
  - l.854/867 name an MG996R, and l.1218 describes the shear as servo + lead screw.
  - l.2438 says "tune the PID control loops for the **encoder-equipped** stepper motors". Everything else (memory, review H-3) says open loop.
  - Which one is true changes the architecture below.
- **Driver feature check.**
  - `HardwareStatus.msg` has `bool[3] stepper_alarm` [V] (review l.1003).
  - Common TB6600 modules expose only PUL/DIR/ENA. I could not verify that an alarm output exists [I].
  - TB6600 has no StallGuard.

---

## (b) Ranked recommendations

Ranking is by expected value for the **real** robot, per unit of effort. R1–R5 are the core of a deployable arm stack.

### R1. Make the simulator run the deployable arm stack: position-mode JTC + an honest stepper/servo plant in MuJoCo
- **What.**
  1. Add a sim mode (e.g. `sim_mode:=mujoco_stepper`) in which `arm_controller` is the same JTC that will run on the Pi:
     - `command_interfaces: [position]` (plus `velocity` on the real interface, see R2);
     - `state_interfaces: [position, velocity]`;
     - `open_loop_control: true`;
     - no PID gains;
     - goal/path tolerances kept as configured.
  2. In MuJoCo, replace the arm `motor` actuators with a small C++ **actuator plugin** (same package style as `leaf_cut.cpp`).
     - **Stepper model** (lift, shoulder, elbow):
       - motor angle θ_m = G·q; command θ* = G·q_cmd, quantised to microsteps;
       - torque at the joint: τ = G·η·T_po(|ω_m|)·sin(N_r(θ* − θ_m)) − c_e·ω_m, with N_r = 50, T_po(ω) from the same pull-out law as the steering model (`main.tex` eq. nutforce).
       - This model reproduces lag, ringing **and slip**. When the load angle passes π/N_r, the rotor drops into the next stable equilibrium four full steps away and stays there (the real failure mode).
       - The plugin counts slips in `act` / a sensor, so the tests can count them.
     - **Belt:** series stiffness and a deadband (backlash) inside the same plugin, using an internal massless motor-side state solved quasi-statically. This adds no new MJCF joints, which respects the CAD-only rule.
     - **MG995 plugin:**
       - setpoint sampled at 50 Hz;
       - deadband ±b_s;
       - P-law with saturation at stall torque 1.18 N·m and no-load speed 6.5 rad/s;
       - gear backlash.
     - **Lift:** the same stepper law through the lead screw; holding force only while the driver is enabled.
  3. Keep the effort-PID results as the "plant study" chapter. Do not tune them further (see R10).
- **Why for this robot.** Today, step loss, belt backlash and servo deadband are not modelled, yet these are exactly the
  failure modes that decide the 2 mm / 1° requirement on the hardware (a.3). The new mode tests what the robot actually does.
- **Sim-to-real impact.** Highest. The controller YAML, MoveIt limits, trajectories and BT become identical in sim and
  real. Only the plant parameters remain uncertain, and R7 identifies them.
- **Effort.** M–L:
  - plugin ≈ 300–500 lines C++;
  - a new controllers YAML;
  - xacro switch;
  - re-running the existing T1–T7 campaign.
- **Risks.**
  - The sin-law with a very stiff spring and 1 kHz physics may need a 0.5 ms step or implicit damping: verify the energy behaviour.
  - Parameter values are uncertain until R7.
  - Model changes need the student's approval [S].
- **Validate.**
  - *MuJoCo:*
    1. Positive control first: command an acceleration that needs > T_po. The plugin must report slips and a 4-full-step offset. Command 30 % of T_po: zero slips.
    2. Then re-run T2/T5 (M2b.2, M3d-cal) with trapezoid vs Ruckig profiles. Report the slips, the TCP line deviation and the residual oscillation.
  - *Hardware:*
    1. Single joint on the bench, camera on a ChArUco board (R7).
    2. Compare the measured ringing frequency and lag with the plugin; fit k_mag, c_e and backlash.
- **Sources.**
  - Lynch & Park, *Modern Robotics* §8.9 (actuation) and §11.3 (velocity-input control), `MR.pdf` in the repo.
  - MuJoCo extension and actuator plugins: https://mujoco.readthedocs.io/en/stable/programming/extension.html
  - mujoco_ros2_control plugin actuators (local docs above) and https://control.ros.org/rolling/doc/mujoco_ros2_control/mujoco_ros2_control/docs/hardware_interface.html
  - JTC `open_loop_control`: https://docs.ros.org/en/humble/p/joint_trajectory_controller (Iron docs: "uses last commands as states for starting the trajectory interpolation", https://control.ros.org/iron/doc/ros2_controllers/joint_trajectory_controller/doc/parameters.html).

### R2. Define the Pi↔ESP32 arm contract so that it is jitter-tolerant and identical to the sim interface
- **What.** One `hardware_interface::SystemInterface` (review H-1: serial, COBS + CRC16, sequence numbers) with the **same joint names and interfaces** as R1.
  - **Commands:** timestamped (t, q, q̇) per joint at 100 Hz, sent ~30–50 ms ahead of their execution time.
    - The ESP32 keeps a short queue and does cubic-Hermite interpolation at its own clock (≥ 1 kHz, or directly as step times).
    - This is the Klipper idea: the host computes the motion, and the MCU executes a time-stamped schedule. A late Pi cycle (non-RT Linux jitter) therefore does not become a velocity jump.
  - **State:** the ESP32 reports the **executed** step count (not an echo of the received command), the link health, a `position_confidence` flag (cleared after a fault, a contactor drop or a detected slip; see R4) and the limit-switch states.
  - **Firmware safety net:**
    - per-joint v/a limits identical to `joint_limits.yaml`, so a bad command cannot exceed the sized envelope;
    - command timeout → controlled decel then hold (not de-energise: the lift is not self-locking);
    - standstill current reduction **off** or characterised (it halves the stiffness, a.3).
  - **MG995:** the hardware interface sends the pitch at 50 Hz through a calibrated angle→µs table (R6). Its state is the
    command, filtered by a first-order servo model, so MoveIt does not believe an instantaneous move.
  - **Step generation:** hardware timers/RMT, e.g. FastAccelStepper (ESP32 RMT/MCPWM, up to ~200 k steps/s), or a custom RMT
    stream. Microstepping 1/16 on all arm TB6600s.
  - Use the Pi with a PREEMPT_RT kernel if available. The design above tolerates jitter either way.
- **Why for this robot.** The 100 Hz serial link is the only path. Streaming bare positions without timestamps gives
  100 Hz velocity steps, which excite the 8–15 Hz modes and waste the jerk limiting of R3.
- **Sim-to-real impact.**
  - High. The same JTC and the same interpolation semantics run in both.
  - The plugin of R1 should apply the same Hermite interpolation to the 100 Hz command stream, so the sim sees the same step-rate signal.
- **Effort.** M (firmware + hardware interface). This is mostly team C's embedded work. I define the contract.
- **Risks.**
  - Clock synchronisation between the Pi and the ESP32 (needs a simple offset estimator).
  - Queue underrun → the firmware must decelerate, not stop dead.
- **Validate.**
  - *MuJoCo:* inject a 20 ms delay / jitter into the command stream in the sim hardware path. Slips stay 0 and the TCP error is unchanged.
  - *Hardware:* a bench logic analyser on PUL lines (no step-rate discontinuity at cycle boundaries); the camera check of R7.
- **Sources.**
  - Klipper kinematics / code overview: https://www.klipper3d.org/Kinematics.html, https://www.klipper3d.org/Code_Overview.html
  - FastAccelStepper: https://github.com/gin66/FastAccelStepper/wiki
  - ros2_control hardware interfaces: `ros2-engineering` skill reference `hardware-interface.md`.

### R3. Jerk-limited, stepper-aware time parameterisation; path-exact slow-down for the cut approach
- **What.**
  1. **Transit moves:**
     - Append `default_planner_request_adapters/AddRuckigTrajectorySmoothing` after TOTG in the OMPL/CHOMP pipelines.
     - Add `has_jerk_limits/max_jerk` to `joint_limits.yaml`. Initial values [I]: shoulder ≈ 15 rad/s³, elbow ≈ 30 rad/s³ (accel ramp ≈ one period of the load mode), lift and pitch from their sizing.
     - Without jerk limits MoveIt falls back to a default (reported 1000 rad/s³), which is useless here.
  2. **Cut approach (last 30 mm):** stop using DLS or Pilz LIN to *generate* the motion.
     - Sample the straight line densely and solve the analytic IK at each sample (µs per solve, `tools/arm_ik.py` / the C++ plugin). This gives a joint path q(s) that is **exactly** on the line.
     - Then time-parameterise it with **TOPP-RA** under the joint v/a limits plus a motor-torque constraint τ_m(q, q̇, q̈) ≤ 50 % T_po(ω_m).
     - Smooth the s-profile with a jerk limit (TOPP-RA then a Ruckig 1-D pass on s, or the jerk-limited 1-D path traversal of arXiv 2407.13423).
     - This is the "local slow-down beyond ~0.51 m" that the DLS study asked for (memory `dls-reference`). It keeps 0 geometric path error and only takes longer near full stretch, so no λ tuning is needed.
  3. **Feasibility gate before execution:** compute RNEA torques along every trajectory (MuJoCo `mj_inverse` or Pinocchio) and reject or re-time anything above 50 % of T_po at speed. That is the existing sizing rule (`arm_model.py`, `STAGE_A_PLAN.md`) turned into a runtime check.
- **Feed-forward vs PID.**
  - On position-commanded steppers there is no torque input, so gravity/inertia feed-forward has nothing to act on.
  - The dynamics belong in the **planner** (R3.3) instead. The lift and the MG995 handle gravity internally.
  - Do not build computed-torque or FF for the real arm.
- **Why for this robot.**
  - Lightly damped 8–15 Hz modes plus open loop means any residual vibration stays uncorrected.
  - Jerk limiting and the "ramp = period" rule null it.
  - The path-exact approach removes the DLS path-error trade-off.
- **Sim-to-real impact.** High, and it is pure software that runs unchanged on the Pi.
- **Effort.** S (Ruckig adapter + YAML) / M (TOPP-RA cut approach, Python first, C++ later in the arm skill node).
- **Risks.**
  - The Humble Ruckig adapter can lengthen motions and has an open issue when used on external trajectories (moveit2 #2556). Test it.
  - TOPP-RA's Python package may be deprecated in favour of C++ bindings (ROS index note).
  - Changing the joint limits / jerk is a gate change → student [S].
- **Validate.**
  - *MuJoCo with the R1 plugin:*
    - compare TOTG vs TOTG+Ruckig on T2/T5;
    - metrics: residual oscillation 0.5 s after the end, slips, cut-line deviation, duration.
  - *Hardware:* the same moves on the bench, camera-measured ringing.
- **Sources.**
  - Ruckig (Berscheid & Kröger, RSS 2021): https://arxiv.org/abs/2105.04830
  - MoveIt time parameterisation tutorial: https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html
  - Ruckig-in-MoveIt discussion: https://discourse.ros.org/t/jerk-limited-trajectory-smoothing-in-moveit2/25089
  - TOPP-RA (Pham & Pham, T-RO 2018): https://arxiv.org/abs/1707.07239, https://github.com/hungpham2511/toppra
  - Jerk-limited 1-D path traversal: https://arxiv.org/abs/2407.13423
  - MR Ch. 9.

### R4. Step-loss management without new hardware: prevent, detect at checkpoints, recover
- **Prevent.**
  - The R3 torque gate (≤ 50 % T_po).
  - Jerk limits.
  - A slower "contact-risk" speed scaling (e.g. 0.3×) inside the canopy and on the cut approach. The arm resists only ≈ 0.9 N at the tool, so pushing through foliage is the main threat, not the free-space dynamics.
- **Detect (software, existing sensors).**
  1. **Look-step residual.** At the look pose the D405 re-detects the stalk.
     - If the correction |Δp| is larger than the perception noise budget (e.g. > 8 mm when the parked base and the registry predict < 3 mm), raise "position suspect". The mission then re-homes the arm or re-looks from a second pose.
     - This uses the planned look-then-move step as a monitor [I].
  2. **Post-cut re-look.** After the shear closes, return to the look pose and check that the stalk keypoints moved to where the model says.
     - A lateral reaction during an off-centre cut can drag the arm.
     - The cut test with the leaf_cut plugin + the R1 stepper plugin can quantify how often this slips in sim.
  3. **Stow check with the limit switches.** At every stow (and on `needs_homing`):
     - drive to the switch at low speed and compare the trigger step count with the expected one;
     - a discrepancy ≥ 1 full step = lost steps, logged as a `HardwareStatus` event;
     - this is the "re-check against a home switch at every stow" from review H-3.
  4. **Fiducial check (optional).** A fixed check pose where the D405 sees a printed ChArUco on the robot frame: the full 4-joint FK vs PnP in ~0.2 s. (A printed marker is a calibration aid, not an actuator/sensor change, but confirm with the student [S].)
  5. **Base IMU (weak, team B).** A sudden arm impact may appear as a base jerk while parked. Useful only as a trigger to re-look.
- **Recover.**
  - BT: `position_confidence=false` → stop the cut, retract along the reverse of the last move at low speed, re-home (`needs_homing`), re-look.
  - The existing SafeStop/needs_homing design (review BT-9) already provides the hook.
- **Not possible in software here.**
  - StallGuard needs Trinamic drivers (hardware).
  - It is also unreliable below ~1–2 motor rev/s, while the arm motors run at ≤ 0.7 rev/s.
  - Back-EMF load-angle estimation needs driver/ADC access to the coils.
  - JTC tolerances on an echoed state detect nothing.
- **Why.** Step loss is silent and corrupts every eye-in-hand transform (review H-3). The cut itself is protected by look-then-move, but the planning scene, the registry and collision checking are not.
- **Sim-to-real impact.** High: it turns a silent failure into a detected and recovered one.
- **Effort.** S–M (BT conditions + a stow-check action + a residual monitor in the arm skill).
- **Risks.**
  - Threshold false positives from perception noise. Calibrate the threshold on recorded look residuals (positive control: deliberately offset a joint by 4 full steps in sim and on the bench).
- **Validate.**
  - *MuJoCo:* the R1 plugin with injected slips (4 full steps at random times). Measure the detection rate and the false-alarm rate of checks 1–3.
  - *Hardware:* deliberately block the elbow by hand at low current on the bench.
- **Sources.**
  - StallGuard limits: Analog/Trinamic AN-002, https://www.analog.com/en/resources/app-notes/an-002.html
  - Back-EMF load angle (hardware-dependent): https://core.ac.uk/works/31329287
  - TI sensorless stall note: https://www.ti.com/lit/slyp727

### R5. Backlash and lost motion: unidirectional final approach (software), then measured compensation
- **What.**
  - Plan the look pose so that every shoulder/elbow/pitch motion from the look pose through the correction and the 30 mm approach goes in **one direction per joint**. Overshoot the look pose slightly if needed (classic "approach from one side").
  - Check the monotonicity with the analytic IK along the line: it is the same q(s) of R3. Where a joint reverses (near the elbow singularity), report it.
  - Measure the backlash per joint with the camera (R7). Optionally add direction-reversal compensation (±b/2) in the hardware interface for transit moves.
  - The vertical yaw axes get no gravity preload. The lift is preloaded by gravity, and the MG995 by the gravity moment, so those two already sit on one flank.
- **Why.** 0.1 mm of lost motion on the 60T pulley = 2.9 mm at the TCP [I]. A unidirectional approach makes the backlash irrelevant exactly when it matters (the cut).
- **Sim-to-real impact.** High for the cut tolerance. Zero cost at run time.
- **Effort.** S.
- **Risks.**
  - The approach direction is fixed by the stalk geometry. A monotonic joint path may not exist for some targets. Then fall back to compensation.
- **Validate.**
  - *MuJoCo:* the R1 plugin with backlash 0–0.2 mm. Cut-point error with vs without the unidirectional rule.
  - *Hardware:* camera repeatability tests from both sides.
- **Sources.**
  - Standard CNC practice (e.g. Marlin backlash compensation, https://marlinfw.org/docs/gcode/M425.html).
  - MR §8.9 (transmission effects).

### R6. Homing that is repeatable to well below the tolerance
- **What.**
  1. **Order:**
     - lift first (it drops with the power off, so it starts at the bottom; home down, then raise to a safe height);
     - then the elbow (fold to a collision-safe side);
     - then the shoulder;
     - the MG995 needs no homing (absolute pot) but gets a calibration table.
  2. **Two-pass homing:** fast seek, back off, slow seek at ≤ 10 % speed, always from the same side.
  3. **Endstop-phase refinement** (Klipper's method):
     - snap the switch trigger to the stepper's electrical phase, so the repeatability becomes the detent repeatability rather than the switch scatter (~0.1 mm typical);
     - with TB6600 the phase is inferred from the commanded step count, which is valid only if the ESP32 and the drivers reset together. That is a firmware rule to enforce.
  4. **MG995:** build the µs→angle table from camera measurements (R7). Always approach the pitch setpoint from the same side, because of its deadband.
- **Why.** Homing offsets enter every absolute pose (planning scene, registry). The look-then-move cut is insensitive to them, but collision margins are not.
- **Effort.** S.
- **Risks.** A switch that is not on the joint side (motor side → the belt backlash is inside the measurement).
- **Validate.**
  - *MuJoCo:* a limit-switch model in the hardware path (trigger with noise). Check the repeatability of the procedure.
  - *Hardware:* 20 homing cycles, camera-measured spread.
- **Sources.** Klipper endstop phase: https://www.klipper3d.org/Endstop_Phase.html

### R7. Calibration and system identification, and closing the sim-real loop with bags
- **What.**
  1. **Camera-based kinematic + hand-eye calibration in one bundle adjustment.**
     - Set-up: a ChArUco board fixed on the base; 40–60 arm poses (both elbow branches, all lift levels).
     - Unknowns: 4 joint zero offsets, the lift scale (lead error), 2–3 link-length/twist corrections and the camera-to-wrist transform.
     - Solve with Levenberg–Marquardt (`scipy.optimize.least_squares`).
     - This supersedes a separate AX=XB step (easy_handeye2 is fine as a cross-check; review P-5).
     - Report observability: the singular values of the identification Jacobian.
  2. **Per-joint identification on the bench (camera as the sensor):**
     - backlash (reversal tests);
     - magnetic stiffness and damping (ringing after a step: f_n and ζ → k_mag, c_e);
     - the maximum safe acceleration vs speed: increase a until the stow check (R4.3) detects a slip. This gives an empirical pull-out curve without a torque sensor.
     - Friction appears as a static lag offset vs direction.
     - MG995: deadband, slew rate, droop vs load.
  3. **Bags:**
     - Record `/arm_controller/joint_trajectory` commands, the hardware-interface executed-step state, the D405 board poses and `HardwareStatus` (rosbag2/MCAP).
     - **Replay** the same command stream into the R1 MuJoCo model (Track B Python, no ROS needed). Fit the plant parameters by minimising the camera-pose residual.
     - This is the sim-real loop: same input, compare outputs, update the model, repeat.
  4. **Domain randomisation** in Track B.
     - Randomise around the fitted values with their fitted uncertainty: k_mag ±30 %, backlash 0–0.2 mm, MG995 deadband 0.3–1°, homing offset ±1 µstep–1 full step, hand-eye ±2 mm/±1°, cut-point noise from team C, stalk compliance.
     - Monte-Carlo the full cut cycle (look → correct → approach) and report P(error ≤ 2 mm / 1°).
     - This is the robustness argument for the thesis. It is an evaluation tool; there is no learning here.
- **Key insight [I].** With eye-in-hand look-then-move, the cut accuracy depends on the **local, relative** accuracy (Jacobian, backlash, hand-eye, step loss during the last ~3 cm), not on the absolute DH accuracy. So prioritise backlash + hand-eye + the R5 rule over a high-order DH calibration.
- **Effort.** M (scripts + a board + bench time).
- **Risks.**
  - D405 RGB PnP accuracy at 15–30 cm (sub-mm expected but must be measured; team C).
  - Board flatness.
- **Validate.** Calibrate in MuJoCo first with known perturbed parameters (a positive control: recover the injected offsets to < 10 %). Then on hardware with hold-out poses.
- **Sources.**
  - MR Ch. 4–5.
  - easy_handeye2: https://github.com/marcoesposito1988/easy_handeye2
  - OpenCV ChArUco: https://docs.opencv.org/4.x/df/d4a/tutorial_charuco_detection.html

### R8. Final approach: keep look-then-move, make it iterative; visual servoing only if the plants demand it
- **What.**
  - Stage 1 (planned): static look-then-move.
  - Add a **second look** only when the first correction exceeds a threshold, i.e. a 2-iteration "static look-and-move" (Hutchinson's taxonomy).
  - **PBVS:** only as Stage 2, at the camera rate (5–15 Hz), during the 30 mm approach, and only if real-plant tests show sway.
    - It would use the analytic IK + Ruckig *online* target updates (Ruckig recomputes in µs from the current commanded state), not MoveIt Servo.
  - **IBVS:** not recommended. The 4-DOF arm with a coupled heading makes the interaction matrix rank-deficient for generic feature sets, and the depth from the D405 makes PBVS natural.
  - **MoveIt Servo:** stays deferred (memory decision): it slows to a stop near the singularity and needs a streaming firmware mode with ramps; R2 provides that later if needed.
- **Why.** Look-then-move cancels the absolute errors (calibration, homing, base parking) with one fresh measurement from 3 cm. The remaining errors are the relative ones (R5, R4).
- **Effort.** S (iteration) / L (PBVS).
- **Validate.** As planned in memory `look-then-move-plan` (inject errors), now with the R1 plugin so that backlash and step loss are part of the injected errors.
- **Sources.**
  - Chaumette & Hutchinson, "Visual servo control I/II", IEEE RAM 2006/2007: https://doi.org/10.1109/MRA.2006.250573
  - Ruckig online: https://github.com/pantor/ruckig

### R9. Constrained IK as a QP: only as a fallback, with the singularity margin as a linear bound
- **What.**
  - The task (x, y, z, pitch) is square for this arm, and the analytic IK is exact, so a QP brings nothing for feasible targets.
  - For infeasible targets (a joint limit, out of reach), solve a 4-variable QP: min ‖W(J Δq − Δx)‖² + λ‖Δq‖² subject to joint bounds.
    - Position is weighted hard, pitch soft.
    - The singularity margin enters as a **linear** bound on the elbow angle within the chosen branch, because det J = a·b·sin φ (memory `mr-book-reference`).
  - Any small dense solver works in microseconds (qpOASES, quadprog, ProxQP). This beats DLS when the limits are active: DLS ignores the limits.
- **Effort.** S. **Priority:** low.
- **Sources.**
  - mink (QP differential IK on MuJoCo): https://github.com/kevinzakka/mink
  - qpsolvers: https://github.com/qpsolvers/qpsolvers
  - DLS: memory `dls-reference`, singularity report §6.3.

### R10. Do not invest further in the effort-PID loop (antiwindup, acceleration FF)
- **What.**
  - Freeze the approved gains as the plant-study baseline.
  - If an effort-mode experiment is ever needed again, use MuJoCo's built-in `mujoco.pid` actuator plugin (it has an integral clamp) rather than writing a custom ros2_control controller.
  - The windup and inertial-lag findings are properties of a loop that the hardware does not have.
- **Why.** Effort in this direction polishes the sim, not the robot.
- **Effort.** none.
- **Sources.**
  - control_toolbox `pid.hpp` [V];
  - MuJoCo changelog (pid actuator plugin): https://github.com/google-deepmind/mujoco/blob/main/doc/changelog.rst

### Needs hardware (out of scope, listed for completeness)
- Joint encoders (AS5600/AS5048 per joint, review H-3) or closed-loop steppers. This is the only way to *continuously* detect step loss and close a real joint loop.
- Trinamic drivers (StallGuard/CoolStep). Even then they are unreliable at the arm's < 1 rev/s.
- Current sensing on the coils (back-EMF load angle).
- Feedback from the MG995 potentiometer (a servo mod).

---

## (c) Interior-point methods (IPM): what they are, the solvers, and where they pay off here

### c.1 What IPM is
- **Problem form.** Take min f(x) subject to g(x) = 0 and h(x) ≥ 0. Write h(x) − s = 0 with slacks s ≥ 0 and duals z ≥ 0.
- **Barrier.** IPM replaces s ≥ 0 by a **log barrier**: min f(x) − μ Σ log s_i.
- **Perturbed KKT.** The optimality conditions are the KKT system with the complementarity relaxed to s_i·z_i = μ.
- **Primal-dual path-following:**
  - take Newton steps on the perturbed KKT system in (x, s, z, y) together;
  - keep s and z strictly positive with a fraction-to-boundary step;
  - drive μ → 0 along the **central path**.
  - Mehrotra's predictor-corrector picks μ adaptively. This is how HPIPM, Clarabel, PIQP and the QP mode of most conic solvers work. IPOPT does the same for nonconvex NLPs, with a filter line search.
- **Complexity.**
  - Theory: O(√ν · log(1/ε)) Newton iterations for convex problems (ν = barrier parameter ≈ the number of inequalities).
  - Practice: 10–40 iterations, almost independent of the problem size.
  - Each iteration solves one KKT linear system:
    - dense: O(n³);
    - sparse LDLᵀ (Clarabel, IPOPT+MUMPS);
    - for optimal-control structure, a Riccati recursion, O(N·(n_x+n_u)³) (HPIPM).
  - So the run time is predictable (good for worst-case timing), and the solution is highly accurate.
- **Weakness: warm start.**
  - The previous optimum lies on the boundary (s_i z_i ≈ 0), off the central path. Starting there makes the first Newton steps tiny.
  - IPMs therefore gain little from warm starts (typically tens of percent at best, with special strategies).
- **Contrast with the alternatives:**
  - **Active-set** (qpOASES) follows the parametric solution from the previous active set and is excellent with warm/hot starts on small dense QPs. Its worst-case iteration count is combinatorial, which makes the timing less predictable.
  - **ADMM** (OSQP) caches one factorisation and has very cheap iterations that warm start well. It converges only linearly, so it reaches moderate accuracy quickly and high accuracy slowly, and it is sensitive to scaling.
  - **Proximal / augmented Lagrangian** (ProxQP) and the proximal-IPM hybrid **PIQP** sit in between and are robust on degenerate or infeasible problems.

### c.2 The solvers

| Solver | Class | Problem | Notes for this project | Source |
|---|---|---|---|---|
| IPOPT | primal-dual IPM, filter line search | general NLP (nonconvex) | via CasADi; offline/plan-time NLPs (calibration with bounds, trajectory optimisation with full dynamics) | Wächter & Biegler, Math. Prog. 2006, https://doi.org/10.1007/s10107-004-0559-y; https://coin-or.github.io/Ipopt/ |
| HPIPM | IPM with Riccati/condensing, BLASFEO kernels | QP with OCP (stage-wise) structure | the QP engine of acados; the right tool *if* MPC is ever run on the Pi | Frison & Diehl 2020, https://arxiv.org/abs/2003.02547; acados: https://arxiv.org/abs/1910.13753 |
| Clarabel | homogeneous-embedding IPM (Rust; Python/C) | LP/QP/SOCP/SDP/exp/power cones | direct quadratic objective; the natural solver for the convex time-optimal SOCP (c.3 #1); in CVXPY | Goulart & Chen, https://arxiv.org/abs/2405.12762 |
| PIQP | proximal IPM | sparse/dense QP | robust to degenerate/infeasible QPs; multistage backend reported faster than HPIPM by the authors (not independently confirmed) | Schwan et al., CDC 2023, https://arxiv.org/abs/2304.00290; https://github.com/PREDICT-EPFL/piqp; https://arxiv.org/abs/2503.12664 |
| OSQP | **ADMM (not IPM)** | QP | cheap iterations, good warm start, C code generation; moderate accuracy | Stellato et al., Math. Prog. Comp. 2020, https://arxiv.org/abs/1711.08013; codegen: https://web.stanford.edu/~boyd/papers/osqp_embedded.html |
| qpOASES | parametric **active set** | small dense QP | best warm/hot start for small MPC/IK QPs | Ferreau et al., Math. Prog. Comp. 2014, https://doi.org/10.1007/s12532-014-0071-1 |
| ProxQP (proxsuite) | proximal augmented Lagrangian | dense/sparse QP | fast on small dense robotics QPs, good warm start | Bambade et al., RSS 2022, https://inria.hal.science/hal-03683733 |

### c.3 Where IPM would add value IN THIS PROJECT (ranked)
1. **Time-optimal parameterisation with speed-dependent pull-out torque (plan time, Pi): REAL VALUE.**
   - Verscheure et al. turned path-constrained time-optimal motion into a convex **SOCP** in the variables b(s) = ṡ² and a(s) = s̈.
   - Torque constraints τ(s) = m(s)a + c(s)b + g(s) are linear in (a, b).
   - The stepper's falling pull-out curve |τ_m| ≤ T_h(1 − |ω_m|/ω_max) is linear in √b along the path, so it is also convex (Ardeshiri et al. 2011 treat such speed-dependent constraints).
   - An IPM (Clarabel) solves it globally. Size: N = 100–200 grid points → ~400–800 variables.
   - Use it to:
     1. compute the provably fastest *stepper-safe* profile for the 30 mm cut approach and for long transits;
     2. derive the per-region v/a/j limits that Ruckig/TOPP-RA then use online;
     3. give the thesis a sound "optimal envelope given frozen motors" result (sizing in reverse, no hardware change).
   - TOPP-RA solves the same family with small LPs and is the practical online choice. The IPM-SOCP version is the benchmark and the way to add the jerk/energy terms that TOPP-RA cannot (Verscheure's time-energy trade-off).
   - Plan-time solve (one per motion), not in the 100 Hz loop.
2. **Offline identification and calibration (R7) with bounds: MODEST VALUE.**
   - IPOPT via CasADi is good when the fit needs physical bounds or constraints (k_mag > 0, backlash ≥ 0, a link length within ±2 mm of the CAD) or a full dynamic model (multiple shooting on the bag data).
   - For the kinematic/hand-eye bundle adjustment, LM (`scipy least_squares`, bounded `trf`) is simpler and enough. Use IPOPT only if LM struggles with the bounds.
3. **Cut-pose selection / pre-cut planning: LOW.**
   - The choice of (pitch, elbow branch, approach offset) maximising the singularity/collision margin is a tiny NLP. With µs analytic IK, enumeration over a pitch grid × 2 branches is global, deterministic and faster than IPOPT.
   - **Parking-pose selection** per aisle area (chosen *before* parking, so it respects the base-stays-still rule) is a coverage problem: a MILP or greedy approach (not an IPM), and team B's area.
4. **Constrained IK QP (R9): NO.** 4 variables: an active-set or closed-form solve is faster and warm-starts trivially. IPM is overkill.
5. **Arm MPC at 100 Hz: NO.**
   - With open-loop steppers there is no measured joint state, so the MPC would only re-plan its own commands.
   - Ruckig already gives time-optimal, jerk-limited, constraint-satisfying online trajectories in µs, deterministically.
   - The only state feedback is the camera (5–30 Hz) during a PBVS approach (R8). Even there, analytic IK + Ruckig online is simpler.
6. **Base MPC (team B): POSSIBLE, but B's call.**
   - Ackermann path tracking with acados+HPIPM at 10–20 Hz is feasible on a Pi 4/5 [I].
   - But the base is parked during the arm work, the rows are straight, the steering is a slow lead-screw stepper with a dead point, and the speed is ≤ 0.2 m/s, so (regulated) pure pursuit is probably enough.
7. **Motor sizing optimisation: NO.** The design is frozen. Only #1's "envelope given the motors" is useful.

### c.4 Compute budget on the Pi and real-time feasibility at 100 Hz

All numbers in this sub-section are [I] estimates, to be replaced by the experiment in c.6.
- **Hardware.**
  - Pi 4: 4× Cortex-A72 at 1.5–1.8 GHz.
  - Pi 5: 4× Cortex-A76 at 2.4 GHz. Raspberry Pi quotes 2–3× the Pi 4 CPU performance (https://www.raspberrypi.com/news/introducing-raspberry-pi-5/).
  - A Pi 4 is roughly 3–6× slower single-thread than a modern laptop core.
- **The 100 Hz budget is 10 ms per cycle.** ros2_control read/update/write + JTC + serial framing need < 1 ms. MoveIt, the BT, the tracker and DDS share the other cores.
  - A solver pinned to an isolated core could use ≈ 3–5 ms per cycle with margin for jitter.
  - With a non-RT kernel, plan for p99 latency spikes of several ms. That is another reason to keep optimisation out of the loop (R2's lead-time queue absorbs them).
- **Estimates per problem:**
  - **HPIPM QP** for a 4-joint triple integrator (n_x = 12, n_u = 4, N = 20–30): tens of µs on a laptop → ~0.1–0.5 ms on a Pi 4. **Feasible at 100 Hz**, but useless without feedback (#5).
  - **4-variable IK QP:** < 50 µs with any solver.
  - **Clarabel SOCP (TOPP, N = 200):** ~5–20 ms laptop → ~20–100 ms Pi 4 → fine at plan time (the arm stops at the look pose anyway).
  - **IPOPT NLP with full dynamics (multiple shooting):** 0.1–1 s on the Pi → offline/plan time only.
  - The acados literature reports ms-level NMPC on embedded industrial computers and ARMv8 support, but I found **no published Pi 4/5 timings** for acados/HPIPM, OSQP or qpOASES. These must be measured.

### c.5 Verdict
- **Use IPM in two places only:**
  1. at plan time, for the convex time-optimal (SOCP) parameterisation with the speed-dependent stepper torque limit (Clarabel), to set and verify the trajectory limits and to give the thesis an optimality result;
  2. offline, for bounded parameter identification (IPOPT/CasADi) when LM is not enough.
- **Do not put an IPM, or any MPC, in the 100 Hz arm loop.** With open-loop steppers there is nothing to feed back, and Ruckig/TOPP-RA deliver the same constraint satisfaction deterministically in µs–ms.
- **If the team later adds the joint encoders** (hardware, out of scope) or runs PBVS with real feedback, acados + HPIPM is the first-choice stack on the Pi, and HPIPM vs PIQP should be benchmarked then.

### c.6 Small experiment for later (offline; light CPU; Track B venv or the Pi itself, never system Python)
**E-IPM-1: stepper-safe time-optimal cut approach and solver benchmark.**

Pass rules fixed before the run:
1. **Inputs.**
   - The 30 cut-approach lines of `COMPARISON_PLAN.md` (`ros2_ws/tools/comparison/`), sampled into q(s) with the analytic IK (`tools/arm_ik.py`).
   - RNEA coefficients m(s), c(s), g(s) from MuJoCo `mj_inverse` on `robot_B.xml` (Track B, CPU only).
2. **Methods.**
   - (a) TOPP-RA with v/a limits + the torque limit;
   - (b) a Verscheure SOCP with the speed-dependent pull-out limit, solved with Clarabel via CVXPY;
   - (c) Ruckig through joint waypoints (no path constraint), as today's practical baseline;
   - (d) TOTG (the current MoveIt pipeline).
3. **Metrics.**
   - duration;
   - peak τ_m/T_po(ω);
   - max geometric line deviation (0 by construction for a/b; measured for c/d);
   - peak jerk;
   - solve time p50/p99 over 1000 repeats (laptop, then Pi 4/5).
4. **Pass rules.**
   - (b) duration ≤ (a) duration + 1 % (cross-check of optimality);
   - all of (a)/(b) satisfy τ_m ≤ 50 % T_po everywhere;
   - Pi p99 solve time ≤ 100 ms for plan-time use.
5. **Second part (solver class benchmark).**
   - Problem: a 4-joint triple-integrator MPC QP (N = 20, box limits on v, a, j) solved with HPIPM, OSQP, qpOASES, PIQP, ProxQP and Clarabel, cold vs warm start, through `qpsolvers` (+ `hpipm_python`).
   - Report p50/p99 on the Pi.
   - Expected [I]: active-set/ProxQP fastest warm, HPIPM fastest cold on the structured form, OSQP fast but least accurate.
6. **Then, in MuJoCo with the R1 plugin** (when it exists): execute (a)/(b)/(c)/(d) for 5 near-stretch targets (0, 12, 18, 20, 25). Pass: 0 slips, line deviation ≤ 1 mm.

Cost: a few minutes of single-core CPU per method on a laptop; no GPU, no Gazebo, no colcon build for parts 1–5.

---

## (d) Open questions

**For the student [S]**
1. Are the arm steppers open loop (memory, review H-3) or "encoder-equipped" (`main.tex` l.2438)? Is there a 5.18:1 planetary gearbox on J2 and a direct stepper on J4 (`main.tex` l.768), or 3:1 belts and an MG995 (`motors.yaml`)? The whole control architecture depends on this.
2. Do you approve adding a `mujoco_stepper` sim mode with a stepper/servo actuator plugin (R1)? It is a model change, not a gain change. The effort-PID results stay as the plant study.
3. Do you approve jerk limits in `joint_limits.yaml` and the Ruckig adapter (R3)? This changes the motion timing in every result.
4. Which TB6600 modules exactly (is there an ALM output for `stepper_alarm`)? Which microstep setting? Is standstill current reduction enabled?
5. Are the limit switches on the joint side or the motor side of the belts?
6. Is a printed ChArUco board on the robot frame acceptable as a calibration/check target (R4.4, R7)?
7. Pi 4 or Pi 5? Both appear in the docs.

**For B (base, navigation, state estimation)**
1. Parking accuracy after "Hold chassis": what 1σ position/heading error do you expect in odom? This sets the look-then-move correction range and the R4 residual threshold.
2. Can the IMU detect arm-induced base motion while parked (≥ 0.05 m/s² events)? It would be a cheap trigger for a re-look (R4.5).
3. Will you run an MPC on the Pi? If so, we should share one acados/HPIPM build and one CPU-core budget (c.4).
4. Parking-pose selection per area to keep the targets within r ≤ 0.51 m (memory `dls-reference`): is it on your side, and with which cost?

**For C (autonomy, perception, embedded, sim-to-real tooling)**
1. Can the ESP32 firmware adopt the timestamped (t, q, q̇) queue with Hermite interpolation and report the *executed* step counts (R2)? What lead time can the link guarantee?
2. What is the D405 stalk cut-point repeatability at 3 cm (σ in mm), and the PnP accuracy on a ChArUco at 15–30 cm? These set the R4.1 thresholds and the R7 calibration accuracy.
3. Will the BT support `position_confidence` → retract + re-home + re-look (R4 recovery), and a stow-time step-count check action?
4. Bag recording: can the mission recorder always log the command stream, the executed steps, the board poses and HardwareStatus in MCAP, so that the R7 replay works from day 1 on the hardware?

---

## Appendix A: derivations of the [I] numbers

- **Magnetic stiffness.**
  - Hybrid stepper torque vs load angle: T = T_h·sin(N_r·Δθ_m), with N_r = 50.
  - Small-signal stiffness at the motor: k_m = T_h·N_r = 0.52 × 50 = 26 N·m/rad.
  - At the joint: k_j = k_m·G² = 26 × 9 = 234 N·m/rad (G = 3).
  - Standstill current reduction to 50 % halves it.
- **Load inertia.**
  - `arm_model.py` ROTOR_J = 5.4e-6 kg m² [V], with the load-to-rotor ratios 1888:1 (shoulder) and 547:1 (elbow) [V] (memory).
  - J_load = ratio·J_r·G² = 0.092 kg m² (shoulder), 0.027 kg m² (elbow). This is the worst-case pose, decoupled approximation; M12 coupling is ignored.
- **Mode frequency.** f_n = √(k_j/J)/(2π) = 8.0 Hz (shoulder), 14.9 Hz (elbow). That is 5.7 / 10.6 Hz at half current. Belt compliance in series lowers it further.
  - The sim PID (p60/p30) gives 4.1 / 5.3 Hz with ζ ≈ 1.
- **Lag at 2 rad/s².**
  - τ = J·α = 0.184 N·m → Δq = τ/k_j = 0.78 mrad (shoulder) → 0.44 mm at 0.559 m.
  - Motor load angle: asin(0.065/0.52)/50 ≈ 2.5 mrad vs a 31 mrad full step. The dynamic margin is ample, so free-space slips are unlikely; contact is the risk.
- **Jerk for a "ramp = period" profile.** j = a_max·f_n = 2.0 × 8.0 ≈ 16 rad/s³ (shoulder), ≈ 30 rad/s³ (elbow). An acceleration ramp lasting exactly one period has a spectral zero at f_n.
- **Step rates.** 1.5 rad/s × 3 = 4.5 rad/s motor = 43 rpm = 143 full steps/s = 2.3 k µsteps/s at 1/16.
- **Corner speed.** ≈ V/(2·L·I·200) = 12/(2 × 2.8 mH × 1.7 A × 200) ≈ 6.3 rps (17HS8401 L ≈ 2.8 mH: catalogue value, not verified).
- **Backlash amplification.**
  - 60T GT2 pitch radius = 19.1 mm, so 0.1 mm of lost motion = 5.2 mrad at the joint → 2.9 mm (shoulder, 0.559 m) / 1.9 mm (elbow, 0.361 m) at the TCP.
- **Resolution.** Full step at the joint = 10.5 mrad. 1/16 µstep = 0.65 mrad. The shoulder goal tolerance is 3.58 mrad [V] (`controllers_effort.yaml`).
- **MG995.**
  - 5 µs deadband, assuming ≈ 120° over 1000 µs → ≈ 0.6°. Pitch goal = 0.73° [V].
  - 50 Hz frame (standard RC servo PWM).
