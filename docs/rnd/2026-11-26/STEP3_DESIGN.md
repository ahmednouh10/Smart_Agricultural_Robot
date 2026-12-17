# Roadmap step 3: honest actuators in MuJoCo (design note)

**Date:** 2026-11-26. **Status:** Phase 1 design, awaiting the reviewer's approval. Nothing in this note is implemented or run yet.
**Pass rules:** `ros2_ws/sim_results/mujoco_deployable/RULES.md` (fixed before any run).
**Inputs read:** `SYNTHESIS.md` §1/§3/§8, `A_arm_control_optimization.md` R1 and App. A, `review_by_A.md` K4, `PROTOCOL.md`, `firmware_core.hpp`, `fake_esp32.hpp`, `fake_esp32_pty.cpp`, `hw_config.hpp`, `greenhouse_robot_system.cpp`, `motors.yaml`, `generate_mjcf.py`, `arm_sim` / `teleop_sim` / `mission_sim` launches, `leaf_cut.cpp`, `tools/mujoco_arm`, `sim_results/mujoco_arm_tuned`, `sim_results/mujoco_base`, the GF775 datasheet.
**Labels:** `[V]` = verified in a file or by a run, `[I]` = inferred or derived here, `ASSUMED` = not from a datasheet or `motors.yaml`, `CANDIDATE` = a new gain that needs the student's approval.

---

## 1. Why, and what must be true at the end

The effort-PID record (`sim_results/mujoco_arm_tuned`, `mujoco_base`) validates loops the robot cannot run [V]: the arm has a torque PID in the plant, the real arm has step pulses and (from 2026-11-26) a motor-shaft encoder; the real servo has no feedback; the real drive is a duty cycle. Step 3 makes the simulation run **the same bytes the real robot will run**:

- the Pi side is `real.launch.py` unchanged: `GreenhouseRobotSystem` + the JTC with position and velocity, the ackermann controller, the blade `GripperActionController`;
- the ESP32 is replaced by a process that runs **the same `firmware_core.hpp` and `protocol.hpp`** with physics instead of an ideal plant.

The effort-PID path (`controllers_effort.yaml`, `arm_sim`, `teleop_sim`, `mission_sim`, `sim_mode` effort) is not touched: it stays as the earlier record. The new path is a new launch and a new MJCF option that is off by default.

## 2. Architecture decision

### 2.1 Options considered

| Option | What it is | Verdict |
|---|---|---|
| **A. Separate process behind a pty** (chosen) | `mujoco_esp32_sim`: MuJoCo + `FirmwareCore` + actuator models, speaking the real serial protocol on a pseudo-terminal. | The only option in which the Pi side (SerialTransport, clock sync, 30 ms jitter buffer, JTC pos+vel, GreenhouseRobotSystem) is **byte-for-byte the deployed code**. |
| B. MuJoCo actuator plugins inside `mujoco_ros2_control` (review K4 as written) | Stepper / servo / DC plugins next to `leaf_cut`, driven by a ros2_control hardware interface. | Rejected as the main path. `mujoco_ros2_control` supplies its own `SystemInterface`, so the Pi-side `GreenhouseRobotSystem`, the timestamped stream, the lead time, the watchdog and the firmware limiter would all be missing; the sim would test a different stack again. The actuator *equations* of K4 are kept (they are exactly the models below), but as plain C++ classes, not MuJoCo plugins. |
| C. `transport:=mujoco` (in-process, like `transport:=fake`) | Same models inside the controller_manager process. | Kept as a **later option** (the new class has the same byte API as `FakeEsp32`, so adding the transport is a 40-line change). Not the default: the pty exercises the real `SerialTransport` and the OS scheduling that the robot will see. |
| D. Lock-step virtual time | Pi side on sim time. | Rejected: `GreenhouseRobotSystem` uses `host_now_us()` (steady wall clock) and the clock-sync filter; changing that is changing the Pi side. |

[I] Consequence of A: **everything runs in wall-clock time**, as on the robot. The campaign rig and mission tools can no longer use `/clock`. Real time is a requirement, not a convenience (§2.4).

### 2.2 Block diagram

```
 campaign rig / mission (rclpy, wall time)                         MoveIt plans replayed from compare.json
   | FollowJointTrajectory goals, /cmd_vel, blade goals
   v
 real.launch.py  (UNCHANGED)   ros2_control_node @ 100 Hz
   |  arm_controller JTC pos+vel (controllers.yaml + controllers_real.yaml, goal gates 2 mm / 1 deg)
   |  ackermann_steering_controller, blade_controller (position GripperActionController), joint_state_broadcaster
   |  hardware: GreenhouseRobotSystem, transport:=serial, port:=<pty>
   |
   |  COBS+CRC16 frames, 921600 baud framing, COMMAND 100 Hz (q, qdot, t_exec) <-> STATE 100 Hz
   v
 mujoco_esp32_sim   (NEW, one process, started under `nice -n 10`)
 +-- thread "sim" (wall-paced loop, 1 ms firmware tick, physics catch-up to wall time)
 |     MujocoEsp32 (same receive()/poll() byte API as FakeEsp32)
 |        FirmwareCore  <-- same header as the ESP32:  queue, Hermite, limiter, watchdog, E-stop, step-loss loop
 |        + DriveLoop (NEW, in the shared header): wheel-encoder speed estimate, position PI + FF, duty
 |        + servo_pwm_us() (NEW, shared): 1 us pulse width, 50 Hz frame latch
 |     step generator (pulse train over each tick)  -->  StepperModel x4 (lift, shoulder, elbow, nut)
 |     servo frames (PWM us)                       -->  ServoModel x2 (MG995 pitch, FT5835M shear)
 |     duty, battery V                              -->  DcDriveModel (SG775 + open differential 2:1)
 |     encoder counts (motor shaft 4096, wheels 2048) <-- rotor / wheel angles  -> core.set_encoder()
 |     MuJoCo (mjModel from generate_mjcf.py --actuation firmware; leaf_cut plugin loaded by path)
 |        applies joint forces through d->qfrc_applied; reads q, qdot, contacts
 +-- thread "pub" (low priority, 50-100 Hz, never blocks "sim")
 |     /ground_truth (Odometry), /leaf_states (FreeJointStateArray, same topic/type as today),
 |     /sim_truth/joint_states (TRUE joint positions), /sim_truth/diag (rtf, lag, slips, clamps)
 +-- truth logger: binary 1 kHz (true q, rotor angle, load angle, motor torque, T_po, slips, duty, rtf, lag)
```

[V] What the Pi sees is exactly what it will see on the robot: arm steppers report the **motor-shaft encoder** (`measured_pos`), the steering nut reports **executed steps** (no encoder), the servos report the **planned command**, the wheels report **wheel encoder counts** and the firmware's speed estimate. The true joint state is visible only in the truth channel; the campaign judges accuracy on that (RULES §4).

### 2.3 Integration with the aisle world and the leaf-cut plugin

- The sim process loads the same MJCF family as today (`generate_mjcf.py --track A --world flat|greenhouse|tomato_aisle`). The tomato aisle brings `<extension><plugin plugin="greenhouse.leaf_cut">`; the process loads `libgreenhouse_leaf_cut.so` with `mj_loadPluginLibrary` before `mj_loadXML` (path from the ament index resource `mujoco_plugins`, as `mujoco_ros2_control` does). The plugin reads contact forces only, so it does not care that the blade is now driven by a servo model.
- `/leaf_states` (`mujoco_ros2_control_msgs/FreeJointStateArray`) and `/ground_truth` keep their names and types, so `tools/mujoco_mission` works once its clock source is wall time. The mission re-run is **not** part of the gates below; Phase 3 includes one smoke cut (2 targets) to prove the shear contact works with the servo model.
- `generate_mjcf.py` gets one new opt-in flag `--actuation firmware` (default `effort`, so all existing outputs stay byte-identical, check V1): no `motor` or `position` actuators at all, arm/wheel/nut/blade joints driven by the sim process; the nut joint's `armature` (its stepper rotor, 171.8 kg) is removed because the rotor becomes its own state; a fixed tendon `differential` (0.5 q_rl + 0.5 q_rr) carries the SG775 rotor inertia as `tendon armature` (supported in MuJoCo 4.0.1, checked). Nothing else changes: masses, inertias, joint damping, contacts, linkage, blade armature (approved 2026-11-22) stay as they are. **CAD only: no new bodies, joints or sensors.**

### 2.4 Real-time strategy

- Cost [V, measured today with the Python bindings, 1 thread, `nice -n 10`]: `mj_step` = **151 us** on the tomato-aisle mission model (nv 179) and **19.7 us** on the arm-only flat model, at dt = 1 ms. That is 7x and 51x real time.
- The firmware tick is 1 ms (as `FakeEsp32`). The MuJoCo timestep defaults to **0.5 ms** (two physics steps per tick; see §5.1 for why 1 ms is not enough for the stepper's rotor resonance). Cost: about 300 us per tick on the aisle model, 40 us on the arm-only model, plus < 50 us for the actuator sub-steps. Expected RTF with margin: >= 3 on the aisle, >= 10 arm-only.
- Wall-clock pacing: the loop advances the physics to `host_now` exactly as `FakeEsp32::advance` does. The ESP32 clock is `host_steady + fixed offset` (the Pi's NTP-style filter is still exercised). If the process falls behind it catches up with several ticks in a burst; the **physics lag** (`wall - sim`) is logged every tick.
- Run validity (RULES V4): RTF >= 0.95 in every 1 s window and lag <= 20 ms (two command periods). A run that violates this is **invalid** and repeated, never reported as a result.
- **Mitigation if the RTF rule fails** (in this order): arm-only campaigns use the flat world; timestep 1 ms with rotor sub-stepping only (sensitivity run shows the effect); `taskset` the sim to a core and the Pi side to another; no other job on the machine. Time dilation is not available (the Pi side is wall-time), so there is no "slow motion" fallback; this is stated, not hidden.
- Threads: the sim loop never calls ROS. A second thread copies a snapshot (double buffer) and publishes. Logging is a pre-allocated ring flushed by the publisher thread.

## 3. What each actuator model must reproduce (inputs from the firmware)

| Axis | Firmware output used | Plant model | Sensor back to the firmware |
|---|---|---|---|
| lift, shoulder, elbow, steering nut | `step_target()` (signed microsteps) each 1 ms tick, spread as a uniform pulse train over the next tick | `StepperModel` (sin-law, pull-out, standstill current, detent, rotor inertia, coupling stiffness and backlash, friction) | arm: encoder counts of the **motor shaft** (4096/rev ASSUMED) via `set_encoder`; nut: none |
| wrist pitch, shear | `servo_pwm_us()` latched every 20 ms | `ServoModel` (deadband, P loop with saturation, stall torque, no-load speed, gear friction) | none (state = planned command) |
| drive | `drive_duty()` from `DriveLoop`, `battery_v` | `DcDriveModel` (SG775 line, drivetrain efficiency, open differential equal split) | wheel encoder counts (2048/rev ASSUMED) -> firmware speed estimate |

## 4. Equations and parameters

Notation: `T_h` holding torque, `N_r = 50` electrical cycles per revolution (200 full steps / 4), `mu` microsteps per full step (16 ASSUMED, TB6600 DIP), `K` motor radians per unit joint motion.

### 4.1 Stepper (NEMA 17 17HS8401S through TB6600)

State per axis: rotor angle `th`, speed `w` (motor shaft), pulse counter `n` (integer microsteps, from the firmware).

1. **Electrical reference:** `th* = dir * n * 2 pi / (200 mu)`. The firmware emits `target - emitted` steps per tick; the model spreads them evenly over the tick, so the pulse count seen at sub-step `j` is `floor(n0 + (n1 - n0) * j/J)` (integer microsteps = **quantisation**).
2. **Load angle and torque (sin law):** `delta = th* - th`;
   `tau_el = T_h * I_f * g(w) * sin(N_r * delta) - c_e * w`.
   Because the law is periodic in `N_r delta = 2 pi` (4 full steps), a rotor pulled past the unstable point (`delta` = 2 full steps) falls into the next equilibrium 4 full steps away: **step loss in whole electrical cycles** with no extra rule. This is the same boundary as `PROTOCOL.md` §5.5 (a normal lag is <= 1 full step; the firmware's correction band is 2 full steps).
3. **Pull-out law** `g(w) = max(0, 1 - |w| / w0)`, `w0 = 83.8 rad/s` (800 rpm at 12 V, the PLACEHOLDER of `motors.yaml`, "pull-out falls linearly to 0"). It gives 0.625 of `T_h` at 300 rpm, so the sizing rule (>= 50 % at <= 300 rpm) holds by construction [V: the arithmetic; I: the physics].
   **Uncertainty:** the 17HS8401S curve is not published and the TB6600 supply voltage is not stated. A chopper drive holds constant torque up to a corner speed `w_c ~ V/(2 L I 200) ~ 6 rev/s` (A, App. A: L = 2.8 mH, catalogue, unverified) and then falls roughly as 1/w, so the real curve is probably *flatter then steeper* than the straight line, and a 24 V supply moves it far to the right. Only two axes can reach the uncertain region: the **lift at its planned maximum (300 rpm)** and the **steering nut at its clamp (about 400 rpm)**. Every other axis runs below 60 rpm, where `g > 0.92` for any plausible curve. The model therefore carries `w0` as a parameter with two sensitivity cases (pessimistic 41.9 rad/s = 400 rpm, optimistic 168 rad/s = 1600 rpm) and the arm campaign reports whether any verdict changes (RULES §6).
4. **Standstill current:** `I_f = 1`, or 0.5 after 0.5 s without pulses when that option is on. Default **off** (ASSUMED; the TB6600 board setting is not decided). Sensitivity case 0.5.
5. **Driver off (E-stop on the arm steppers, `ENABLE` low):** `tau_el = 0` except the detent torque `-T_det sin(N_r th)`, `T_det = 0.02 N m` ASSUMED (typical 17HS 1.5-2.5 N cm). The lift keeps its holding current (`hold_on_estop`, student decision).
6. **Damping:** `c_e` is set so the rotor alone has `zeta = 0.10` at standstill: `c_e = 2 * 0.10 * sqrt(T_h N_r J_r) = 2.4e-3 N m s/rad` ASSUMED (chopper drives are lightly damped; a back-EMF estimate would give a 10x larger number but a current-regulating chopper hides most of it). Sensitivity 0.03 and 0.3.
7. **Rotor:** `J_r w_dot = tau_el + tau_det - tau_reaction - tau_fric`, `J_r = 5.4e-6 kg m^2` (arm: `arm_model.py ROTOR_J`, a catalogue value; nut: `motors.yaml` 6.8e-6).
8. **Transmission** (joint coordinate `q`; `K` = 3 rad/rad for the 20:60 belts, `2 pi / 0.008` = 785.4 rad/m for the lift, `2 pi belt / 0.00125` = 5026.5 rad/m for the nut): coupling displacement `x = th/K - q`; backlash half width `b` (dead zone: `x_e = x - clamp(x, -b, b)`); elastic force/torque on the joint `F = k_c x_e + c_c d(x_e)/dt`; the rotor feels `-F/K` plus friction.
9. **Transmission loss** (belt 0.95, T8 screw 0.64, M8 steering screw 0.30, all from `motors.yaml`): Coulomb friction proportional to the transmitted load, `tau_fric = c_f |F|/K * tanh(w/w_eps)` with `c_f = 1/eta - 1` and `w_eps = 0.1 rad/s`. Driving the load costs `(1 + c_f)/K` per unit force (efficiency `eta`); back-driving gains `(1 - c_f)/K` (efficiency `2 - 1/eta`, 0.4375 for the lift, negative for the steering screw: self-locking). One law for all three transmissions.
10. **Encoder:** `counts = floor(dir * th * cpr / (2 pi))` on the **motor shaft** (ASSUMED placement and 4096 cpr, `motors.yaml hardware`); it does not see belt compliance or backlash.
11. **Integration:** the rotor is integrated at sub-steps `dt_sub = min(50 us, 0.2 / w_max)` (`w_max` = max of the magnetic-spring and the coupling resonance, about 2200 rad/s for the rotor, so 50 us or 25 us), semi-implicit Euler on `(w, th)`. The joint coordinate is extrapolated linearly over the MuJoCo step; the mean coupling force of the sub-steps is applied once per physics step through `qfrc_applied`.
12. **Diagnostics (truth only, not visible to the firmware):** load angle, motor torque, `T_po(w)`, and the slip count `c = round((th - th*) N_r / 2 pi)` in electrical cycles (4c full steps).

### 4.2 Hobby servos (MG995 wrist pitch, FT5835M shear)

1. **Command:** the firmware converts the planned angle to a pulse width `pw = center + dir * us_per_rad * q` (1 us resolution, ASSUMED) and latches one value per 20 ms frame. The servo's electronics see that value at the frame boundary: **the command is a 50 Hz sample-and-hold**, so it lags 0-20 ms.
2. **Target angle:** `th_t = dir (pw - center_s)/ us_per_rad_s`. Default: the servo's mapping equals the firmware's (636.6 us/rad ASSUMED = +-45 deg over 1000-2000 us, +-90 deg over 500-2500 us; reviewer correction R1). Sensitivity: scale error +-5 % and offset +-10 us (the bench calibration that `PROTOCOL.md` §3 calls for).
3. **Internal P loop with deadband:** `e = th_t - th` (ideal potentiometer); `u = clamp(K_p * sign(e) * max(0, |e| - db), -1, 1)`, `K_p = 1/e_sat`, `e_sat = 5 deg` ASSUMED (proportional band of a hobby servo), `db` = **2.5 us** (the MG995 sheet says "dead band 5 us"; read as the total width, +-2.5 us, ASSUMED; the other reading, +-5 us, is a sensitivity case).
4. **Torque (DC line, shorted motor in the deadband):** `T = T_s (u - w/w_nl) - F_c tanh(w/0.05)` clamped to `+-T_s`; `T_s` = stall torque, `w_nl` = no-load speed. Sources: MG995 1.18 N m, 6.545 rad/s (6 V); FT5835M 3.48 N m, 5.454 rad/s (7.4 V). For the shear, the joint torque limit is `3.48 * 0.9 / 2 = 1.566 N m` per blade, the value already in the effort model [V].
5. **Friction and inertia:** `F_c = 0.05 N m` (gear train, ASSUMED; lets the arm sag inside the deadband, as a real servo does); output inertia: MG995 `3e-4 kg m^2` ASSUMED (rotor 3e-8 times (motor/output speed ~ 96)^2, same method as the FT5835M note in `mujoco_model.yaml`); the shear keeps its approved MJCF armature 1.8e-3 per blade.
6. **No sensor to the firmware**: `pos` stays the planned command (PROTOCOL §3). The plant torque acts on the true joint, so a droop or a deadband miss is a real position error that nothing on the robot sees; the campaign measures it on the truth channel.

### 4.3 DC drive (SG775125000-60K, one motor, open differential 2:1)

Data [V from `motors.yaml` and the GF775 datasheet]: 12 V, no-load 5000 rpm (`w0 = 523.6 rad/s`), stall torque `T_s = 0.2644 N m` (bare motor), stall current 14.0 A, no-load current 0.6 A, gearbox 60.2:1, gearbox efficiency 0.73, final drive 2:1, drivetrain efficiency 0.85, 83 rpm gearbox output.

1. **Voltage law:** duty `d in [-1, 1]` from the firmware, battery `V_b` (12.6 V ASSUMED, reported by STATE) -> `V = d V_b`.
2. **Torque (DC motor):** `T_m = (kt/R)(V - ke w_m)`. From the stall and no-load data: `kt/R = T_s / 12 V = 0.0220 N m/V`, `ke = 12 V / w0 = 0.0229 V s/rad`. These two numbers are what the datasheet fixes; `kt` and `R` separately are not used (the datasheet's 14 A and 0.6 A give `kt = 0.0189` and `ke = 0.0220`, 16 % apart, so a single SI constant is not consistent with it; the Track B line `T = T_s (u - w/w0)` is used, which is exact at the two data points). The winding inductance `L = 1 mH` ASSUMED gives a 1.2 ms current lag; modelled as a first-order filter.
3. **Drivetrain:** `gear = 60.2 * 2 = 120.4`. Motor shaft speed `w_m = gear * (w_rl + w_rr)/2`. Equal torque split: each rear wheel receives `0.5 * gear * eta * T_m` with `eta = 0.73 * 0.85 = 0.62` driving, `eta_back = 2 - 1/eta` braking (same Coulomb law as §4.1 step 9). Verified by arithmetic [I]: carrier stall torque 19.75 N m, no-load wheel speed 4.35 rad/s = 0.448 m/s.
4. **Rotor inertia:** `J_rot = 1.1e-5 kg m^2` ASSUMED (775 rotor, about 100 g, 15 mm radius) reflected through `gear^2`: 0.16 kg m^2 at the carrier, comparable to the vehicle's `m r^2` (0.38 empty, 0.51 full). Applied as `tendon armature` of the differential tendon.
5. **Wheel encoders:** `counts = floor(theta_wheel * 2048 / 2 pi)` per rear wheel (ASSUMED 2048/rev, `motors.yaml`), index 0 = rear right.
6. **Loads in the plant (unchanged from the effort model):** wheel-joint rolling resistance (`C_rr = 0.10`), tyre-soil contact, vehicle mass 35.6 kg (empty) or 47.9 kg (full).

### 4.4 Firmware additions (shared header, so the ESP32 gets them too)

Roadmap step 2 left the drive speed loop and the servo pulse conversion out ("gains need the student's approval"). The sim cannot run the drive without them, so they are added to the shared core and the fake ESP32, with unit tests:

- `DriveLoop` (new class in `firmware_core.hpp`): wheel speed per wheel from the encoder counts over a 20 ms window (the 2048-count resolution gives 0.15 rad/s per count at that window), carrier position from the mean count, then
  `duty = (v_ref / w_c0) * (12/V_b) + Kp e + Ki integral(e) + Kd (v_ref - v_meas)`, anti-windup by back-calculation, a dead-band (`d_db`) for static friction, `e = carrier_ref - carrier_meas`. The reference is the limiter output the core already produces (`lim.p`, `lim.v`), so the existing clamp counter and acceleration clamp apply. `FirmwareCore::state` fills `wheel_counts`, `wheel_vel`, `drive_duty`.
- **CANDIDATE gains, derived and not approved.** Plant (duty to carrier speed): `G(s) = w_c0 / (tau s + 1) / s`, `w_c0 = 4.349 rad/s`, `tau = J_c R_eq / ...` simplified to `J_c / b` with `b = T_c,stall / w_c0 = 4.54 N m s/rad` and `J_c = m r^2 + J_rot gear^2 = 0.537` (empty) to `0.668` (full) kg m^2, so `tau = 0.118` to `0.147 s` [I]. With FF removing the reference, the error characteristic is `tau s^3 + (1 + w_c0 Kd) s^2 + w_c0 Kp s + w_c0 Ki = 0`. Placing a triple pole at `-p` for the mid-range `tau_d = 0.133 s`: `Kd = (3 p tau_d - 1)/w_c0`, `Kp = 3 p^2 tau_d / w_c0`, `Ki = p^3 tau_d / w_c0`. With `p = 6 rad/s`: **Kp = 3.30 duty/rad, Kd = 0.32 duty/(rad/s), Ki = 6.6 duty/(rad s)** [I, computed here]. **Re-derived in Phase 2 by `greenhouse_esp32_sim/scripts/drive_candidate.py` (a colcon test re-runs it), 3 significant digits: Kp 3.29, Ki 6.59, Kd 0.319, and the acceleration feed-forward `tau_ff = tau_d` = 0.133 s (reviewer condition, amendment A1):** `duty += tau_ff a_ref / w_c0 (V_nom/V_b)`, `a_ref` = the limiter's acceleration. Added in Phase 2 and also CANDIDATE: `error_limit` 0.1 rad (the position error the loop acts on is clamped: a blocked robot does not lunge) and the stiction compensation `deadband_duty` 0.09 (about half of the empty-tank rolling-resistance duty 0.18; it is the dead-band of PROTOCOL 3, not a rolling-resistance model). Over `tau` from 0.10 to 0.18 s the closed-loop poles stay in the left half plane (worst pair -4.9 +- 4.6j at 0.18 s, computed). They go into `motors.yaml hardware.axes.drive.speed_pi` marked CANDIDATE; Phase 2 re-derives them with a script, checks them in the unit loop (RULES U12) and lists them for approval. The campaign reports the result with the candidate and says so.
- `servo_pwm_us(axis)`: `pwm_center_us + dir * pwm_us_per_rad * lim.p`, rounded to 1 us, latched at the 50 Hz frame (`frame_hz` is already in `motors.yaml`).
- Nothing else in the executor changes. `FakeEsp32` is adapted only to keep passing its tests (it feeds ideal wheel counts to the new `DriveLoop`).

### 4.5 Parameter table

All plant numbers go to a new `sim_plant:` block in `motors.yaml` (read by the sim process at run time, so sensitivity cases are command-line overrides recorded in the results). Firmware numbers go to the existing `hardware:` block and are regenerated into `hw_config.hpp` (`gen_hw_config.py --check` must pass; the generator also validates the new block).

| Parameter | Value | Source / status |
|---|---|---|
| T_h (17HS8401S) | 0.52 N m | `motors.yaml` store data [V] |
| N_r, full steps | 50, 200 | 1.8 deg motor [V] |
| microsteps mu | 16 | TB6600 DIP, `motors.yaml` ASSUMED |
| pull-out zero speed w0 | 83.8 rad/s (800 rpm) | `motors.yaml` steering PLACEHOLDER; ASSUMED for all four steppers |
| corner speed model | none by default | sensitivity only (24 V / chopper) |
| rotor inertia J_r | 5.4e-6 arm, 6.8e-6 nut | `arm_model.py` ROTOR_J (catalogue), `motors.yaml` (catalogue) |
| rotor damping c_e | 2.4e-3 N m s/rad | ASSUMED (zeta 0.10) |
| detent torque | 0.02 N m | ASSUMED |
| standstill current factor | 1.0 (off) | ASSUMED |
| belt ratio / efficiency | 3.0 / 0.95 | `motors.yaml` [V] |
| T8 lead / efficiency | 8 mm / 0.64 | `motors.yaml` [V] |
| nut screw lead / belt / efficiency | 1.25 mm / 1:1 / 0.30 | `motors.yaml` [V] |
| belt stiffness at the joint k_c (shoulder, elbow) | 1.0e3 N m/rad | ASSUMED: GT2 6 mm, `2 EA r^2 / L`, EA about 1.5e5 N, r = 19.1 mm, L = 0.1 m, two spans; sensitivity 3e2 and 3e3 |
| screw axial stiffness k_c (lift, nut) | 3e6 N/m | ASSUMED (steel T8 screw about 2e7 N/m in series with nut and bearing); chosen low enough to stay integrable |
| coupling damping c_c | 0.05 of critical | ASSUMED |
| backlash b | 0 | task default; sensitivity 0.05 and 0.1 mm lost motion at the belt (5.2 mrad per 0.1 mm, A App. A) |
| encoder placement / counts | motor shaft / 4096 | `motors.yaml hardware` ASSUMED (student: placement open) |
| servo MG995 | 1.18 N m, 6.545 rad/s, 6 V | store data [V] |
| servo FT5835M | 3.48 N m, 5.454 rad/s, 7.4 V, eta 0.9, shared 2 | store data [V] |
| servo deadband | +-2.5 us | MG995 sheet 5 us, read as total width; ASSUMED |
| servo proportional band e_sat | 5 deg | ASSUMED |
| servo gear friction F_c | 0.05 N m | ASSUMED |
| servo output inertia (MG995) | 3e-4 kg m^2 | ASSUMED (method of `mujoco_model.yaml`) |
| PWM resolution, frame | 1 us, 50 Hz | ASSUMED, `motors.yaml hardware` |
| SG775 data | 12 V, 5000 rpm, 0.2644 N m, 14 A, 0.6 A, 60.2:1, 0.73 | datasheet and `motors.yaml` [V] |
| drivetrain eta / final drive | 0.85 / 2:1 | `motors.yaml` [V] |
| battery voltage | 12.6 V | ASSUMED (the fake ESP32's value) |
| winding inductance | 1 mH | ASSUMED |
| rotor inertia SG775 | 1.1e-5 kg m^2 | ASSUMED |
| wheel encoder | 2048/rev rear wheels | `motors.yaml hardware` ASSUMED |
| drive PI (Kp, Ki, Kd) | 3.30, 6.6, 0.32 | **CANDIDATE** (§4.4) |
| MuJoCo timestep | 0.5 ms (record: 1 ms) | design choice, §5.1 |

## 5. Numerics and what they cost

### 5.1 Why not dt = 1 ms for everything
The magnetic spring is stiff: the rotor alone resonates at `sqrt(T_h N_r / J_r) = 2194 rad/s` (350 Hz). At the lift the spring referred to the screw is `T_h N_r K^2 = 1.6e7 N/m` against about 15 kg (resonance about 1000 rad/s); at the nut `6.6e8 N/m` against 182 kg (about 1900 rad/s). An explicit force on the joint is stable only for `w dt < 2` and accurate for much less. The rotor is therefore integrated at 25-50 us sub-steps inside the model, and the MuJoCo step is 0.5 ms so the joint-side coupling stays at `w dt <= 0.5` for the lift and nut. [I] The shoulder and elbow (`w` about 50-100 rad/s) would be fine at 1 ms.
Cost: the plant differs from the record in its timestep (1 ms there). The sensitivity set re-runs one case at 1 ms with sub-stepping only, and the unit check U6 compares ringing frequency and energy at 0.5 ms and 0.25 ms.

### 5.2 Explicit risks
- The tomato-aisle model with the 0.5 ms step may be the RTF limit: measured in Phase 2 before anything else (spike), and reported in the Phase 2 stop report.
- `leaf_cut` uses a hold of 20 *steps*: at 0.5 ms the effective hold time halves. Its `hold_steps` is therefore doubled in the firmware-mode MJCF (config value, not code) so the hold time stays 20 ms. Stated as a change of the cut model.

## 6. Files to create or modify (Phase 2, branch `step3-mujoco-actuators`)

**New package `ros2_ws/src/greenhouse_esp32_sim`** (ament_cmake, C++17; depends on `greenhouse_robot_hardware` headers, `mujoco_vendor`, `yaml-cpp`, `rclcpp`, `nav_msgs`, `sensor_msgs`, `mujoco_ros2_control_msgs`, `ament_index_cpp`)

| File | Content |
|---|---|
| `include/greenhouse_esp32_sim/plant_params.hpp` | loads `motors.yaml sim_plant`, `--set key=value` overrides, derived constants |
| `include/greenhouse_esp32_sim/stepper_model.hpp` | `StepperModel` (§4.1), no MuJoCo dependency, unit-testable |
| `include/greenhouse_esp32_sim/servo_model.hpp` | `ServoModel` (§4.2) |
| `include/greenhouse_esp32_sim/dc_drive_model.hpp` | `DcDriveModel` (§4.3) |
| `include/greenhouse_esp32_sim/mujoco_esp32.hpp` | `MujocoEsp32`: same `receive/poll` API as `FakeEsp32`; FirmwareCore + models + MuJoCo coupling |
| `src/mujoco_esp32_sim.cpp` | the process: pty, wall-paced loop, plugin loading, truth logger, publisher thread, `--set`, `--keyframe` |
| `launch/deployable_sim.launch.py` | generate MJCF (`--actuation firmware`), start the sim (`nice -n 10`), include `real.launch.py port:=<pty> transport:=serial` unchanged |
| `test/test_stepper_model.cpp`, `test_servo_model.cpp`, `test_dc_model.cpp`, `test_loop_toy.cpp`, `test_mujoco_smoke.cpp` | RULES §3 (U1-U12, F1-F4 on a toy plant and one MuJoCo smoke) |

**Modified**

| File | Change |
|---|---|
| `greenhouse_robot_hardware/include/.../firmware_core.hpp` | `DriveLoop`, `servo_pwm_us`, wheel counts/velocity/duty in `state()` |
| `.../fake_esp32.hpp`, `src/fake_esp32_pty.cpp` | adapt to the new core API (no behaviour change) |
| `.../test/test_firmware_core.cpp` | tests for DriveLoop, servo pulse, wheel velocity estimate |
| `greenhouse_robot_hardware/scripts/gen_hw_config.py` | new `hardware` keys (drive PI CANDIDATE, wheel filter window, PWM resolution), `sim_plant` validation; `--check` stays green |
| `greenhouse_robot_bringup/config/motors.yaml` | `sim_plant:` block and the new `hardware` keys, each with source / ASSUMED / CANDIDATE |
| `greenhouse_robot_mujoco/scripts/generate_mjcf.py` | `--actuation firmware` flag (default off, outputs otherwise byte-identical) |
| `greenhouse_robot_hardware/PROTOCOL.md` | §3 drive loop, §5 servo pulse; note on the sim |
| `ros2_ws/tools/mujoco_deployable/` | `rig.py` (wall-time rig, truth reader), `run_campaign.py`, `analyze.py`, `report.py` (generates `SUMMARY.md` from `results.json`) |
| `docs/rnd/2026-11-26/SYNTHESIS.md` §8 | progress line (after the reviewer accepts Phase 2) |

**Untouched:** `controllers_effort.yaml`, `steering_controller.yaml`, `controllers.yaml`, `controllers_real.yaml`, `real.launch.py`, `arm_sim`, `teleop_sim`, `mission_sim`, `differential_effort_controller`, every approved gain.

## 7. Test plan (details and numbers in RULES.md)

1. **Unit checks of each model against its analytic expectation** (no ROS, no MuJoCo except one smoke): U1-U10 (stepper torque law, stall, pull-out curve, slip multiples, quantisation, ringing/energy, belt and backlash, encoder, DC line and split, servo slew / deadband / stall / 50 Hz latch).
2. **Firmware in the loop** on a toy mechanical load: DriveLoop (U12), clamp counter zero on all 131 replayed planner trajectories (50 M2b.2 + 58 M3d-cal + 23 S2) (U11), encoder loop corrects an induced slip of 1 and 3 cycles, faults at 5 cycles (F1), no false resync (F2), E-stop rules with real physics (F4), plus one MuJoCo smoke (arm holds pose, no drift, RTF).
3. **Arm campaign** (RULES §4): the same groups as `mujoco_arm_tuned` (steps, a2, a1, a3, task_M2b.2, task_M3d-cal, s2), gates of the student decision on the **truth** channel and the controller's own report side by side.
4. **Base campaign** (RULES §5): `drive` and `steer` scenarios of `tools/mujoco_base`, empty and full tanks, with the -13 mm soft limit; steering slip and load from the model.
5. **Sensitivity** (RULES §6): backlash, belt stiffness, pull-out `w0`, servo deadband and calibration, standstill current, timestep.
6. **Comparison table** against the effort-PID record, same metrics, both values, difference; findings listed, none hidden.
7. Real-time factor and lag logged in every run (RULES V4).

## 8. What the models still cannot represent

- The **true 17HS8401S pull-out curve** and the TB6600 chopper behaviour (current rise time, decay mode, mid-band resonance, micro-step torque ripple, a real supply voltage). The law is a bounded stand-in (§4.1.3); the verdicts that depend on it are listed in the sensitivity table.
- Homing, limit switches and the step-phase snap: a HOME request is a bookkeeping reset to the true state (as in the fake ESP32).
- E-stop wiring, TB6600 alarm, battery sag, motor temperature, driver current limits other than the sin-law amplitude.
- Servo internals beyond the P loop (amplifier saturation shape, ripple, gear backlash, temperature, stall protection, the real analog loop gain); the potentiometer is ideal.
- The USB link: no UART timing, jitter or drops beyond what the OS adds to the pty; `lead_time` (30 ms) is therefore not stress-tested the way the Pi 4 will test it.
- Belt tension, wear, belt skipping (tooth jump) and loose set screws.
- Encoder noise, index pulse, quadrature glitches; the wheel-encoder placement and counts are ASSUMED.
- Sensors of step 4 (IMU, D405) are not in this step; the STATE gyro/accel fields stay zero (the process has a hook to fill them).
- Contacts of the cut (`leaf_cut`) are the existing engine model; the servo only drives the jaws.
- Time: wall-clock only, no faster-than-real-time runs, host scheduling jitter of the laptop (not a Pi 4) is in the loop.
- Transmission friction is `tanh(w/w_eps)` times the load, so it is zero at standstill: the lift's static (gravity) load is carried entirely by the magnetic spring, never by screw friction. That is conservative (a real T8 screw has some stiction), reviewer note R4.
- The plant is tuned to nothing: every ASSUMED value stands until the bench (roadmap step 10). Results are statements about this model, not predictions with an error bar.

## 9. Questions for the reviewer

1. Is a MuJoCo timestep of 0.5 ms (record: 1 ms) acceptable? It is needed for the lift/nut stiffness (§5.1); the effort record stays at 1 ms.
2. Default belt stiffness (1e3 N m/rad at the joint) is ASSUMED and moves the lumped joint stiffness by about 20 %. Accept as default with the 3e2 / 3e3 sensitivity?
3. The drive-loop gains (Kp 3.30, Ki 6.6, Kd 0.32) are CANDIDATE: approve for the campaign, or request a different design target?
4. T1 "steps" of the record send a one-point position step. With the firmware limiter that is clamped by design. RULES §4 replaces it by a clamped-step characterisation (reported, not graded). Agree?
5. Servo deadband read as +-2.5 us (total 5 us). The other reading is a sensitivity case. Agree?
6. The mission/aisle tools use `/clock`; they need a wall-time switch before a full mission run. Is a 2-target smoke cut enough for this step?
7. Adding `DriveLoop` and `servo_pwm_us` to the shared firmware core changes `hw_config.hpp` and its config hash; both are regenerated. Agree that this belongs in step 3 (it was left open in step 2)?

## 10. Effort

- **Phase 2:** about 1500-2000 lines of C++ (models, coupling, process, tests), about 300 lines of Python (generator flag, launch, rig), YAML and docs. The first task is the RTF spike on the aisle model. Roughly 4-5 working days of focused work.
- **Phase 3:** simulation wall time about 1 h 15 min on this laptop (arm groups about 27 min, base about 15 min, sensitivity about 10 min, startups), one run at a time, plus analysis scripts and the report. About 2 working days.

## 11. Phase 2 record (2026-11-26): deviations from this note, and findings

**Deviations (all in code, motors.yaml and tests; reasons given)**
- **D1 rigid coupling for the lift and the steering nut.** A finite screw stiffness (3e6 N/m) would need the light side of the coupling integrated below the MuJoCo step, and 1e8 N/m (physical for the M8 screw) cannot be integrated at 0.5 ms. The rotor is therefore the joint (theta = K q): J_r K^2 is armature, friction and electromagnetic damping are returned as extra IMPLICIT joint damping (`dof_damping`), the electrical torque is an explicit joint force. The belts (shoulder, elbow) keep the elastic rotor with sub-steps. Consequence: no backlash or compliance sensitivity case for the lift and nut (S1/S2 apply to the belts only).
- **Electromagnetic damping acts on the slip speed** (rotor minus rotating field), not on the rotor speed, so the pull-out curve is the net sustainable load as in a datasheet (unit check U3).
- **Load estimate for the friction law** is the force of the rest of the system on the joint (`qfrc_passive + qfrc_constraint - qfrc_bias`, minus our own damping and force), not the motor force; with the motor force the friction fed back on itself (found by U8b).
- **Rigid pull-out at speed:** the electrical torque is averaged over 8 sub-samples of the commanded angle inside a physics step, with the rotor-motion extrapolation blended in between 10 and 30 rad/s only (it acts as numerical damping k dt/2).
- **Transmission loss at stall:** the DC drive uses the motoring efficiency at standstill (the datasheet stall torque already includes the gearbox efficiency), U9. Friction smoothing speed 0.01 rad/s (was 0.1): the self-locking nut screw then creeps < 0.1 mm/min.
- **Firmware step-loss recovery redesigned** (found by the MuJoCo loop test F1; the fake ESP32 could never show it; root cause is in the step-2 design, reviewer analysis): re-issuing the lost steps by moving the step bookkeeping emitted steps outside the limiter while the reference kept moving, so after a blocked-rotor release the field already ran at the reference speed from a rotor at rest and the rotor kept slipping (gradual feeding at 30 full steps/s did not help). The shared core now RE-BASES (PROTOCOL 5.5): the bookkeeping absorbs the lost cycles without steps, the follower restarts from the encoder position/velocity and catches up through the limiter. Faults: jump > 16 full steps, gap > 16 full steps for 100 ms, more than 5 re-bases in 1 s. Result in MuJoCo (F1): 1-cycle and 3-cycle blocks recovered, final error 0.15 / 0.06 full steps, truth slip never above 1 cycle, no fault; a 210 ms block recovered; a rotor blocked for 1.5 s faults (rate rule). Amendment A7.
- **Amendment A5** (RULES section 9): U12 thresholds (overshoot 10 %, stop 3 counts).
- **U6b** (lift ringing vs sqrt(T_h N_r K^2 / m_eff), nominal damping and screw loss): 162.4 Hz measured against 162.8 Hz analytic at 0.5 ms (w dt 0.51, -0.2 %), 162.0 Hz at 0.25 ms (-0.5 %).
- `gen_hw_config.py` also validates the `sim_plant` block; `kConfigHash` changed with each new generated number (protocol version 1 and the frame layout are unchanged).

**Findings reported, not hidden**
- **U11 FAILS** (125 to 131 of 131 saved planner trajectories change the clamp counter, depending on the replay variant). Two causes, both real: (1) JTC's quintic through the planner's constant-acceleration waypoints with the state point at a = 0 overshoots the planned acceleration (2.75 vs 2.0 rad/s^2 at the first segment of M2b.2 target 1, clamp 2.2); (2) the saved approach trajectories (Pilz LIN, DLS) carry velocity/acceleration columns that are finite differences, inconsistent with their positions, so any spline through them has fake accelerations (clamp counts of 1400-3500). Positions + velocities only (cubic) removes cause (1) for the moves but not (2); 6 of 131 pass. **Sources of cause (2):** the M2b.2 approach is MoveIt's Pilz LIN response stored verbatim (`tools/comparison/run_compare.py` `pose_goal_plan`, lines 99-105; the numbers come from MoveIt's `pilz_industrial_motion_planner` `TrajectoryGeneratorLIN`, outside this repo: for target 1 the positions imply a = 1.09 rad/s^2 on the elbow while the first A sample is 0.54 and V(0.1 s) is 0.054, half of 0.109); the M3d-cal approach is `dls_line` (`run_compare.py` lines 333-365, `V = qd` of the damped-least-squares step and `A = np.gradient(V, ts)` at line 365, 10 ms samples); `m1_line` (lines 30-47) builds V and A by `np.gradient` with V[0] = V[-1] = 0. Amendment A6 (RULES): P3 is split into graded P3a and reported P3b, and the fix (Ruckig / jerk-limited time parameterisation, consistent approach trajectories) is assigned to roadmap step 5. The 1.10 clamp margin or the trajectory generation has to change, or U11 has to be redefined: reviewer decision.
- **F1 now passes** after the re-base redesign (above). The earlier failure was a real firmware design flaw, not a model artefact.
- **Servo droop:** the pitch holds the home pose 0.78 deg off (deadband 0.22 deg + droop + gear friction), closer to the 0.73 deg goal gate than the effort model ever showed (selftest and F6: final error 0.82 deg with a ramp).
- **Drive limit cycle:** at 0.2 m/s the candidate loop alternates the duty between 0.58 and 0.635 (the 20 ms speed window has 0.15 rad/s resolution); to be quantified for the parked base (amendment A3).
- **RTF spike (single thread, nice 10, firmware tick + 2 MuJoCo steps of 0.5 ms + models):** flat 25x, greenhouse 25x, tomato aisle 3.3x real time. With the full ROS stack (`deployable_sim.launch.py`, flat world) the process log shows RTF 0.9997 and a compute time of 70-80 us per tick.
- **End to end:** `deployable_sim.launch.py` brings up real.launch.py against the simulated ESP32 (all four controllers active) and a 0.2 rad shoulder goal SUCCEEDED, truth 0.2006 rad.
