# Steering-angle encoders on the two front wheels: design note

**Student, 2026-12-18:** "Add two encoders on the two front wheels for steering angle feedback." Written before any code change.

## Today (what assumes "no steering measurement")
- One stepper drives the steering nut; the two kingpin angles are never measured. The Pi reports `table(executed nut position)` for both kingpins
  (`greenhouse_robot_system.cpp` l.305; PROTOCOL.md section 3, axis 3).
- The nut has no encoder, so a missed step is invisible; the steering must be homed after every power-up and after an E-stop
  (`firmware_core.hpp`: `homed_steer`, `invalidate(STEER_NUT)`, ModeRequest HOME_STEER; BT `needs_homing`).
- Wheel odometry (Ackermann controller) uses the commanded/table angle, not a measured one.
- Simulation (`greenhouse_esp32_sim`) reads the true kingpin angles only for the truth log (`s.kingpin`), not as a sensor.

## Assumptions (to be confirmed by the student; labelled ASSUMED everywhere)
- A1: **absolute** magnetic encoder (AS5600 class, 12 bit = 0.088 deg) on each kingpin axis, read by the **base** ESP32 (I2C), sampled in the tick that builds STATE.
- A2: zero offsets calibrated once on the bench (wheels straight), stored in `motors.yaml` `hardware:`.
- A3: encoder noise 1 LSB, mounting error up to 0.5 deg until calibrated.

## Change (one step at a time, tests first)
1. **Single source of numbers**: `motors.yaml hardware: kingpin_encoders` (counts per rev, direction, zero offsets, mismatch limits) -> `hw_config.hpp`; the config hash changes.
2. **Protocol version 3**: STATE gains `kingpin_counts 2 x i32` (raw, right/left) and status bit `ST_KINGPIN_OK`; a board without them sends 0 / bit clear.
3. **Firmware core**:
   - with absolute encoders the steering position is known at power-up: the nut follower starts at `inverse_table(mean measured single-track angle)` and `pos_valid_steer` is set without homing (homing stays available);
   - **step-loss check on the nut**: `table(nut)` vs the measured angles; beyond 1 full-step equivalent the follower is re-based on the measurement (same rule as the arm), repeated re-bases or a large jump = fault;
   - **left-right consistency**: the two measured angles must fit the CAD linkage table within a limit (CANDIDATE 1.0 deg) for 100 ms, else fault (encoder slipped, magnet lost, bent tie rod);
   - an encoder that stops answering clears `ST_KINGPIN_OK` and sets a fault.
4. **Pi side**: kingpin state interfaces = the **measured** angles (calibrated); odometry then uses real steering; new GPIO flags `kingpin_ok`, `kingpin_mismatch_deg`.
5. **Simulated ESP32**: encoder model from the MuJoCo kingpin joints (12-bit quantisation, 1 LSB noise, ASSUMED offset), so step 3's honest actuators now have honest steering feedback.
6. **Fault table** (BT_DESIGN 4.7) gains rows: steering encoder lost, steering mismatch -> SafeStop (base) + hand back; added to the B13 campaign.

## Pass rules (to be written in `sim_results/steering_encoders/RULES.md` before the runs)
- unit tests: protocol round trip v3, firmware start-up without homing, re-base on injected nut step loss, mismatch fault, encoder-lost fault;
- simulated ESP32: steering error measured vs truth below 0.2 deg (calibrated) in the step-3 drive campaign; odometry heading error along a row no worse than today.

## Questions for the student
1. Are the encoders **absolute** (they know the angle at power-up, e.g. AS5600) or incremental (need homing)? Model and resolution?
2. On the kingpin axis itself, or through a gear?
3. Read by the base ESP32 (my assumption) or the arm board?
