# Pi ↔ ESP32 interface: protocol version 3

This is the normative description of the links between the Raspberry Pi 4 (ROS 2, ros2_control) and the **ESP32** (one board since 2026-12-18; two were used 2026-12-15 to 12-17) (step generation, PWM, encoders, IMU, E-stop).

**Version 3 (2026-12-18): ONE ESP32 for the whole robot again** (student). An I2C multiplexer (TCA9548A class, ASSUMED) puts every magnetic encoder and the IMU on one
I2C bus, which frees the pins that had needed a second board. `motors.yaml hardware.boards` has one entry, `robot`, with all seven axes; `hardware.i2c_mux` lists the channels
(lift, shoulder, elbow, wrist, the two front-wheel steering encoders, IMU) and the sweep period (2 ms ASSUMED: each sensor is read every second 1 ms tick).
The frames are unchanged from version 2; the version number and the config hash change, so a board flashed for two boards is refused. The two-board code paths stay and are
used again if `hardware.boards` gets two lists (their tests skip themselves with one board). Port: `port` (default `/dev/esp32`); status GPIO block `esp32_robot`.
Sections below that speak of "both boards" apply per board; with one board, "one stops, both stop" is simply that board.

**Steering-angle encoders (protocol 3, 2026-12-18; student: one magnetic encoder per front wheel, through a gear, model not decided).** STATE gains
`kingpin_counts 2 x i32` (raw, right then left, before `board`) and status bit 8 `ST_KINGPIN_OK`; fault codes 13 `F_STEER_MISMATCH`, 14 `F_STEER_ENCODER_LOST`.
Firmware (`firmware_core.hpp steering_from_kingpins`): the two angles give the single-track angle, the inverse CAD table gives the measured nut position. It is
absolute, so the steering is valid at power-up and after an E-stop without HOME_STEER; the nut gets the step-loss re-base of the arm with thresholds scaled to the
encoder resolution and the gear backlash (`kNutResyncBandFullSteps`, `kNutStepLossFaultFullSteps`); left and right must fit the linkage within `kKingpinMismatch`
for `kKingpinMismatchTime`, and no reading for `kKingpinLostTime` is a fault. Pi: the kingpin state interfaces are the measured angles while `ST_KINGPIN_OK`
(GPIO `esp32/kingpin_ok`), else the table of the executed nut. All encoder numbers are ASSUMED (`motors.yaml hardware.kingpin_encoders`); rules and results:
`sim_results/steering_encoders/RULES.md`.

**Version 2 (2026-12-15):** two boards because of the pin count, and a magnetic encoder on every arm motor including the wrist (student). Design and assumptions: `docs/rnd/2026-12-15/TWO_ESP32_DESIGN.md`; test results: `ros2_ws/sim_results/two_esp32/`.
 It is roadmap step 2 of `docs/rnd/2026-11-26/SYNTHESIS.md`. It merges the contracts that R&D reviewers A, B and C proposed in their cross-reviews (§3).

**Code that implements this document**

| File | What it holds | Shared by |
|---|---|---|
| `include/greenhouse_robot_hardware/protocol.hpp` | framing and messages | both ends |
| `include/greenhouse_robot_hardware/firmware_core.hpp` | executor rules (§5) | ESP32 firmware, fake ESP32, MuJoCo actuator models (step 3) |
| `include/greenhouse_robot_hardware/hw_config.hpp` | every number | all of the above; GENERATED |
| `src/greenhouse_robot_system.cpp` | the Pi side | `hardware_interface::SystemInterface` |
| `src/fake_esp32_pty.cpp`, `transport:=fake` | the fake ESP32 | CI and dry runs |

**Status (2026-11-26):** implemented on the Pi side and in the fake ESP32. It has **not** run on an ESP32 or a motor yet; what is missing for that is listed in §8.

Verified:
- `colcon test`: 15 tests, 0 failures.
  - protocol: CRC check value, COBS, round trips, corruption rejected;
  - firmware core: tracking without clamping, step clamp, watchdog, step-loss correction then fault, E-stop rules, steering soft limit;
  - SystemInterface against the fake ESP32: no jump on activation, arm, steering table and drive tracking with zero clamps;
  - the config is fresh.
- `real.launch.py transport:=fake`: all four controllers active; a `FollowJointTrajectory` goal SUCCEEDED, ending on target to within encoder resolution; `/cmd_vel` moved `/odom`.
- The same arm goal SUCCEEDED through the real `SerialTransport` against `fake_esp32_pty`.

## 1. One source of numbers

`scripts/gen_hw_config.py` writes `hw_config.hpp` from the following sources. Nothing is typed twice.

| Source | Provides |
|---|---|
| `greenhouse_robot_bringup/config/motors.yaml` | motors, transmissions, and the `hardware:` block (link, axes, microsteps, encoders, servo calibration, step-loss thresholds, steering soft limit, E-stop hold) |
| URDF (xacro) | joint position limits; check that the planning velocity ≤ the URDF velocity |
| `greenhouse_robot_moveit_config/config/joint_limits.yaml` | planning velocity and acceleration of the arm and servo joints |
| `greenhouse_robot_mujoco/config/steering_linkage.yaml`, `steering_controller.yaml`, `mujoco_model.yaml` | CAD linkage table (nut ↔ kingpins), nut ramp limits, dead point |
| `greenhouse_robot_bringup/config/controllers.yaml` | wheel radius |

**Firmware clamps** are `limit_margin` (1.10) × the planning limits. The planner never reaches them, so a clamp that acts is a fault counter (`clamp_count`), not a hidden behaviour.

**Config hash.** `kConfigHash` is a CRC32 of all generated numbers. The ESP32 reports its own hash in `HELLO_ACK`. A mismatch refuses the connection: rebuild and reflash from the same `motors.yaml`.

**Freshness.** `colcon test` runs `gen_hw_config.py --check`. It fails if the header is stale or a consistency check fails. The checks are:
- planning velocity ≤ URDF velocity;
- `motors.yaml` `joint_velocity` = `joint_limits.yaml`;
- soft limit ≥ 3 mm from the linkage dead point;
- a monotonic steering table;
- encoder placement and counts consistent;
- microsteps a power of two;
- lead time ≥ 2 periods;
- fault > resync band ≥ 1 full step.

## 2. Transport and framing

**Two boards.** Each ESP32 has its own USB serial port, HELLO, clock, sequence numbers and watchdog. Both run the same firmware; `motors.yaml` `hardware.boards` says which axes each one runs (the split is ASSUMED).

| Board | Axes | Also wired to it |
|---|---|---|
| `arm` (0) | lift, shoulder, elbow, wrist pitch, shear | the arm encoders |
| `base` (1) | steering nut, drive | rear wheel encoders, IMU, battery voltage; later pump and valves |

- Frames carry all 7 axes on both links. A board ignores the axes it does not own and reports them as 0.
- **Ports:** `port_arm` and `port_base`, default `/dev/esp32_arm` and `/dev/esp32_base`. These are udev names: `ttyUSB0/1` can swap between boots. Example rule, one line per board, with the USB socket path from `udevadm info -a /dev/ttyUSB0`:
  `SUBSYSTEM=="tty", KERNELS=="1-1.2", SYMLINK+="esp32_arm"`
- **Swapped ports are refused.** `HELLO_ACK` says which board answers; a mismatch fails the configuration and names both boards.


- **Link:** USB serial, 921600 baud, 8N1. Every frame is `COBS(packet) 0x00`.
- **Packet:** `type u8 | seq u16 | payload | crc16 u16`.
  - The CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over `type..payload`.
  - All fields are little-endian; floats are IEEE binary32.
- **Rejected frames:**
  - a bad COBS encoding, CRC, type or exact payload length is dropped and counted;
  - a frame longer than 512 B before its delimiter is discarded.
- **Rate:** 100 Hz in both directions (the `controller_manager` rate).
  - COMMAND is about 100 B and STATE about 200 B, together about 30 % of the line rate.
  - STATE is sent on the ESP32's own 100 Hz timer, not as a reply to COMMAND.

| Type | Direction | Payload |
|---|---|---|
| `HELLO` 0x01 | Pi → ESP32 | `protocol_version u16, config_hash u32, host_time_us u64, board u8` (the board the Pi expects) |
| `HELLO_ACK` 0x81 | ESP32 → Pi | `protocol_version u16, config_hash u32, firmware_version u32, esp_time_us u64, board u8` (`config_hash = 0` means refused) |
| `COMMAND` 0x02 | Pi → ESP32 | `host_time_us u64, t_exec_us u64, mode u8, outputs u8, 7 × {ref f32, ref_dot f32, cmd u8}` |
| `STATE` 0x82 | ESP32 → Pi | `esp_time_us u64, echo_host_us u64, echo_rx_esp_us u64, status u16, fault_code u16, clamp_count u16, switches u16, queue_depth u8, clamp_axes u8, 7 × {steps i32, counts i32, pos f32, vel f32}, wheel_counts 2 × i32, wheel_vel 2 × f32, gyro 3 × f32, accel 3 × f32, drive_duty f32, battery_v f32, board u8` |

## 3. Axes, units and modes

| # | Axis | Mode | Unit | Pi-side mapping |
|---|---|---|---|---|
| 0 | `lift_joint` | STEP_STREAM | m | position (+ velocity) command |
| 1 | `shoulder_joint` | STEP_STREAM | rad | position (+ velocity) command |
| 2 | `elbow_joint` | STEP_STREAM | rad | position (+ velocity) command |
| 3 | `steering_nut` | STEP_STREAM | m from straight ahead | the two kingpin position commands → single-track angle → nut (CAD table); kingpin states = table(executed nut) |
| 4 | `wrist_pitch_joint` | SERVO_PWM | rad | position (+ velocity) command |
| 5 | `right_blade_joint` | SERVO_PWM | rad | position command; `left_blade_joint` mimics it |
| 6 | `drive` | VEL_LOOP | rad of wheel (carrier = mean of the rear wheels) | the two rear-wheel velocity commands → mean → integrated position stream |

- **STEP_STREAM:**
  - The ESP32 interpolates the timestamped `(q, q̇)` setpoints (cubic Hermite) onto the step generator (RMT/MCPWM), through the clamp limiter.
  - `steps` = emitted microsteps; `counts` = encoder.
  - `pos` = the encoder if one is fitted, else the executed steps.
- **SERVO_PWM:**
  - The ESP32 converts the angle to µs: `pwm_center_us + dir · pwm_us_per_rad · q` at 50 Hz. The calibration values are ASSUMED; calibrate them on the bench.
  - **Wrist:** it has an encoder on the joint, so `pos` is a measurement. A slow integrator (the trim, values approved by the student 2026-12-16) shifts the pulse until the encoder reads the plan; see rule 9.
  - **Shear:** no encoder. `pos` is the planned (commanded) position, never a measurement. The cut is confirmed by vision, never by a "stall" flag (R&D finding A-6).
- **VEL_LOOP:**
  - The ESP32 runs the speed PI on the wheel encoders at 0.5–1 kHz, with feed-forward, dead-band and battery-voltage compensation. It follows the integrated carrier position, so a velocity profile that integrates to the goal stops on the goal count.
  - The position error it keeps is bounded, so a blocked robot does not lunge when it is freed.
  - The PI gains need the student's approval (R&D finding B-1) and are not set yet.

## 4. Time

**Two clocks.** The boards boot at different times, so the Pi runs one clock sync per board and converts the same cycle time to each. The arm and the base then execute a cycle together.

**Clock offset**
- Every STATE echoes the `host_time_us` of the last COMMAND and the ESP32 time it arrived.
- Offset = fastest command trip (Pi to ESP32) of the last 64, minus its travel time (half of the best round trip, at most 1 ms). The way back is not used for the offset:
  STATE waits up to 10 ms in the Pi's serial buffer for the next `read()`, and half of that used to end up in the estimate (step 5).
- Implementation: `gh_hw::ClockSync`; exported as GPIO `clock_offset_us` / `link_delay_us`.

**Lead time (jitter buffer)**
- `t_exec = t_sample + lead_time` on the board's clock, with lead_time = 30 ms (ASSUMED).
- `t_sample` is the exact time for which the controllers computed the setpoint. `sample_clock_controller` hands it to the plugin through the
  command interface `esp32/sample_time` (without it the plugin uses the start of its `read()`). This matters: between setpoints 10 ms apart, 5 us of
  scatter already looks like more acceleration than the clamp allows (step 5). Clock-offset corrections are therefore slewed at 1 us per cycle.
- Measure the p99 of write-to-ESP32 jitter on the Pi 4 and set lead_time ≥ 3 × that value.
- Everything the ESP32 executes is delayed by the lead time. The controllers see that delay as part of the plant, and the MuJoCo models in step 3 must include it.

## 5. Executor rules (firmware_core.hpp)

1. **Queue.** One ring of 32 setpoints per axis.
   - A setpoint whose time is not later than the last one replaces it.
   - Before the first setpoint the axis holds (WAIT).
   - After the last setpoint it decelerates to rest (UNDERRUN, status bit). It never extrapolates into a crash.
2. **Clamp.** `|v| ≤ v_max`, `|a| ≤ a_max` (`limit_margin` × planning limits), with a braking cap so the axis does not overshoot.
   - Every tick where the clamp changes the motion increments `clamp_count` and sets that axis's bit in `clamp_axes`.
   - A reference that is a step, or that needs more speed than planned, is clamped. Examples: a JTC point with positions only, which JTC interpolates linearly, or a steering change faster than the nut's 8.3 mm/s. MoveIt trajectories carry velocities and accelerations, so they are not clamped.
   - `ackermann_steering_controller` sends unshaped steering and speed steps, so steering and drive clamps are expected until roadmap step 5 shapes those commands on the Pi.
   - Position references are clamped to the axis limits. For the steering nut this means the right soft limit −13 mm (single-track −17.8°, student 2026-11-26) and the left kingpin limit.
3. **Watchdog.** No valid COMMAND for 200 ms means every axis decelerates at `a_max` and holds (status `WATCHDOG`). The next valid COMMAND clears it; the queue restarts empty.
4. **E-stop** (hard-wired input; the firmware reads it in an ISR). On a press:
   - step outputs stop, queues are cleared and the firmware drops to disabled;
   - stepper drivers are disabled except the lift (`hold_on_estop`, student 2026-11-26: the T8 screw is not self-locking, so the lift keeps its holding current);
   - both servos stay powered and hold their last position, the shear included (student 2026-12-16; this replaces "the shear opens"). Their supply must therefore not run through the E-stop contact;
   - the valves close (spraying, roadmap item 7).
   - A stepper without an encoder that was de-energised loses `position_valid`. This applies to the steering nut, so it must be homed again.
   - The arm steppers keep `position_valid` because their encoders keep counting.
   - Releasing the E-stop **never** re-enables the firmware. The Pi must send `ENABLE`.
5. **Step loss** (arm steppers with encoders, student 2026-11-26). `err` is encoder - planned position, measured in full steps.
   - A loaded stepper lags by up to 1 full step without losing anything, and a slip loses whole electrical cycles of 4 full steps.
   - `|err| <= 2` (`resync_band`): nothing happens.
   - `2 < |err| <= 16`: the firmware **re-bases** (step 3, 2026-11-26; the earlier "re-issue the lost steps" made the field run away from a rotor at rest,
     found by the MuJoCo loop test): (a) bookkeeping only: `offset` is set so that the position implied by the field equals the encoder position
     while the emitted step target is unchanged (no step burst); (b) the follower restarts from the encoder position and the filtered encoder velocity
     (10 ms); (c) it closes the gap to the moving reference through the limiter (`v_max`, `a_max`), inside the torque budget by sizing. While the
     rotor stays blocked this repeats and the field stays within about 2 full steps of the rotor.
   - FAULT `F_STEP_LOSS_<joint>` (all queues cleared, the joint holds where the encoder says, `position_valid_arm` cleared, re-homing required) if:
     a single jump of `|err|` exceeds `kStepLossFaultFullSteps` (16, ASSUMED); or the planned position and the encoder are further apart than that
     for `kFaultGapTime` (100 ms); or an axis re-bases more than `kMaxResyncs` (5) times within `kResyncWindow` (1 s).
     Reading of the gap rule: "reference" is the limiter's planned position, not the raw setpoint: with the raw setpoint a rotor frozen for 300 ms
     while the reference moves at 1 rad/s is 28 full steps behind (more than 16) for 130 ms and would fault by construction.
   - The FAULT is bookkeeping only too: the emitted step target does not move (2026-12-22; before, it jumped by the whole gap in one tick).
   - All thresholds are ASSUMED and must be checked on the bench.
6. **Homing** is a firmware routine (deterministic switch timing).
   - Arm: toward the `home` side in two passes, snapping the switch reading to the step phase. `HOME_ARM` triggers it.
   - Steering: toward the **left** end only (`HOME_STEER`; R&D finding B-R2).
   - The firmware never starts any other motion on its own.
   - An E-stop, `HOLD` or a fault ends a running homing for good (2026-12-22). It does not continue after the release; the Pi must ask again. `HOME_ARM` and `HOME_STEER` are refused during an E-stop or a fault.
   - The routine must keep the status bit `HOMING` set while it runs: the mission accepts a homing only when it saw this bit.
7. **Modes** (`mode` byte, edge-triggered):

   | Code | Mode | Meaning |
   |---|---|---|
   | 1 | ENABLE | refused during an E-stop or a fault |
   | 2 | HOLD | disable motion; hold |
   | 3 | HOME_ARM | run the arm homing routine |
   | 4 | HOME_STEER | run the steering homing routine |
   | 5 | CLEAR_FAULT | clear the fault |

   - The Pi sends ENABLE in its first 5 frames after `on_activate`.
   - Any later request goes through the GPIO command `esp32/mode_request`, which the writer resets to 0. The writer is `esp32_mode_controller` (`greenhouse_robot_controllers/ModeRequestController`): each message on `/esp32_mode_controller/commands` is written for one cycle, then 0 for one cycle.
   - **No old target after a stop** (Pi side, `guard_arm()`, 2026-12-22). After an E-stop, a fault, HOLD or a homing the arm controller still has its old target. The plugin sends axis
     command HOLD to the four arm joints until the commands of all four start where the joints are (2 mm, 0.03 rad: a new plan does), then TRACK for all four together. The shear: an old
     close command is not carried on; an open command always passes. The watchdog alone does not start this guard.
8. **One stops, both stop** (Pi side, `stop_both()`). The robot never runs on one board.
   - E-stop or fault on either board: both get HOLD in the same control cycle. ENABLE is refused until it is cleared.
   - One board enabled and the other not, or only one watchdog tripped, for more than 30 ms: both get HOLD. A short Pi hiccup trips both watchdogs, and both recover as before.
   - No STATE from one board for `link_timeout`, or its clock goes back (it restarted): both get HOLD and `read()` returns ERROR.
   - Nothing re-enables by itself. The Pi must send ENABLE. That includes a link that comes back (section 6, "Lost link").
   - The E-stop button is wired to both boards (confirmed by the student 2026-12-16). The Pi rule is the second layer, not the first.
9. **Wrist servo with encoder.**
   - Trim: `offset += ki · (plan − encoder)` while the plan is nearly at rest and the error is outside `band`, limited to ±`limit`.
   - While disabled or in an E-stop the servo keeps its last command. Only if the joint was moved by more than `rebase_error` does the plan restart from the encoder, so it neither creeps nor jumps back.
   - Plan and encoder further apart than `fault_error` for `fault_time`: FAULT `F_SERVO_TRACKING` (12). The plan stops where the joint is.
10. **Per-axis `cmd`:** TRACK follows the stream; HOLD, COAST and BRAKE clear the queue and decelerate to rest.

## 6. Pi side (GreenhouseRobotSystem)

**Lifecycle**
- `on_configure`: open the transport, exchange HELLO / HELLO_ACK (2 s), check the version and the config hash, wait for STATE and a clock offset.
- `on_activate`: command = current state for every joint (no jump), then ENABLE.
- `on_deactivate`: HOLD.

**read() and write()**
- `read()` drains the port. If no STATE has arrived for more than `link_timeout` (200 ms), it returns ERROR, and the controller manager drops the hardware (see "Lost link").
- A firmware fault or E-stop is reported through the GPIO states and a throttled log. The controllers then see the joints not following, and their tolerances abort the goals.
- `write()` sends one COMMAND per cycle. A non-finite position command keeps the last reference. A missing velocity command is replaced by the finite difference of the position commands.

**Lost link** (2026-12-22; `on_error()`, `greenhouse_base_executive/link_keeper`)
- A silent board (200 ms), a restarted board or a failed write (a pulled USB cable) is an error of the hardware component. The plugin sets `link_ok` and `enabled` to 0 at once, closes the port, and the component becomes "unconfigured".
- **The controllers go on running.** Humble 2.54 does not stop them after a hardware error (seen in `test_real_reconnect.py`). Joint states stay frozen at the last values, so only `link_ok` and `enabled` tell the truth. Before this change the status went on saying "link ok, enabled" after the cable was pulled.
- The ESP32 stops the motors by itself: its watchdog trips after 200 ms without frames.
- `link_keeper` (started by `real.launch.py`) asks for the component again every 2 s. `on_configure()` sends HOLD frames during the handshake, so a board that kept running is disabled first.
- **It always comes back in HOLD.** The first start of the program sends ENABLE, a start after an error does not. A `mode_request` from before is void. The arm does not go on to its old target (`guard_arm()`).
- A board that restarted has no arm position: home it. A failed first start is not repaired; it stays a failed start.
- To check on the bench: many ESP32 boards reset when a program opens the serial port (DTR/RTS). Then every reconnect is also a restart with a new homing. The auto-reset can be disabled on the board, or the native USB port used.

**GPIO** (in the URDF). `esp32/*` is the robot as a whole: `link_ok` and `enabled` need both boards; `estop`, `watchdog`, `fault` and `homing` come from either; the clock values are the worse link. `esp32_arm/*` and `esp32_base/*` give each board's own status.
- State interfaces: `link_ok`, `enabled`, `estop`, `watchdog`, `fault`, `fault_code`, `position_valid_arm`, `position_valid_steer`, `homing`, `queue_depth`, `clamp_count`, `clamp_axes`, `clock_offset_us`, `link_delay_us`, `battery_v`.
- `battery_v` is NaN until the firmware has measured it (2026-12-22): `set_battery()` was never called, or its sensor failed (`set_battery(NaN)`). The firmware must never send an assumed voltage. The drive loop then uses the nominal voltage.
- Command interface: `mode_request`.

**Parameters** (`<hardware><param>`): `transport` (serial | fake), `port_arm`, `port_base`, `baud`, `lead_time`, `link_timeout`, `steer_nut_zero_offset` (steering-zero calibration, the only place it is applied), `fake_start_homed`.

**Effort state** is exported as 0 because it is not measured on this robot. 

**IMU** (step 4, 2026-12-16). `gyro` [rad/s] and `accel` [m/s²] of the base board's STATE, raw: no bias removed, sensor axes = `imu_link`.
- Exported as the ros2_control sensor `imu` and published by `imu_sensor_broadcaster` on `/imu/data`. Orientation is not measured: NaN, `orientation_covariance[0] = -1`.
- If the last base STATE is older than 2.5 frames (25 ms), the values become NaN, so an old sample never looks fresh.
- The firmware must sample the IMU in the tick that builds the STATE frame. Part, place and axes are ASSUMED (`motors.yaml` `sim_plant.imu`, `imu_link` = `base_link`).

## 7. Running it

```bash
# fake ESP32 in-process (no hardware), the full real-robot bringup
ros2 launch greenhouse_robot_bringup real.launch.py transport:=fake
# the real serial path against a fake ESP32 behind a pseudo-terminal
ros2 run greenhouse_robot_hardware fake_esp32_pty /tmp/gh_fake_esp32 &      # makes ..._arm and ..._base
ros2 launch greenhouse_robot_bringup real.launch.py port_arm:=/tmp/gh_fake_esp32_arm port_base:=/tmp/gh_fake_esp32_base
# after editing motors.yaml (or the URDF / joint_limits.yaml / linkage)
python3 src/greenhouse_robot_hardware/scripts/gen_hw_config.py && colcon build --packages-select greenhouse_robot_hardware
```

## 8. Not done yet (needed before the first motor turns)

**Firmware**
- The ESP32 firmware itself (ESP-IDF / Arduino), which links `firmware_core.hpp` and `protocol.hpp`. It needs:
  - RMT or MCPWM step generation;
  - PCNT encoder counting;
  - the drive speed PI, with gains approved by the student;
  - IMU reading over I2C;
  - the E-stop ISR and the homing routines.

**Bench measurements** that replace the ASSUMED values:
- microsteps (TB6600 DIP switches);
- encoder type, placement and counts (now also the wrist), and how they are read: several AS5600s share one I2C address;
- the wrist trim values;
- servo PWM calibration;
- the Pi 4 jitter, which sets lead_time;
- the step-loss thresholds;
- wheel-encoder placement and counts.

**Later roadmap steps**
- MuJoCo actuator models that run `firmware_core.hpp` with stepper, servo and PWM-motor physics (step 3).
- The steer-hold-while-stationary guard (step 5).
- Valve and pump outputs (item 7).

## 9. Step 3 additions (2026-11-26; protocol version 1 and the frame layout are unchanged)

- **Drive speed loop (`DriveLoop`, `firmware_core.hpp`)**: wheel speeds from the encoder counts over a 20 ms window; `duty = (v_ref + tau_ff a_ref)/w_c0 (V_nom/V_b) + kp e + ki int(e) + kd (v_ref - v_meas) + dead-band`, `e` = planned minus measured carrier position clamped to +-`error_limit`; anti-windup by conditional integration; BRAKE (duty 0, motor shorted) when not enabled, in E-stop or when the axis command is not TRACK; COAST on the axis command COAST. All gains are CANDIDATE (`motors.yaml hardware.axes.drive.speed_loop`). STATE carries `wheel_counts`, `wheel_vel` and `drive_duty` from it when the hardware feeds `set_wheel_counts`.
- **Servo pulse (`servo_pwm_us`)**: `pwm_center_us + dir pwm_us_per_rad q_planned`, 1 us resolution, latched once per 20 ms frame, clamped to 500..2500 us.
- **Step-loss recovery**: re-base instead of re-issuing the lost steps (section 5.5), with the rate / gap / jump fault rules.
- **Simulation**: `greenhouse_esp32_sim/mujoco_esp32_sim` runs this core against MuJoCo behind a pseudo-terminal (`docs/rnd/2026-11-26/STEP3_DESIGN.md`).
