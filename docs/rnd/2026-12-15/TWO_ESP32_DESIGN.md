# Two ESP32s and a magnetic encoder on every arm motor

Student, 2026-12-15: "All arm motors have magnetic encoder, and there are actually two esp32s not one because of the amount of i/os."
This note changes the roadmap step 2 interface (`greenhouse_robot_hardware`, PROTOCOL.md) and the step 3 simulated ESP32. Pass rules: `ros2_ws/sim_results/two_esp32/RULES.md`, written before the code.

## 1. What was given and what is ASSUMED

| Item | Value | Source |
|---|---|---|
| Number of boards | 2 | student |
| Magnetic encoder on every arm motor | lift, shoulder, elbow, wrist pitch | student |
| Board `arm` | lift, shoulder, elbow, wrist pitch, shear | ASSUMED; the student is checking with the electrical and control team (2026-12-16) |
| Board `base` | steering nut, drive, rear wheel encoders, IMU, battery; later pump and valves | ASSUMED |
| Shear servo | no encoder | confirmed by the student 2026-12-16 |
| Encoder resolution | 4096 counts per turn (12 bit) | ASSUMED |
| Encoder placement | motor shaft of each arm joint | student 2026-12-16. For the wrist this is read as the servo's output shaft, which drives the joint directly (1:1): the same number as "on the joint" |
| Servos in an E-stop | wrist and shear stay powered and hold | confirmed by the student 2026-12-16: their supply does not run through the E-stop contact (cutting it is dangerous: the wrist would drop) |
| E-stop | one button wired to both boards | confirmed by the student 2026-12-16 |

Every ASSUMED item is one line in `motors.yaml` (`hardware:`). Changing it means regenerating `hw_config.hpp`; no code changes.

## 2. Design

- **One firmware, two roles.** `FirmwareCore(board)` runs only the axes that `motors.yaml` gives to that board. Both boards share the queue, limiter, watchdog, E-stop and step-loss code, so nothing is written twice. `kBoardAll` (one board with every axis) stays for the existing unit tests.
- **One link per board.** Each has its own port, HELLO, clock sync, sequence numbers and watchdog. The frame layout keeps all 7 axes. A board ignores the axes it does not own and reports them as zero.
- **Swapped cables are refused.** HELLO and HELLO_ACK carry the board id. If the arm port answers as the base board, configuration fails. Protocol version 2.
- **Common time base.** The Pi stamps both commands with the same control-cycle time, converted to each board's clock. Arm and base stay synchronous to within the clock-sync error.
- **One stops, both stop.** If one board reports E-stop, fault or watchdog, or its link is lost, the Pi sends HOLD to the other in the same control cycle. It never re-enables by itself. If the Pi itself dies, each board's own 200 ms watchdog stops it.
- **Modes.** ENABLE, HOLD and CLEAR_FAULT go to both boards. HOME_ARM goes to `arm`, HOME_STEER to `base`.
- **Nothing changes above the hardware interface.** The `esp32/*` states stay, as the combination of both boards: `link_ok` and `enabled` are AND; `estop`, `watchdog`, `fault` and `homing` are OR; `clock_offset_us` and `link_delay_us` are the worst case. The safety supervisor and the behaviour tree are untouched. `esp32_arm/*` and `esp32_base/*` are added for diagnosis.

## 3. The wrist encoder

Until now the wrist reported its own command. Step 3 measured the truth 0.30 to 0.86 deg below it under load (`tables/t3.csv`, `t4.csv`), and the controller's goal tolerance is 0.731 deg (0.01276 rad). Reporting the true angle alone would make the controller reject moves it accepts today, so the firmware must also correct the sag:

- **Trim.** A slow integrator adds an offset to the servo target until the encoder reads the planned angle. It integrates only while the plan is nearly at rest, ignores errors inside a small band (so it does not hunt in the servo's own dead band), and is limited. A jammed wrist therefore cannot wind it up. Its values are **CANDIDATE**: they need the student's approval.
- **No creep while idle.** A stepper follows its encoder while disabled. A servo must not: commanding it to its sagged angle makes it sag again, and it walks down. The servo keeps its last command.
- **After an E-stop** the wrist may have been moved. On ENABLE, if it is further from its old command than `rebase_error`, the plan restarts from the encoder. It does not jump back.
- **New fault `F_SERVO_TRACKING`** (wrist only): plan and encoder further apart than `fault_error` for `fault_time`. This catches a jammed or unplugged wrist, which was impossible before.

## 4. Not covered

No ESP32 or motor has run this. The pin map, the encoder bus (several AS5600s share one I2C address, so they need a multiplexer or the analog/PWM output) and the E-stop wiring need the real parts.
