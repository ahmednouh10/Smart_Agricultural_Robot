# Greenhouse Tomato-Leaf Trimming Robot: System Overview

*Status as of 5 December 2026 (Phase 2 nodes added, section 2.6), reconciled with the student's decisions of 2026-12-05 (Q1 sprayer, Q2 base driving, Q3 look pose and
servo alignment, Q4 time rule, D4 perception computer, stock OctoMap). Sources: final presentation deck, `docs/architecture/ros_system_diagram.dot`,
controller configs, perception branch `perception-d405` (design note `docs/rnd/2026-12-04/PERCEPTION_DESIGN.md`, `ros2_ws/sim_results/perception/`),
decision contract `docs/rnd/2026-12-05/INTERFACES.md`. What changed, and what still conflicts in the deck and the thesis:
`docs/rnd/2026-12-05/DOCS_RECONCILIATION.md`.
Legend: ✅ implemented and validated in simulation · 🟡 implemented, partly validated · 🔵 planned · 🟣 Phase 2: code and unit tests written on branches `a5p2/*`, not yet run in simulation · ❌ tried and rejected.
Labels used below: **verified** = read from code or a script in this repo; **inferred** = follows from verified facts but was not run; **ASSUMED** = a guess to be measured.*

---

## 1. The robot

| Part | Description |
|---|---|
| **Mobile base** | Ackermann (car-like, front-steered). Wheelbase 0.39 m, wheel radius 0.103 m, 35.6–47.9 kg. One SG775 DC gearmotor drives the rear wheels via an open 2:1 differential. Steering: one NEMA 17 stepper turns an M8 lead screw; the nut drives the CAD steering linkage. |
| **Manipulator (4-DOF, P-R-R-R)** | Lift (T8 screw, 0–0.42 m, **0.04 m/s**) · shoulder and elbow (vertical axes, NEMA 17 + GT2 belt 3:1, ±90° / ±143°) · wrist pitch (MG995 servo, ±90°) · shear (FT5835M servo, two blades). Reach 0.51–0.56 m, cut height 0.44–0.86 m. |
| **Sensor** | Intel RealSense D405 depth camera on the wrist, above the shear (simulated: 640×360, 87×58° FOV, depth 0.07–0.50 m). |
| **Computers** | Raspberry Pi 4 (all ROS 2 control, MoveIt, Servo, OctoMap) · **two ESP32s**, arm and base (1 kHz motor firmware, same code; student 2026-12-15) · **perception laptop with an NVIDIA GeForce RTX 3050** running the AI model on CUDA (student decision D4; the Jetson Orin Nano and the "YOLO on the Pi 4" ideas are dropped, see 8.4 and the history in 7.2). |
| **Sprayer (future)** | Four tanks, a diaphragm pump and four solenoid valves are **future hardware** (student decision Q1, 2026-12-05). The spray steps stay in the mission as **disabled stubs** (`spray_enabled = false`: the stub returns SUCCESS and logs "sprayer disabled"). |
| **Actuator electronics** | 4× TB6600 → NEMA 17 (lift, shoulder, elbow, steering nut) · BTS7960 → SG775 · servo PWM · magnetic encoder on every arm motor (wrist included), wheel encoders · IMU (I²C) · hard-wired E-stop. |

---

## 2. System architecture

### 2.1 Layers: decide → interpolate → actuate

```
┌────────────────────── PERCEPTION LAPTOP (NVIDIA RTX 3050, CUDA YOLO; student decision D4) ───────────────────────┐
│ realsense2_camera / d405_sim_camera --colour--> leaf_detector (YOLO26-L best.pt, CUDA)                           │
│                                     --depth---> petiole_estimator (Option B: RANSAC stem + petiole cylinders)    │
│ leaf_detector --/detections--> petiole_estimator        chrony: laptop clock = Pi clock (TF at image stamp)      │
└──────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
                    │ /cut_targets (Detection3DArray, base_footprint)   │ aligned depth image (to the OctoMap updater)
                    ▼                                                   ▼  (Ethernet, ROS 2 / CycloneDDS)
┌──────────────────────────────────── RASPBERRY PI 4: ROS 2 Humble, CycloneDDS ────────────────────────────────────┐
│ mission executive (today: mission.py; planned: BehaviorTree.CPP v4 + safety_supervisor)                          │
│   ├─ MoveGroup / ExecuteTrajectory ─► move_group: analytic IK, OMPL + CHOMP, Pilz LIN, DLS timing,               │
│   │                                   stock OctoMap updater (DepthImageOctomapUpdater) [planned]                 │
│   ├─ start/stop_servo, delta_twist_cmds ─► servo_node (moveit_servo, TCP frame) [planned]                        │
│   ├─ GripperCommand ─► blade_controller                                                                          │
│   ├─ /hold_chassis (Bool lock) ─────────────────┐                                                                │
│   └─ DriveSegment [planned, only after          │      teleop ─► /cmd_vel_teleop ──┐                             │
│        WaitForOperatorAck] ─► row_drive ─► /cmd_vel_row ──► twist_mux [planned] ◄────┘                           │
│                                 priority: lock > teleop > row_drive ─► /cmd_vel                                  │
│   move_group ──FollowJointTrajectory──┐       servo_node ──/arm_controller/joint_trajectory──┐                   │
│   (one commander of the arm at a time, see 2.5) ▼                                              ▼                 │
│ ros2_control controller_manager @ 100 Hz  (one process, loop: read() -> update() -> write()):                    │
│    arm_controller (JTC, PID) · blade_controller · ackermann_steering_controller (/cmd_vel) ·                     │
│    joint_state_broadcaster · imu_sensor_broadcaster [planned]                                                    │
│    resource manager ◄──read()/write() every 10 ms──► GreenhouseRobotSystem (hardware plugin, see 2.4)            │
│ robot_state_publisher (URDF → /tf) · robot_localization EKF [planned]                                            │
└──────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
                 2 × USB serial 921.6 kbaud · COBS + CRC-16 · 100 Hz each way · clock sync, t_exec = now + 30 ms
┌────────────────────────────────────────── 2 × ESP32 (ARM, BASE): SAME FIRMWARE, 1 kHz ───────────────────────────┐
│ firmware_core.hpp (shared with sim + fake ESP32): set-point queues + Hermite interpolation ·                     │
│ v/a limiter + clamp counter · drive speed PID + feed-forward · step-loss re-base from encoders ·                 │
│ watchdog 200 ms · E-stop rules          hardware shell (step pulses, PWM, encoders) [not written]                │
└──────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
                                                    ▼
TB6600 + NEMA 17 (lift, shoulder, elbow, steering nut) · BTS7960 + SG775 (one motor) · MG995 wrist · FT5835M shear ·
encoders · IMU · E-stop (cuts driver power; lift and servos keep holding) · pump + 4 valves (future hardware, sprayer disabled)
```

### 2.2 ROS 2 nodes, topics and actions

| From → To | Interface | Type | Status |
|---|---|---|---|
| camera → leaf_detector | `/camera/color/image_raw` | sensor_msgs/Image | ✅ sim |
| camera → petiole_estimator | `/camera/aligned_depth_to_color/image_raw` + `/camera/color/camera_info` | Image, CameraInfo | ✅ sim |
| petiole_estimator → camera | `/camera/depth_request` (depth on demand, A1) | std_msgs/Int32 | ✅ sim |
| leaf_detector → petiole_estimator | `/detections` | vision_msgs/Detection2DArray | ✅ sim |
| petiole_estimator → mission | `/cut_targets` (cut point, petiole direction, confidence, classes) | vision_msgs/Detection3DArray | 🟡 |
| perception ↔ mission | `/perception/area_request`, `/area_done`, `/drive_request`, `/drive_done`, `/status` | std_msgs/String | 🟡 |
| camera depth → OctoMap updater (inside move_group) | depth image + camera_info → `occupancy_map_monitor/DepthImageOctomapUpdater` (stock `moveit_ros_perception`; no custom mapping code) | sensor_msgs/Image | 🔵 (design: `OCTOMAP_DESIGN.md`) |
| mission → move_group (scene) | `/clear_octomap`, `/apply_planning_scene` | std_srvs/Empty, moveit_msgs/ApplyPlanningScene | 🔵 |
| mission → servo_node | `/servo_node/start_servo` (once), `/servo_node/pause_servo` / `unpause_servo`, `/servo_node/delta_twist_cmds` (TwistStamped, frame `tcp`), `/servo_node/status` | Trigger / TwistStamped / Int8 (names per INTERFACES.md §3; types to verify in moveit_servo 2.5.10) | 🔵 |
| servo_node → arm_controller | `/arm_controller/joint_trajectory` (1 point; shares `arm_controller` with MoveIt, one commander at a time, see 2.5) | trajectory_msgs/JointTrajectory | 🔵 |
| mission → move_group | MoveGroup / ExecuteTrajectory | action | ✅ |
| move_group → arm_controller | `/arm_controller/follow_joint_trajectory` | control_msgs/FollowJointTrajectory | ✅ |
| mission → blade_controller | `/blade_controller/gripper_cmd` | GripperCommand action | ✅ |
| teleop / row_drive → twist_mux → base | `/cmd_vel_teleop`, `/cmd_vel_row` → **twist_mux** (lock `/hold_chassis` > teleop > row_drive) → `/cmd_vel` → ackermann_steering_controller `~/reference_unstamped` | geometry_msgs/Twist, std_msgs/Bool (lock) | ✅ today: one publisher straight on `/cmd_vel` (teleop or scenario script); 🔵 twist_mux, row_drive |
| mission → row_drive | `DriveSegment` action, started only after `WaitForOperatorAck`; `HandBackToOperator` if the operator must take over | action `greenhouse_interfaces/action/DriveSegment` | 🟣 Phase 2 (code + unit tests, not yet run in sim) |
| safety_supervisor → mission | `/safety/status` (50 Hz) from `/dynamic_joint_states` `esp32/*` | greenhouse_interfaces/SafetyStatus | 🟣 Phase 2 |
| Pi ↔ laptop clocks | chrony (so TF at the image stamp is valid for the transformation of `/cut_targets` into `base_footprint`) | NTP-style | 🔵 |
| joint_state_broadcaster → all | `/joint_states` (50 Hz) | sensor_msgs/JointState | ✅ |
| robot_state_publisher → all | `/tf`, `/tf_static` (arm + camera frames) | TF | ✅ |
| ackermann controller → EKF | `/odom` | nav_msgs/Odometry | ✅ (EKF 🔵) |
| sim only | `/ground_truth`, `/leaf_states`, `/clock` | Odometry, FreeJointStateArray, Clock | ✅ sim |

### 2.3 Simulation architecture (same code as the robot)

```
MuJoCo physics (tomato aisle, leaf-cut plugin, closed-loop steering linkage,
stepper pull-out / servo dead-band / DC-motor models)
   └── mujoco_esp32_sim behind a pty  ◄── serial ──►  unchanged real.launch.py on ROS 2
                                                       (GreenhouseRobotSystem, controllers, MoveIt)
Mirror renderer (separate process, same MJCF): poses itself from /joint_states, /ground_truth,
/leaf_states → renders the D405 colour + depth on the NVIDIA GPU (EGL) → camera topics
```

- **One source of numbers:** `motors.yaml` → simulation actuator models and the firmware header `hw_config.hpp`.
- Plant leaves use real PlantVillage leaf photos as textures (CC BY-SA 3.0), so the model detects them.

### 2.4 How `GreenhouseRobotSystem` maps `ackermann_steering_controller` onto the hardware

The standard Ackermann controller expects **four** drive-and-steer actuators: two rear-wheel **velocity** commands and two front **kingpin position** commands.
This robot has **one** drive motor and **one** steering stepper. The hardware plugin therefore collapses the four commands to two axes of the base ESP32.
Verified by reading `ros2_ws/src/greenhouse_robot_hardware/src/greenhouse_robot_system.cpp` (`write()` lines 290-306, `read()` lines 207-240),
`include/greenhouse_robot_hardware/greenhouse_robot_system.hpp` (header comment lines 4-9) and `kinematics.hpp` (lines 11-31). Not run in this phase.

| Direction | Controller side | What the plugin does | ESP32 axis |
|---|---|---|---|
| command, **drive** | `rear_left_wheel_joint`, `rear_right_wheel_joint`: velocity | takes the **mean** of the finite velocity commands (zero if none is finite): `v = (v_left + v_right) / 2`; integrates it, `carrier += v·dt`; sends `ref = carrier` (a position stream) and `ref_dot = v` | `DRIVE` (BTS7960 + SG775, speed PID in the firmware) |
| command, **steering** | `front_left_steering_joint`, `front_right_steering_joint`: position | `single_track(dl, dr) = atan(2·tan(dl)·tan(dr) / (tan(dl) + tan(dr)))` (average of the two angles if they have different signs); then the **CAD linkage table** `nut_from_single_track()`; then **clamp to the soft limits** of the nut axis; `ref_dot = (s − previous s) / dt`; plus `steer_nut_zero_offset` | `STEER_NUT` (TB6600 + NEMA 17, trapezoid + PD) |
| state, **steering** | the two kingpin joints | both kingpin states are `left_from_nut(s)` and `right_from_nut(s)` of the **one** measured nut position (the steering nut has no encoder: its state is the executed step count). The two kingpins are never measured separately | `STEER_NUT` |
| state, **drive** | the two rear-wheel joints | position = encoder counts / counts per unit; velocity = measured wheel velocity (per wheel, from the rear wheel encoders) | `DRIVE` + wheel counters |
| state, front wheels and mimic joints | `front_*_wheel`, mimic joints | **estimated**: the mean of the two rear velocities, integrated (front wheels are not measured); mimic joints copy their master | none |

Why the mean is correct: an open differential makes the carrier (ring gear) speed the average of the two wheel speeds, so one carrier velocity is the right thing to command.
The wheel speed *difference* in a turn is produced by the mechanical differential, not by the controller (**inferred** from the open-differential model, validated in `ros2_ws/VALIDATION.md` and `ros2_ws/sim_results/single_motor`).

Steering soft limits (**verified**, `hw_config.hpp` line 45 and `motors.yaml` lines 143 and 171): nut lower limit **−0.013 m** (right turn, single-track −17.8°, R_min about 1.21 m; the dead point is at −16.1 mm, `kSteerDeadPoint`), upper limit **+0.0368 m** (left end, the homing end).
The same table and the same limits are compiled into the ESP32 firmware (one header, `hw_config.hpp`), so the clamp exists on both the Pi and the ESP32.
Consequence for twist_mux and row_drive: they only ever produce a (v, ω) command. They cannot ask for a steering angle beyond the soft limit, because the plugin clamps it.

### 2.5 Who commands the arm, and who commands the base

**Arm.** Exactly one commander of `arm_controller` at a time: Idle, PlannedMotion (MoveGroup, M3d-cal, Pilz), ServoActive or Halted (INTERFACES.md §4).
`stop_servo` before every planned motion; Servo only at the pre-cut standoff; SafeStop cancels the JTC and MoveGroup goals and calls `stop_servo`.

**Base.** Between stations the base moves only by `DriveSegment` (row_drive, stops on odometry), and only **after** `WaitForOperatorAck`.
If the operator must take over, the tree runs `HandBackToOperator`. All base velocity commands pass through `twist_mux`:

| Priority (high to low) | Input | Topic |
|---|---|---|
| 1 (lock) | `HoldChassis` lock: blocks every velocity input while the arm works | `/hold_chassis` (std_msgs/Bool) |
| 2 | operator teleop | `/cmd_vel_teleop` |
| 3 | row_drive | `/cmd_vel_row` |
| output | | `/cmd_vel` → `ackermann_steering_controller` |

Phase 2 (2026-12-05, decision 14 and board B2) refined this table: numeric priorities teleop 100, row_drive 50, `/cmd_vel_hold` 255 (an explicit zero Twist that `HoldChassis` publishes while it holds, not masked by the lock because masking is strict `<`), lock `/hold_chassis` 255, all timeouts 0.5 s. The lock is engaged at start-up when the BT is absent (a lock with a timeout that was never published counts as locked); the bench override is `ros2 topic pub -r 10 /hold_chassis std_msgs/msg/Bool "{data: false}"` or `base_executive.launch.py bench_override:=true`.
**Verified with the real `twist_mux` 4.3.0 process (unit test, 2026-12-05):** no zero Twist is published when the lock engages (0 messages in 1.5 s), so a moving base is stopped only by an explicit zero from `row_drive` or `/cmd_vel_hold`, or by the controller's `reference_timeout` of 0.5 s. Numbers: `PHASE2_TESTS_D_RESULTS.md` (generated).
The base is parked while the arm works. Moving the base is never a fix for an arm problem. The config is `ros2_ws/src/greenhouse_base_executive/config/twist_mux.yaml` (Phase 2, not yet run in simulation).

### 2.6 Phase 2 nodes (code and unit tests on branches `a5p2/*`; **not yet run in simulation**)

| Node (package) | Role | Interface | Branch |
|---|---|---|---|
| `bt_executor` (`greenhouse_bt`, C++, BehaviorTree.CPP 4.11.1) | the mission tree; owns the arm-ownership rule, `ScopedAllowOctomap`, the event log with the time-budget events; spray nodes are disabled stubs | consumes `/safety/status`; actions `MoveArm`, `AlignAtStandoff`, `DriveSegment`; lock `/hold_chassis` 10 Hz and `/cmd_vel_hold` | `a5p2/bt` |
| `move_arm_server` (`greenhouse_arm_commander`) | planned arm motion: analytic IK goal, MoveGroup plan only, calibrated DLS retime, FollowJointTrajectory (M3d-cal port); LINE = Pilz LIN or joint-space line | action `MoveArm` | `a5p2/arm` |
| `standoff_aligner` (`greenhouse_arm_commander`) | lateral alignment at the pre-cut pose: one-shot IK correction first, then the Servo P-law; exit 1.2 mm for 4 fresh frames | action `AlignAtStandoff` (`/standoff_aligner/align`) | `a5p2/servo` |
| `row_drive` (`greenhouse_base_executive`) | drives a distance, closed on `/odom`; explicit zero Twist on `/cmd_vel_row` at every end; `ODOM_LOST`, `BLOCKED`, `TIMEOUT`; one goal at a time | action `DriveSegment` (`/row_drive/drive_segment`) | `a5p2/docs` |
| `safety_supervisor` (`greenhouse_base_executive`) | `/dynamic_joint_states` `esp32/*` GPIO flags, controller states and clock link to `/safety/status` at 50 Hz; `healthy` = AND of ten conditions; stale input is unhealthy (fail closed); `reason` = first failing condition | topic `/safety/status` (`SafetyStatus`) | `a5p2/docs` |
| `twist_mux` 4.3.0 (config in `greenhouse_base_executive`) | base command arbitration with the chassis lock | `/cmd_vel_teleop`, `/cmd_vel_row`, `/cmd_vel_hold`, `/hold_chassis` to `/cmd_vel` | `a5p2/docs` |
| OctoMap flag (`greenhouse_robot_moveit_config`) | stock `DepthImageOctomapUpdater` inside `move_group`; launch flag `octomap:=true`, **default OFF** (default launch unchanged) | `/clear_octomap`, `/apply_planning_scene` | `a5p2/octomap` |
| `servo_node` (stock `moveit_servo`) | started once at bring-up; `pause_servo` / `unpause_servo` give the ownership (in Humble `stop_servo` and `pause_servo` both only pause) | `/servo_node/*` | `a5p2/servo` |

`healthy` is false while `homing` is true, so the homing sweep must not be guarded by `SystemHealthy` (question to B on the board). Thresholds `max_link_delay_us` 50 ms (clock_ok), `blocked_time_s` 3 s are ASSUMED (bench items). The architecture diagram marks these nodes "PHASE 2, not yet run in sim"; the pass rules and the generated results of the base executive are `docs/rnd/2026-12-05/PHASE2_TESTS_D.md` and `PHASE2_TESTS_D_RESULTS.md`.

---

## 3. System pipeline (what the robot does, end to end)

### 3.1 Mission level

```
 for each work area along the aisle:
   1. DRIVE      DriveSegment (row_drive, stops on odometry) to the area's stop pose, started only after WaitForOperatorAck;
                 HandBackToOperator if the operator must take over (P-law today; Stanley / pure pursuit planned)
   2. PARK       base holds still (≤ 2.1 mm drift measured) — NO base movement while the area is handled
   3. SCAN       per height band: arm to the tilted low look pose, D405 frame → YOLO → diseased-leaf candidates (ProcessLevel)
   4. PLAN       order targets bottom→top in 5 cm height bands, one side at a time, nearest leaf next
                 (the spray steps of the tree are disabled stubs: spray_enabled = false)
   5. per leaf → leaf pipeline (3.2)
   6. RETRY      leaves skipped in step 5 get one more try (leaves above them are gone by now)
   7. LOG        leaves still left are logged for a worker; arm to stow
```

### 3.2 Leaf pipeline: decided 2026-12-05 (Q3, Q4); design notes `A5_REFINEMENT_DESIGN.md`, `BT_DESIGN.md`; not yet written or committed as code

```
 coarse 3-D estimate from the band scan (YOLO box + depth → stem cylinder + petiole cylinder, RANSAC; Option B)
   │
   ▼
 TILTED LOW LOOK POSE (wrist pitch, MG995) per height band   — leaves are grouped by band (ProcessLevel); lift speed 0.04 m/s unchanged
   │
   ▼
 ONE frame at the look pose ──► YOLO (right leaf? any diseased leaf missed by the scan?) ──► re-fit stem axis + petiole axis on the depth
   │
   ▼
 confident?  (petiole inliers, visible length, cut point 4–5 cm from stem, ≥ 26 mm stem clearance)
   ├─ yes ──► move to the PRE-CUT POSE (TCP 30 mm in front of the cut point; camera depth to the cut point ≈ 150 mm)
   │            ──► MoveIt Servo ALIGNMENT at the pre-cut pose (start_servo, delta_twist_cmds in the tcp frame, stop_servo)
   │            ──► 30 mm straight STROKE WITHOUT camera feedback ──► shear closes ──► verify leaf detached ──► retract
   └─ no  ──► ONE backup view (pre-set tilted pose) ── still not confident ──► skip → retry at end of area
```

**Camera distance, and why "80–120 mm" cannot be a camera distance** (verified: `python3 docs/architecture/proposed_a5/d405_geometry.py`, which reads the camera and TCP joints of `greenhouse_robot_body.xacro`):
the cut point (TCP) is **119.8 mm ahead of the camera and 60.8 mm below its axis**. So the camera sees the cut point at a depth that is always at least 119.8 mm, never at a small distance.

| TCP standoff from the cut point | Camera depth to the cut point | Angle below the camera axis | In the 58° vertical FOV |
|---|---|---|---|
| 120 mm | 239.8 mm | 14.2° | yes |
| 80 mm | 199.8 mm | 16.9° | yes |
| **30 mm (pre-cut pose)** | **149.8 mm** | **22.1°** | yes |
| 20 mm | 139.8 mm | 23.5° | yes |
| 10 mm | 129.8 mm | 25.1° | yes |
| 0 mm | 119.8 mm | 26.9° | yes |
| blade pivot | 90.9 mm | 31.9° | **no** (image row 382 of 360) |

So a camera depth of 80–120 mm would put the cut point *at or behind the shear jaws*: at 119.8 mm the TCP is exactly at the cut point, the blade tips are at 132.5 mm, and the pivot at 90.9 mm is outside the field of view. The phrase "80–120 mm" only makes sense as a **TCP standoff** (distance of the shear to the cut point), which corresponds to camera depths of about 200–240 mm. The pre-cut standoff is 30 mm and the camera depth there is about 150 mm. The simulated D405 depth range is 0.07–0.50 m (`d405_geometry.py` header), so 150 mm is inside it.

**Time budgets (decision Q4; the exact phase boundaries are fixed with `A5_REFINEMENT_DESIGN.md`; amendment A5-T in `ros2_ws/sim_results/a5/RULES.md`):**

| Budget | Covers | Gate | Status |
|---|---|---|---|
| **Motor-only** | transit + 30 mm approach + shear close | **4 s** (the original per-leaf rule, unchanged) | gate stays |
| **One cut leaf, with the camera** | from the move to the close look until the cut is checked and the arm is back at its safe pose | **median ≤ 30 s, no leaf over 60 s** | rule K7, student 2026-12-22 (`ros2_ws/sim_results/a5_camera/RULES.md`, amendment 5) |
| ~~Camera-included leaf~~ | motor-only + capture, YOLO, petiole fit, Servo alignment | ~~≤ 10 s, hard maximum 15 s~~ | Q4, dropped by the student 2026-12-22 |

The original 4 s verdicts stay visible (section 7 and the cut-cycle results in 6.2). Note: the original cut-cycle rule counted a 0.5 s look budget *inside* the 4 s; the motor-only gate has no look term (question 3 in `DOCS_RECONCILIATION.md`).

**Earlier draft of this pipeline (discussed on 2026-12-05 before the decisions, superseded, kept as history):** look pose "camera above the coarse cut point, looking down, ~12 cm above" and "approach with visual servoing WHILE MOVING (last 30 mm)". Both are replaced by the decisions above: the look-down pose cost about 3 s of lift travel each way at 0.04 m/s (old issue 8.2), and servoing while moving is replaced by alignment at the pre-cut pose plus a blind 30 mm stroke.

**Earlier time estimate of that draft (ASSUMED, not measured; the phase list is out of date, the numbers are kept as history):**

| Phase of the earlier draft | Earlier estimate |
|---|---|
| Arm from previous leaf to the look pose | 2–3 s |
| Close-up frame + YOLO + fits | < 0.5 s |
| Look pose → pre-cut (camera sits on the shear) | ~1 s |
| Servoing on the last 30 mm, while moving (now: alignment at the pre-cut pose, no moving servo) | 1–2 s |
| Shear close + retract | 1.5–2.5 s |
| **Total** | **~6–9 s** |

The new budget numbers (alignment time, Servo settling) have to be measured in Phase 2; none exists yet.

### 3.3 Arm motion pipeline (every move)

```
target (x, y, z, wrist pitch) → closed-form IK (exact, 36–41 µs) → MoveIt: OMPL + CHOMP collision-free path
→ Jacobian + damped least squares decide joint speeds along the path (deterministic, bounded near singularity)
→ Pilz-style 30 mm straight approach → JointTrajectoryController (PID) → hardware interface → ESP32
→ Hermite interpolation + v/a limiter → stepper / servo
```

At the pre-cut pose only, MoveIt Servo (`servo_node`) may take over the arm for the camera alignment and publishes one-point trajectories to `/arm_controller/joint_trajectory`. It goes through the same `arm_controller` and the same ESP32 limiter and watchdog, so the approved gains and the 1.5 rad/s / 2.0 rad/s² gates are unchanged. The planner collision checks use the stock MoveIt OctoMap built from the D405 depth (`DepthImageOctomapUpdater`).

---

## 4. Software frameworks and tools

| Framework / tool | Role |
|---|---|
| **ROS 2 Humble** (Ubuntu 22.04, CycloneDDS) | middleware: nodes, topics, actions, TF |
| **ros2_control** (100 Hz robot, 1 kHz sim) | controller_manager, Ackermann steering, trajectory and gripper controllers, custom drive controller (sim) |
| **MoveIt 2.5.10** | OMPL + CHOMP paths, Pilz LIN, **custom analytic C++ IK plugin** (exact pitch, 41 µs); **stock OctoMap** (`moveit_ros_perception`, `DepthImageOctomapUpdater`, installed 2.5.10) and **MoveIt Servo** (`moveit_servo` 2.5.10, installed) for the pre-cut alignment |
| **MuJoCo** | the only simulator now (Gazebo used earlier, agreed within 1.4–4.9 %); leaf-cut plugin |
| **Pinocchio** | RNEA, CRBA, ABA dynamics from the MJCF |
| **Python + SymPy** | symbolic Newton–Euler and Lagrange, sizing, analysis tools |
| **C++ on ESP32** | shared firmware core, COBS/CRC-16 serial protocol |
| **Ultralytics YOLO + PyTorch (CUDA)** | runs the AI model `best.pt` on the perception laptop's NVIDIA RTX 3050 (not TensorRT, not a Jetson) |
| **twist_mux 4.3.0** (installed) | merges the base velocity inputs with a lock: `/hold_chassis` > teleop > row_drive |
| **chrony** | keeps the Pi clock and the laptop clock together |
| **RViz2** | MoveIt panel with live Pinocchio torques and motor-load bars |
| **Planned** | BehaviorTree.CPP v4 (4.11.1 installed; `behaviortree_ros2` is not in apt) + Groot2, robot_localization EKF, Ruckig jerk limits |

---

## 5. Mathematical models

| Model | Used for | Key result |
|---|---|---|
| Ackermann single-track model (forward / inverse kinematics, Ackermann condition, no-slip limit) | odometry, steering commands | turning-radius error ≤ 2.15 % |
| Steering-linkage loop closure (two circle intersections per side) | nut travel → wheel angle table | Ackermann error ≤ 0.68°; dead point at −16.1 mm → soft limit 17.8°, R_min 1.21 m |
| Drive dynamics (axle loads, traction, DC-motor line, differential) | motor sizing | SG775 chosen (continuous 102 % of rated, accepted) |
| DH model + closed-form forward kinematics | arm pose | DH = PoE = URDF to 6×10⁻¹⁶ m |
| Closed-form inverse kinematics (pitch → lift → planar 2R) | exact joint targets | 0 failures in 20 000 random poses |
| Jacobian + singularity analysis | approach planning | stretched elbow (0.559 m) only reachable singularity |
| Newton–Euler, Lagrange, Pinocchio | torques, motor loads | agree to 10⁻¹⁵; tool force dominates (τ = Jᵀf) |
| Actuator models (stepper pull-out, servo dead-band, DC motor + diff) | honest simulation | in MuJoCo |
| Pinhole D405 camera model (depth → 3-D points) | perception | reprojection error 0.69 px (P1) |

---

## 6. Controllers (approved gains — unchanged)

### 6.1 Mobile base
| Loop | Controller | Gains / limits |
|---|---|---|
| Drive speed (sim / Pi) | PI + 0.4 m/s² ramp + motor-line torque clamp | Kp 20, Ki 40 |
| Drive speed (ESP32) | PID by pole placement + voltage and acceleration feed-forward | triple pole 6 rad/s: Kp 3.29, Ki 6.59, Kd 0.319 |
| Steering | linkage table (δ → nut) → trapezoid (≤ 8.3 mm/s) → nut PD | P 2.75×10⁶, D 8.76×10⁴ |
| Navigation | park-then-manipulate + P-law along the row; planned: `DriveSegment` (row_drive, stop on odometry) only after `WaitForOperatorAck`, `HandBackToOperator` as fallback, via twist_mux (lock > teleop > row_drive) | Stanley / pure pursuit planned; MPC/NMPC/MPPI and Nav2 ❌ |

Results: rise time 0.37 s, settling 0.51 s, 0 % overshoot, 230/242 base checks pass (12 explained), odometry error 0.07–0.38 %.

### 6.2 Manipulator
| Joint | Kp | Ki | Kd | Goal tolerance |
|---|---|---|---|---|
| Lift | 3000 | 1000 | 150 | 2 mm |
| Shoulder | 60 | 2 | 4.63 | 3.58 mrad |
| Elbow | 30 | 5 | 1.72 | 5.54 mrad |
| Wrist | 8 | 20 | 0.15 | 12.8 mrad |

- **Damped least squares (DLS)**: decides joint speeds for every motion (MoveIt supplies only the path); feasible reach 0.512 m.
- **Motion planning M3d-cal** (selected from 7 methods): analytic IK goals + OMPL/CHOMP path + 30 mm straight approach + calibrated DLS.
- Cut cycle without camera: 21/24 leaf cycles ≤ 4 s (median 2.84 s); lift speed is the limit for band changes. (This verdict used the original rule: transit + 0.5 s look + approach + 0.4 s cut ≤ 4 s. It stays visible. From 2026-12-05 the 4 s gate applies to the motor-only part and the camera-included leaf has a 10 s / 15 s gate, Amendment A5-T.)

### 6.3 Firmware (two ESP32s, 1 kHz)
One firmware, two boards: `arm` (lift, shoulder, elbow, wrist, shear) and `base` (steering, drive, wheel encoders, IMU); the split is ASSUMED. If one stops, both stop (`PROTOCOL.md` rule 8). The wrist encoder corrects the servo's sag (rule 9, values approved 2026-12-16).
Set-point queue + Hermite interpolation · velocity/acceleration limiter · step-loss re-base from encoders · position-error clamp 0.1 rad · 200 ms watchdog.

---

## 7. Perception

### 7.1 Settled
| Item | Decision |
|---|---|
| AI model (D1, final) | `best.pt` = YOLO26-L pose; classes Early Blight, Healthy, Late Blight, Powdery Mildew, Septoria; one keypoint = base of each **leaflet**; 57 ms on GPU |
| What to cut (D2, D3) | only leaves marked not healthy; the **whole leaf at the petiole** |
| Where it runs (D4, decided 2026-12-05) | **perception laptop with the NVIDIA GeForce RTX 3050**, YOLO on CUDA (PyTorch, not TensorRT). Not the Pi 4, not a Jetson |
| Option B | model decides **which** leaf (Q4: ≥ 1 detection, score-weighted majority diseased); depth decides **where**: RANSAC stem cylinder ø 8–13 mm, petiole cylinder ø 3–7 mm |
| Cut point | clearest petiole point **4–5 cm from the stem** (approved 2026-12-04), **≥ 26 mm** from the stem (B8) |
| Shear capture | the petiole is caught only within **2.39 mm** (A-P7) |
| Simulator fix | drawn petiole = physical petiole (was 3.6–4.8 mm apart) |
| Priority | leaving a diseased leaf is worse than cutting a healthy one → disease rule NOT made stricter |
| Decided (A5, 2026-12-05, not yet written as code) | one stop per area, no base movement · tilted low look pose + height-band grouping, no search · first good view → cut · one backup view, then retry at end of area · YOLO on the close-up · **Servo alignment at the pre-cut pose, then a 30 mm stroke without camera feedback** (replaces "servoing while moving") · camera-included leaf ≤ 10 s (max 15 s); motor-only part ≤ 4 s |

### 7.2 Methods tried
| Method | Outcome |
|---|---|
| Synthetic (drawn) leaves | ❌ model detected almost nothing → photo textures |
| Leaflet keypoints → petiole line → cut point | ❌ too few leaflet points inside a plant (P3 8/83, P5 3/12) |
| Option B, one stop, camera fixed in the cut direction | ❌ end-on views (B1 8/12, B4 0/12) |
| Option B, 3 parking stops per area (A3) | ❌ rejected: base must not move (B1 12/12, B4 0/12) |
| A4 stage 1: view search + up to 4 views + re-look | 🟡 accurate (B4 10/12, median 1.33 mm) but 2.5–3 min per leaf |
| One-leaf physics demo (a2_L2) | ✅ leaf cut and fell; 0.2 mm from the petiole axis, but 54 mm from stem (stem estimate 13 mm off) |
| Stage 2 drafts (servoing, approach collision check, ROS node) | stopped, uncommitted, kept for A5 |
| Perception on a Jetson Orin Nano (TensorRT FP16) | ❌ dropped (cost); the old diagram, thesis section 1.5 and `system_architecture_review.md` still described it before this reconciliation |
| Perception on the Pi 4 (YOLO on CPU) | ❌ replaced by decision D4: laptop with RTX 3050 (CPU YOLO on the laptop took about 0.42 s per image, `PERCEPTION_DESIGN.md` D4; CUDA 57 ms per frame, same file, line 175) |

---

## 8. Open issues (state after the decisions of 2026-12-05)

The first four issues were open when this section was written. They are **resolved by decision 2026-12-05**; the text of each issue is kept, with what is decided and what still has to be validated.

1. **4 s vs 10 s.** *(was: the original requirement is ≤ 4 s per leaf (hard maximum); the new perception budget is 10 s (max 15 s). Does it replace the 4 s rule once the camera is included?)*
   **Resolved by decision 2026-12-05 (Q4):** the 4 s stays as the gate on the **motor-only** part (transit + approach + cut). The **camera-included leaf** is gated at **10 s, hard maximum 15 s**. The original 4 s verdicts stay visible. Written as Amendment A5-T in `ros2_ws/sim_results/a5/RULES.md`.
   **Changed 2026-12-22 (student):** the 10 s / 15 s limit is dropped. New rule K7: median at most 30 s per cut leaf, no leaf over 60 s (`ros2_ws/sim_results/a5_camera/RULES.md`, amendment 5). The 4 s motor-only gate stays.
   *Still to validate:* the measurement boundaries (phase start and end events) with S; whether the motor-only gate keeps the old 0.5 s look term (question 3 in `DOCS_RECONCILIATION.md`); a run that measures both budgets (Phase 2, pass rules after the student approves).
2. **Lift speed (0.04 m/s).** *(was: looking down from ~12 cm above the cut point costs ~3 s each way; options: a lower tilted look pose, grouping leaves by height, or the faster lift 0.084 m/s)*
   **Resolved by decision 2026-12-05 (Q3):** tilted low look pose + height-band grouping (`ProcessLevel`); the lift speed 0.04 m/s is unchanged (approved limit). The faster lift (0.084 m/s) is not chosen.
   *Still to validate:* that the tilted look pose sees the stem and petiole well enough (end-on views failed before, B1/B4), and the real time per band change. The finding that leaves more than about 7.6 cm apart in height cannot fit 4 s at 0.04 m/s remains true for the motor-only gate (band changes are reported as repositioning steps, not as leaf cycles).
3. **Collision check uses the simulator's plant geometry.** *(was: a real robot must build it from D405 depth, e.g. MoveIt octomap)*
   **Resolved by decision 2026-12-05:** use the **stock MoveIt OctoMap** (`moveit_ros_perception`, `DepthImageOctomapUpdater`); no custom mapping code. Design: `OCTOMAP_DESIGN.md`.
   *Still to validate:* the Pi 4 CPU load of the updater (the 2026-11-26 synthesis said "keep MoveIt without octomap on the Pi", `SYNTHESIS.md` line 145); how the D405 depth reaches the Pi (which computer the camera is plugged into); false obstacles from leaves at the 30 mm stroke (allowed-collision matrix); `clear_octomap` between stations.
4. **Perception computer.** *(was: the diagram shows a Jetson Orin Nano (TensorRT FP16); the deck says the Pi 4; decision D4 is a laptop; one choice must be fixed and the diagram and deck updated)*
   **Resolved by decision 2026-12-05 (D4):** the perception laptop with the NVIDIA RTX 3050, YOLO on CUDA. This overview and `ros_system_diagram.dot` are updated. **Not yet updated:** the final deck (slides 5, 32) and thesis section 1.5 and its figure, listed in `DOCS_RECONCILIATION.md` for the student to approve.
   *Still to validate:* latency of the Ethernet link between laptop and Pi, chrony offset between the two clocks, and who owns the laptop on the real robot (power, mounting). Nothing of this is measured yet.
5. **Wrong cuts.** The model marks many healthy leaves as diseased (23 in A4); accepted by priority 7.1, but the close-up YOLO check should at least confirm the petiole belongs to the targeted leaf. *Open.*
6. **Sim-to-real gaps.** Ideal depth (no D405 noise), no leaf swing when touched, simulated lighting. *Open.*
7. **Sprayer.** Decided (Q1): disabled stubs; pump + 4 valves are future hardware. Nothing to validate until the hardware exists.
8. **Base driving between stations.** Decided (Q2): `DriveSegment` only after `WaitForOperatorAck`, `HandBackToOperator` as fallback, twist_mux with the lock on top. *To validate (Phase 2):* the lock actually blocks teleop and row_drive, and the base stops within `reference_timeout` (0.5 s, `controllers.yaml` line 44) when the mux goes silent.
9. **Camera view planning (limitation).** The robot picks its close-up angles with a simple rule: least blocked view first, up to a fixed number of angles. It treats places it has never seen as free, evaluates each picture largely on its own, and does not stop early when the stalk is hidden from every angle. In the realistic scene much time goes into attempts that end without a cut (`ros2_ws/sim_results/a5_camera/CUT_TIMES.md`). *Open, not planned for this project: see 8.1.*

### 8.1 Future research (student 2026-12-22: intended for the master's, not started)
Nothing in this list is implemented or tested, and none of it is a step of the present roadmap.

- **Next-best-view planning (NBV):** choose each new camera view by how much new information about the stalk it should give; mark unseen space as unknown; give up on a leaf when no view is promising; combine the pictures into one 3D model; use the same idea for scanning.
  Published on tomato plants: [semantics-aware NBV](https://arxiv.org/abs/2306.09801) (82.7 % of the relevant plant parts with seven views), [gradient-based NBV](https://arxiv.org/abs/2311.16759) (ten times less computation than a sampling-based planner, simulation only).
- **Reinforcement learning (RL):** not used anywhere in this project. A possible use is to learn in simulation which view to take next, as in [Zeng et al., ICRA 2022](https://doi.org/10.1109/ICRA46639.2022.9811800) (simulated crops). The MuJoCo model of this robot could be the training environment; its baseline would be the simple rule above and a normal NBV planner.

---

## 9. Working rules
- Pass rules (`RULES.md`) written **before** any run; changes are dated amendments that keep old verdicts.
- Generated numbers only (no hand-typed results).
- CAD-only: no new parts (second camera rejected).
- Approved gains unchanged.
- No new roadmap step without the student's go.
- Base parked while the arm works; moving the base is never a fix for an arm problem.
- Proven subsystems unchanged (analytic IK plugin, M3d-cal, `motors.yaml`, ESP32 firmware, `blade_controller`).
- Laptop safety: thermal limits, NVIDIA GPU only (never the AMD iGPU).
- Visualizations: a command for the live MuJoCo viewer, not a video (unless a video is asked for).
