# Greenhouse Disease-Trimming Robot: System Architecture Review

**Revision 2 (2026-11-06).** This revision applies the student's decisions and the independent review in `docs/REVIEW.md`:

- The wrist (R3) is a **pitch** joint.
- The robot keeps **two independent rear motors** with `ackermann_steering_controller`.
- The lift keeps the **CAD height**: `lift_joint` 0..0.42 m (workspace `lift_upper` default), with the guide top 1.016 m above ground.
- **Four separate pesticide tanks**, one per product (revision 3).

Revision 3 (2026-11-06) fixes the REVIEW "Revision 2 re-review" items: the resume scheme, the workspace numbers, the BT port contracts, four-tank fluidics, and the pick_ik wording.

Names, frames and topics now follow the implemented workspace `ros2_ws/` (the source of truth). §7 answers the review finding by finding.

Reviewer role: robotics systems architecture. Target stack: ROS 2 Humble, MoveIt 2, ros2_control, BehaviorTree.CPP v4 / Groot2.

Inputs:

- `Robot System Architecture-2026-11-05-213912.png` (hardware/compute block diagram)
- `Groot2 BT diagram-2026-11-05-213925.png` (behavior tree)
- `Tri-Priority Crop Harvesting Flow-2026-11-05-213933.png` (mission flowchart)
- `urdf/Assem6_urdf.urdf` (SW2URDF export)
- `ros2_ws/URDF_ANALYSIS.md` and the `greenhouse_robot_*` packages (the cleaned description, controllers and MoveIt config)
- `docs/REVIEW.md` (independent review)

Severity scale: **CRITICAL** (blocks the thesis goal or is a safety hazard), **IMPORTANT** (will cost weeks or degrade results), **NICE-TO-HAVE**.

---

## 0. Executive summary

The design is unusually mature for this stage. It has a hardwired E-stop and contactor, a firmware command-timeout watchdog, N-of-M detection consensus, blacklisting, per-cut timeouts, a single mission YAML, re-homing after faults, and a Groot2-designed tree with a separate SafeStop. Most problems below are about **error semantics, safety coverage, where the computation runs, and making the mission fit the real 4-DOF kinematics**.

Top issues:

1. **The E-stop does not cut power to the 12 V spray valves and pump or the 6 V servos.** The shear servo stays powered, so it can still close on a hand. (CRITICAL)
2. **Autonomous row driving has no obstacle or person sensing.** The only camera (a D405) is on the wrist, and the arm is stowed while driving. (CRITICAL)
3. **The original BT reports errors as "row complete".** `ForceSuccess` wraps the station loop, `CutElseBlacklist` does not retract, and `max_cut_attempts` is never used. (CRITICAL; the revised tree in §4 fixes all of these)
4. **YOLO detects diseased leaves, not petioles.** A "3D cut point" taken from a leaf box is not a cut point. (CRITICAL)
5. **The 4-DOF arm with a pitch wrist cannot choose the approach heading.** For a given TCP position and pitch there are only two headings (elbow branches), and a straight approach drifts the heading 3–10° over 10 cm. Cut-pose selection, IK and approach must be designed around this. (IMPORTANT)
6. **The mission YAML does not fit the CAD.** `z_start 0.05 / z_step 0.15 / z_max 1.40 m` compares with 0.42 m of lift travel. With the wrist level, the TCP covers 0.437–0.858 m above ground; with ±45° wrist pitch it covers 0.335–0.961 m. Redefine z as lift travel and accept the canopy band as a scope limit (§2.3 M-2). (IMPORTANT)
7. **The compute split is backwards, and the hosts have no clock sync.** MoveIt and the octomap run on the Raspberry Pi while depth is produced on the Jetson, and "TF at image stamp" breaks without chrony. (IMPORTANT/CRITICAL)
8. **Tip-over is a verification item, not a blocker.** The CAD masses give a 212 mm lateral margin and about a 33° static tip angle at the worst case; re-check with the battery, liquid and hoses included. (IMPORTANT, verify)

---

## 1. Faithful transcription of the three diagrams

### 1.1 Robot System Architecture (block diagram)

**Power and safety** (lavender box):

- `24 V battery + fuse` feeds two branches:
  - `Hardwired E-stop` → `Motor contactor`. The contactor has three outputs, each labelled `motor power`:
    - to `2x BTS7960 rear motors` (Chassis)
    - to `3x TB6600 joint steppers` (Arm and tool)
    - to `Lift lead screw servo driver` (Arm and tool)
  - `Bucks: 12 V valves, 6 V servos, 5 V logic, Jetson and RPi rails`. The three drawn lines end at the Jetson box, the Raspberry Pi box, and the ESP32 region. No buck line is drawn into the valves or the servos.
- A dotted line labelled `contact state` runs from the `Hardwired E-stop` box to the ESP32 firmware block.

**Jetson Orin Nano: PERCEPTION ONLY** (pink box):

- `realsense2_camera` → `color + aligned depth` → `yolo26_node` ("TensorRT, detect + 3D cut point").
- `yolo26_node` → `Detection3DArray, Ethernet DDS` → `target_tracker` (on the Pi).
- Dotted line `enable detection window` from `bt_orchestrator` to `yolo26_node`.
- Dotted line `annotated image` from `yolo26_node` to `hmi_server`.

**Raspberry Pi: ALL ROS 2 CONTROL** (teal box):

- `target_tracker` ("TF at image stamp to arm_base") → `/targets/active` → `bt_orchestrator`.
- `bt_orchestrator` ("BehaviorTree.CPP v4 + BT.ROS2 Groot2Publisher") has these outputs:
  - `MoveGroup action` → `move_group` ("(MoveIt2) OMPL + custom 4-DOF IK plugin static scene first, octomap later") → `joint trajectory` → `controller_manager`
  - `Shear, Spray, DriveSegment` → `controller_manager` (directly)
  - `DriveSegment` → `row_drive` ("DriveSegment, heading hold, stop by odometry distance") → `cmd_vel` → `controller_manager`
  - `ack, abort, status` ↔ `hmi_server` ("web UI, teleop, ack / abort")
- `hmi_server` → `teleop cmd_vel` → `controller_manager`. The teleop path and the `row_drive` path both enter the controller manager directly. There is no mux.
- `controller_manager` ("arm: JointTrajectoryController + tool I/O; chassis: ackermann_steering_controller") ↔ `setpoints / state` ↔ `micro_ros_agent`.
- `controller_manager` → `joint states` → `robot_state_publisher, joint_state_broadcaster`.
- `micro_ros_agent` ↔ `USB serial 921600` ↔ ESP32.

**ESP32 firmware (single board)**:

- Text: "micro-ROS client + real-time engine, step timers, MCPWM, PCNT, LEDC, limit ISRs, steering angle to servo calibration table, command-timeout watchdog, E-stop sense (MCP23017 expander if pins run short)".
- Outputs: `Spray valve(s) + nozzle`, `Shear servo`, `3x TB6600 joint steppers`, `Lift lead screw servo driver`, `2x BTS7960 rear motors`, `Steering servo + Ackermann linkage`.
- Inputs: `Hard stops + homing / limit switches`, `Wheel encoders`, `IMU` (via `I2C`).

**Arm and tool** (cyan): `Spray valve(s) + nozzle`, `Shear servo`, `Hard stops + homing / limit switches`, `3x TB6600 joint steppers`, `Lift lead screw servo driver`.
**Chassis** (green): `2x BTS7960 rear motors`, `Wheel encoders`, `IMU`, `Steering servo + Ackermann linkage`.

Things the **diagram** does not show: a pump, pressure or flow sensing, tank-level sensors, the number of valves (only "valve(s)"), arm joint encoders, obstacle sensors, a battery monitor, a joystick.

The **CAD** (from `export.log`, see REVIEW A-9/A-10) does contain some of these: `Pump-1`, five solenoid valves (`Janatics-Solenoid VALVE-1,2,3,4,7`), one `Tank-1`, and a `realsense_d405-1`. It also contains a `rear_differential-1`, two `transimission_shaft` parts and a single `motor_mount-1`. These contradict the student's decision to use two independent rear motors, so the CAD must be updated (§2.4 B-3).

### 1.2 Groot2 BT diagram

The numeric prefix on each child ("1 -", "2 -", ...) is the execution order. The drawn left-to-right placement is shuffled, so the list below is ordered by number.

**BehaviorTree ID: Brain (main)**

```
KeepRunningUntilFailure
└── Fallback: TopLevel
    ├── 1  ReactiveSequence: GuardedMission
    │      ├── 1  Condition: SystemHealthy (e-stop, battery, tank, faults, heartbeats)
    │      └── 2  SubTree: Mission
    └── 2  SubTree: SafeStop
```

**BehaviorTree ID: Mission**

```
Sequence: Mission
├── 1  Action: WaitForOperatorAck (StatefulAction, RUNNING until ack AND preflight OK)
├── 2  Action: HomeArmIfNeeded
├── 3  ForceSuccess
│      └── KeepRunningUntilFailure
│          └── Sequence: StationLoop
│              ├── 1  SubTree: Station
│              ├── 2  Inverter → Condition: RowEndReached
│              └── 3  Action: DriveSegment (station_spacing)
└── 4  Action: HandBackToOperator
```

**BehaviorTree ID: SafeStop (first steps need no motor power)**

```
Sequence: SafeStop
├── 1  Action: CloseAllValves
├── 2  ForceSuccess → Action: HaltArmTrajectory
├── 3  ForceSuccess → Action: HoldChassis
├── 4  Action: NotifyFault (reason)
└── 5  Action: WaitForOperatorReset (StatefulAction, sets needs_homing)
```

**BehaviorTree ID: Station**

```
Sequence: Station
├── 1  Action: HoldChassis
├── 2  SubTree: ProcessRow (side = LEFT)
├── 3  SubTree: ProcessRow (side = RIGHT)
└── 4  Action: StowArm
```

**BehaviorTree ID: ProcessRow (port: side)**

```
Sequence: ProcessRow
├── 1  Action: OrientArmToRow (side)
├── 2  Action: MoveToLevel (z_start)
└── 3  Repeat (num_cycles = n_levels)
       └── Sequence: ProcessLevel
           ├── 1  Action: SettlePose
           ├── 2  SubTree: Vantage
           └── 3  Action: StepUp (z_step, clamped at z_max)
```

**BehaviorTree ID: Vantage**

```
Sequence: Vantage
├── 1  Action: InspectWindow (enable perception, K frames, consensus)
├── 2  ForceSuccess
│      └── KeepRunningUntilFailure
│          └── Sequence: TrimLoopBody
│              ├── 1  Condition: HasInfectedLeaf (out: leaf) — FAILURE when none left
│              └── 2  Fallback: CutElseBlacklist
│                     ├── 1  Sequence: CutAndReinspect
│                     │      ├── 1  Timeout 30 s → SubTree: CutLeaf (leaf)
│                     │      └── 2  Action: InspectWindow
│                     └── 2  Action: BlacklistTarget (leaf) — "returns SUCCESS so the loop moves on"
├── 3  ForceSuccess
│      └── Sequence: TargetedSpray
│          ├── 1  Action: SelectPesticide (out: pesticide_id) — FAILURE if window had no infection
│          ├── 2  Action: AimSprayer
│          └── 3  Action: Spray (pesticide_id) — StatefulAction, interlocked, logs dose
└── 4  Action: LogWindowResult
```

**BehaviorTree ID: CutLeaf (port: leaf)**

```
Sequence: CutLeaf
├── 1  Action: MoveToPreCut (leaf)
├── 2  Action: RefineTargetAtStandoff
├── 3  Action: CartesianApproach
├── 4  Action: ActuateShear
└── 5  Action: RetractToSafe (drops leaf in tray)
```

### 1.3 Tri-Priority Crop Harvesting Flow (flowchart)

**Mission start**

1. "Operator drives manually until aligned with the row".
2. "Operator presses ALIGNED + START ROW".
3. Decision "Preflight OK? E-stop released, links alive, battery, tank".
   - No: "show failing check", back to step 2.
   - Yes: "Home arm joints against hard stops / switches, move to stow".

**Station (robot stopped)**

1. "Hold chassis (encoder hold), confirm zero velocity".
2. "Active side = LEFT, then RIGHT".
3. "Rotate arm toward active side".
4. "Lower lift to z_start", then into the Vantage window.

**Config note** (grey box, dotted into the Vantage window): "Single YAML: z_start 0.05 m, z_step 0.15 m, z_max 1.40 m, station_spacing, max_cut_attempts, cut timeout, spray ms per pesticide". **These lift values must change** to fit the CAD; see §2.3 M-2.

**Vantage window (one lift level)**

1. "Settle pose, reset window flags".
2. "Inspect window: grab K frames, N-of-M consensus".
3. Decision "Actionable infected leaf? (not blacklisted)".
   - Yes:
     1. "Plan to pre-cut pose at standoff". On "plan / IK fail or timeout", go to Blacklist.
     2. "Re-detect at standoff, refine cut pose". On "target lost", go to Blacklist.
     3. "Cartesian final approach, then shear". On "timeout", go to Blacklist.
     4. "Drop leaf in catch tray, retract to safe pose", then "re-inspect" (back to Inspect window).
     - Blacklist box: "Blacklist target, log reason, retract to safe pose", then "re-inspect" (back to Inspect window).
   - "No, window clear": decision "Infection logged in this window?"
     - Yes: "Select pesticide from table, aim nozzle, spray pulse(s), log dose (interlock: chassis held, shear idle)".
     - No: "Log window result".
     - Both branches go to decision "z at or above z_max?"
       - No: "Step lift up by z_step", back to "Settle pose".
       - Yes: "Both sides done?" (Station complete).

**Station complete**

1. Decision "Both sides done?"
   - No: "rotate 180 deg", back to "Rotate arm toward active side".
   - Yes: "Stow arm, release chassis hold".
2. Decision "Row end reached? (odometry distance)".
   - No: "DriveSegment(station_spacing) straight line, IMU yaw + encoders, stop by distance, not time", back to "Hold chassis".
   - Yes: "Report row summary, IDLE: operator takes over".

**Fault path (never reported as complete)**

1. "Any state" with triggers "E-stop, abort, motor fault, link loss, stale perception, battery or tank critical".
2. "SAFE STOP: close valves, halt trajectory, hold chassis, alarm on HMI".
3. Decision "Operator reset?"
   - No: loop back to step 2.
   - Yes: "Clear faults, flag arm for re-homing", then "Report row summary, IDLE".

### 1.4 Consistency between the three diagrams

| Item | Flowchart | BT | Architecture |
|---|---|---|---|
| Retract after blacklist | yes ("Blacklist target, log reason, retract to safe pose") | **no**, `BlacklistTarget` only | n/a |
| `max_cut_attempts` | in YAML | **not used anywhere** | n/a |
| Re-inspect after blacklist | yes | no (goes straight to `HasInfectedLeaf`) | n/a |
| Homing | always at mission start | `HomeArmIfNeeded` (`needs_homing` never initialised) | limit switches present |
| Level loop termination | "z at or above z_max?" | `Repeat(n_levels)` **and** `StepUp` clamped at `z_max` (two sources of truth) | n/a |
| Lift range | z_max 1.40 m | n/a | CAD/workspace: 0.42 m of travel (**conflict**) |
| Row following | "IMU yaw + encoders" | `DriveSegment` | "heading hold, stop by odometry distance" |
| Teleop arbitration | operator drives manually | n/a | `teleop cmd_vel` and `row_drive cmd_vel` both go straight into `controller_manager` (**no mux**) |
| Frame for targets | n/a | `leaf` port | `arm_base` (not a URDF link) |

### 1.5 Kinematics: export vs. workspace

The SW2URDF export is unusable as-is: every revolute and prismatic axis is `0 0 0`, the limits are in degrees or arbitrary units, velocity and effort are 0, names contain spaces, the steering is a closed loop, and the tool, camera and nozzle frames are missing. The workspace package `greenhouse_robot_description` fixes all of this, and its re-framing reproduces the CAD to 0.0009 mm (verified independently in REVIEW §3). **Its names are used throughout this report.**

| Export joint | Workspace joint | Type / axis (q = 0) | Range (workspace) |
|---|---|---|---|
| `PRISMATIC JOINT` | `lift_joint` | prismatic, +z | 0..0.42 m (`lift_upper` xacro arg; carriage vs guide-top bound, confirm on hardware) |
| `R11 JOINT ` | `shoulder_joint` | revolute, vertical (yaw) | ±1.57 (placeholder) |
| `R2 JOINT ` | `elbow_joint` | revolute, vertical (yaw) | ±2.50 (placeholder) |
| `R3 JOINT ` | `wrist_yaw_joint` → **renamed `wrist_pitch_joint`** | revolute, **horizontal (pitch)**, +q = nose down | ±1.57 |
| `RIGHT BLADE JOINT` | `right_blade_joint` (master) | revolute | 0..0.1745 |
| `LEFT BLADE JOINT` | `left_blade_joint` (mimic ×+1, axis flipped) | revolute | 0..0.1745 |
| `RR/RL WHEEL joint` | `rear_right_wheel_joint` / `rear_left_wheel_joint` | continuous, +y | — |
| rack + `SJ*` linkage | `front_right_steering_joint` / `front_left_steering_joint` | revolute, +z (kingpins) | ±0.70 |
| `FR/FL WHEEL joint` | `front_right_wheel_joint` / `front_left_wheel_joint` | continuous (passive, state-only) | — |

Links: `base_footprint` (ground) → `base_link` (+0.2231 m) → `lift_link` → `arm_link1` → `arm_link2` → `wrist_link` (cutter plus D405) → `right_blade_link`, `left_blade_link`, `tool0` (on the wrist axis), `tcp` (cutting point, **+Z = approach**), `camera_link`, `nozzle_link` (placeholder). `imu_link` hangs off `base_link`.

Geometry: wheelbase 0.390 m; rear track 0.440 m (physical); kingpin track 0.280 m (the value now used as the controller's `rear_wheel_track`, §2.4 B-3); wheel radius 0.103 m. Arm link lengths are L1 = 0.1975 m (shoulder→elbow) and L2 = 0.2088 m (elbow→wrist). The TCP sits in `wrist_link` at (0.145, −0.059, −0.001) m, and the D405 face at (0.026, −0.059, 0.061) m, looking along +x. The total mass is 32.39 kg.

**Kinematic class (student decision).** The arm is a lift (prismatic z), then a shoulder yaw and an elbow yaw (vertical axes), then a wrist **pitch** (horizontal axis, perpendicular to the forearm). The controllable task space is **TCP position (x, y, z) + tool pitch φ**. Tool heading is coupled: ψ = θ_shoulder + θ_elbow + const, so it is **not** an independent DOF. The earlier "SCARA, position + yaw" description applies to the first three joints only.

---

## 2. Critical analysis

### 2.1 Behavior tree

| # | Severity | Finding | Rationale | Fix (implemented in §4) |
|---|---|---|---|---|
| BT-1 | **CRITICAL** | `ForceSuccess(KeepRunningUntilFailure(StationLoop))` makes **every** failure look like "row end", including a failed `DriveSegment`, `StowArm`, or side. `HandBackToOperator` then reports success. | `KeepRunningUntilFailure` exits on the first FAILURE from any child. This contradicts the flowchart's "never reported as complete". | Latch a `row_end` blackboard flag **only** on the path where `RowEndReached` is true and the station completed. After the loop, test the flag (`ScriptCondition`) instead of re-evaluating `RowEndReached`. A failure at the last station then does not count as completion (REVIEW A-4). Anything else propagates to a soft `AbortRow`. |
| BT-2 | **CRITICAL** | `CutElseBlacklist` → `BlacklistTarget` does not retract. When `Timeout 30 s` halts `CutLeaf` mid-approach, the arm is left **inside the canopy**. | The flowchart retracts after blacklisting; the BT does not. Halting a MoveIt goal stops motion but does not back the arm out. | The failure branch becomes `Sequence{ EnsureArmSafe, UpdateTarget(CUT_FAILED) }`. `EnsureArmSafe` opens the shear, retreats along −approach, then makes a joint move to a safe pose. Its failure propagates. |
| BT-3 | **CRITICAL** | There is no attempt bound and no window budget. A leaf that is still detected after a "successful" cut loops forever. `max_cut_attempts` exists only in the YAML. | The loop ends only when no target is left. | The world model tracks `cut_attempts`, and `GetNextTarget` excludes targets that are blacklisted or exhausted. The loop is wrapped in `Timeout(window_budget_ms)`. |
| BT-4 | **IMPORTANT** | `Repeat(n_levels)` fails on the first failing `ProcessLevel`, which skips higher levels and the whole RIGHT side. `n_levels` duplicates `z_start/z_step/z_max`. | Repeat stops on child FAILURE. | Each level is a `Fallback{ Vantage, Sequence{ EnsureArmSafe, LogWindowFailed } }`. This includes inspect failures (REVIEW A-7). `n_levels` is derived once from the YAML and the URDF lift limit (§2.3 M-2). |
| BT-5 | **IMPORTANT** | `Station` fails if the LEFT side fails, so RIGHT is never done. | Plain Sequence. | A per-side Fallback with `EnsureArmSafe` plus a log. |
| BT-6 | **IMPORTANT** | `HoldChassis` is a one-shot action, not a guard. Nothing re-checks during arm motion that the base is stationary. `DriveSegment` has no "arm stowed" precondition. | The arm reaches about 0.55 m sideways from the shoulder axis. Driving with it out risks collisions with plants, posts and people, and adds lateral load. | Wrap the arm work in `ReactiveSequence{ IsChassisHeld, … }`, and check `IsArmStowed` before driving. The firmware enforces both too (§2.6). |
| BT-7 | **IMPORTANT** | `SystemHealthy` conflates severities. A single empty tank, low battery, stale perception (perception is **disabled** between windows) and the E-stop all trigger the same hard SafeStop. | Too many SafeStops make the robot unusable. | Use graded levels from `safety_supervisor`: STOP → SafeStop; DEGRADED → finish the current cut, then soft abort; WARN → disable only the affected function. Only STOP is in the reactive guard. |
| BT-8 | **IMPORTANT** | The root `KeepRunningUntilFailure` ends the whole tree if `SafeStop` ever returns FAILURE. | Fallback FAILURE propagates to the root. | Wrap TopLevel in `ForceSuccess`, and make each SafeStop step except the reset wait a ForceSuccess. |
| BT-9 | **IMPORTANT** | `needs_homing` is read by `HomeArmIfNeeded` but only written by SafeStop. On the first mission the blackboard entry does not exist, so `getInput` fails (REVIEW A-6). Nothing resets it either. | The flowchart says "always home at mission start". | Initialise it once at tree start (`Script needs_homing:=true`). `HomeArm` writes `false` on success, and SafeStop sets it to `true` **at its start** (the steppers lose position when the contactor opens). |
| BT-10 | **IMPORTANT** | There is no soft-abort path. An operator abort or a non-safety failure should not cut motor power. | A SafeStop forces re-homing. | Add `SubTree AbortRow`. |
| BT-11 | **IMPORTANT** | `HasInfectedLeaf` reads a streaming topic into the blackboard, so the result can change between the condition and the motion. | Race condition. | Snapshot API: the `InspectWindow` action returns a `window_id`, and `GetNextTarget(window_id)` returns a stable ID. |
| BT-12 | **IMPORTANT** | `DriveSegment(station_spacing)` is relative. Retrying after a partial drive (blocked at 0.3 m) drives a full segment again and overshoots (REVIEW A-5). | Relative goal + retry = non-idempotent. | Make the goal **absolute in the `row` frame**: `target_x_row = (station_index + 1) · station_spacing`. Retrying then only covers the remaining distance. |
| BT-13 | **IMPORTANT** | `SelectPesticide` returns FAILURE both for "no infection" (normal) and for errors. | It is impossible to tell the two apart in the logs. | Split it into `WindowHasInfection` (condition) and `SelectPesticide` (error or empty tank only, with a reason). |
| BT-14 | NICE-TO-HAVE | The "Tri-Priority" ordering is implicit. | Make it explicit: P0 safety (reactive guard plus firmware), P1 cut, P2 protective spray (after cuts, covering fresh wounds). | Document it in the XML. |
| BT-15 | NICE-TO-HAVE | There is no row resume after a SafeStop. | Long rows. | Persist `row_id` and `station_index`; `WaitForOperatorAck` offers to resume. |
| BT-16 | NICE-TO-HAVE | Halting semantics. | Every custom `StatefulActionNode` must cancel its goal in `onHalted()`; `behaviortree_ros2` action nodes do this already. | Add a tick-then-halt unit test per node. |

**Library status on this machine (REVIEW A-3).** Only `ros-humble-behaviortree-cpp-v3` 3.8.7 is installed. The tree in §4 and `Groot2Publisher` need **BehaviorTree.CPP v4**:

```bash
sudo apt install ros-humble-behaviortree-cpp          # v4.x (package/library name behaviortree_cpp)
cd ~/Assem6_urdf/ros2_ws/src && git clone -b humble https://github.com/BehaviorTree/BehaviorTree.ROS2.git   # no Humble apt package
cd .. && rosdep install --from-paths src -i -y && colcon build --packages-up-to behaviortree_ros2
```

Do **not** link v3 and v4 into the same executable: both use the `BT` namespace. v3 can stay installed for other packages, such as Nav2 on Humble, which depends on it.

### 2.2 Perception

| # | Severity | Finding / recommendation |
|---|---|---|
| P-1 | **CRITICAL** | **The cut point is not the detection.** The YOLO model localizes diseased leaf area, but shearing needs the **petiole** (or the leaf-base attachment). Options: (a) add a `petiole` class or a YOLO-pose keypoint (leaf base, leaf tip) with the same Ultralytics toolchain; (b) a geometric search at standoff that segments the leaf (YOLO-seg) and finds the narrowest connected region toward the stem in depth. Recommended: (a), with a fallback that cuts across the blade 2–3 cm from the leaf base. The detector also outputs the **petiole direction** (the two keypoints), which drives the wrist-pitch choice (§2.3 M-4). This is the biggest technical risk; prototype it on bench images now. |
| P-2 | **CRITICAL** | **Time sync between Jetson and Pi.** "TF at image stamp" needs the image stamp (Jetson clock) and `/joint_states` (Pi clock) on one timeline. Run chrony with the Pi as server and the Jetson as client, and alarm when the offset exceeds 2 ms. If everything runs on one host (§2.7), the problem disappears. |
| P-3 | **IMPORTANT** | **Camera: the D405 is already chosen** (in the CAD on `wrist_link`). It is the right eye-in-hand camera, with a 0.07–0.5 m optimal range and global shutter. Real driver: `realsense2_camera` with **`publish_tf:=false`**; the URDF owns `camera_link → camera_color_frame → camera_color_optical_frame` and the depth frames, which have the same names as the driver defaults (REVIEW B-9). Launch with `align_depth.enable:=true`, the spatial and temporal filters off for edge-accurate thin structures, and fixed exposure. Note: because the camera is on `wrist_link`, it **tilts with the wrist pitch**, so inspection views can look up or down to extend vertical coverage (§2.3 M-2). |
| P-4 | **IMPORTANT** | **Robust 3D from thin structures.** Use the median of valid depth inside the segmentation mask (eroded 2 px), and reject the target if `depth_valid_ratio < 0.3`. Deproject with the colour `camera_info`. Output in `camera_color_optical_frame` with the original image stamp. |
| P-5 | **IMPORTANT** | **Hand-eye calibration.** Solve AX = XB (eye-in-hand) with `easy_handeye2` or MoveIt Calibration and a ChArUco board, after homing. Write the result into the URDF `camera_joint` origin (xacro argument), not into a separate static TF publisher, so MoveIt self-filtering uses the same transform. Simulation note: the workspace sensor sits on `camera_color_frame` with coincident frames at 848×480 (fixed). If the 2.2° roll in `camera_joint` remains (REVIEW R2-1), the simulated image is rolled by that amount, so remove it before testing perception in simulation. |
| P-6 | **IMPORTANT** | **Detection gating.** Replace the "enable detection window" topic with an **`InspectWindow` action** served by the world model. It activates the detector (lifecycle `activate`), collects K frames while `/joint_states` velocity is about 0, clusters detections in `odom` with an N-of-M rule, and returns the targets and a `window_id`. |
| P-7 | **IMPORTANT** | **De-duplication.** At 0.25 m range the D405 vertical FOV covers about 0.28 m, so with the revised `z_step` of 0.13 m (§2.3 M-2) each leaf is seen in about two windows; the wrist-tilted views add more. Store targets in **`odom`**, associate by 3D distance (about 3 cm) and class, and keep a persistent registry with states and `cut_attempts`. Key disease-map records by `(row_id, station_index, side, level_index)` and by position in the `row` frame (§3.4). |
| P-8 | **IMPORTANT** | **YOLO deployment.** Export to ONNX, then build the TensorRT engine **on the Jetson** (FP16, or INT8 with greenhouse calibration images). The engine is tied to the JetPack/TensorRT version; use JetPack 6 (Ubuntu 22.04, Humble). Run the detector as a composable node in the camera's container with intra-process communication. Send only compressed, throttled annotated images to the HMI. |
| P-9 | **IMPORTANT** | **Octomap versus targets.** With an octomap active, the target leaf and its neighbours are obstacles, so the final approach is always in collision and every cut is rejected. Policy: a static scene of row boxes plus hard obstacles. For the final Cartesian approach only, add an ACM entry allowing `<octomap>` against `wrist_link`, `right_blade_link` and `left_blade_link`, or clear a box around the target; restore it on every exit. Clear the octomap at every station (`/clear_octomap`). Use the depth-image updater only while a window is active (`max_range` ≈ 0.8 m). |
| P-10 | NICE-TO-HAVE | **Look-closer strategy.** A wide inspection at 0.25–0.35 m, then a refine view at about 0.12–0.15 m per target. Use a second viewpoint (another wrist pitch, or the other elbow branch) when depth is poor. |
| P-11 | NICE-TO-HAVE | **Lens fouling.** The nozzle and camera share `wrist_link`. Spray with the camera pitched away, or shielded, and monitor image sharpness. |

### 2.3 Manipulation (lift + shoulder yaw + elbow yaw + wrist pitch)

| # | Severity | Finding / recommendation |
|---|---|---|
| M-1 | **IMPORTANT (verify)** | **Static stability.** Using the CAD masses (32.39 kg; arm plus tool about 1.15 kg) and the support polygon x ∈ [−0.200, 0.190] m, y ∈ ±0.220 m, the reviewer computed the **worst case** (lift 0.40, arm sideways; the 0.42 limit changes it negligibly): a **212 mm lateral margin**, a **≈ 33° static lateral tip angle** (28.5° longitudinal), and **≈ 6.4 m/s² lateral acceleration to tip**. Gazebo with tilted gravity first **lifted a wheel at 34–38°**. This is not a blocker. Still to verify with real data, since the CAD lacks them: the battery and electronics mass and position, liquid in the tank(s) (and any extra tanks from S-2), hoses, and dynamic braking with the arm extended. The longitudinal (rear) margin of 176 mm is now the smaller one. |
| M-2 | **IMPORTANT** | **The lift range and mission YAML don't fit.** In the CAD the guide top is 1.016 m above ground and the workspace lift range is 0..0.42 m. **TCP height definition used throughout (matches REVIEW R2.5):** TCP height above ground, `tcp` frame. With the wrist level it runs from 0.437 m (lift 0) to **0.858 m** (lift 0.42). With pitch ±45° the **cuttable band is 0.335–0.961 m**. At the full ±1.57 rad pitch it is 0.293–1.003 m (geometric only; nose-up or nose-down cuts are impractical). The flowchart's `z_start 0.05 / z_step 0.15 / z_max 1.40 m` cannot be met under either interpretation (REVIEW §6a). **Recommendation:** (1) define `z` as **`lift_joint` position** (travel, metres); (2) read `z_max` from the URDF limit of `lift_joint`, not from a duplicated constant; (3) `z_start: 0.0`, `z_step: 0.13`, giving `n_levels = floor((z_max − z_start)/z_step) + 1` = **4 levels (0, 0.13, 0.26, 0.39 m)** for the 0.42 m limit, at about 50% overlap with the D405 FOV; (4) at the top and bottom levels, take extra views at a wrist pitch of about ±20° to extend coverage; (5) state the band as a **thesis scope limit**. Tall crops (tomato, cucumber at 2–4 m) are covered only in their lower canopy. Update the flowchart config note accordingly. |
| M-3 | **IMPORTANT** | **What the arm can and cannot do.** The task space is (x, y, z, φ). For a target position and pitch, the **heading ψ is determined**: there are exactly two solutions (elbow left/right), typically 35–65° apart in heading. Roll is fixed. Consequences: (a) the blade plane always contains the horizontal wrist pitch axis and the approach vector, so its normal lies in the vertical plane of the heading; (b) a petiole is cut best when it is roughly perpendicular to that plane. φ = 0 suits a vertical petiole, and a non-zero φ suits a petiole inclined toward or away from the robot along the heading. A petiole inclined **sideways** to the heading can only be matched by choosing the other elbow branch, or else it is cut obliquely; (c) leaves hanging straight down below the TCP band are out of scope. Record these as design constraints in the thesis. |
| M-4 | **IMPORTANT** | **Cut-pose selection** (in `arm_skills`, from the target's cut point p and petiole direction u from P-1). For each elbow branch b ∈ {+1, −1}, and for φ on a grid in the pitch limits (e.g. 5° steps): solve the analytic IK (M-5). Score feasible solutions by the angle between u and the blade-plane normal, the joint-limit margin, the standoff collision-freeness, and the camera's view of p. Pick the best. The goal is then `(p, φ, b)`, **not** a 6D pose. The standoff is `p − s·a`, where a is the approach (+Z of `tcp`) and s ≈ 0.12–0.15 m. |
| M-5 | **IMPORTANT** | **IK.** Analytic and closed form for this structure. Let `d_f` and `d_l` be the TCP offsets in `wrist_link` along the forward and pitch-axis directions (CAD ≈ 0.145 m and −0.059 m), and `d_z` the vertical one. (1) Given φ, the vertical offset of the TCP from the wrist axis is `−d_f sinφ + d_z cosφ`, so `q_lift = z − z_wrist0 − (that offset)`. (2) The horizontal projection of elbow→TCP is a **rigid composite link**: the L2 vector plus `d_f cosφ` along the forearm direction plus `d_l` across it. Its length L2'(φ) and fixed angular offset β(φ) follow from that. (3) Planar 2R IK with (L1, L2'(φ)) gives the shoulder and elbow angles for both branches. (4) `q_wrist_pitch = φ − φ0` (the fixed CAD offset). Implement it as a `kinematics::KinematicsBase` plugin (about 200 lines). It takes a requested `tcp` pose, extracts the position and pitch, ignores the requested heading, and reports the heading it achieved. **MoveIt fallback options:** KDL with `position_only_ik: true` (installed, used in the workspace now) solves position, but **the 4th DOF is redundant for a position goal, so pitch comes out arbitrary**; the reviewer measured a median 34.6° arbitrariness in the free angle. That is acceptable for demos only. `pick_ik` (`ros-humble-pick-ik`) works only if the requested orientation is **consistent** (heading from the analytic pre-solve plus the desired pitch). Otherwise it fails the orientation threshold and returns **no solution** (unless approximate solutions are requested). Interim alternative for demos: KDL position-only plus a MoveIt `OrientationConstraint` (tight about the pitch axis, ±π about z) or a joint constraint on `wrist_pitch_joint`; unconstrained, the reviewer saw the pitch run to its 1.57 limit. Use the analytic plugin for cutting. |
| M-6 | **IMPORTANT** | **Motions.** (1) Go to the standoff with a **joint-space goal** from the analytic IK (`MoveGroup`, OMPL RRTConnect, time-parameterized). (2) **Final approach:** a straight TCP line from the standoff to p at constant φ. The heading cannot stay constant along that line; it drifts by **≈ 3–10° over a 10 cm approach** (computed for representative targets 0.35–0.5 m from the shoulder, worst near the inner workspace). Generate the path in `arm_skills` by solving the analytic IK every 5 mm, check each state with the planning scene (with the octomap ACM exception, P-9), and execute it as a joint trajectory via `/execute_trajectory`. Do not use `/compute_cartesian_path` with 6D waypoints; it will fail or jump. Accept the drift if the blade opening covers it, or shorten the approach and choose the branch whose heading points most radially. (3) **Retreat** by reversing the same path. |
| M-7 | **IMPORTANT** | **`arm_skills` server.** One C++ node with `MoveGroupInterface` and `PlanningSceneInterface` owns all MoveIt logic: cut-pose selection, IK, planning, approach and retreat generation, ACM toggling, and named poses. SRDF states existing in the workspace are `home`, `cad_pose`, `stow`, `open`, `closed`; **propose adding `safe_left` and `safe_right`**. BT nodes stay thin action clients. On halt, the server restores the ACM and retracts. |
| M-8 | **IMPORTANT** | **Shear.** The workspace models `right_blade_joint` as master and `left_blade_joint` as a mimic (×+1, axis flipped), driven by `blade_controller` (`position_controllers/GripperActionController`, action `/blade_controller/gripper_cmd`). With `allow_stalling: true` (as configured), a stalled shear (petiole not cut) returns **SUCCEEDED**, so the cut check must read `result.stalled` and `result.reached_goal` (REVIEW B-6). On hardware, add current sensing (INA219/INA226) on the servo supply: a peak then a drop means "cut"; saturation means stalled, so open and report `CUT_STALLED`. |
| M-9 | **IMPORTANT** | **Leaf disposal.** "RetractToSafe (drops leaf in tray)" assumes the end-effector holds the cut leaf; a plain two-blade shear drops it into the canopy and spreads inoculum. Use a cut-and-hold blade (a grip pad behind one blade) or suction, or accept drop-to-floor plus manual collection. This is a mechanical decision. |
| M-10 | NICE-TO-HAVE | **MoveIt Servo** is not worth it with open-loop steppers and a coupled heading. "Re-detect at standoff, then one approach" is enough. |
| M-11 | NICE-TO-HAVE | **Execution settings.** Set `allowed_start_tolerance` to about 0.02 rad. Use `TimeOptimalTrajectoryGeneration` with conservative stepper limits. With open-loop steppers the state equals the command, so JTC path tolerances say nothing; keep the goal tolerances. |

### 2.4 Mobile base and row following

| # | Severity | Finding / recommendation |
|---|---|---|
| B-1 | **CRITICAL** | **No obstacle or person detection while driving autonomously.** Add a forward 2D LiDAR (a new `laser_link`, not yet in the URDF) or ToF sensors plus a bumper switch to the ESP32 stop line. Put `nav2_collision_monitor` (Humble) between `row_drive` and `twist_mux`, and limit speed to ≤ 0.2 m/s. |
| B-2 | **IMPORTANT** | **Row following on odometry alone drifts.** (1) A `robot_localization` `ekf_node` fuses `/odom` (vx, yaw rate) and `/imu/data` (yaw rate; heading only if the magnetometer is reliable) in `two_d_mode`. (2) **Row frame, one scheme:** the `row` origin is **station 0**. It is latched **once**, when a new row starts (`resume_station = 0`), and persisted by `row_drive` (origin in `odom`, keyed by `row_id`, saved to disk). On resume it is **never re-latched at the current pose**: if `odom` is continuous (same EKF session), the stored origin is reused; if `odom` was reset (reboot), the operator places the robot at station k and the origin is re-anchored **k·spacing behind** the current pose. Every drive goal is therefore `target_x_row_m = (k+1)·station_spacing` from station 0. (3) `row_drive` tracks y_row = 0 with pure pursuit under the Ackermann curvature limit, and stops at the **absolute** `target_x_row_m` with a trapezoidal profile and a 5 cm creep. (4) Optionally add lateral correction from the LiDAR (line fit to the row or pipe rail) or side ToF sensors. A pipe-rail aisle, if present, removes the problem mechanically. |
| B-3 | **IMPORTANT** | **Drive train and controller (student decision: two independent rear motors).** Keep `ackermann_steering_controller` as in the workspace: two rear traction joints (velocity) and two kingpin joints (position). The controller computes per-wheel speeds, which acts as an electronic differential across the two BTS7960 drives. **The CAD still shows `rear_differential-1`, two transmission shafts and one `motor_mount-1`; update it to two motor mounts with no differential** (REVIEW B-4). Humble uses a single `rear_wheel_track` for the steering angles, the steer-to-centre odometry inversion (both kingpin quantities) and the rear-wheel speed split (a rear quantity). The workspace now sets it to the **kingpin track 0.28**. That makes the commanded kingpin angles exact and gave lower odometry yaw error in the reviewer's Gazebo A/B test (+1.2% vs +3.9% at 0.44). The cost is a slightly wrong rear speed split in turns (~7% at R = 1 m), which is irrelevant on straight rows; the EKF with the IMU dominates yaw anyway. On hardware, the `SystemInterface` collapses the two kingpin commands into one servo angle through the firmware calibration table, and reports both back through the linkage model. |
| B-4 | **IMPORTANT** | **Odometry TF ownership.** The workspace's `use_ekf` launch argument decides it. With **`use_ekf:=true`**, `robot_localization` owns `odom → base_footprint` (publishing `/odometry/filtered`) and the controller runs with **`enable_odom_tf: false`**. With `use_ekf:=false`, the controller publishes it (`~/tf_odometry` remapped to `/tf`). Never run both. Use `true` for every autonomous run. |
| B-5 | **IMPORTANT** | **Command arbitration.** The controller's `~/reference_unstamped` is remapped to **`/cmd_vel`** in the workspace, so `/cmd_vel` must have exactly one publisher: **`twist_mux`**. Inputs: `/cmd_vel_joy` (priority 100) > `/cmd_vel_hmi` (90) > `/cmd_vel_auto_safe` (10). Locks: `/e_stop_lock` (255) and `/pause_auto` (20). Timeouts 0.3–0.5 s. Prefer a physical joystick with a deadman for alignment. Any joystick input during autonomy pauses the mission. |
| B-6 | **IMPORTANT** | **Holding at a station.** Use BTS7960 brake mode (both low sides on). Detect the chassis as stationary when `/odometry/filtered` speed < 5 mm/s for 300 ms. |
| B-7 | NICE-TO-HAVE | **Nav2.** Only `nav2_collision_monitor` and `nav2_lifecycle_manager` are needed. Full Nav2 adds a second BT that would compete with yours. |

### 2.5 Spraying

| # | Severity | Finding / recommendation |
|---|---|---|
| S-1 | **CRITICAL** | **The E-stop does not de-energize the valves, the pump, or the 6 V servos** (they are on the bucks, not behind the contactor). Route those rails through a second contactor pole or a safety relay, and use normally-closed valves. |
| S-2 | **IMPORTANT** | **Fluidics: four separate tanks (student decision).** **The CAD must be updated.** It shows one `Tank-1`, one `Pump-1`, five valves (`VALVE-1,2,3,4,7`) and **no nozzle** (`nozzle_link` is a placeholder). Required changes: three more product tanks, a small clean-water flush tank, the nozzle, and the hose up the arm. Then re-run the M-1 stability check with full tanks (mount them low and central). **Recommended topology (reuses the CAD pump and 5 valves):**<br>• tank *i* (i = 1..4) → NC solenoid *Vi* (CAD VALVE-1..4) → check valve → shared **suction manifold**;<br>• flush tank → NC solenoid *V5* (CAD VALVE-7) → the same manifold;<br>• manifold → the single 12 V diaphragm **pump** → pressure switch/transducer → one hose through lift, shoulder and elbow → NC valve or anti-drip check at the **nozzle**.<br>Only one tank valve is ever open; the firmware enforces this.<br>**Product change = purge:** open V5, pump the shared dead volume (manifold + pump + hose; a 4 mm ID × 1.5 m hose alone is ≈ 19 mL) ×2 to a purge cup or the ground away from the crop, then prime the new product into the same waste. The firmware tracks `product_in_line` and purges automatically when it differs (`purge_if_changed`).<br>**Sensing:** a minimum-level float switch per product tank **and** on the flush tank; optional analog level sensors and a flow meter for measured dose.<br>Alternative: one small pump per tank into a check-valved manifold. It avoids suction-side mixing but adds 3 pumps; with it, the shared line still needs the flush.<br>Route the hose against the shoulder, elbow and wrist limits. |
| S-3 | **IMPORTANT** | **Dosing in firmware.** The BT requests `SprayDose(product_id, pulse_ms, n_pulses)`; the ESP32 runs the sequence atomically (pump, pressure check, valve, close, report). Add a firmware maximum open time. |
| S-4 | **IMPORTANT** | **Interlocks in firmware.** No valve opens unless the chassis is stationary, the shear is idle and open, the arm is idle, the contactor is closed and no fault is active. The BT checks the same conditions only to explain refusals. |
| S-5 | IMPORTANT | **Per-tank availability.** Each product tank has its own `product_available[i]`. An empty tank raises WARN, which disables **only that product**; windows needing it are logged `skipped_tank_empty:i`. An empty **flush** tank disables product *changes*: only the product already in the line may be sprayed. Neither condition causes a SafeStop. Preflight shows all five levels. |
| S-6 | NICE-TO-HAVE | Log every spray (`WindowRecord`) for traceability. |

### 2.6 Hardware interface and real-time

| # | Severity | Finding / recommendation |
|---|---|---|
| H-1 | **IMPORTANT** | **`controller_manager` → micro-ROS agent → ESP32 is a double DDS hop.** Write a custom `hardware_interface::SystemInterface` that owns the serial port: COBS framing, CRC16, sequence numbers, 100 Hz. It plugs into the workspace's `sim_mode:=real` / `hardware_plugin` xacro argument with **identical joint names**. Drop micro-ROS from the control path. |
| H-2 | **IMPORTANT** | **One ESP32 does everything.** Pin step generation and the PCNT handling to one core and communication to the other, using RMT or hardware timers for steps. Alternatively use two MCUs (chassis and arm/tool) behind the same `SystemInterface`. |
| H-3 | **IMPORTANT** | **Open-loop steppers.** Missed steps are invisible and corrupt every eye-in-hand transform. Add absolute magnetic encoders (AS5600/AS5048) per joint, or use closed-loop steppers. At least wire the driver alarm outputs, and re-check against a home switch at every stow. |
| H-4 | IMPORTANT | **Watchdog.** If no valid command arrives for 200 ms: brake the wheels, freeze the arm, close the valves, open the shear, and report `CMD_TIMEOUT`. The E-stop input interrupt disables every PWM output independently of the main loop. |
| H-5 | IMPORTANT | **IMU path.** In simulation the IMU is a Gazebo plugin publishing `/imu/data`. On hardware the ESP32 IMU comes through the `SystemInterface` as `imu_sensor_broadcaster` state interfaces, with `~/imu` remapped to **`/imu/data`**, so the EKF configuration is identical. (The workspace has no IMU ros2_control interface yet.) |
| H-6 | NICE-TO-HAVE | Make the custom nodes lifecycle nodes and manage them with `nav2_lifecycle_manager`. Run `ros2_control_node` with `SCHED_FIFO`; PREEMPT_RT is not required at 100 Hz. |

### 2.7 Compute placement, DDS, simulation, logging, HMI

| # | Severity | Finding / recommendation |
|---|---|---|
| C-1 | **IMPORTANT** | **MoveIt and octomap on the Pi while depth is on the Jetson.** Preferred: run all of ROS 2 on the Jetson Orin Nano (JetPack 6 = Ubuntu 22.04 = Humble). If the split is kept, put `move_group`, `arm_skills`, the octomap and the world model on the Jetson (Option A, §3.2). |
| C-2 | **IMPORTANT** | **The Pi's OS.** Humble needs Ubuntu 22.04, and a **Raspberry Pi 5 is not officially supported on 22.04**. A Pi 4 is fine. Use the same distro on every host. |
| C-3 | IMPORTANT | **DDS.** Use CycloneDDS everywhere, with the same `ROS_DOMAIN_ID`, bound to the wired interface, and larger socket buffers. Never send raw images across hosts; the HMI goes through `rosbridge`. |
| C-4 | IMPORTANT | **Simulator.** The workspace uses **Gazebo Classic 11 + `gazebo_ros2_control`**, because `gz_ros2_control` is not installed. That is acceptable for the thesis timeline. Move to Fortress (`ros-humble-gz-ros2-control`) later if needed. |
| C-5 | NICE-TO-HAVE | rosbag2 with MCAP (`ros-humble-rosbag2-storage-mcap`) and a selective topic list. Add the BT `FileLogger2` or `SqliteLogger` alongside `Groot2Publisher`. |
| C-6 | NICE-TO-HAVE | A disease map in SQLite (`disease_logger`), with CSV/PNG row reports. |
| C-7 | NICE-TO-HAVE | HMI: `rosbridge_server` + `web_video_server` + a small web page, or Foxglove. Add a `diagnostic_aggregator`. |

---

## 3. End-to-end data-flow pipeline

### 3.1 Pipeline overview

```
Sensors ─► Perception ─► World model ─► Decision (BT) ─► arm_skills / row_drive ─► ros2_control ─► MCU ─► Actuators
   ▲                                       ▲   ▲                                                   │
   │                                       │   └── safety_supervisor ◄── hw status, diagnostics ◄─┘
   └──────────── TF / joint states ◄───────┘
Operator ─► joystick / HMI ─► twist_mux ─► /cmd_vel ─► ackermann_steering_controller
Operator ◄── HMI ◄── mission status, images, reports
```

### 3.2 Node table (Option A: Jetson + Pi; under Option B everything runs on the Jetson)

Names that are already implemented in `ros2_ws` are marked ✓. Everything else is a proposal.

| Subsystem | Node | Package | Kind | Host | Main I/O |
|---|---|---|---|---|---|
| Sensing | `realsense2_camera` (D405, `publish_tf:=false`) | `realsense2_camera` | regular, C++ | Jetson | colour, aligned depth, camera_info |
| Perception | `leaf_detector` | **custom** `agri_perception` | lifecycle, C++ (TensorRT) or Python | Jetson | images → raw `LeafTargetArray`, annotated image |
| World model | `target_world_model` | **custom** `agri_perception` | lifecycle | Jetson | `InspectWindow` action; `GetNextTarget`/`UpdateTarget`/`SelectPesticide` srv |
| Manipulation | `move_group` ✓ | `greenhouse_robot_moveit_config` | regular | Jetson | MoveGroup, ExecuteTrajectory, compute_ik, octomap |
| Manipulation | `arm_skills` | **custom** `agri_manipulation` | regular, C++ | Jetson | `MoveArm`, `HomeArm` actions |
| Control | `controller_manager` ✓ + `SystemInterface` | ✓ `greenhouse_robot_bringup` + **custom** `agri_hardware` | C++ | Pi | serial to the ESP32 |
| Control | `joint_state_broadcaster` ✓ | `joint_state_broadcaster` | controller | Pi | `/joint_states` |
| Control | `arm_controller` ✓ | `joint_trajectory_controller` | controller | Pi | `lift_joint, shoulder_joint, elbow_joint, wrist_pitch_joint` |
| Control | `blade_controller` ✓ | `position_controllers/GripperActionController` | controller | Pi | `right_blade_joint` (+ mimic) |
| Control | `ackermann_steering_controller` ✓ | `ackermann_steering_controller` | controller | Pi | `/cmd_vel` in, `/odom` out |
| Control | `imu_sensor_broadcaster` (hardware only) | `imu_sensor_broadcaster` | controller | Pi | → `/imu/data` |
| Control | `agri_io_controller` | **custom** `agri_controllers` | controller, C++ | Pi | `SprayDose` action, `HardwareStatus` |
| State | `robot_state_publisher` ✓ | `robot_state_publisher` | regular | Pi | `/tf`, `/tf_static`, `/robot_description` |
| Localization | `ekf_filter_node` (`use_ekf:=true`) | `robot_localization` | regular | Pi | `/odom` + `/imu/data` → `/odometry/filtered`, TF `odom→base_footprint` |
| Mobility | `row_drive` | **custom** `agri_navigation` | lifecycle, C++ | Pi | `DriveSegment` action; `/cmd_vel_auto`; publishes the `row` frame |
| Mobility | `collision_monitor` | `nav2_collision_monitor` | lifecycle | Pi | `/cmd_vel_auto` + `/scan` → `/cmd_vel_auto_safe` |
| Mobility | LiDAR driver | vendor | regular | Pi | `/scan` (`laser_link`) |
| Mobility | `twist_mux` | `twist_mux` | regular | Pi | → `/cmd_vel` |
| Operator | `joy_node`, `teleop_twist_joy_node` | `joy`, `teleop_twist_joy` | regular | Pi | `/cmd_vel_joy` |
| Operator | `rosbridge_websocket`, `web_video_server`, `hmi_backend` | existing + **custom** `agri_hmi` (Python) | regular | Pi | web UI; `/cmd_vel_hmi`; mission services |
| Safety | `safety_supervisor` | **custom** `agri_safety` | lifecycle, C++ | Pi | `/safety/state`, `/e_stop_lock` |
| Decision | `bt_orchestrator` | **custom** `agri_bt` (BT.CPP v4 + `behaviortree_ros2`) | regular, C++ | Pi | clients for all of the above; Groot2 on port 1667 |
| Logging | `disease_logger`, rosbag2 (MCAP) | **custom** `agri_logging` + `rosbag2` | regular | Pi | SQLite, bags |

### 3.3 Interfaces

**Camera input.** The perception nodes subscribe to remappable names (`~/color`, `~/depth`, `~/camera_info`), and the launch remaps them per `sim_mode`:

| Logical input | Simulation (workspace ✓) | Real D405 (`realsense2_camera` defaults) |
|---|---|---|
| colour | `/camera/image_raw` | `/camera/camera/color/image_raw` |
| depth (aligned to colour) | `/camera/depth/image_raw` | `/camera/camera/aligned_depth_to_color/image_raw` |
| camera_info | `/camera/camera_info` | `/camera/camera/color/camera_info` |
| point cloud (optional) | `/camera/points` | `/camera/camera/depth/color/points` (`pointcloud.enable:=true`) |

**Perception and world model**

| Name | Type | Notes |
|---|---|---|
| `/perception/raw_targets` | `agri_interfaces/msg/LeafTargetArray` | frame `camera_color_optical_frame`, image stamp |
| `/perception/detections_2d` | `vision_msgs/msg/Detection2DArray` | debug, standard tooling |
| `/perception/annotated/compressed` | `sensor_msgs/msg/CompressedImage` | 2–5 Hz to the HMI |
| `/perception/inspect_window` | action `agri_interfaces/action/InspectWindow` | |
| `/world/get_next_target`, `/world/update_target`, `/world/select_pesticide` | srv `agri_interfaces/srv/*` | |
| `/world/targets` | `agri_interfaces/msg/LeafTargetArray` | frame `odom` |
| `/world/target_events`, `/world/markers` | `TargetEvent`, `visualization_msgs/msg/MarkerArray` | |

**Manipulation**

| Name | Type | Notes |
|---|---|---|
| `/arm_skills/move_arm`, `/arm_skills/home` | `agri_interfaces/action/MoveArm`, `HomeArm` | BT → arm_skills |
| `/move_action`, `/execute_trajectory` | `moveit_msgs/action/MoveGroup`, `ExecuteTrajectory` | arm_skills → move_group |
| `/compute_ik`, `/check_state_validity` | `moveit_msgs/srv/GetPositionIK`, `GetStateValidity` | |
| `/apply_planning_scene`, `/clear_octomap` | `moveit_msgs/srv/ApplyPlanningScene`, `std_srvs/srv/Empty` | ACM toggling, clearing |
| `/arm_controller/follow_joint_trajectory` ✓ | `control_msgs/action/FollowJointTrajectory` | joints `lift_joint, shoulder_joint, elbow_joint, wrist_pitch_joint` |
| `/blade_controller/gripper_cmd` ✓ | `control_msgs/action/GripperCommand` | check `stalled` / `reached_goal` |
| `/joint_states` ✓ | `sensor_msgs/msg/JointState` | |

MoveIt: group `arm` = chain `base_link → tcp` ✓; group `end_effector` = blades ✓; end effector `shear` ✓. **No virtual joint; the planning frame is `base_footprint`** ✓ (REVIEW A-8). The octomap lives in the planning frame and is cleared at each station, which is valid because the base is held still while the arm works.

**Mobility**

| Name | Type | Notes |
|---|---|---|
| `/row_drive/drive_segment` | action `agri_interfaces/action/DriveSegment` | absolute goal in the `row` frame |
| `/cmd_vel_auto` → `/cmd_vel_auto_safe` | `geometry_msgs/msg/Twist` | through the collision monitor |
| `/cmd_vel_joy`, `/cmd_vel_hmi` | `geometry_msgs/msg/Twist` | twist_mux inputs |
| `/e_stop_lock`, `/pause_auto` | `std_msgs/msg/Bool` | twist_mux locks |
| `/cmd_vel` ✓ | `geometry_msgs/msg/Twist` | twist_mux output = controller `~/reference_unstamped` (remapped) |
| `/odom` ✓ | `nav_msgs/msg/Odometry` | controller odometry (remapped) |
| `/imu/data` ✓ (sim) | `sensor_msgs/msg/Imu` | same name on hardware via remap |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF (`use_ekf:=true`) |
| `/scan` | `sensor_msgs/msg/LaserScan` | new LiDAR |

**Tool, safety, mission**

| Name | Type | Notes |
|---|---|---|
| `/agri_io_controller/spray_dose` | action `agri_interfaces/action/SprayDose` | |
| `/agri_io_controller/hw_status` | `agri_interfaces/msg/HardwareStatus` | |
| `/safety/state` | `agri_interfaces/msg/SafetyState` | transient-local QoS, 10 Hz |
| `/mission/status`, `/mission/window_records` | `MissionStatus`, `WindowRecord` | |
| `/mission/start_row` | srv `agri_interfaces/srv/StartRow` | operator ack + preflight result |
| `/mission/abort`, `/mission/reset_faults`, `/mission/pause` | `std_srvs/srv/Trigger`, `Trigger`, `SetBool` | |
| `/diagnostics`, `/diagnostics_agg` | `diagnostic_msgs/msg/DiagnosticArray` | |

### 3.4 Frames and TF tree (workspace names)

```mermaid
graph TD
  odom["odom (EKF if use_ekf:=true, else controller)"] --> base_footprint
  odom --> row["row (origin = station 0, latched once per row, persisted by row_drive)"]
  base_footprint --> base_link
  base_link --> rear_left_wheel_link
  base_link --> rear_right_wheel_link
  base_link --> front_left_steering_link --> front_left_wheel_link
  base_link --> front_right_steering_link --> front_right_wheel_link
  base_link --> imu_link
  base_link --> laser_link["laser_link (proposed, not in URDF yet)"]
  base_link --> lift_link["lift_link (lift_joint)"]
  lift_link --> arm_link1["arm_link1 (shoulder_joint)"]
  arm_link1 --> arm_link2["arm_link2 (elbow_joint)"]
  arm_link2 --> wrist_link["wrist_link (wrist_pitch_joint)"]
  wrist_link --> right_blade_link
  wrist_link --> left_blade_link
  wrist_link --> tool0["tool0 (on wrist axis)"]
  wrist_link --> tcp["tcp (+Z = approach)"]
  wrist_link --> nozzle_link["nozzle_link (placeholder)"]
  wrist_link --> camera_link
  camera_link --> camera_color_frame --> camera_color_optical_frame
  camera_link --> camera_depth_frame --> camera_depth_optical_frame
```

Rules:

- **`odom → base_footprint`** has exactly one publisher, chosen by `use_ekf`.
- Everything below `base_footprint` comes from `robot_state_publisher`. The D405 driver runs with `publish_tf:=false`.
- Targets are produced in `camera_color_optical_frame`, stored in `odom`, and reported in `row`.
- No `map` frame is needed for straight rows.

### 3.5 Node architecture diagram

```mermaid
flowchart LR
  subgraph OPER["Operator"]
    JOY["joy_node + teleop_twist_joy"]
    WEB["Browser HMI"]
  end

  subgraph JET["Jetson Orin Nano"]
    RS["realsense2_camera (D405, publish_tf false)"]
    DET["leaf_detector (lifecycle, TensorRT)"]
    WM["target_world_model (lifecycle)"]
    MG["move_group (OMPL, analytic lift-yaw-yaw-pitch IK, octomap)"]
    SK["arm_skills"]
  end

  subgraph PI["Raspberry Pi (or same Jetson, Option B)"]
    BT["bt_orchestrator (BT.CPP v4 + BT.ROS2, Groot2)"]
    SAFE["safety_supervisor (lifecycle)"]
    HMI["rosbridge + web_video_server + hmi_backend"]
    LOG["disease_logger + rosbag2 (MCAP)"]
    RD["row_drive (lifecycle)"]
    CMON["collision_monitor"]
    LID["lidar driver"]
    MUX["twist_mux"]
    EKF["ekf_filter_node (use_ekf true)"]
    RSP["robot_state_publisher"]
    subgraph CM["controller_manager + SystemInterface"]
      JSB["joint_state_broadcaster"]
      JTC["arm_controller"]
      BLC["blade_controller"]
      ACK["ackermann_steering_controller"]
      IMUB["imu_sensor_broadcaster"]
      IOC["agri_io_controller"]
    end
  end

  subgraph MCU["ESP32 firmware (watchdog, interlocks)"]
    FW["step gen, PWM, encoders, servos, valves, pump, E-stop sense"]
  end

  RS -->|"color + aligned depth"| DET
  RS -->|"depth"| MG
  DET -->|"/perception/raw_targets"| WM
  DET -->|"/perception/annotated/compressed"| HMI
  BT -.->|"action InspectWindow"| WM
  BT -.->|"srv GetNextTarget / UpdateTarget / SelectPesticide"| WM
  WM -->|"/world/target_events"| LOG
  BT -.->|"action MoveArm / HomeArm"| SK
  SK -.->|"MoveGroup, ExecuteTrajectory, compute_ik"| MG
  MG -.->|"FollowJointTrajectory"| JTC
  SK -.->|"/blade_controller/gripper_cmd"| BLC
  BT -.->|"action DriveSegment"| RD
  BT -.->|"action SprayDose"| IOC
  RD -->|"/cmd_vel_auto"| CMON
  LID -->|"/scan"| CMON
  CMON -->|"/cmd_vel_auto_safe"| MUX
  JOY -->|"/cmd_vel_joy"| MUX
  HMI -->|"/cmd_vel_hmi"| MUX
  SAFE -->|"/e_stop_lock"| MUX
  MUX -->|"/cmd_vel"| ACK
  ACK -->|"/odom"| EKF
  IMUB -->|"/imu/data"| EKF
  EKF -->|"/odometry/filtered + TF odom to base_footprint"| RD
  JSB -->|"/joint_states"| RSP
  JSB -->|"/joint_states"| MG
  RSP -->|"/tf"| WM
  IOC -->|"hw_status"| SAFE
  SAFE -->|"/safety/state"| BT
  BT -->|"/mission/status, window_records"| HMI
  BT -->|"window_records"| LOG
  WEB <-->|"websocket"| HMI
  HMI -.->|"srv StartRow / abort / reset / pause"| BT
  CM <-->|"USB serial, COBS+CRC, 100 Hz"| FW
```

### 3.6 One vantage window: sequence

```mermaid
sequenceDiagram
  participant BT as bt_orchestrator
  participant WM as target_world_model
  participant DET as leaf_detector
  participant SK as arm_skills
  participant MG as move_group
  participant IO as agri_io_controller
  BT->>WM: InspectWindow(side, station, level, K)
  WM->>DET: activate
  DET-->>WM: raw_targets x K (camera frame, image stamp)
  WM->>DET: deactivate
  WM-->>BT: window_id, confirmed targets (odom)
  loop until no target or window budget
    BT->>WM: GetNextTarget(window_id)
    WM-->>BT: target (id, cut point, petiole direction)
    BT->>SK: MoveArm(STANDOFF, target)
    SK->>SK: choose pitch and elbow branch, analytic IK
    SK->>MG: MoveGroup (joint goal)
    BT->>WM: InspectWindow(roi=target) for refine
    BT->>SK: MoveArm(APPROACH, allow_foliage_contact)
    SK->>MG: ExecuteTrajectory (IK every 5 mm, constant pitch)
    BT->>SK: close shear (check stalled), then MoveArm(RETREAT)
    BT->>WM: UpdateTarget(CUT_SUCCEEDED or CUT_FAILED)
  end
  BT->>WM: SelectPesticide(window_id)
  BT->>IO: SprayDose(product_id, pulse_ms, n)
  BT->>BT: LogWindowResult -> /mission/window_records
```

---

## 4. Revised behavior tree (BehaviorTree.CPP v4 XML)

### 4.1 Design rules

- Only STOP-level safety is reactive at the root. DEGRADED is checked before each station and each target.
- There are three exits: row complete (only through the latched `row_end` flag), soft abort, and SafeStop.
- Every failure inside the canopy goes through `EnsureArmSafe`, and that node's own failure escalates.
- Each window is a snapshot (`window_id`); attempt counts live in the world model.
- Drive goals are absolute in the `row` frame, so retries are idempotent.
- `needs_homing` and `row_end` are initialised before first use.

### 4.2 XML

```xml
<root BTCPP_format="4" main_tree_to_execute="Brain">

  <!-- ===================== ROOT ===================== -->
  <BehaviorTree ID="Brain">
    <Sequence>
      <Script code="needs_homing := true; row_end := false; station_index := 0"/>   <!-- initialised once at tree start -->
      <KeepRunningUntilFailure>
        <ForceSuccess>                                       <!-- the brain never stops ticking -->
          <Fallback name="TopLevel">
            <ReactiveSequence name="GuardedMission">
              <IsSafetyNotStop safety_state="{safety}" reason="{fault_reason}"/>
              <SubTree ID="Mission" _autoremap="true"/>
            </ReactiveSequence>
            <Sequence name="SoftAbortIfSafe">                <!-- mission failed, no STOP-level fault -->
              <IsSafetyNotStop safety_state="{safety}" reason="{fault_reason}"/>
              <SubTree ID="AbortRow" _autoremap="true"/>
            </Sequence>
            <SubTree ID="SafeStop" _autoremap="true"/>
          </Fallback>
        </ForceSuccess>
      </KeepRunningUntilFailure>
    </Sequence>
  </BehaviorTree>

  <!-- ===================== MISSION ===================== -->
  <BehaviorTree ID="Mission">
    <Sequence>
      <WaitForOperatorAck row_id="{row_id}" station_index="{station_index}" resume="{resume}"/>  <!-- ALWAYS writes station_index (0 = new row) -->
      <Script code="row_end := false"/>
      <LoadMissionParams n_levels="{n_levels}" n_stations="{n_stations}" station_spacing="{station_spacing}"
                         window_budget_ms="{window_budget_ms}" cut_timeout_ms="{cut_timeout_ms}"/>  <!-- n_levels from YAML + URDF lift limit -->
      <HomeArmIfNeeded needs_homing="{needs_homing}"/>      <!-- /arm_skills/home; writes needs_homing=false on success -->
      <LatchRowFrame row_id="{row_id}" resume="{resume}" station_index="{station_index}"/>  <!-- new row: latch origin = station 0; resume: reuse persisted origin (or re-anchor k*spacing behind) -->
      <Fallback name="RowLoopOrRowEnd">
        <KeepRunningUntilFailure>
          <Sequence name="StationLoop">
            <IsSafetyBelow level="DEGRADED" safety_state="{safety}"/>
            <IsNoOperatorOverride/>
            <SubTree ID="Station" _autoremap="true"/>        <!-- includes StowArm -->
            <Fallback name="ContinueOrFinish">
              <Inverter>
                <RowEndReached station_index="{station_index}" n_stations="{n_stations}"/>
              </Inverter>
              <Sequence>                                     <!-- reached only if this station SUCCEEDED and it is the last one -->
                <Script code="row_end := true"/>
                <AlwaysFailure/>                             <!-- ends the loop -->
              </Sequence>
            </Fallback>
            <IsArmStowed/>
            <Script code="next_x := (station_index + 1) * station_spacing"/>
            <RetryUntilSuccessful num_attempts="2">          <!-- safe: absolute goal, retry drives only the remainder -->
              <DriveSegment target_x_row_m="{next_x}" max_speed_mps="0.15" timeout_s="30"/>  <!-- measured from station 0 -->
            </RetryUntilSuccessful>
            <Script code="station_index += 1"/>
          </Sequence>
        </KeepRunningUntilFailure>
        <ScriptCondition code="row_end == true"/>            <!-- SUCCESS only via the latched flag -->
      </Fallback>
      <HandBackToOperator summary="row_complete"/>
    </Sequence>
  </BehaviorTree>

  <!-- ===================== STATION ===================== -->
  <BehaviorTree ID="Station">
    <Sequence>
      <HoldChassis/>                                         <!-- /pause_auto, brake, |v| < 5 mm/s for 300 ms -->
      <ClearOctomap/>
      <ReactiveSequence name="ArmWorkWhileHeld">
        <IsChassisHeld/>
        <Sequence>
          <Fallback>
            <SubTree ID="ProcessRow" side="LEFT" _autoremap="true"/>
            <Sequence><EnsureArmSafe/><LogSideFailed side="LEFT"/></Sequence>
          </Fallback>
          <Fallback>
            <SubTree ID="ProcessRow" side="RIGHT" _autoremap="true"/>
            <Sequence><EnsureArmSafe/><LogSideFailed side="RIGHT"/></Sequence>
          </Fallback>
          <StowArm/>                                         <!-- MoveArm NAMED 'stow' -->
        </Sequence>
      </ReactiveSequence>
    </Sequence>
  </BehaviorTree>

  <!-- ===================== ONE SIDE ===================== -->
  <BehaviorTree ID="ProcessRow">
    <Sequence>
      <OrientArmToRow side="{side}"/>                        <!-- MoveArm NAMED 'safe_left' / 'safe_right' (to add to SRDF) -->
      <Script code="level_index := 0"/>
      <Repeat num_cycles="{n_levels}">
        <Sequence name="ProcessLevel">
          <MoveToLevel level_index="{level_index}"/>         <!-- lift_joint = z_start + level_index * z_step -->
          <SettlePose settle_ms="300"/>
          <Fallback>                                         <!-- a failed window never aborts the side -->
            <SubTree ID="Vantage" _autoremap="true"/>
            <Sequence><EnsureArmSafe/><LogWindowFailed level_index="{level_index}"/></Sequence>
          </Fallback>
          <Script code="level_index += 1"/>
        </Sequence>
      </Repeat>
    </Sequence>
  </BehaviorTree>

  <!-- ===================== ONE WINDOW ===================== -->
  <BehaviorTree ID="Vantage">
    <Sequence>
      <RetryUntilSuccessful num_attempts="2">
        <InspectWindow side="{side}" station_index="{station_index}" level_index="{level_index}"
                       k_frames="5" min_hits="3" window_id="{window_id}" n_confirmed="{n_confirmed}"/>
      </RetryUntilSuccessful>

      <!-- P1: cut, bounded by attempts (world model) and a window budget -->
      <ForceSuccess>
        <Timeout msec="{window_budget_ms}">
          <KeepRunningUntilFailure>
            <Sequence name="TrimLoopBody">
              <IsSafetyBelow level="DEGRADED" safety_state="{safety}"/>
              <GetNextTarget window_id="{window_id}" target="{target}"/>   <!-- FAILURE when none actionable -->
              <Fallback name="CutElseRecover">
                <Sequence>
                  <Timeout msec="{cut_timeout_ms}">
                    <SubTree ID="CutLeaf" _autoremap="true"/>
                  </Timeout>
                  <UpdateTarget target="{target}" event="CUT_SUCCEEDED"/>
                </Sequence>
                <Sequence>
                  <EnsureArmSafe/>                           <!-- open shear, retreat, safe pose; failure escalates -->
                  <UpdateTarget target="{target}" event="CUT_FAILED" reason="{last_error}"/>
                </Sequence>
              </Fallback>
              <InspectWindow side="{side}" station_index="{station_index}" level_index="{level_index}"
                             k_frames="3" min_hits="2" window_id="{window_id}" n_confirmed="{n_confirmed}"/>
            </Sequence>
          </KeepRunningUntilFailure>
        </Timeout>
      </ForceSuccess>
      <EnsureArmSafe/>

      <!-- P2: protective spray -->
      <ForceSuccess>
        <Sequence name="TargetedSpray">
          <WindowHasInfection window_id="{window_id}"/>
          <SelectPesticide window_id="{window_id}" product_id="{product_id}" pulse_ms="{pulse_ms}" n_pulses="{n_pulses}"/>
          <IsProductAvailable product_id="{product_id}" safety_state="{safety}"/>  <!-- per-tank level; flush needed if product changes -->
          <IsSprayPermitted/>
          <AimSprayer window_id="{window_id}"/>              <!-- MoveArm AIM: pitch the camera away from the plume -->
          <SprayDose product_id="{product_id}" pulse_ms="{pulse_ms}" n_pulses="{n_pulses}" dose_ml_est="{dose_ml}"/>
        </Sequence>
      </ForceSuccess>
      <LogWindowResult window_id="{window_id}"/>
    </Sequence>
  </BehaviorTree>

  <!-- ===================== ONE CUT ===================== -->
  <BehaviorTree ID="CutLeaf">
    <Sequence>
      <MoveToStandoff target="{target}" standoff_m="0.13" pitch_rad="nan" elbow_branch="0"
                      pitch_rad_used="{cut_pitch}" elbow_branch_used="{elbow_branch}" error="{last_error}"/>  <!-- selects and WRITES pitch/branch -->
      <RefineTarget target="{target}" error="{last_error}"/>                       <!-- ROI InspectWindow -->
      <OpenShear/>
      <ApproachCut target="{target}" pitch_rad="{cut_pitch}" elbow_branch="{elbow_branch}" error="{last_error}"/>  <!-- reads what MoveToStandoff wrote -->
      <CloseShear error="{last_error}"/>                     <!-- FAILURE if result.stalled or not reached_goal -->
      <RetreatCut distance_m="0.13"/>
      <DisposeLeaf/>                                         <!-- only with a cut-and-hold end-effector -->
    </Sequence>
  </BehaviorTree>

  <!-- ===================== SOFT ABORT (motors stay powered) ===================== -->
  <BehaviorTree ID="AbortRow">
    <Sequence>
      <ForceSuccess><CloseAllValves/></ForceSuccess>
      <ForceSuccess><HoldChassis/></ForceSuccess>
      <ForceSuccess><EnsureArmSafe/></ForceSuccess>
      <ForceSuccess><StowArm/></ForceSuccess>
      <ForceSuccess><NotifyFault reason="{fault_reason}" severity="ABORT"/></ForceSuccess>
      <HandBackToOperator summary="aborted"/>
    </Sequence>
  </BehaviorTree>

  <!-- ===================== SAFE STOP (no motor power assumed) ===================== -->
  <BehaviorTree ID="SafeStop">
    <Sequence>
      <Script code="needs_homing := true"/>
      <ForceSuccess><CloseAllValves/></ForceSuccess>
      <ForceSuccess><HaltArmTrajectory/></ForceSuccess>
      <ForceSuccess><HoldChassis/></ForceSuccess>
      <ForceSuccess><NotifyFault reason="{fault_reason}" severity="STOP"/></ForceSuccess>
      <WaitForOperatorReset/>
    </Sequence>
  </BehaviorTree>
</root>
```

Notes:

- **v4 constructs used:** `Script`, `ScriptCondition`, `AlwaysFailure`, `KeepRunningUntilFailure`, `RetryUntilSuccessful num_attempts`, `Repeat num_cycles`, `Timeout msec`, `ReactiveSequence`, and `SubTree` with `_autoremap` plus literal ports. All of these are standard BT.CPP 4.x.
- **Blackboard keys initialised before use:** `needs_homing`, `row_end` and `station_index` in Brain; `level_index` in ProcessRow; `cut_pitch` and `elbow_branch` are written by `MoveToStandoff` before `ApproachCut` reads them. `WaitForOperatorAck` **always** writes `station_index` (0 for a new row), so a second row never inherits the previous index.
- **Resume:** `next_x = (station_index + 1)·station_spacing` is always measured from the station-0 origin, which is never re-latched on resume (§2.4 B-2). After resuming at station k, the first drive goes to station k+1 with no overshoot.
- **Behaviour at the last station.** If `Station` fails there, the loop fails before `row_end` is set, so the result is `AbortRow`, not "row complete". `row_end` is set only after a successful `Station`, which includes `StowArm`.
- **Safety conditions.** `IsSafetyNotStop` and `IsSafetyBelow` read `/safety/state`, and return FAILURE when the message is older than 0.5 s.
- **Halting.** ROS-facing nodes derive from `behaviortree_ros2` `RosActionNode`/`RosServiceNode`, so `halt()` cancels the goal.

### 4.3 BT node → ROS interface map

| BT node | Kind | ROS interface |
|---|---|---|
| WaitForOperatorAck | StatefulAction | state of `/mission/start_row` (served by the BT process) |
| LoadMissionParams | SyncAction | `bt_orchestrator` parameters (mission YAML) plus the `lift_joint` limit from `/robot_description` |
| HomeArmIfNeeded | RosActionNode | `/arm_skills/home`; `needs_homing` is an **InOut** port |
| LatchRowFrame | RosServiceNode | `/row_drive/latch_row` (`agri_interfaces/srv/LatchRow`) |
| DriveSegment | RosActionNode | `/row_drive/drive_segment` (`target_x_row_m` from station 0) |
| RowEndReached | Condition | `station_index + 1 >= n_stations` |
| HoldChassis, IsChassisHeld | StatefulAction / Condition | `/pause_auto`, `/odometry/filtered` |
| IsArmStowed | Condition | `/joint_states` vs SRDF `stow` |
| ClearOctomap | RosServiceNode | `/clear_octomap` |
| OrientArmToRow, MoveToLevel, StowArm, MoveToStandoff, ApproachCut, RetreatCut, EnsureArmSafe, AimSprayer, SettlePose | RosActionNode | `/arm_skills/move_arm` (mode field) |
| InspectWindow, RefineTarget | RosActionNode | `/perception/inspect_window` |
| GetNextTarget, UpdateTarget, SelectPesticide, WindowHasInfection | RosServiceNode | `/world/*` |
| OpenShear, CloseShear, DisposeLeaf | RosActionNode | `/blade_controller/gripper_cmd` |
| IsProductAvailable | Condition | `/safety/state` `product_available[product_id-1]`, plus `flush_available` if `product_id` ≠ `product_in_line` |
| IsSprayPermitted | Condition | `/agri_io_controller/hw_status` |
| SprayDose, CloseAllValves | RosActionNode | `/agri_io_controller/spray_dose` (`product_id = 0` closes all) |
| HaltArmTrajectory | cancel | `/arm_skills/move_arm`, `/arm_controller/follow_joint_trajectory` |
| IsSafetyNotStop, IsSafetyBelow | RosTopicSubNode | `/safety/state` |
| NotifyFault, HandBackToOperator, Log* | SyncAction | `/mission/status`, `/mission/window_records` |
| WaitForOperatorReset | StatefulAction | `/mission/reset_faults` + `/safety/state == OK` |

**Port declarations of the custom nodes** (port names = action/service field names):

| Node | Input ports | Output / InOut ports |
|---|---|---|
| WaitForOperatorAck | — | out `row_id`, out `station_index` (always written; 0 = new row), out `resume` (bool) |
| HomeArmIfNeeded | — | **InOut** `needs_homing` (reads; writes `false` on success) |
| LatchRowFrame | `row_id`, `resume`, `station_index` | — |
| DriveSegment | `target_x_row_m`, `max_speed_mps`, `timeout_s` | out `x_row_reached_m`, out `error_code` |
| InspectWindow | `side` (string `LEFT`/`RIGHT`, converted to `uint8` in the node), `station_index`, `level_index`, `k_frames`, `min_hits`, `roi_target_id` | out `window_id`, out `n_confirmed` |
| GetNextTarget | `window_id` | out `target` |
| MoveToStandoff | `target`, `standoff_m`, `pitch_rad` (NaN = choose), `elbow_branch` (0 = choose) | out `pitch_rad_used`, out `elbow_branch_used`, out `error` |
| ApproachCut | `target`, `pitch_rad`, `elbow_branch` | out `error` |
| SelectPesticide | `window_id` | out `product_id`, out `pulse_ms`, out `n_pulses` |
| IsProductAvailable | `product_id`, `safety_state` | — |
| SprayDose | `product_id`, `pulse_ms`, `n_pulses` | out `dose_ml_est` |

---

## 5. Custom interfaces package: `agri_interfaces`

Dependencies: `std_msgs`, `geometry_msgs`, `vision_msgs`, `builtin_interfaces`, `rosidl_default_generators`.

### 5.1 Messages

`msg/LeafTarget.msg`

```
# Raw: frame = camera_color_optical_frame, stamp = image stamp.
# Tracked: frame = odom, stamp = last observation.
uint8 STATE_DETECTED=0
uint8 STATE_CONFIRMED=1
uint8 STATE_CUT_DONE=2
uint8 STATE_CUT_VERIFIED=3
uint8 STATE_BLACKLISTED=4
uint8 SIDE_LEFT=0
uint8 SIDE_RIGHT=1

std_msgs/Header header
string id                          # world-model track id; empty for raw detections
string disease_class
float32 score
vision_msgs/BoundingBox2D bbox     # raw only
geometry_msgs/Point leaf_centroid  # masked median-depth centroid
bool cut_point_valid
geometry_msgs/Point cut_point      # petiole cut point
geometry_msgs/Vector3 petiole_dir  # unit vector leaf base -> stem (zero if unknown); drives pitch/branch choice
float32 depth_valid_ratio
uint8 side
uint32 station_index
uint32 level_index
uint8 state
uint8 cut_attempts
uint16 n_observations
string blacklist_reason
```

(The cut **pose** is computed by `arm_skills`, because only (position, pitch, elbow branch) is controllable. The resulting `tcp` pose has +Z = approach.)

`msg/LeafTargetArray.msg`

```
std_msgs/Header header
string window_id
agri_interfaces/LeafTarget[] targets
```

`msg/TargetEvent.msg`

```
uint8 EV_CONFIRMED=0
uint8 EV_CUT_SUCCEEDED=1
uint8 EV_CUT_FAILED=2
uint8 EV_CUT_VERIFIED=3
uint8 EV_BLACKLISTED=4
std_msgs/Header header
string row_id
string window_id
agri_interfaces/LeafTarget target
uint8 event
string reason
```

`msg/WindowRecord.msg`

```
std_msgs/Header header
string row_id
string window_id
uint32 station_index
uint8 side
uint32 level_index
float32 lift_position_m
float32 wrist_pitch_rad
geometry_msgs/Pose camera_pose_row
uint16 n_confirmed
string[] disease_classes
uint16 cuts_succeeded
uint16 cuts_failed
uint8 product_id                   # 0 = none
uint16 n_pulses
uint32 pulse_ms
float32 dose_ml
string result                      # "clear", "treated", "skipped_tank_empty", "error:<...>"
```

`msg/HardwareStatus.msg`

```
std_msgs/Header header
bool estop_pressed
bool contactor_closed
bool mcu_link_ok
uint32 mcu_uptime_ms
uint16 cmd_timeout_trips
bool[4] joint_homed                # lift, shoulder, elbow, wrist_pitch
uint16 limit_switch_mask
bool[3] stepper_alarm
float32 battery_voltage
float32 shear_current_a
bool pump_on
uint8 active_valve                 # 0 none, 1..4 product tank valve (CAD VALVE-1..4), 5 flush (CAD VALVE-7)
uint8 product_in_line              # product currently filling the shared line (0 = water/flushed)
float32 line_pressure_kpa
bool[4] tank_above_min             # per product tank, index = product_id - 1
float32[4] tank_level_l            # NaN if no analog sensor on that tank
bool flush_tank_above_min
uint32 fault_code
```

`msg/SafetyState.msg`

```
uint8 OK=0
uint8 WARN=1
uint8 DEGRADED=2
uint8 STOP=3
std_msgs/Header header
uint8 level
bool estop_pressed
bool contactor_closed
bool mcu_link_ok
bool perception_ok                 # evaluated only while a window is active
bool clock_sync_ok
float32 battery_voltage
float32 battery_soc
bool[4] product_available          # per tank, index = product_id - 1
bool flush_available               # product changes allowed only if true
string[] reasons
```

`msg/MissionStatus.msg`

```
uint8 IDLE=0
uint8 WAIT_ACK=1
uint8 RUNNING=2
uint8 PAUSED=3
uint8 ABORTING=4
uint8 SAFE_STOP=5
std_msgs/Header header
uint8 mode
string row_id
uint32 station_index
uint8 side
uint32 level_index
string active_bt_node
uint16 targets_confirmed
uint16 cuts_succeeded
uint16 cuts_failed
uint16 sprays
string message
```

### 5.2 Services

`srv/StartRow.srv`

```
string row_id
uint32 resume_station
uint32 n_stations                  # 0 = row_length / station_spacing from YAML
---
bool accepted
string[] failed_checks
```

`srv/LatchRow.srv`

```
string row_id
bool resume                        # false: latch origin = current pose (station 0)
uint32 station_index               # resume only: if odom was reset, re-anchor origin station_index*spacing behind current pose
---
bool ok
bool reanchored                    # true if odom discontinuity forced a re-anchor
geometry_msgs/Pose origin_in_odom
string message
```

`srv/GetNextTarget.srv`

```
string window_id
---
bool found
agri_interfaces/LeafTarget target
```

`srv/UpdateTarget.srv`

```
uint8 CUT_SUCCEEDED=1
uint8 CUT_FAILED=2
uint8 CUT_VERIFIED=3
uint8 BLACKLIST=4
string target_id
uint8 event
string reason
---
bool ok
uint8 new_state
uint8 cut_attempts
```

`srv/SelectPesticide.srv`

```
string window_id
---
bool spray_required
bool available
uint8 product_id
uint32 pulse_ms
uint16 n_pulses
string reason
```

### 5.3 Actions

`action/InspectWindow.action`

```
uint8 side
uint32 station_index
uint32 level_index
uint16 k_frames
uint16 min_hits
float32 max_duration_s
string roi_target_id
---
uint8 ERR_NONE=0
uint8 ERR_NO_FRAMES=1
uint8 ERR_TF=2
uint8 ERR_TIMEOUT=3
uint8 error_code
string window_id
uint16 n_confirmed
uint16 n_new
agri_interfaces/LeafTarget[] targets
---
uint16 frames_processed
uint16 detections_so_far
```

`action/DriveSegment.action`

```
float32 target_x_row_m             # ABSOLUTE along-row coordinate in the 'row' frame (idempotent on retry)
float32 max_speed_mps
float32 timeout_s
---
uint8 ERR_NONE=0
uint8 ERR_TIMEOUT=1
uint8 ERR_BLOCKED=2
uint8 ERR_SLIP=3
uint8 ERR_LATERAL=4
uint8 error_code
float32 x_row_reached_m
float32 lateral_error_m
float32 heading_error_rad
---
float32 distance_remaining_m
float32 speed_mps
bool blocked
```

`action/MoveArm.action`

```
uint8 MODE_NAMED=0                 # SRDF state: home, stow, safe_left, safe_right, ...
uint8 MODE_JOINT=1                 # [lift_joint, shoulder_joint, elbow_joint, wrist_pitch_joint]
uint8 MODE_LEVEL=2                 # lift only
uint8 MODE_STANDOFF=3              # choose pitch + elbow branch for target, analytic IK, joint-space plan
uint8 MODE_APPROACH=4              # straight TCP line at constant pitch, IK every 5 mm
uint8 MODE_RETREAT=5
uint8 MODE_ENSURE_SAFE=6
uint8 MODE_AIM_SPRAYER=7
uint8 mode
string named_target
float64[] joint_positions
uint32 level_index
agri_interfaces/LeafTarget target
float32 pitch_rad                  # NaN = let arm_skills choose
int8 elbow_branch                  # -1, +1, 0 = choose
float32 standoff_m
float32 distance_m
float32 velocity_scale
bool allow_foliage_contact
---
uint8 ERR_NONE=0
uint8 ERR_IK=1
uint8 ERR_PLAN=2
uint8 ERR_PATH_INCOMPLETE=3
uint8 ERR_EXECUTION=4
uint8 ERR_CANCELLED=5
uint8 error_code
float32 pitch_rad_used
int8 elbow_branch_used
float32 heading_drift_rad          # max heading change along an approach
string message
---
string phase
```

`action/SprayDose.action`

```
uint8 product_id                   # 0 = close all
uint32 pulse_ms
uint16 n_pulses
bool purge_if_changed              # default true: purge with the flush tank if product_id != product_in_line
---
uint8 ERR_NONE=0
uint8 ERR_INTERLOCK=1
uint8 ERR_TANK_EMPTY=2             # that product's tank below minimum
uint8 ERR_FLUSH_EMPTY=5            # change needed but flush tank empty
uint8 ERR_NO_PRESSURE=3
uint8 ERR_TIMEOUT=4
uint8 error_code
float32 dose_ml_est
uint16 pulses_done
---
uint16 pulses_done
float32 line_pressure_kpa
```

`action/HomeArm.action`

```
bool force
---
bool success
bool[4] joint_homed
string message
---
string current_joint
```

---

## 6. Prioritized action list

### Stage 1: now (purchasing + CAD), cheap now and expensive later

1. **E-stop wiring (S-1):** valve, pump and servo rails behind the safety contactor; NC valves.
2. **Obstacle sensing for autonomous driving (B-1):** LiDAR or ToF sensors plus a bumper.
3. **CAD updates:** two rear motor mounts and no differential (B-3); add 3 product tanks + a flush tank, the nozzle and the arm hose, and assign VALVE-1..4/7 (S-2); add the battery and electronics masses (M-1).
4. **Leaf disposal (M-9):** cut-and-hold vs. drop.
5. **Arm feedback (H-3)** and **shear current sensing (M-8)**.
6. **Mission YAML (M-2):** z = `lift_joint` travel, `z_start 0.0`, `z_step 0.13`, `z_max` = URDF limit (giving 4 levels); write the canopy band down as a scope limit. Update the flowchart config note.
7. **Compute (C-1, C-2):** prefer a single Jetson; check the Pi model against Ubuntu 22.04.

### Stage 2: simulation (workspace `ros2_ws`)

8. **Rename and re-axis the wrist** to `wrist_pitch_joint` (`axis 0 1 0`) and finalise the `lift_joint` limit (in progress by the workspace agent). Fix the Gazebo camera sensor frame and FOV (P-5).
9. **Analytic lift-yaw-yaw-pitch IK plugin (M-5)** to replace KDL position-only. Add the `safe_left` and `safe_right` SRDF states (M-7).
10. **`arm_skills` (M-4, M-6, M-7):** cut-pose selection, the constant-pitch approach generator with heading-drift reporting, ACM handling.
11. **Stability re-check in Gazebo (M-1)** after the CAD mass updates, including braking with the arm out.
12. **Install BT.CPP v4 and build `behaviortree_ros2` from source (§2.1).** Implement the §4.2 XML with mock nodes, and unit-test the error paths: last-station failure, absolute-drive retry, halt cancellation.
13. **Perception on recorded data:** TensorRT engine, petiole keypoints (P-1), robust depth (P-4), world model (P-7).
14. **Mobility:** EKF with `use_ekf:=true` (B-4), `row_drive`, `collision_monitor`, `twist_mux` → `/cmd_vel` (B-5).
15. **Simulated end-to-end:** plants as meshes, the full BT loop, octomap with the ACM policy (P-9), logger, HMI.

### Stage 3: hardware bring-up

16. **ESP32 firmware first** (watchdog, E-stop ISR, interlocks, spray sequencer, step generation), bench-tested without ROS.
17. **`SystemInterface` over serial (H-1)** via `sim_mode:=real`, with identical joint names, plus `imu_sensor_broadcaster` → `/imu/data` (H-5).
18. **Clock sync, CycloneDDS, D405 with `publish_tf:=false`, hand-eye calibration** (P-2, P-3, P-5, C-3).
19. **Field tests in order:** straight drive and stop accuracy → single-window inspection → single cut on a potted plant → dose calibration per product → full row. Record with rosbag2 MCAP and the BT logger.

---

## 7. Response to review (`docs/REVIEW.md`)

| Finding | Response |
|---|---|
| A-1 tip-over CRITICAL, inconsistent heights | **Accepted.** M-1 is downgraded to IMPORTANT (verify) and uses the reviewer's numbers. The 1.35, 1.7 and 1.92 m figures are removed. `1.40 m` appears only where the flowchart's YAML is quoted and flagged for change. Heights now come from the CAD (§1.5, M-2). |
| A-2 names don't match the workspace | **Accepted.** All joints, links, frames, controllers and topics now use the workspace names (§1.5, §3). Proposals not yet in the workspace are marked. |
| A-3 BT v4 / BT.ROS2 not installed | **Accepted.** Install notes added (§2.1). |
| A-4 last-station failure reported as complete | **Accepted.** Fixed with a latched `row_end` flag plus `ScriptCondition` (§4.2). |
| A-5 relative DriveSegment retry overshoots | **Accepted.** The goal is now the absolute `target_x_row_m`, and the retry is kept because it is now idempotent. |
| A-6 `needs_homing` uninitialised | **Accepted.** Initialised in Brain; HomeArm writes `false`; SafeStop sets `true` first. |
| A-7 inspect failure still aborts higher levels | **Accepted.** Each level is wrapped in a Fallback with `EnsureArmSafe` + log. |
| A-8 virtual joint statement wrong | **Accepted.** No virtual joint; the planning frame is `base_footprint`; the octomap is cleared per station. |
| A-9 fluidics ignore the CAD | **Accepted; resolved by the student's decision (four separate tanks).** S-2 is redesigned for 4 tanks plus flush and flags the CAD update (it shows 1 tank, 1 pump, 5 valves, no nozzle). Tank checks are per tank in the BT and interfaces. |
| A-10 D405 already chosen | **Accepted.** P-3 rewritten. |
| A-11 contact-state origin | **Accepted.** §1.1 wording fixed. |
| B-3 KDL position-only leaves the free angle arbitrary | **Accepted, with one refinement.** The reviewer suggests `pick_ik` with a non-zero `rotation_scale` as an alternative. With the pitch wrist the heading is **coupled**, so `pick_ik` only behaves if the requested orientation is already consistent (heading from an analytic pre-solve). **Correction (re-review R2.4a):** I originally wrote that `pick_ik` then trades position accuracy for orientation. In fact, with `orientation_threshold` set it fails the test and returns **no solution** (unless approximate solutions are requested). The conclusion is unchanged. I therefore keep the analytic plugin as the solution for cutting, and treat `pick_ik` as an interim option only (M-5). |
| B-4 rear differential in the CAD | **Superseded by the student's decision** (two motors, keep Ackermann). The CAD must be updated (B-3). |
| B-5 Humble steering-track quirk / tricycle for hardware | **Partially accepted.** The quirk is documented (about 2.2° at R = 1 m, harmless on straight rows). Per the student's decision, Ackermann is kept on hardware as well; the single steering servo is handled in the `SystemInterface`. |
| B-6 `allow_stalling` returns SUCCEEDED on stall | **Accepted.** The cut check reads `stalled` / `reached_goal` (M-8; `CloseShear` in the BT). |
| B-7 double odom TF | **Accepted.** Resolved by `use_ekf` (B-4). |
| B-8 sim camera frame/FOV, B-9 `publish_tf` | **Accepted.** Recorded in P-3 and P-5. The fix belongs to the workspace. |

I did not reject any finding outright. The only partial disagreements are the `pick_ik` refinement (B-3) and the hardware steering controller (B-5), which the student has already decided.
