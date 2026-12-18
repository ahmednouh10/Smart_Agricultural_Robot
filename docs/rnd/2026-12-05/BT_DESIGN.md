# BehaviorTree.CPP v4 executive: design note and draft pass rules (A5 Phase 1, agent B, 2026-12-05)

Status: **DRAFT for review.** Phase 1 only: documents and drafts. Nothing was built, launched or simulated.
The student owns every decision; section 11 lists the ones that are open.
Files: `docs/rnd/2026-12-05/drafts/bt/main_tree.xml` (tree), `nodes_model.xml` (Groot2 node model), `migration_map.md` (mission.py to tree).
Contract used: `docs/rnd/2026-12-05/INTERFACES.md` (names, Q1 to Q4), board entries B1, B2, D2.

Labels used in every table: **verified** (read in a file or reproduced by the dry run of section 7), **inferred** (reasoned, not run), **ASSUMED** (needs a measurement or a decision).
Jargon, defined once: *tick* = one pass of the tree from the root. *Halt* = the tree stops a running node. *ACM* = MoveIt's allowed-collision matrix (which pairs may touch). *JTC* = the arm's joint trajectory controller. *Servo* = MoveIt Servo (small corrections from camera error). *Latch* = a flag that stays set until someone clears it.

---

## 1. What I found first (it shaped the design)

| # | Finding | Evidence | Label |
|---|---|---|---|
| F1 | BehaviorTree.CPP 4.11.1 is installed next to v3.8.7 (Nav2 uses v3). Headers live in `behaviortree_cpp/`, v3 in `behaviortree_cpp_v3/`. Never link both into one executable (both use namespace `BT`). | `/opt/ros/humble/include`, `dpkg -l` | verified |
| F2 | `behaviortree_ros2` is not installed and I could not fetch its source (no network in this session). Its compatibility with BT.CPP 4.11.1 is therefore **not verified**. | n/a | not verified |
| F3 | A `Timeout` halts its child **from a timer thread**, not from the tick thread. In the dry run all 8 halts of a timed-out `MoveToLookPose` reported `on_tick_thread=0`. Every `onHalted()` must therefore be thread-safe. | `decorators/timeout_node.h` (member `TimerQueue timer_`), dry run | verified |
| F4 | `onHalted()` is called only for a node that is RUNNING. A decorator's `halt()` is also called when the node is idle (my dummy `ScopedAllowOctomap` was halted in a normal run). `ScopedAllowOctomap::halt()` must be idempotent. | `action_node.h:187-189`, dry run | verified |
| F5 | `ReactiveSequence` halts the running child when an earlier child fails, and in the same tick the next sibling of the `Fallback` (SafeStop) starts. Dry run: SafeStop began in the same tick (14) as the halt. The class allows only one asynchronous child (`reactive_sequence.h`); ours has one (`Mission`). | `controls/reactive_sequence.h`, dry run | verified |
| F6 | `Finally` and `TryCatch` are not suitable for the ACM restore: their cleanup child gets one tick inside `halt()` on the halting thread, an asynchronous cleanup child gets `onStart` then `onHalted` at once, and a halt from a `Timeout` timer gets a single tick. A custom decorator is safer. | `controls/finally_node.h` doc comment | verified |
| F7 | `Script`, `_skipIf` and `Repeat num_cycles` can read root-blackboard keys written `@key`. Plain `key` inside a subtree is local (`station_index + 1` failed: "operand not initialized"). | dry run | verified |
| F8 | The arm encoders are on the **motor shaft**, 4096 counts per revolution, ASSUMED. They are incremental (quadrature counts), not absolute. The firmware keeps `position_valid_arm` across a hard E-stop (encoders keep counting), clears it after a step-loss fault (more than 16 full steps), and starts with it false after a reset. The steering nut has no encoder: its position is lost on E-stop. | `motors.yaml:140,163-170`, `PROTOCOL.md:125-131`, `firmware_core.hpp` (`set_estop`, `check_step_loss`, `pos_valid_*` start false) | verified |
| F9 | The ESP32 status the executive needs is already exported as GPIO state interfaces `esp32/{link_ok, enabled, estop, watchdog, fault, fault_code, position_valid_arm, position_valid_steer, homing, queue_depth, clamp_count, clamp_axes, clock_offset_us, link_delay_us, battery_v}`. `joint_state_broadcaster` publishes them on `/dynamic_joint_states` (`publish_dynamic_joint_states = true` default, header). | `greenhouse_robot_system.cpp:25`, `greenhouse_robot.ros2_control.xacro:99-105`, `joint_state_broadcaster_parameters.hpp:78` | verified (publication of GPIO values on that topic: inferred) |
| F10 | The only way to send `HOME_ARM` (3), `HOME_STEER` (4), `CLEAR_FAULT` (5), `ENABLE` (1) is the GPIO command interface `esp32/mode_request`. No controller exposes it today (`real.launch.py` spawns only joint_state_broadcaster, arm_controller, blade_controller, ackermann). A `forward_command_controller` on `esp32/mode_request` is a Phase 2 bringup change. After an E-stop the firmware is **never** re-enabled automatically; the Pi must send `ENABLE`. | `greenhouse_robot_system.cpp:273-278`, `real.launch.py:53-58`, `PROTOCOL.md:126` | verified |
| F11 | The simulation hardware plugin defaults to `fake_start_homed = true`, so `position_valid_arm` is true at start in simulation and `HomeArmIfNeeded` ends at once. The same tree still homes on the real robot. | `greenhouse_robot_system.cpp` (`fake_homed_`) | verified |
| F12 | **M3d-cal is not a ROS interface today.** The calibrated DLS approach (`dls_line`, `run_m3d_cal`, parameters in `sim_results/comparison/dls_calibration.json`) is an offline Python tool. `mission.py` sends direct JTC goals with a trapezoid. MoveIt only gives the path. | `tools/comparison/run_compare.py:333-397` | verified |
| F13 | MoveIt's executor sends JTC goals **without** the 5 mm path tolerance of the cut approach (`controllers.yaml` has `trajectory: 0.0`); `mission.py` sends its own goal with `cut_tolerances.yaml`. | `controllers.yaml`, `cut_tolerances.yaml`, `mission.py send_arm` | verified |
| F14 | The IK plugin accepts any tip link that is fixed to the wrist pitch link (`tcp->getParentLinkModel()` must be the pitch child) and reads only position and pitch. The group `arm` has chain `base_link` to `tcp`. | `analytic_arm_ik.cpp:47-51`, `greenhouse_robot.srdf:13` | verified |
| F15 | twist_mux (D2): lock `/hold_chassis` priority 255, timeout 0.5 s; a never-published lock counts as locked; masked messages are dropped (no zero Twist). So a halted `DriveSegment` is stopped only by the 0.5 s `reference_timeout` unless something publishes an explicit zero at priority 255. | board D2, `twist_mux_locks.yaml` comment | verified by D (header); the "no zero Twist" part inferred |
| F16 | **Retracted (my first inference).** I read the symbols `preempt_active_goal` and `topic_callback` in the JTC library and inferred that a Servo message could take over an active goal. Agent S checked the upstream Humble source and reports that Humble JTC does **not** preempt an active action goal on a topic message. The owner rule (pause Servo before every planned goal) stays, because two commanders on one controller is still wrong, but the reason is the rule, not a verified takeover. | board S2 | S: verified in source; mine: withdrawn |
| F17 | A cancelled JTC goal makes the controller hold position (symbol `goal_cancelled_callback`). I did not verify the hold behaviour; it is the basis of "cancel = stop". | symbols only | inferred |

---

## 2. The tree

### 2.1 Structure

`main_tree.xml` has 12 subtrees. Order of children is the order in the file.

```
Brain: KeepRunningUntilFailure
 TopLevel (Fallback)
  GuardedMission (ReactiveSequence): SystemHealthy, SubTree Mission
  SubTree SafeStop
Mission (Sequence): Script row_end:=false, WaitForOperatorAck, HomeArmIfNeeded,
   RowLoopOrRowEnd (Fallback):
      KeepRunningUntilFailure -> StationLoop (Sequence): SubTree Station, Inverter(RowEndReached),
          IsArmStowed, HomeSteeringIfNeeded, WaitForOperatorAck(clear_to_drive), ReleaseChassis,
          DriveOrHandBack (Fallback: DriveSegment, HandBackToOperator(wait)), Script station_index+1
      ScriptCondition row_end==true
   HandBackToOperator(row complete)
Station (Sequence): HoldChassis, ClearOctomap, ProcessRow LEFT, ProcessRow RIGHT, RetryBlacklistedOnce, StowArm
ProcessRow(side): OrientArmToRow, MoveToLevel (TOP band, student 2026-12-06), Repeat n_levels -> ProcessLevel
ProcessLevel(side,z_level): SettlePose, Vantage, StepDown (skipped after band 0; was StepUp bottom -> top until 2026-12-06, RULES A5-P3 amendment 2)
Vantage(side,z_level): InspectWindow,
   ForceSuccess -> KeepRunningUntilFailure -> TrimLoopBody:
        HasInfectedLeaf, CutElseBlacklist (Fallback):
            CutAndReinspect: Timeout(cut_timeout_ms) -> SubTree CutLeaf, InspectWindow
            SubTree RecoverThenBlacklist
   ForceSuccess -> SubTree TargetedSpray (stubs), LogWindowResult
RecoverThenBlacklist(leaf,side,reason): Fallback(Inverter(SystemHealthy), RecoverRetract), BlacklistTarget
CutLeaf(leaf,side): MoveToLookPose, Fallback ConfirmTarget(CloseUpConfirm, SubTree BackupViewConfirm),
   MoveToPreCut, RefineTargetAtStandoff, ScopedAllowOctomap -> Sequence Stroke(CartesianApproach, ActuateShear, LinearRetract),
   VerifyDetached, RetractToSafe
BackupViewConfirm: MoveToBackupView, CloseUpConfirm
RetryBlacklistedOnce: ForceSuccess -> RequeueBlacklisted, KeepRunningUntilFailure -> HasRetryLeaf, Fallback(Timeout CutLeaf, RecoverThenBlacklist)
TargetedSpray: SelectPesticide, AimSprayer, Spray     (all stubs, Q1)
SafeStop: ForceSuccess(HaltArmTrajectory), ForceSuccess(HoldChassis wait_settled=false), ForceSuccess(CloseAllValves),
          ForceSuccess(NotifyFault), WaitForOperatorReset
```

### 2.2 Why each guard is where it is

- **GuardedMission** checks `SystemHealthy` on every tick before anything else. When it fails, the running motion node is halted in that tick and `SafeStop` starts in the same tick (F5).
- **Any failure that reaches `TopLevel`** also goes to `SafeStop` (the `Fallback`). A failing `Station` is not hidden (E1).
- **Failures that must not be swallowed** by the `ForceSuccess` in `Vantage` (for example a retract that cannot finish) call `RaiseFault`: they set the executor **fault latch**. `SystemHealthy` fails while the latch is set. The next tick halts everything and runs `SafeStop`. The latch is cleared only by `WaitForOperatorReset`.

### 2.3 Changes against the student's Groot2 design (each one needs the student's eye)

| # | Change | Reason |
|---|---|---|
| E1 | `Mission`: the Groot2 `ForceSuccess` over the station loop is replaced by `Fallback(loop, ScriptCondition row_end==true)` | With `ForceSuccess`, a failing `Station` ends the loop and the mission reports "row complete". Now only the row end gives SUCCESS; anything else reaches SafeStop. |
| E2 | Before each `DriveSegment`: `IsArmStowed`, `HomeSteeringIfNeeded`, `WaitForOperatorAck(clear_to_drive)`, `PerceptionReady` (2026-12-18), `ReleaseChassis`; `HandBackToOperator(wait_for_ack)` as fallback; `station_index` increment | Q2. The steering nut loses its position on E-stop and the firmware refuses to steer without it (F8). The ack gate is switchable (`ack_before_drive`). |
| E3 | `ClearOctomap` after `HoldChassis` | proposal 03_behavior_tree. |
| E4 | `RetryBlacklistedOnce` after both sides | proposal 03; leaves above a blocked leaf are gone by then. |
| E5 | `RecoverRetract` before `BlacklistTarget`, skipped when `SystemHealthy` failed | proposal 03 and the student's rule. Implemented as `Fallback(Inverter(SystemHealthy), RecoverRetract)`: unhealthy makes the Inverter succeed, so the retract is skipped. |
| E6 | `MoveToLookPose` and `ConfirmTarget` (close-up, backup view) at the start of `CutLeaf` | Q3 and proposal 03. |
| E7 | `ScopedAllowOctomap` around the stroke; `LinearRetract` inside it; `VerifyDetached` after it | proposal 03 and 05. |
| E8 | `SafeStop`: `HaltArmTrajectory` first; `CloseAllValves` and `NotifyFault` wrapped in `ForceSuccess` | the arm must stop before anything else; SafeStop must never fail half way. The Groot2 picture lists `CloseAllValves` first; the proposal diagram moved the halt up. |
| E9 | `StepUp` has `_skipIf="z_level + 1 >= @n_levels"` | Groot2 runs a clamped `StepUp` after the last band. That adds a chart edge (`StepUp` to `SideDone`) that the old chart does not have; skipping it keeps the old edge (found by the dry run, `migration_map.md` section 5). |
| E10 | `ProcessLevel`, `RecoverThenBlacklist`, `BackupViewConfirm`, `TargetedSpray`, `RetryBlacklistedOnce` are subtrees | reuse (`RecoverThenBlacklist` is used twice) and readable Groot2 view. Behaviour is the same as inline. |

---

## 3. Every node

### 3.1 Conventions

- **Type.** C = ConditionNode. S = SyncActionNode (no waiting, returns at once). A = StatefulActionNode (`onStart` / `onRunning` / `onHalted`). D = DecoratorNode. **A-ROS** = a StatefulActionNode that owns one ROS client call (action, service) through my own thin wrapper (section 6.1).
- **onHalted rule (all A nodes): it never starts a motion.** It may only send a cancel request (`async_cancel_goal`), publish a message, call `stop_servo`, and clear its own state. It must not wait for an answer (no spin, no `future.wait`). It must be safe to call from a timer thread (F3): state is guarded by a mutex and the ROS clients are thread-safe.
- **Blackboard.** Global keys `{@key}`: `needs_homing`, `station_index`, `n_stations`, `n_levels`, `station_spacing`, `cut_timeout_ms`, `ack_before_drive`, `spray_enabled` (false), `fault_reason`. Local keys: `side`, `z_level`, `leaf`, `cut_plan`, `row_end`, `n_confirmed`, `n_retry`, `leaf_side`, `pesticide_id`. `cut_plan` has the C++ type `CutPlan` (cut point, direction, pre-cut pose, pitch, IK branch in `base_footprint`), set by `CloseUpConfirm`, refined by `RefineTargetAtStandoff`. The tree holds **only the leaf id**; target state lives in the perception gateway.
- **Timeouts** are wall-clock (the `Timeout` decorator uses a steady-clock timer, verified header). Ports named `timeout_s` are checked inside the node. Values labelled with their source.
- Names of interfaces are those of INTERFACES.md section 3. Interfaces marked **PROPOSED** are not in that table yet (board B1; section 6.4).

### 3.2 Conditions and sync nodes

| Node | Type | Ports and blackboard | ROS interface | SUCCESS / FAILURE | onHalted |
|---|---|---|---|---|---|
| `SystemHealthy` | C | in `max_age_ms` (200); out `reason` | subscribes `/safety/status`; fault latch | SUCCESS: newest message younger than `max_age_ms`, `healthy`, latch clear. FAILURE: otherwise (fail closed; writes `reason` to `{@fault_reason}`) | n/a |
| `IsArmStowed` | C | in `tol_m` 0.002, `tol_deg` 1.0 | `/joint_states` vs SRDF state `stow` (0, 1.4, -2.4, 0) | SUCCESS within tolerance (the goal gates 2 mm / 1 deg) | n/a |
| `RowEndReached` | C | in `station_index`, `n_stations`; out `row_end` | none | SUCCESS: `station_index + 1 >= n_stations` | n/a |
| `HasInfectedLeaf` | C | in `side`, `z_level`; out `leaf` | service `/perception/next_target` (PROPOSED). The response also carries the coarse cut pose; the executor keeps it in an in-process cache keyed by leaf id, so `CloseUpConfirm` can fill `coarse_cut` of S's request | SUCCESS: an unblacklisted leaf in this band. FAILURE: none left or the service did not answer within 1 s (ASSUMED) | n/a |
| `HasRetryLeaf` | C | out `leaf`, `leaf_side` | same service, mode retry | SUCCESS: a blacklisted leaf with no retry yet | n/a |
| `NotifyFault` | S | in `reason` | publishes `/bt/status` (String) and logs | always SUCCESS | n/a |
| `RaiseFault` | S | in `reason` | none (latch) | always SUCCESS | n/a |
| `BlacklistTarget` | S | in `leaf`, `reason` | service `/perception/blacklist` (PROPOSED), fire and forget | SUCCESS (a lost call is logged, the loop moves on) | n/a |
| `RequeueBlacklisted` | S | out `n_retry` | service `/perception/requeue_blacklisted` (PROPOSED) | SUCCESS: at least one leaf marked; FAILURE: none | n/a |
| `LogWindowResult` | S | in `side`, `z_level` | `/bt/status` | SUCCESS | n/a |
| `ReleaseChassis` | S | none | sets the lock publisher value to false (`/hold_chassis`, std_msgs/Bool, 10 Hz) | SUCCESS | n/a |
| `CloseAllValves`, `SelectPesticide`, `AimSprayer`, `Spray` | S | `pesticide_id` | none | **Stubs (Q1)**: SUCCESS and log "sprayer disabled" while `spray_enabled == false`. Behaviour when `true` is not designed (no hardware). | n/a |

### 3.3 Operator, base and safety nodes

| Node | Type | Ports | ROS interface | SUCCESS / FAILURE | onHalted |
|---|---|---|---|---|---|
| `WaitForOperatorAck` | A | in `purpose`, `enabled`; inout `station_index` | service `/bt/operator_command` (PROPOSED, hosted by the executor); reads `/safety/status` | RUNNING until an `ack` command arrives **and** preflight is OK (healthy, link_ok, enabled, no estop, no fault, controllers_ok). SUCCESS on ack. `enabled=false` gives SUCCESS at once. No FAILURE (it waits). For `start_row` it sets the lock to false so the operator can align with teleop. | clears the pending prompt |
| `HomeArmIfNeeded` | A-ROS | inout `needs_homing`; in `timeout_s` 60 (ASSUMED) | reads `esp32/position_valid_arm`, `homing`; writes `esp32/mode_request` = 3 through a forward controller (Phase 2); then `/joint_states` | SUCCESS at once when `needs_homing` is false and `position_valid_arm` is true. Otherwise: confirm arm ownership Idle, send HOME_ARM, RUNNING until `homing` true then false and `position_valid_arm` true; sets `needs_homing=false`. FAILURE on timeout, fault, or E-stop. | sends HOLD (mode 2). Abort path for a running homing routine is ASSUMED (the firmware homing is not written). Never moves the arm itself. |
| `HomeSteeringIfNeeded` | A-ROS | in `timeout_s` 30 (ASSUMED) | `esp32/position_valid_steer`, `mode_request` = 4 | same pattern, for the steering nut (homes toward the left end only, `PROTOCOL.md`) | sends HOLD |
| `HoldChassis` | A | in `wait_settled`, `settle_ms` 300, `hold_v_mps` 0.005, `timeout_s` 15 | publishes lock true on `/hold_chassis` at 10 Hz; reads `/odom` speed | `wait_settled=false`: SUCCESS after the lock is published. Otherwise SUCCESS when speed stays below the limit for `settle_ms`; FAILURE after `timeout_s` ("chassis did not settle", `mission.py hold_chassis`). Also asks D's priority-255 zero topic (board B2). | leaves the lock engaged (safe side) |
| `ClearOctomap` | A-ROS | in `timeout_s` 2.0 | service `/clear_octomap` (std_srvs/Empty) | SUCCESS on response. FAILURE if the service is missing or silent (stale map = fault, conservative; see question B-Q8) | drops the pending request |
| `DriveSegment` | A-ROS | in `distance_m`, `max_speed_mps` 0.20, `timeout_s` 120 (`mission.yaml drive`) | action `/row_drive/drive_segment`, type `greenhouse_interfaces/action/DriveSegment` (PROPOSED) | SUCCESS: result `success`. FAILURE: aborted, rejected, no server, or timeout | `async_cancel_goal`; row_drive must publish an explicit zero Twist on cancel (F15) |
| `HandBackToOperator` | A | in `summary`, `wait_for_ack` | `/bt/status`; `/bt/operator_command`; sets the lock false | `wait_for_ack=false`: SUCCESS at once. `true`: RUNNING until the operator says "aligned" (SUCCESS) or "abort" (FAILURE) | clears the prompt |
| `HaltArmTrajectory` | A-ROS | in `confirm_timeout_ms` 1000 | see section 4.2 | SUCCESS when the arm is confirmed stopped by state. FAILURE after the timeout and the latch is raised | n/a (runs in SafeStop) |
| `WaitForOperatorReset` | A | inout `needs_homing` | `/bt/operator_command` "reset"; `esp32/mode_request` 5 (CLEAR_FAULT) and 1 (ENABLE) when needed | RUNNING until reset **and** hardware healthy; then clears the latch and sets `needs_homing` (section 4.5). SUCCESS. No FAILURE. | none |

### 3.4 Arm motion nodes

All of them derive from one base class `ArmMotionNode`. Its `onStart` does, in this order: (1) ask the arm-ownership object for the planned-motion token (section 4.4), which first runs `stop_servo` and waits for the confirmation; (2) resolve the goal (joint target from the leaf, the safe pose, or the stored `cut_plan`; tool transform of section 5); (3) call MoveGroup with `plan_only = true` on `/move_action`; (4) retime with the calibrated DLS timing; (5) send **its own** FollowJointTrajectory goal on `/arm_controller/follow_joint_trajectory`, with the tolerances of the motion (transit: controller defaults, goal 2 mm / 1 deg; approach: `cut_tolerances.yaml`, path 5 mm TCP budget). The BT never uses `/execute_trajectory` (one commander only, F13).

| Node | Goal | Timeout (planning + execution) | SUCCESS / FAILURE |
|---|---|---|---|
| `OrientArmToRow` | `side_safe(side)`: TCP x 0.30, y +/-0.26 m in `base_link` (`mission.yaml safe_pose`), blades outward | plan 5 s (ASSUMED, as `run_compare.py t_budget`) + trajectory time + 2 s | SUCCESS: JTC result SUCCESSFUL. FAILURE: no plan, goal rejected, aborted, tolerance miss |
| `MoveToLevel` | same pose at lift `z_start + z_level * z_step` | as above | as above |
| `StepUp` | next band, clamped at `z_max` | as above | as above; `z_level` incremented on SUCCESS |
| `StowArm` | SRDF `stow`, shear closed | as above | as above |
| `MoveToLookPose` | tilted low look pose from the gateway (`/perception/get_look_pose`, PROPOSED); M3d-cal | as above | as above; FAILURE also when the gateway has no feasible pose |
| `MoveToBackupView` | one preset tilted pose for the leaf | as above | as above |
| `MoveToPreCut` | pre-cut pose: TCP 30 mm in front of the cut point, from `cut_plan` | as above | as above |
| `CartesianApproach` | straight 30 mm to the cut point; Pilz LIN through `/move_action` (plan only), fallback to the DLS line near 0.559 m | plan 2 s (ASSUMED) + trajectory | SUCCESS only if the final joint error is inside the cut goal tolerance |
| `LinearRetract` | straight 30 mm back | as above | as above |
| `RetractToSafe` | pre-cut then `side_safe(side)`; opens the shear after the retract | as above | as above |
| `RecoverRetract` | the same motion as `RetractToSafe`, plus open shear; first checks `SystemHealthy` again | as above | FAILURE **raises the fault latch** (an arm that cannot retract is a SafeStop) |
| `SettlePose` | none; reads `/joint_states` | 3 s (ASSUMED) | SUCCESS when all joint speeds are below 0.01 rad/s (m/s for the lift) for `settle_ms` (the controller's `stopped_velocity_tolerance` is 0.01, `controllers.yaml`) |

`onHalted` of every motion node: `async_cancel_goal` on the JTC goal and on the MoveGroup goal, mark the ownership token as **Cancelling** (section 4.4). It never plans or sends a new goal.

| Node | Interface and behaviour | SUCCESS / FAILURE | onHalted |
|---|---|---|---|
| `InspectWindow` | action `/perception/inspect_window` (PROPOSED): K frames, N-of-M consensus; ports `k_frames` 5, `min_hits` 3, `timeout_s` 3 (ASSUMED) | SUCCESS: window answered, `n_confirmed` written (zero is a normal answer). FAILURE: no answer in time | cancel the goal |
| `CloseUpConfirm` | service `/perception/refine_cut_point`, mode CLOSEUP (S, adopted; request has `leaf_id`, `coarse_cut`, `mode`, `timeout_s` 1.5); writes `cut_plan` | SUCCESS: `success` true (petiole found, confident, window and B8 26 mm clearance OK). FAILURE: any `reason` other than OK (logged) | drop the pending call (a service call cannot be cancelled; the answer is ignored) |
| `RefineTargetAtStandoff` | action `/standoff_aligner/align`, type `greenhouse_interfaces/action/AlignAtStandoff` (S, adopted). Goal: `cut_point` from the plan, `exit_tolerance_m` 0.0015, `n_frames` 3, `timeout_s` 2.0, `max_total_correction_m` 0.006. The node first takes the Servo token; the server unpauses Servo. | SUCCESS: `aligned` (lateral error at most 1.5 mm for 3 consecutive fresh frames, spread at most 0.6 mm; S's definition); writes `final_cut_point` into `cut_plan`. FAILURE: TIMEOUT, TARGET_LOST, CORRECTION_LIMIT, SERVO_HALT, ARM_BUSY, NO_SERVO | cancel the goal; the server pauses Servo; no motion started |
| `ScopedAllowOctomap` | decorator, section 3.5 | the child's status | idempotent restore, non-blocking |
| `ActuateShear` | action `/blade_controller/gripper_cmd` (GripperCommand), close to 0 | SUCCESS: result is stalled or reached **and** the jaws closed through the petiole within `cut_timeout_s` 3 (`mission.yaml cut.cut_timeout`). FAILURE otherwise (`allow_stalling: true` means the action itself succeeds on a stall; reading the result is required) | cancel, open the shear is NOT started here |
| `VerifyDetached` | same service, mode VERIFY_DETACHED | SUCCESS: `detached` true. FAILURE: STILL_ATTACHED or no answer (leaf is blacklisted and retried once) | drop the pending call |

### 3.5 `ScopedAllowOctomap` (decorator)

State machine: IDLE, APPLYING, CHILD, RESTORING.
1. First tick: call `/get_planning_scene` with components `ALLOWED_COLLISION_MATRIX` (128) and **store the whole original ACM message**. Build a modified copy with MoveIt's `collision_detection::AllowedCollisionMatrix` (`setEntry("<octomap>", {links}, true)`) and send it with `/apply_planning_scene` as `scene.is_diff = true`. O's caution (board O1, verified in `setPlanningSceneDiffMsg`): a diff ACM **replaces** the whole matrix when `entry_names` is not empty; it is never a partial update. Return RUNNING until the answer arrives (`timeout_s`; FAILURE and nothing relaxed if it does not).
2. Tick the child. When the child returns SUCCESS or FAILURE, apply the saved original ACM the same way and return RUNNING until it is confirmed; then return the child's status. Order (O1): relax after the Servo pause and before the Pilz LIN; restore after the 30 mm `LinearRetract`. This node is the single writer of the ACM.
3. `halt()` (called from the tick thread by a `ReactiveSequence`, or from a timer thread by a `Timeout`): if a relaxation is active, send the restore **without waiting** and record it as pending; halt the child; the pending restore is checked on the next tick. O says a blocking call with a 1 s limit would also be acceptable here. I chose non-blocking because `halt()` can run on the timer thread under the `Timeout` mutex and a 1 s wait there would delay the tick. A failed or unanswered restore raises the fault latch (the ACM would stay open).
4. `halt()` when nothing is applied does nothing (F4).
Entries (verified by O, board O1): object `<octomap>` against `right_blade_link` and `left_blade_link`, nothing else (not `wrist_link`, not arm links).

---

## 4. Safety

The hardware E-stop and the ESP32 watchdog (200 ms, `PROTOCOL.md:119`) are the safety. The tree is a second layer. Its numbers are not a safety claim.

### 4.1 Three ways a node is halted, and what each may do

| Cause | Who calls `halt` | Thread | What follows |
|---|---|---|---|
| `SystemHealthy` fails (E-stop, link, fault, latch) | `ReactiveSequence GuardedMission` | tick thread (verified: same tick, 14 of the dry run) | `onHalted` of the running node cancels its goals. Same tick: `TopLevel` runs `SafeStop`. **No retract**: `RecoverRetract` is never reached because the whole `Mission` subtree is halted. |
| A `Timeout` (cut longer than `cut_timeout_ms`) | the `Timeout` timer | **timer thread** (verified) | `onHalted` cancels the goals; the `Timeout` returns FAILURE; `CutElseBlacklist` runs `RecoverThenBlacklist`: the **only** place where a retract motion starts after a halt is the explicit node `RecoverRetract`. |
| `SafeStop` already running | `HaltArmTrajectory` (a normal node, not a halt) | tick thread | cancels everything still active and confirms by state |

`onHalted()` never starts a motion. A unit test enforces it (B3): a thread-local flag `in_halt` is set around every `halt()`; any goal send while it is set fails the test.

### 4.2 `HaltArmTrajectory`

Steps, all non-blocking, one per tick:
1. Call `/servo_node/pause_servo` and `/servo_node/stop_servo` (both Trigger). S reports that in Humble both only set the paused flag, so the second call is redundant but matches the contract name (board S2, verified by S in the headers and upstream source).
2. `async_cancel_all_goals()` on `/arm_controller/follow_joint_trajectory` (the request for all goals: it also stops goals sent by other clients, such as a MoveIt executor or RViz; `rclcpp_action/client.hpp:547-555`, verified) and on `/move_action`.
3. Set the ownership state to **Halted** at once (no node may start a motion; section 4.4).
4. **Confirm by state**, not by "the call returned": (a) the status topic `/arm_controller/follow_joint_trajectory/_action/status` shows no goal ACCEPTED, EXECUTING or CANCELING; (b) the Trigger answers were success and no message arrived on `/arm_controller/joint_trajectory` for 100 ms (S's own rule is 2 periods = 68 ms; I use the longer value because this is the SafeStop path); (c) all joint speeds in `/joint_states` below 0.01.
5. SUCCESS when all hold. After `confirm_timeout_ms` (1000, ASSUMED): raise the latch, log which of (a), (b), (c) failed, return FAILURE (`ForceSuccess` lets `SafeStop` go on).

### 4.3 `StopServo` placement: decision

**Decision: inside the base class of every arm motion node (`ArmMotionNode::onStart`), enforced by the arm-ownership object, not an explicit tree node.**
Reasons:
- An explicit `StopServo` node in the XML can be forgotten or moved when someone edits the tree in Groot2. A rule that protects the arm must not depend on a drawing.
- The check is cheap and idempotent: S's convention is `start_servo` once at bringup, then `unpause_servo` / `pause_servo` for ownership (in Humble `stop_servo` and `pause_servo` both only pause, board S2). The guard calls `pause_servo`, waits for the Trigger answer, and skips the call when the ownership state shows Servo was never unpaused.
- The tree still shows the guarantee: the node descriptions in `nodes_model.xml` name it, and the event log records a `servo_stopped` event before each `plan` event.
Exception: `RefineTargetAtStandoff` owns the Servo phase. S's `AlignAtStandoff` server pauses Servo and confirms it **before it returns any result** (also on cancel, timeout, failure; field `servo_stopped`). The node still checks `servo_stopped` and, if it is false or the goal was cancelled, calls `pause_servo` itself before it returns.

### 4.4 Arm ownership enforced in the executor (diagram 06)

One object `ArmOwnership` (mutex, one instance in the process) holds the state: **Idle, PlannedMotion, ServoActive, Cancelling, Halted, Homing**. Cancelling is my addition: after a cancel request the arm is not yet Idle; a new planned motion waits for the JTC goal's terminal result (or 500 ms, ASSUMED, then fault).

| Transition | Allowed when | Enforced by |
|---|---|---|
| Idle to PlannedMotion | `stop_servo` confirmed (or never started) | `ArmMotionNode::onStart` |
| PlannedMotion to Idle | JTC result received | the node's result callback |
| Idle to ServoActive | the node is `RefineTargetAtStandoff` **and** the flag `at_precut` is set by a successful `MoveToPreCut` (cleared by any other motion start) | `RefineTargetAtStandoff::onStart` |
| ServoActive to Idle | `stop_servo` confirmed | same node, every exit |
| any to Cancelling | a halt cancelled a goal | `onHalted` |
| Cancelling to Idle | terminal JTC result seen | result callback |
| any to Halted | `HaltArmTrajectory` | SafeStop |
| Halted to Homing | operator reset and `needs_homing` | `HomeArmIfNeeded` |
| Halted to Idle | operator reset, `position_valid_arm`, no homing needed | `WaitForOperatorReset` |
| Homing to Idle | `homing` false and `position_valid_arm` true | `HomeArmIfNeeded` |
| PlannedMotion to ServoActive, ServoActive to PlannedMotion | **never** (must pass Idle) | any other request returns FAILURE |

An illegal request makes the node return FAILURE **and raise the fault latch** (an ownership violation is a programming error, so it ends in SafeStop). One unit test per illegal transition (B2).

### 4.5 `HomeArmIfNeeded` with incremental encoders

What the hardware reports (F8): `position_valid_arm` = the firmware believes the arm position is known. With **incremental** motor-shaft encoders it is true after homing, stays true across a hard E-stop, becomes false after a step-loss fault or any ESP32 reset.

Rule implemented:
- `needs_homing` (blackboard) is set to **true** at `WaitForOperatorReset` after any SafeStop whose cause includes an E-stop, a step-loss fault, or `position_valid_arm == false`.
- `HomeArmIfNeeded` homes when `needs_homing || !position_valid_arm`.
- Because the encoders sit on the motor shaft, they cannot see a slipped belt (GT2 belt, 3:1) while the stepper is de-energised after an E-stop. Default: **re-home after every E-stop** (conservative). A parameter `trust_encoders_after_estop` (default false) would skip this when the student accepts the risk (question B-Q1). If absolute joint encoders are fitted later, `needs_homing` stays false after a stop.
- In simulation `fake_start_homed` makes `position_valid_arm` true at start (F11), so the same tree skips homing there; faults injected in simulation can set it false (needed for test B5).
Risk (open): the firmware homing drives toward the lower limits blind; shoulder and elbow may sweep into plants. Homing only starts after the operator ack, but the sweep path is not checked (question B-Q2).

### 4.6 Base hold and the twist_mux lock

- The executor publishes `/hold_chassis` (std_msgs/Bool) at 10 Hz from one publisher object. Its value: **true** from process start, false during `WaitForOperatorAck(start_row)`, `HandBackToOperator` and after `ReleaseChassis`, true again from `HoldChassis`. With D's timeout of 0.5 s (F15) a dead executor means a locked base.
- `/hold_chassis` does not stop a moving base (F15). `SafeStop` therefore also needs an explicit zero Twist that is not masked: board B2 proposes a topic `/cmd_vel_hold` with priority 255 (equal to the lock, masking is strict `<`) on which `HoldChassis` publishes zero at 10 Hz while holding. `row_drive` must publish its own zero on cancel.
- Base parked rule (student): the tree never commands the base between `HoldChassis` and the end of `Station`; the lock enforces it.

### 4.7 Fault table (first version; the fault-injection tests of B13 follow it)

| Fault | Detected by | Tree reaction |
|---|---|---|
| E-stop pressed | `esp32/estop` to `/safety/status.healthy=false` | halt, SafeStop; reset needs `ENABLE`; `needs_homing` per 4.5 |
| ESP32 link lost / watchdog | `link_ok` false, `watchdog` true | same |
| Firmware fault (step loss) | `fault`, `fault_code` | same; `position_valid_arm` false forces homing |
| Battery below threshold | `battery_v` | SafeStop or hand-back (question B-Q5) |
| `/joint_states` stale | `controllers_ok` / `clock_ok` false | same |
| Executor fault latch | `RaiseFault` | same |
| Planner / JTC failure in one leaf | node FAILURE | retract, blacklist, retry once (no SafeStop) |
| Cut longer than `cut_timeout_ms` | `Timeout` | halt, `RecoverRetract`, blacklist |
| Perception service down | node FAILURE | **SafeStop** at the next step that needs perception (student decision 2026-12-18; before: leaf blacklisted, then go on). A leaf in work may be blacklisted first. Before EVERY drive `PerceptionReady` asks for a fresh picture (student 2026-12-18): no answer or no picture = SafeStop with the chassis locked, the robot does not drive. `ClearOctomap` failure goes to SafeStop |
| ACM restore failed | `ScopedAllowOctomap` | latch, SafeStop |
| Drive failed | `DriveSegment` FAILURE | `HandBackToOperator(wait)` |

---

## 5. Tool transforms (shear now, sprayer later)

Today the group `arm` has the single tip `tcp` (SRDF line 13), and the IK plugin reads only the tip's fixed offset from the pitch link (F14). Options:
1. **Upstream rigid transform in the motion node (recommended).** Every motion node has a port `tool` (default `tcp`). The node looks up the static transform `T_tcp<-tool` from tf2 once and converts the requested tool pose `X_tool` into `X_tcp = X_tool * (T_tcp<-tool)^-1` before it calls MoveGroup. Everything below the node (MoveGroup, IK plugin, Pilz, JTC) sees only `tcp`. No change to the SRDF, the URDF or the proven IK plugin. Pure math, unit-testable by comparing with tf2 results.
2. A second planning group with its own tip (`sprayer_tcp`) in the SRDF. The plugin accepts it (F14), but it adds a group, a kinematics entry and a planning-pipeline configuration: more files to keep in step.
3. Ask MoveIt to plan for another link (`link_name` in the constraints). MoveIt can transform, but whether Pilz LIN accepts a link other than the group tip is **not verified**.
Recommendation: option 1. One caveat: the IK takes pitch from the orientation, so a tool frame with a pitch offset must be converted with the full rotation, not only the position. A sprayer link would need a CAD frame first (CAD-only rule); no change now.

---

## 6. ROS integration

### 6.1 `behaviortree_ros2` or own wrappers

| | Pinned source build of `BehaviorTree.ROS2` | Own thin wrappers `RosActionNodeBase<Action>`, `RosServiceNodeBase<Srv>` (about 300 lines) |
|---|---|---|
| Compatibility with BT.CPP 4.11.1 | **not verified** (F2). It targets BT.CPP 4.x; a version pin and a build on the Pi are needed. | by construction: written against the installed headers |
| Halt behaviour | I recall the stock `RosActionNode` cancels the goal in `halt()` and may wait for the answer with a private executor; **unverified**, and a blocking wait would break rule "onHalted never blocks" | designed: cancel is `async_cancel_goal`, no waiting |
| Shared arm ownership, fault latch, event log | has to be bolted on | built in (base class) |
| Dependencies | one more source package in `ros2_ws/src`, a build step and rosdep on the Pi | none |
| Cost | 0.5 day to build and pin | 2 days including tests (ASSUMED) |
| Maintenance | upstream changes | ours |
**Recommendation: own wrappers.** The student decides (question B-Q2). Do not link BT.CPP v3 and v4 in one executable (F1).

### 6.2 Process layout

- One executable `bt_executor` (package `greenhouse_bt`), one `rclcpp::Node`.
- **Tick thread** = the main thread: `tree.tickOnce()`, then `tree.sleep(20 ms)`. `tickOnce` re-ticks at once when a node calls `emitWakeUpSignal` (the `Timeout` does); verified in `bt_factory.h`. **50 Hz, ASSUMED** (tick period 20 ms matches the 50 Hz `/safety/status` and the JTC 50 Hz state publication; worst-case detection about 40 ms).
- **ROS thread(s)**: `MultiThreadedExecutor`, 2 threads, spinning the node. Action clients, service clients and subscriptions live in one mutually exclusive callback group (the callbacks only fill caches and futures). The tick thread never spins and never calls `future.wait()` (the skill's "callback waits" rule).
- Caches written by callbacks and read by nodes: `/safety/status`, `/joint_states`, `/odom`, `/servo_node/status`, action status topics. Each is a small struct guarded by a mutex with a receive time.
- `HoldChassis` / lock publisher: one timer at 10 Hz in the executor.
- **Executor choice:** not the Nav2 pattern of ticking inside an executor timer, because a `Timeout` halt would then block the executor thread during a long tick. The separate tick thread keeps callbacks running while the tree ticks.

### 6.3 Parameters (`bt_executor`)

| Parameter | Default | Source |
|---|---|---|
| `tree_file`, `main_tree` | installed `main_tree.xml`, `Brain` | this note |
| `tick_hz` | 50 | ASSUMED |
| `station_spacing` | 1.8 m | `tomato_aisle.yaml` `target_plants` step 4 x `plant_spacing` 0.45 (inferred) |
| `n_stations` | 3 (simulation `areas: 3`) | `tomato_aisle.yaml:79`; real value from the row |
| `z_start`, `z_step`, `z_max` | 0.20, 0.15, 0.35 m | `mission.yaml levels`. Conflicts with the 5 cm bands of SYSTEM_OVERVIEW 3.1 (question B-Q4) |
| `n_levels` | computed: `floor((z_max - z_start)/z_step + 1e-9) + 1` = 2 | derived |
| `cut_timeout_ms` | 30000 | the Groot2 design (`Timeout 30 s`) |
| `ack_before_drive` | true (literal reading of Q2) | question B-Q3 |
| `spray_enabled` | false | Q1 |
| `hold_v_mps`, `settle_ms` | 0.005, 300 | Groot2 BT XML; `mission.yaml hold_v` 0.001 (amendment A1) |
| `drive.max_speed_mps`, `drive.timeout_s` | 0.20, 120 | `mission.yaml drive` |
| `groot_port`, `groot_bind` | 1667, `127.0.0.1` | below |
| `event_log_dir` | `~/.ros/greenhouse_bt/` | section 6.5 |

The executor writes the global keys into the root blackboard from these parameters **before** the first tick (the tree XML itself holds no values, so Groot2 shows a clean tree).

### 6.4 Packages and interfaces (proposed; nothing created in Phase 1)

`greenhouse_interfaces` (new, interface package):
- `msg/SafetyStatus.msg`: `std_msgs/Header header; bool healthy; bool estop; bool link_ok; bool watchdog; bool fault; bool enabled; bool position_valid_arm; bool position_valid_steer; bool homing; bool controllers_ok; bool clock_ok; uint16 fault_code; float32 battery_v; string reason`. Published at 50 Hz on `/safety/status` by `safety_supervisor`. `clock_ok` = `/joint_states` fresh (not `/clock`, which the robot does not have).
- `action/DriveSegment.action`: goal `float32 distance_m, float32 max_speed_mps, float32 timeout_s`; feedback `float32 travelled_m, remaining_m, speed_mps`; result `bool success, uint8 error_code, float32 travelled_m`.
- `srv/OperatorCommand.srv`: request `string command` (ack, reset, abort, aligned), `int32 station_index` (-1 = unchanged); response `bool accepted, string message`.
- **Adopted from S (board S2), in this package:** `srv/RefineCutPoint.srv` at `/perception/refine_cut_point` (modes CLOSEUP, BACKUP, VERIFY_DETACHED; used by `CloseUpConfirm`, the second `CloseUpConfirm` in `BackupViewConfirm`, and `VerifyDetached`) and `action/AlignAtStandoff.action` at `/standoff_aligner/align` (used by `RefineTargetAtStandoff`). The field lists are S's (S's note, `A5_REFINEMENT_DESIGN.md` section 8); they are not copied here.
- Still PROPOSED by me; the Python gateway owns the logic: services `next_target`, `blacklist`, `requeue_blacklisted`, `get_look_pose`, action `inspect_window`.
`greenhouse_bt` (new): library `greenhouse_bt_nodes`, executable `bt_executor`, executable `safety_supervisor`, the arm motion library, `chart_map.yaml`, launch file, installed tree and nodes model.

### 6.5 Groot2, logging

- `BT::Groot2Publisher(tree, port, bind_address)` (3-argument constructor, verified `groot2_publisher.h:40`). It binds `port` and `port + 1` (header line 17-19) and **has no authentication**: anyone who can reach it can read the blackboard and insert breakpoints that change results (header security note). Default bind `127.0.0.1`; remote use through an SSH tunnel (question B-Q6).
- Event log: a `StatusChangeLogger` subclass writes JSON lines (`migration_map.md` section 5.1) and publishes `/bt/events`. Also `BT::FileLogger2` (`.btlog`) for Groot2 replay. A condition that ticks every cycle is logged only on a change of value.
- Time stamps: `t_ros` (node clock) and `t_wall`. Timeouts are wall-clock. A campaign run is valid only if the real-time factor is at least 0.95 (value used by `perception/RULES.md` P2); otherwise a 30 s cut timeout would not mean 30 simulated seconds.

---

## 7. What I ran in Phase 1 (verified)

A throwaway program outside the repo (`/tmp/btcheck`, not committed): it reads `nodes_model.xml`, registers dummy nodes for the 42 node types, loads `main_tree.xml`, ticks it with scripted outcomes (2 stations, 2 bands), and writes `BT::writeTreeNodesModelXML` and `BT::writeTreeXSD`. Compiled against BehaviorTree.CPP 4.11.1.

| Check | Result |
|---|---|
| `main_tree.xml` loads, all ports and keys resolve | pass |
| `xmllint --schema` with the generated XSD | validates |
| generated node model vs hand-written `nodes_model.xml` (42 nodes, port names, directions, types) | 0 differences |
| scenario `normal` | row completes; trace conforms to the old chart `ALLOWED` with 0 bad edges |
| scenario `cutfail` | blacklist, retry once; 3 chart edges outside the old chart (`migration_map.md` 5.2) |
| scenario `timeout` (cut timeout 150 ms) | `Timeout` halts the child on a timer thread (8 of 8), then `RecoverRetract`, `BlacklistTarget` |
| scenario `unhealthy` (during `ActuateShear`) | `ReactiveSequence` halts the node on the tick thread; `SafeStop` starts in the same tick; after reset the mission re-enters `Station` |
Not checked: ROS behaviour, timing, Groot2 itself (the GUI was not opened in Phase 1; pass rule B7 asks for one manual open), the real node code (not written).

---

## 8. Migration

See `drafts/bt/migration_map.md`: every `mission.py` state and function, the sim-only logic that leaves the tree, the Python / C++ split, and the C1 check carried over (event log, chart v2).

---

## 9. Risks, assumptions, open points for peers

| # | Item | Owner |
|---|---|---|
| R1 | M3d-cal must be ported to a ROS-callable C++ library (F12). Largest work item; needs a parity test. | main session / student |
| R2 | The mode forward controller for `esp32/mode_request` is missing (F10). Homing, reset and enable depend on it. | main session |
| R3 | Firmware homing is not written; abort path of a running homing is ASSUMED. | hardware work |
| R4 | The gateway services `next_target`, `blacklist`, `requeue_blacklisted`, `get_look_pose` and action `inspect_window` are my proposal (section 6.4). S's two interfaces and O's ACM entry are adopted. | perception owner |
| R5 | A twist_mux lock alone does not stop a moving base; explicit zero topic proposed (board B2). | D |
| R6 | JTC hold-on-cancel is inferred (F17). A mocked-server test cannot show it; a simulation test must. | Phase 3 |
| R7 | `Timeout` halts on a timer thread; a data race in a node is easy to write. ThreadSanitizer in the unit tests (B11). | B |
| R8 | The 30 s cut `Timeout` does not enforce the 15 s hard maximum of Q4 (question B-Q7). | student |
| R9 | Operator takes over with teleop while `DriveSegment` runs: twist_mux gives teleop priority, `row_drive` must detect "no progress" and fail. | D, B |

---

## 10. Proposed pass rules (DRAFT) B1 to B14

Written before any run. Positive control = a deliberately broken variant that must FAIL the rule. Thresholds with their source:

| ID | Rule | Threshold and reason | Label |
|---|---|---|---|
| B1 | **Halt latency.** From a `healthy=false` message (its stamp) to: every arm goal cancelled **and** Servo stopped, as seen by the mocked servers | at most 100 ms, over at least 100 injections (p100). Budget: 20 ms status period + 20 ms tick + cancel round trip, margin 2x; well below the 200 ms ESP32 watchdog. Arm at 1.5 rad/s moves 0.15 rad in 100 ms (about 75 mm at a 0.5 m reach, ASSUMED), so the number is not generous. Positive control: server answers 200 ms late, must FAIL | [P] proposed, ASSUMED margin |
| B2 | **Servo and planned motion never overlap.** From the event log and the mock servers: no JTC goal active while Servo is ServoActive; no `start_servo` success while a goal is active; every illegal ownership transition returns FAILURE and raises the latch | 0 overlaps in at least 200 cut cycles; one test per illegal transition. Positive control: remove the `stop_servo` call, rule must FAIL | [P] |
| B3 | **No motion from `onHalted`.** Goal sends while the `in_halt` flag is set | 0, for every motion node and for both halt sources (tick thread, timer thread). Positive control: a node that sends a goal in `onHalted` must FAIL | [P] |
| B4 | **ACM restored 100 %.** After each `ScopedAllowOctomap` exit the ACM equals the saved copy | 100 % of at least 30 cycles: 10 success, 10 failure, 10 halted (5 by `Timeout`, 5 by `ReactiveSequence`); unanswered restore raises the latch. Positive control: skip the restore on halt, must FAIL | [P] |
| B5 | **`needs_homing` honoured.** After an injected E-stop, step-loss fault or ESP32 reset no arm goal is accepted before `HomeArmIfNeeded` has finished | 0 arm goals before homing, per fault type (3 types x 10). After E-stop with valid encoders: homing runs unless the student chose `trust_encoders_after_estop` | [P], depends on question B-Q1 |
| B6 | **Event log conforms.** (a) chart v2 edges and vocabulary (`migration_map.md` 5.2); (b) tree-order check of section 5.3; checks 3 to 5 of old C1 unchanged | 0 violations in every run; positive control: a log with two children swapped and one with a retract inside a halt must FAIL | [REC] checks 3-5; [P] new parts |
| B7 | **Groot2 loads the XML.** (a) `main_tree.xml` parses with all nodes registered; (b) generated node model equals `nodes_model.xml`; (c) `xmllint` with the generated XSD; (d) one manual open in Groot2 (screenshot) | (a) to (c) 0 differences, automatic in CI; (d) reported, not gated | [P]; (a)-(c) already pass in the dry run |
| B8 | **Unit tests with mocked servers**, one file per node family: start sends exactly one goal; result mapping (SUCCEEDED, ABORTED, CANCELED, rejected, no server) to SUCCESS / FAILURE; timeout; halt sends exactly one cancel; for `HaltArmTrajectory` each of the confirmation conditions (a)(b)(c) alone can make it fail | 100 % pass; mutation controls: five seeded bugs (no cancel, double goal, wrong mapping, blocking wait, missing latch) must each fail at least one test | [P] |
| B9 | **Base parked.** Between `HoldChassis` and the end of `Station`: no non-zero `/cmd_vel`; displacement and yaw as before | at most 5 mm and 0.5 deg, no non-zero command (read from the recorded `/cmd_vel`) | [REC] old C1.3 |
| B10 | **Drive only after the ack, arm stowed.** Every `DriveSegment` goal is preceded in the same row by an accepted `clear_to_drive` ack (when `ack_before_drive`) and an `IsArmStowed` SUCCESS | 0 violations; stow within 2 mm / 1 deg (old C1.4) | [REC] + [P] |
| B11 | **Thread safety.** All unit tests also run under ThreadSanitizer with `Timeout` firing while the tree ticks (1000 stress rounds) | 0 reported races | [P] |
| B12 | **Same tree for sim and real.** `main_tree.xml` identical (byte) in both runs; executor sources contain no `/ground_truth`, `/leaf_states`, `/perception/truth`; the live node's subscription list has none of them | 0 hits | [P] |
| B13 | **Fault table.** One injection per row of section 4.7 (10 each) | every injection ends in the reaction of the table; SafeStop reached within 1 s (ASSUMED) for the SafeStop rows | [P] |
| B14 | **Milestone events for the time budgets.** The event log carries, with ROS time, the events S1 needs: `StationReady` (HoldChassis settled and arm at the safe pose), `look_arrived` / `look_done`, `align_start` / `align_end`, `verify_start` / `verify_end`, and `jaws_through(n)` (first joint sample of the right blade below 0.02 rad after the close command, or the GripperCommand result with reached or stalled). Each is emitted by the node named in `chart_map.yaml` | every event present for every leaf, in order; T_leaf, T_cam, T_motor computable by script; the gates (10 s / 15 s, 4 s) belong to the amendment of D and S | [REC] Q4, S1 |

Run validity for every campaign: real-time factor at least 0.95, executor tick period p99 at most 40 ms (twice the nominal), laptop thermal rules of `greenhouse-deployable-sim`.

---

## 11. Questions for the student

| # | Question | My recommendation |
|---|---|---|
| B-Q1 | After a hard E-stop, should the arm be re-homed every time, or trust the motor-shaft encoders (they keep counting)? | Re-home every time at first; a belt can slip while the stepper has no power and the encoder cannot see it. |
| B-Q2 | Homing drives the arm blind toward its lower limits. Is the operator ack enough, or must homing only happen in a clear area? Also: own thin ROS wrappers (recommended) or a source build of `behaviortree_ros2` (not verified with 4.11.1)? | Ack plus a "stow area clear" prompt; own wrappers. |
| B-Q3 | Q2 says `DriveSegment` starts only after `WaitForOperatorAck`. Ack before **every** drive (my literal reading), or once per row? | Every drive until the first field tests, then switch `ack_before_drive` off if you want. |
| B-Q4 | Height bands: `mission.yaml` has `z_step` 0.15 m (2 bands), SYSTEM_OVERVIEW says 5 cm bands (4 bands). Which one is the default? | 0.15 m now (what was validated); 5 cm is one parameter. |
| B-Q5 | Low battery: SafeStop, or finish the station and hand back? Which voltage? | Hand back after the current leaf; threshold from the battery datasheet. |
| B-Q6 | Groot2 on the Pi: local only, or reachable from the laptop (no password on that port)? | Local only, use an SSH tunnel. |
| B-Q7 | The tree's `Timeout` is 30 s (Groot2 design) while Q4 sets a hard maximum of 15 s per leaf. Keep 30 s as a watchdog, or tighten to 15 s so the tree enforces the maximum? | Keep 30 s; measure the 15 s in analysis (rule B14). |
| B-Q8 | If `ClearOctomap` fails (map service missing), SafeStop (my default) or continue with the old map? | SafeStop; a stale map is a hidden obstacle list. |
| B-Q9 | Chassis settle speed: 5 mm/s (Groot2 XML) or 1 mm/s (RULES amendment A1, measured on ground truth)? Wheel odometry noise may make 1 mm/s hard to meet on the real robot. | 5 mm/s for the tree, keep the 5 mm / 0.5 deg parked-base rule as the real check. |
| B-Q10 | Approve chart v2 (`migration_map.md` 5.2) as a dated RULES amendment, labelled before results? | Yes. |

## 12. Phase 2 as built (2026-12-05; agent B, finished by the reviewer after B's handoff, `B_HANDOFF.md`)

Package `ros2_ws/src/greenhouse_bt/` (C++, BT.CPP 4.11.1): `bt_executor` (tree `trees/main_tree.xml`, Groot2Publisher, blackboard
globals from `config/`), node library (`nodes_basic`, `nodes_arm`, `nodes_perception`), `ArmOwnership`, `ScopedAllowOctomap` +
`acm_utils`, `RosActionNode` base on plain rclcpp_action (no behaviortree_ros2 in Humble apt). Pass criteria:
`PHASE2_TESTS_B.md` (written before the first run); test counts: section 12.3.

### 12.1 Deviations from sections 1-11
- `SystemHealthy` / the guard read the raw `SafetyStatus` flags, not D's `healthy` (D sets `healthy` false while homing or with an
  invalid position, which would stop the homing sweep itself; board D3, open question for the student).
- `HasInfectedLeaf` / `HasRetryLeaf` are actions (they call `NextTarget`), not conditions; `HasRetryLeaf` asks side "" and z_level -1 (ASSUMED "any").
- Operator interface = String topic `/bt/operator_command` (ack, reset, abort, aligned): no OperatorCommand.srv in greenhouse_interfaces yet.
- Cut pitch sign (-60 deg) and the approach axis are ASSUMED in `include/greenhouse_bt/cut_plan.hpp`; M's MoveArm takes TCP pose + pitch,
  the flange-level IK with the tool transform is inside M's server.
- `StowArm` does not close the shear; `RetractToSafe` uses the current lift.
- `chart_map.yaml` (BT events -> chart states) is not implemented: Phase 3.
- All peer servers (MoveArm, AlignAtStandoff, row_drive, safety_supervisor, perception gateway) were exercised against mocks only.

### 12.2 Reviewer fixes during the handoff
1. **Real bug:** a halt could cancel a goal whose handle the client had already dropped (result arrived first);
   `rclcpp_action` then throws `UnknownGoalHandleError` out of the halt and the whole tick (`Tree.UnhealthyDuringTheCutEndsInSafeStop`).
   Fix: `safeCancelGoal()` in `ros_nodes.hpp` (skip when the result is in, catch UnknownGoalHandleError, log anything else); used on
   all three cancel paths (halt, cancel-on-accept, goal timeout). `HaltArmTrajectory` already caught exceptions around cancel-all.
2. **Test race, not a node bug:** `Homing.InvalidPositionForcesHomingEvenWithoutFlag` checked the published mode before the mock's
   subscription had received it. The node homes on an invalid position as specified (A7). Fix: wait for delivery, then check
   that HOME_ARM was sent exactly once (criterion unchanged).
3. T4 goal-count bound: B's first bound (20) was not in the pre-registered rule T4; replaced by 12 = 6 moves x 2 leaves with the
   count printed. The pre-registered T4 properties (event order, pause before every MoveArm goal, ACM restored) are unchanged.

4. **Real gap:** `HaltArmTrajectory` cancelled the arm goals (`follow_joint_trajectory`, `move_arm`) but not the shear: the
   shear open/close goals are fire-and-forget (`commandShear`), so a shear motion could continue after SafeStop. Fix: SafeStop also
   cancels all `blade_controller/gripper_cmd` goals; new test `SafeStop.HaltArmAlsoCancelsShearGoals`.
5. **Test trigger:** T5 (`Tree.UnhealthyDuringTheCutEndsInSafeStop`) fired the E-stop at the FIRST gripper goal, which is the
   shear-open command before the approach (debug log: the halted node was `MoveToPreCut`, not `ActuateShear`). It now waits for
   the cut itself (`shear_close_cmd` event and the second gripper goal). The T5 criterion is unchanged.
6. Count mismatch explained: `colcon test-result` adds the 6 CTest entries (one per test binary, `Testing/*/Test.xml`) to the
   gtest cases: B's "69 tests, 4 failures" = 63 gtests + 6 binaries, 2 failing cases counted twice.

**Final result (reviewer, 2026-12-05, through the build guard, 3 consecutive runs):** 64 gtest cases (B's 63 + the shear-cancel
test) in 6 binaries, `colcon test-result`: 70 tests, 0 errors, 0 failures, 0 skipped, in each of the 3 runs.
Not done (Phase 3 or later): TSAN build, mutation controls, B1 halt-reaction with 100 injections (30 used), `chart_map.yaml`.

### 12.3 GPIO `mode_request` (finding, no bringup change)
Humble has no `gpio_command_controller`. Candidate: a `forward_command_controller` claiming the GPIO command interface
`esp32/mode_request`; the BT publishes `std_msgs/Float64MultiArray [mode]` on `/esp32_mode_controller/commands`
(1 ENABLE, 2 HOLD, 3 HOME_ARM, 4 HOME_STEER, 5 CLEAR_FAULT). Adding that controller changes the bringup config:
**student decision before Phase 3.** Until then homing/hold/enable commands from the BT reach nothing outside the mocks.

### 12.4 Chart v2
B's draft (`drafts/bt/chart_v2_amendment.md`, filed by D as RULES A5-CV2) lists 7 edges in 3 failure-path groups
(blacklist ends the band loop; retry of blacklisted leaves; restart after SafeStop). Decision 11 said "3 new edges":
ASSUMED group = edge. Student: keep the 7 edges in 3 groups, or trim to 3 single edges.
