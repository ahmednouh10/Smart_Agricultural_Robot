# Migration map: `mission.py` to the BehaviorTree.CPP v4 executive (DRAFT, A5 Phase 1, agent B, 2026-12-05)

Sources read: `ros2_ws/tools/mujoco_mission/mission.py` (636 lines), `mission.yaml`, `analyze.py` (C1 check, lines 48-73),
`sim_results/mujoco_integrated/RULES.md` section 2, and the tree in `main_tree.xml` of this folder.
Labels: **verified** = read in a file or reproduced by the dry run of section 5; **inferred** = reasoned, not run; **ASSUMED** = needs a decision or a measurement.

## 1. The rule for moving code

The tree must run unchanged against `real.launch.py` and against `mujoco_esp32_sim` (INTERFACES.md section 2, student rule "same code as the robot").
So the migration does three things at once:
1. Every state of `mission.py` becomes a tree node (section 2).
2. Everything `mission.py` does only because it is a simulation test is dropped from the tree or moved to analysis (section 3).
3. Every ROS call becomes a client of an interface the real robot also has (section 4).

## 2. Every `mission.py` state and function

`ALLOWED` (mission.py lines 82-107) has 25 states. Column "BT node" is the node that now emits the state name in the event log.

| mission.py state / function | What it does today | BT node (main_tree.xml) | Notes |
|---|---|---|---|
| `OperatorAlign` | scripted drive from the start pose to the area-1 stop pose (stand-in for the operator) | `WaitForOperatorAck purpose=start_row` (first half) | The operator aligns with teleop, then acks. The scripted drive is test scaffolding, not part of the tree. |
| `StartRow` | log only | `WaitForOperatorAck` (second half) | Event log writes `StartRow` when the ack arrives. |
| `Preflight` | log PASS: 5 controllers active, clock running, manifest loaded | `WaitForOperatorAck` (RUNNING until ack **and** preflight OK) + `SystemHealthy` | Preflight now reads `/safety/status` (link_ok, enabled, not estop, not fault, position flags, controllers_ok). |
| `HomeArm` | sim: arm to stow, encoders absolute | `HomeArmIfNeeded` | Real: runs the firmware homing only when `needs_homing` or `position_valid_arm` is false. Sim: `fake_start_homed = true` (greenhouse_robot_system.cpp, param default), so it ends at once. |
| `HoldChassis` | zero command, wait speed under 1 mm/s for 300 ms, 15 s limit | `HoldChassis` | Speed from `/odom` (not `/ground_truth`). Limit `hold_v_mps` 0.005 (BT XML value) vs 0.001 of RULES amendment A1: a decision for the reviewer (see BT_DESIGN question B-Q9). Also publishes the `/hold_chassis` lock. |
| `OrientArmToRow` | move to `side_safe(side)` (TCP 0.30 / 0.26 m, mission.yaml `safe_pose`) | `OrientArmToRow` | M3d-cal move (MoveGroup plan only, own FollowJointTrajectory goal). |
| `MoveToLevel` | move to `side_safe(side, level lift)` | `MoveToLevel` | `lift = z_start + z_level * z_step`. |
| `SettlePose` | wait 0.3 s | `SettlePose` | Waits for joint speeds under a limit for 300 ms instead of a fixed time. |
| `InspectWindow` | wait 0.2 s, then read ground truth targets of the band | `InspectWindow` | Calls the perception gateway; the manifest and ground truth are gone from the tree. |
| `MoveToPreCut` | `plan['q_pre']` joint move + open shear in parallel | `MoveToPreCut` | Shear opens in `MoveToLookPose` (see below), not in parallel here. |
| `RefineTargetAtStandoff` | camera mode: re-look at /cut_targets, correct the plan; else dwell 0.2 s | `RefineTargetAtStandoff` | Now MoveIt Servo alignment at the pre-cut pose (student Q3). |
| `CartesianApproach` | 30 mm straight line, own JTC goal with `cut_tolerances.yaml` path and goal tolerances | `CartesianApproach` inside `ScopedAllowOctomap` | Pilz LIN, fallback M3d-cal DLS line near 0.559 m. The node sends the JTC goal itself so the tolerances survive (MoveIt's executor would drop them). |
| `ActuateShear` | blade close goal, then wait for `qb < 0.02` up to 3 s | `ActuateShear` | Reads `result.stalled` and `reached_goal` (controllers.yaml line 91 comment), not only the action status. |
| `RetractToSafe` | line back to pre-cut, then side safe pose, open shear | `LinearRetract` (30 mm) then, after `VerifyDetached`, `RetractToSafe` | Split in two so the stroke (and the ACM relaxation) ends before verification. |
| `Blacklist` (function `fail`) | log, open shear, move to side safe pose, record | `RecoverRetract` then `BlacklistTarget` | Order swapped on purpose: retract first (student), skipped when `SystemHealthy` failed. |
| `TargetedSpray` | log "SKIPPED" | `SelectPesticide`, `AimSprayer`, `Spray` stubs | Q1: return SUCCESS, log "sprayer disabled". |
| `LogWindowResult` | log cut and blacklisted ids of the band | `LogWindowResult` | |
| `StepUp` | next level | `StepUp` | `_skipIf` after the last band (E9). |
| `SideDone` | log | end of the `ProcessRow` subtree (status RUNNING to SUCCESS) | The event log writer maps the subtree completion to `SideDone`. |
| `StowArm` | move to STOW, close shear | `StowArm` | |
| `RowEndReached` | log Yes / No | `RowEndReached` | Output port `row_end`. |
| `DriveSegment` | `drive_to(stop_pose)`, ground-truth distance, P law | `WaitForOperatorAck(clear_to_drive)`, `ReleaseChassis`, `DriveSegment` action | The P law (mission.yaml `drive`) moves into `row_drive`, which stops on `/odom`. |
| `ReportRow` | log | `HandBackToOperator summary="row complete"` | |
| `Idle` | log | end of the row, or tree idle at `WaitForOperatorAck` | |
| `SafeStop` | any exception in the runner: log, zero command | `SafeStop` subtree | Real behaviour now: halt arm, hold chassis, notify, wait for operator reset. |

Functions with no node of their own: `Mission.drive_to` (to `row_drive`), `plan_target` / `base_pt_fp` / `target_from_camera` (perception gateway), `side_safe` (arm skill), `line` (arm skill), `hold_chassis`, `arm_stowed_check` (to `IsArmStowed` plus the analysis script).

New nodes with no `mission.py` state (they need a place in the amended chart, section 5): `ClearOctomap`, `MoveToLookPose`, `CloseUpConfirm`, `MoveToBackupView`, `ScopedAllowOctomap` (decorator, no state of its own), `LinearRetract`, `VerifyDetached`, `RecoverRetract`, `RequeueBlacklisted`, `HasRetryLeaf`, `IsArmStowed`, `HomeSteeringIfNeeded`, `ReleaseChassis`, `HaltArmTrajectory`, `NotifyFault`, `WaitForOperatorReset`, `HandBackToOperator(wait_for_ack)`.

## 3. Sim-only logic that must NOT be in the tree (all verified in mission.py)

| In mission.py | Why it is sim-only | Where it goes |
|---|---|---|
| `/ground_truth` (`Robot.base()`, `drive_to`, `hold_chassis`, `arm_stowed_check` of the base) | the real robot has no ground truth | `row_drive` and `HoldChassis` use `/odom`; the analysis script keeps `/ground_truth` for scoring only |
| `/leaf_states`, `leaf_z`, `z_leaf_before/after`, result `cut` / `cut_unconfirmed` | leaf positions come from the simulator | `VerifyDetached` uses the D405; the analysis script scores with `/leaf_states` |
| manifest (`robot_mission.aisle.json`), `FORBIDDEN_MANIFEST_KEYS`, `GuardedManifest`, `plan_target(tg["cut_point_world"])` | manifest cut points are ground truth | perception gateway only; the tree sees leaf ids |
| `Sim` class (launches the simulation in a process group) | test harness | stays in the campaign script, outside the tree |
| `sim_init_restow` (move to STOW before the mission) | the effort-driven sim arm sags before `arm_controller` is active | harness step; the tree starts from the measured pose |
| `Robot.alive()` (sim clock stalled more than 10 s wall) | uses `/clock`, which does not exist on the robot | `safety_supervisor` field `clock_ok` = `/joint_states` fresh (works in both) |
| `use_sim_time` parameter, `ROS_DOMAIN_ID` 67 | environment | launch / harness |
| direct `FollowJointTrajectory` goals with `trapezoid()` joint profiles | the tools run the planner in Python | replaced by the arm motion library (BT_DESIGN section 3.4); a parity test compares both |

A static check (pass rule B12) greps the executor sources for `/ground_truth`, `/leaf_states`, `/perception/truth`, `use_sim_time` branches, and the running node's subscription list must not contain them.

## 4. What stays Python and what becomes C++

| Component | Language | Reason |
|---|---|---|
| `bt_executor` (tree, nodes, ownership, event log, Groot2) | C++ (BehaviorTree.CPP 4.11.1) | the tree library is C++; halt callbacks must be fast and thread-safe |
| `safety_supervisor` (`/safety/status`) | C++ | small, 50 Hz, no GIL |
| arm motion library (M3d-cal port, tool transform, ownership) | C++ library inside `greenhouse_bt` | needed in `onStart` / `onHalted`; parity test against `tools/comparison/run_compare.py` |
| perception nodes `leaf_detector`, `petiole_estimator`, `d405_sim_camera`, mirror renderer | Python (unchanged) | YOLO, depth fits |
| perception gateway (scan, selection, look pose, close-up fit, verify, target registry, blacklist) | Python | it is the refactored `orchestrator.py` (read-only draft in the `perception-d405` worktree) behind services; the BT keeps no target state |
| `row_drive` (`DriveSegment` server) | Python first | the P law and constants are in `mission.py` `drive_to` and `mission.yaml` `drive` |
| campaign runner and analysis (`analyze.py`) | Python | reads the event log |

Not yet existing (verified): a ROS-callable M3d-cal. `run_compare.py` `dls_line` and `run_m3d_cal` are offline tools. This is the largest Phase 2 work item (BT_DESIGN section 3.4, risk R1).

## 5. The C1 conformance check, carried over

Today (analyze.py lines 48-73): C1 passes when (1) every state name is in `ALLOWED`, (2) every logged edge is in `ALLOWED`, (3) the base is parked between `HoldChassis` and `StowArm` (at most 5 mm and 0.5 deg, no non-zero command), (4) the arm is at stow during `OperatorAlign` and every `DriveSegment`, (5) every area runs LEFT then RIGHT.

### 5.1 Event log

The executor writes one JSON line per node status change (a `BT::StatusChangeLogger` subclass; transitions to IDLE enabled so halts are visible, verified API: `abstract_logger.h`, `enableTransitionToIdle`):
`{t_ros, t_wall, tick, uid, path, id, name, prev, status, chart_state}`.
`chart_state` is filled from a small table `chart_map.yaml` (node id to the 25 legacy names) that is part of the draft in section 2. Conditions that tick every cycle (`SystemHealthy`) are logged only when their value changes (the dry run shows two lines per tick for it otherwise).
Milestone events for the time budgets (agent S, board S1) are written as extra lines: `StationReady`, `look_arrived`, `look_done`, `align_start`, `align_end`, `verify_start`, `verify_end`, `jaws_through(n)` (BT_DESIGN rule B14).

### 5.2 What I ran (dry run, verified)

A throwaway program in `/tmp` registered dummy nodes generated from `nodes_model.xml`, loaded `main_tree.xml` with BehaviorTree.CPP 4.11.1 and ticked it with scripted outcomes (2 stations, 2 bands). I mapped the trace to chart states with the table above (new nodes dropped) and checked it against `ALLOWED`.

| Scenario | Result |
|---|---|
| normal (cuts succeed) | 0 edges outside `ALLOWED`. The happy path conforms to the old chart unchanged. |
| cut fails once (ActuateShear FAILURE, retry later) | edges outside `ALLOWED`: `Blacklist` to `TargetedSpray`; `SideDone` to `MoveToPreCut`; `RetractToSafe` to `StowArm` |
| cut times out (Timeout halts `MoveToLookPose`) | `Blacklist` to `TargetedSpray` |
| SystemHealthy fails during `ActuateShear` | SafeStop started in the same tick as the halt; after reset the mission re-enters `Station` (the two extra edges are the restart) |

So the old chart cannot be reused as it is for the failure paths. Proposed **chart v2** (a dated RULES amendment, labelled before results, for the student to approve):
- add `Blacklist -> TargetedSpray` and `Blacklist -> LogWindowResult` (the tree does not re-inspect after a blacklist; the new flow diagram 02 draws the same);
- add `SideDone -> MoveToPreCut`, `SideDone -> StowArm`, `RetractToSafe -> StowArm`, `RetractToSafe -> MoveToPreCut` (the once-only retry of blacklisted leaves runs after both sides);
- add `SafeStop -> OperatorAlign` (restart after the operator reset runs `WaitForOperatorAck` first);
- keep checks 3 to 5 unchanged (base parked, stowed while driving, LEFT then RIGHT); the `/cmd_vel` check reads the recorded `/cmd_vel` topic because the tree no longer holds the mission's own command log.

### 5.3 A stronger check (proposed, rule B6)

In addition to the edge table, check the log against the XML itself: for every `Sequence` and `ReactiveSequence`, a child may start only after the previous child returned SUCCESS in the same activation; for every `Fallback`, child k+1 starts only after child k returned FAILURE; every `Timeout` FAILURE is preceded by a halt of its child. A positive control (a log with two children swapped) must fail.

## 6. What the dry run does NOT prove

Dummy nodes return scripted values. It proves that the XML parses, that every port and blackboard key is declared and typed consistently, that `@key` globals work in `Script`, `_skipIf` and `Repeat`, that the generated XSD accepts the file, and that the halt order matches the design. It proves nothing about ROS behaviour, timing, or the real nodes.
