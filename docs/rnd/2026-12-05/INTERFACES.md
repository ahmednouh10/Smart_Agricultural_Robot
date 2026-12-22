# A5 + BT migration: shared contract for the Phase 1 team (2026-12-05)

Branch base: `a5-integration` (from `perception-d405` aff6e60). Proposed architecture diagrams: `docs/architecture/proposed_a5/`
(page: https://claude.ai/artifact/Cww4Lg276bWk8szNWN8xKj). The main session (Opus) is the reviewer; the student owns every decision.

## 1. Student decisions (2026-12-05, "Accept all defaults for Q1-Q4, go Phase 1 agents")

| # | Decision |
|---|---|
| Q1 Sprayer | `TargetedSpray` (`SelectPesticide`, `AimSprayer`, `Spray`), `CloseAllValves` and the tank check stay as **disabled stubs** (`spray_enabled = false`: stub returns SUCCESS, logs "sprayer disabled"). Pump + 4 valves = future hardware. |
| Q2 Driving | Between stations: **`DriveSegment` (row_drive, stop on odometry) started only after `WaitForOperatorAck`**, `HandBackToOperator` as fallback. twist_mux priority: `HoldChassis` lock > teleop > row_drive. |
| Q3 Look pose | **Tilted low look pose** (wrist pitch MG995) + height-band grouping (`ProcessLevel`); lift speed 0.04 m/s unchanged. **Servo alignment at the pre-cut pose** (TCP 30 mm in front of the cut point, camera depth about 150 mm); then the 30 mm straight stroke without camera feedback. |
| Q4 Time rule | Dated RULES amendment: the original **4 s** per-leaf limit stays as the gate on the **motor-only** part (transit + approach + cut); the **camera-included leaf** is gated at **10 s, hard maximum 15 s**. Original 4 s verdicts stay visible. *Changed by the student 2026-12-22: the 10 s / 15 s limit is dropped; new rule: median at most 30 s per cut leaf, no leaf over 60 s (K7, `ros2_ws/sim_results/a5_camera/RULES.md`, amendment 5).* |
| D4 | Perception runs on the **laptop with the NVIDIA RTX 3050**; Jetson Orin Nano and Pi-4-perception references are removed from docs. |
| OctoMap | **Stock MoveIt OctoMap** (`moveit_ros_perception`, `occupancy_map_monitor/DepthImageOctomapUpdater`). No custom mapping code. |

Installed 2026-12-05 (apt, Humble): `behaviortree_cpp` 4.11.1, `moveit_ros_perception` 2.5.10, `moveit_servo` 2.5.10, `twist_mux` 4.3.0.
NOT available in apt: `behaviortree_ros2` (would need a source build: propose, do not do it in Phase 1).

## 2. Non-negotiables (from SYSTEM_OVERVIEW.md section 9 and the student)
- Approved gains unchanged (arm PIDs, drive PI/PID, steering PD); controller gates 1.5 rad/s, 2.0 rad/s2; goal 2 mm / 1 deg.
- Proven subsystems untouched: analytic IK plugin `greenhouse_arm/AnalyticArmIK` (36-41 us), M3d-cal pipeline (OMPL + CHOMP + calibrated DLS timing),
  `motors.yaml` single source of numbers, ESP32 firmware (t_exec = now + 30 ms, Hermite, re-base, 200 ms watchdog), `blade_controller`, MuJoCo + mirror renderer.
- CAD only: no new parts/sensors. Collision or filter-only geometry changes are allowed only as a proposal.
- Base parked at a station while the arm works. Moving the base is never a fix for an arm problem.
- Pass rules before runs; generated numbers only (scripts), never hand-typed metrics.
- **Phase 1 = design + draft pass rules only. No simulation, no colcon build of new packages, no edits inside `ros2_ws/src/`.**
- Laptop: NVIDIA GPU only, never the AMD iGPU; thermal rules of the `greenhouse-deployable-sim` skill. Phase 1 needs no heavy compute.

## 3. Interface names (all agents use exactly these; change only via the board, section 6)

| Interface | Name | Type | Owner |
|---|---|---|---|
| Planned arm motion | `/move_action` | moveit_msgs/action/MoveGroup | existing |
| Execute a planned path | `/execute_trajectory` | moveit_msgs/action/ExecuteTrajectory | existing |
| JTC goals | `/arm_controller/follow_joint_trajectory` | control_msgs/action/FollowJointTrajectory | existing |
| Servo output to JTC | `/arm_controller/joint_trajectory` | trajectory_msgs/JointTrajectory | S |
| Servo control | `/servo_node/start_servo`, `/servo_node/stop_servo` (+ pause/unpause) | std_srvs/srv/Trigger (verify in 2.5.10) | S |
| Servo drift | `/servo_node/change_drift_dimensions` | moveit_msgs/srv/ChangeDriftDimensions (verify) | S |
| Servo input | `/servo_node/delta_twist_cmds` | geometry_msgs/TwistStamped, frame `tcp` | S |
| Servo status | `/servo_node/status` | std_msgs/Int8 (verify) | S |
| Clear map | `/clear_octomap` | std_srvs/srv/Empty | O |
| ACM / scene changes | `/apply_planning_scene` | moveit_msgs/srv/ApplyPlanningScene | O |
| Shear | `/blade_controller/gripper_cmd` | control_msgs/action/GripperCommand | existing |
| Base velocity | `/cmd_vel_teleop` (teleop), `/cmd_vel_row` (row_drive) -> twist_mux -> `/cmd_vel` | geometry_msgs/Twist | D documents, B uses |
| Chassis hold | `/hold_chassis` twist_mux lock | std_msgs/Bool | B |
| Safety summary | `/safety/status` | B proposes the message | B |
| Drive between stations | `DriveSegment` action | B proposes `greenhouse_interfaces/action/DriveSegment` | B |
| Targets | `/cut_targets` | vision_msgs/Detection3DArray in `base_footprint` | existing |
| Close-range refinement request | proposed by S (service or action that returns a refined cut point from a fresh frame) | S | S |

Frames: `base_footprint`, `base_link`, `wrist_link`, `tool0` (flange on the pitch axis), `tcp` (shear cut point, z = approach),
`camera_color_optical_frame`. MoveIt group `arm` = chain base_link -> `tcp` today.
Blackboard keys (B owns the list): `needs_homing` (bool), `spray_enabled` (bool, false), `leaf` (target), `side`, `z_level`, `fault_reason`.

## 4. Arm ownership rule (all agents)
Exactly one commander of `arm_controller` at a time: Idle / PlannedMotion (MoveGroup, M3d-cal, Pilz) / ServoActive / Halted.
`stop_servo` before every planned motion; Servo only at the pre-cut standoff; SafeStop cancels JTC + MoveGroup goals and calls `stop_servo`.
`onHalted()` never starts a motion (non-blocking): the retract after a timeout is an explicit tree node (`RecoverRetract`), skipped when SystemHealthy failed.

## 5. Ownership of files (each agent writes only its own files, on its own branch)

| Agent | Branch / worktree | Writes |
|---|---|---|
| D docs | `a5/docs` | `docs/SYSTEM_OVERVIEW.md`, `docs/architecture/ros_system_diagram.*`, the dated Q4 RULES amendment, `docs/rnd/2026-12-05/DOCS_RECONCILIATION.md` |
| O OctoMap | `a5/octomap` | `docs/rnd/2026-12-05/OCTOMAP_DESIGN.md`, `docs/rnd/2026-12-05/drafts/octomap/*` |
| S A5 refinement | `a5/servo` | `docs/rnd/2026-12-05/A5_REFINEMENT_DESIGN.md`, `docs/rnd/2026-12-05/drafts/servo/*`, `ros2_ws/tools/a5_analysis/*` (pure analysis scripts) |
| B behavior tree | `a5/bt` | `docs/rnd/2026-12-05/BT_DESIGN.md`, `docs/rnd/2026-12-05/drafts/bt/*` (tree XML, node model, migration map) |

Each design note ends with **"Proposed pass rules (DRAFT)"** (IDs D*, O*, S*, B*) and **"Questions for the student"**. Pass rules go into
`ros2_ws/sim_results/a5/RULES.md` only after the student approves them (the reviewer consolidates).

## 6. Coordination board
Shared file (outside git, all worktrees): `/home/ahmednouh/.claude/jobs/1f25b3b8/tmp/a5_board.md`.
Append only, one entry per message: `## [time] FROM -> TO: subject` + 1-5 lines. Read it at the start, before every interface decision, and before you finish.
Interface questions to another agent go on the board (you may also try SendMessage to that agent if ListAgents shows it). Do not wait more than
a few minutes for an answer: assume the contract in section 3, write the assumption in your note, and move on.
