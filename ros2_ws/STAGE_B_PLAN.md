# Stage B: MoveIt Inverse Kinematics, Planners and Execution (Plan and Fixed Pass Rules)

**Status:** pass rules fixed on 2026-11-14, BEFORE any Stage B run. They are not to be changed after the results are known.
**Scope:** compare the IK solvers and planners discussed with the student, on the CAD-only arm, then execute the chosen pipeline in Gazebo.
**Reference solution:** the analytic IK, `tools/arm_ik.py` (verified in A0 to 5e-16 m).
**Reference text:** Modern Robotics, Ch. 6 (IK), Ch. 9 (time scaling) and Ch. 10 (planning).
**Configuration:** `greenhouse_robot_moveit_config/config/*`. Every tuning value that is not derived is marked ASSUMED in its file.

## 1. What is compared

| Group | Variant | Config |
|---|---|---|
| IK | Analytic (reference, not in MoveIt) | `tools/arm_ik.py` |
| IK | KDL, position-only, equal joint weights (current default) | `kinematics.yaml` |
| IK | KDL, position-only, pitch weight 0 (pitch frozen at the seed = the requested pitch) | `kinematics_kdl_pitchlock.yaml` |
| IK | pick_ik, position-only | `kinematics_pick_ik.yaml` |
| IK | pick_ik with orientation (rotation_scale 0.5, reachable goal orientation) | `kinematics_pick_ik_orient.yaml` |
| Planner | Direct: analytic joint goal + straight joint line (the Stage A method) + collision check | harness |
| Planner | Pilz PTP | `pilz_industrial_motion_planner` |
| Planner | OMPL RRTConnect | `ompl` |
| Planner | CHOMP (standalone, quintic-spline start) | `chomp` |
| Planner | OMPL RRTConnect + CHOMP post-processing (`chomp/OptimizerAdapter`) | `ompl_chomp` |
| Planner | Hybrid: Pilz PTP, else CHOMP, else OMPL+CHOMP, else OMPL | harness |
| Approach | Pilz LIN, 30 mm along the blade direction, pre-cut to cut | `pilz_industrial_motion_planner` |

- **IK goals:** every goal is (x, y, z, pitch); the tool yaw is not free.
- **Planner goals:** joint goals from the analytic IK. This avoids 6-D poses (MR Ch. 6; see B1).
- **Time scaling:** MoveIt's TOTG for every planner except Pilz, which uses its own trapezoidal profile.
- **Not compared:** Ruckig jerk smoothing. Our `joint_limits.yaml` has no jerk limits, and adding them would be a new assumption.

## 2. Scene (planning scene, frame base_footprint)
Built from the greenhouse generator parameters (`models/greenhouse/params.json`); no number is typed in the harness. The robot is at the aisle centre.
- Raised beds: 0.15 m high, from |y| = 0.35 m outwards.
- Stems: cylinders r = 8 mm, 0.45 m apart, on the plant lines at |y| = 0.50 m, up to the tallest plant (0.81 m).
- Neighbouring leaves: thin plates 0.14 × 0.06 × 0.004 m, three per stem, seed 11. Heights 0.35–0.80 m; they point towards the aisle within ±40°.
- **Cut targets:** 30 cut points, seed 13, 0.06–0.12 m in front of a stem towards the aisle, z 0.40–0.80 m. Pitch is chosen from {−0.3, 0, 0.3} rad. Each target must be IK-reachable with |sin φ| ≥ 0.2, and both the cut and the pre-cut state must be collision-free in the scene; otherwise it is redrawn and the count of discarded draws is reported.
- The target leaf itself is not in the scene: it is the object being cut.
- Start state: the SRDF `home` pose with lift 0.2 m.

## 3. Tests and pass rules

### B1: IK solvers (move_group `/compute_ik`, mock hardware)
- **Targets:** 200 reachable targets (seed 5, |sin φ| ≥ 0.2, pitch within ±1 rad).
- **Seed:** `home`, with the pitch set to the target pitch (this matters only for pitch-lock).
- **Request timeout:** 0.05 s.
- **Metrics:** success rate, TCP position error, pitch error vs the requested pitch, elbow branch, and solve time (client wall time; the analytic IK is timed in-process).
- **Pass, for use with pitch-controlled cutting:** success ≥ 95 %; position error ≤ 1 mm; pitch error ≤ 1° for ≥ 95 % of the targets.
- Position-only variants are expected to fail the pitch rule. Their pitch drift is reported as the finding.

### B2: planners, scene goals (`/plan_kinematic_path`, mock hardware)
- **Requests:** each planner plans start → pre-cut for the 30 targets, planning time budget 5 s, scaling 1.0.
- **Metrics:** success; planning time; trajectory duration; joint path length; TCP path length; peak joint jerk of the time-parameterised trajectory (third difference); repeatability (the same request twice, relative difference in joint path length).
- **Collision check:** each returned path is re-checked at 2 cm joint resolution against the scene (`/check_state_validity`). It must be collision-free, or the plan counts as failed.
- **Pass:**
  - a planner *qualifies* if success ≥ 90 % and median planning time ≤ 1.0 s;
  - it is *deterministic* if the repeat difference is ≤ 1 % for every goal;
  - the hybrid pipeline must reach ≥ 95 % success.

### B2-LIN: final approach
- **Request:** Pilz LIN from the pre-cut to the cut pose (30 mm), for the targets where the pre-cut pose is reached.
- **IK used inside LIN:** each kinematics variant that passes B1. If none passes, KDL pitch-lock and pick_ik-orient are both run and labelled.
- **Metrics:** success; maximum TCP deviation from the straight line; pitch drift; tool-yaw change. The yaw change is a property of the arm: the yaw is coupled to the position.
- **Pass:** deviation ≤ 1 mm and pitch drift ≤ 1° for every successful LIN, and LIN success ≥ 80 %.

### B3: execution in Gazebo (effort mode)
- **Trajectories:** the hybrid-pipeline trajectories (pre-cut, then LIN) for 10 targets, sent to `arm_controller`.
- **Metrics:** the same as Stage A A2, plus the final TCP error from Gazebo ground truth.
- **Pass:** the A2 motor rules (steppers ≤ 50 % of holding torque and ≤ 300 rpm commanded; servo ≤ 80 % of stall), and final TCP error ≤ 2 mm.

## 4. Evidence labels
- **Independent:** the analytic IK vs the numerical solvers; Gazebo ground truth vs the planned TCP.
- **Not modelled:** plant compliance (leaves and stems are rigid in planning); real sensing (the scene is given, not perceived); stepper electromagnetics.

## 5. Outputs
`sim_results/stage_b/*.json` and figures, `tools/stage_b/*`, and `STAGE_B.md`, generated from the JSON with no hand-typed numbers.
