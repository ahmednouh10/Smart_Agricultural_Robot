# Plan: re-simulating the mobile base in MuJoCo (rolling resistance from the contact model)

Status: PLAN ONLY, nothing executed (student request, 2026-11-18). Pass rules in §6 are fixed before any run; any later
change is added as a dated, labelled amendment.

## 1. Purpose and scope

**Why MuJoCo for the base (student decision, 2026-11-18).** MuJoCo's contact model has a rolling-friction term. Gazebo
Classic (ODE), used so far, has none, so rolling resistance was imposed as a fixed Coulomb friction torque
C_rr · N_i · r on each wheel joint, with N_i the static load (`sim.launch.py`, `wheel_friction()`).

That approximation has three consequences:
- The torque does not follow load transfer (5° slope, acceleration, drawbar pull, unequal grip).
- It does not change with the real normal force when a wheel is unloaded.
- Several Gazebo comparisons are therefore *by construction*, not independent (VALIDATION.md §6.13: T3 flat cruise,
  T5 wheel torque, T7 motor torque).

In MuJoCo, rolling resistance comes from the wheel–ground contact, proportional to the actual normal force at every
step.

**Goal.** Re-run the base validation (VALIDATION_PLAN.md T1–T8, T9, C1–C3) with:
- the same robot model;
- the same controllers (`ackermann_steering_controller` chained into `DifferentialEffortController`);
- the same motor data and the same pass rules;
- MuJoCo as the physics engine, through `mujoco_ros2_control`.

Each result is compared:
1. with the analytical model: the pass/fail check;
2. with the Gazebo result: reported, not a gate.

**Out of scope:**
- the arm (it stays on the existing Gazebo baseline; perception and arm work go to Isaac Sim on a GPU machine);
- Nav2 and row following;
- T10 (ODE force-dependent slip calibrated to Brixius: there is no equivalent ODE slip parameter in MuJoCo; see §9);
- real hardware.

## 2. Fixed inputs (unchanged from VALIDATION_PLAN.md §2)

- **Robot model:** the URDF generated from the CAD (`greenhouse_robot.urdf.xacro`): the same links, joints, masses,
  inertias and limits. CAD-only rule: no joint, part or sensor is added.
- **Motor data:** `motors.yaml`: SG775 drive (`drive:=sg775`), ideal source (`drive:=ideal`) for T1–T4, steering stepper.
- **Tuned parameters:** μ (0.5 default), C_rr = 0.10, controller gains (`controllers_effort.yaml`, base part), the speed
  ramp of 0.4 m/s². No retuning without the student's approval.
- **Tank fill:** `tank_fill` 0 and 1, as before. The MJCF is regenerated per fill.
- **Slope:** tilted gravity, as before.

## 3. Phase 0: feasibility checks (read-only plus installs; installs need the student's approval)

Each item must be answered before Phase 1. Its answer is written into §10 with the source.

| # | Question | How it is checked | If no |
|---|---|---|---|
| F1 | Is `ros-humble-mujoco-ros2-control` installable? (Not found in the local apt index on 2026-11-18; the index may be stale.) | `apt update` + `apt-cache policy` (approval: system change); else a source build in the workspace | Source build; if that fails, stop and report |
| F2 | Does its hardware interface expose **effort** command interfaces and run **chained** controllers (`ackermann` → `DifferentialEffortController`)? | Its docs and source; a minimal 1-joint effort test | Stop. Fallback (student decision): a standalone MuJoCo loop with the controller logic ported. The controllers would then no longer be identical, which lowers the value of the comparison |
| F3 | Rolling friction semantics: confirm in the **official** MuJoCo XML reference that `condim="6"` plus the third `friction` coefficient bound a rolling torque = μ_roll · N, with μ_roll a length | Official docs (`geom/friction`, `condim`) + the M0 controls (§5) | Rework the mapping in §4.3 |
| F4 | Friction combination: MuJoCo combines two geoms' friction by **maximum** by default (Gazebo/ODE took the minimum). Confirm, and choose explicit `<contact><pair>` or `priority` so that each tyre–ground pair has exactly the intended μ and μ_roll | Official docs + a static test with mismatched μ | Must be solved before T4/T8 |
| F5 | Measurement: normal force per wheel, axle torque, ground-truth pose and speed. Available as `ros2_control` state or sensor interfaces, or MJCF sensors published by the plugin? | Plugin docs; a test publish | Read `mjData` contact forces via a small plugin-side or offline tool (to be designed) |
| F6 | URDF → MJCF route: is there a supported converter in the package, or MuJoCo's own URDF compiler (meshes, inertias, mimic joints)? | Docs; convert once and run the mass/inertia check of §4.1 | Write the generator ourselves (§4) |

## 4. Phase 1: the MuJoCo model (generated, never hand-edited)

New package `greenhouse_robot_mujoco` (MJCF generator, launch, config) and `tools/mujoco_base/` (tests, analysis).

**4.1 Generator.** A script writes the MJCF from the expanded URDF (the same xacro arguments, per tank fill):
- bodies, joints, limits, masses, inertias and centres of mass are copied;
- a check script compares URDF and MJCF and **must** agree to 1e-6 on every mass, inertia element and COM;
- the result is recorded in the run log.

**4.2 Actuators.**
- One `motor` (torque) actuator per driven joint: the two rear wheels and the two kingpins.
- Arm joints get torque actuators so the arm holds its home pose under its own controller. The arm stays in the
  model, because its mass and centre of mass matter for the wheel loads.
- `ctrlrange` = the URDF effort limits, which come from `motors.yaml`.
- The torque–speed limits are still applied in `DifferentialEffortController`, exactly as in Gazebo.

**4.3 Wheel–ground contact.**

| Quantity | Gazebo (now) | MuJoCo (plan) |
|---|---|---|
| Sliding friction | μ on tyre and soil, minimum taken | μ per tyre–ground pair (explicit, F4) |
| Torsional friction | patch radius 0.02 m | second friction coefficient = μ · 0.02 · 3π/16 (same ODE formula), `condim="6"` |
| Rolling resistance | joint friction torque C_rr · N_static · r | contact rolling coefficient μ_roll = C_rr · r = 0.10 × 0.103 = 0.0103 m. Wheel-joint `frictionloss` = 0, so it is **not double counted** |
| Contact stiffness, damping | kp = 5e5 N/m, kd = 3000 N·s/m | `solref` in direct mode (negative values = stiffness, damping), if F3/F6 confirm it; else the time-constant form matched to the same values |

**4.4 Solver.**
- Timestep 1 ms, the same as Gazebo; `controller_manager` at 1000 Hz.
- Integrator, cone type (elliptic for anisotropic sliding) and iterations are recorded.
- C1 checks the step size.

**4.5 Slope.** `<option gravity>` tilted by 5°, as in Gazebo.

## 5. Phase 2: integration, then the controls that must pass before any T-test

**Integration:**
- the launch file starts `mujoco_ros2_control` with the base part of `controllers_effort.yaml` (unchanged), the same
  `motor_setup()` drive data, `robot_state_publisher` and the spawners;
- the stale-simulation guard and the shutdown-on-failure handler, as in `sim.launch.py`;
- live parameter values are read at the start of each run (runtime provenance) and logged.

**Positive and negative controls (gate for Phase 3):**
- **M0a static loads:** robot at rest, flat. N_r and N_f must match T1 within ±10 %. This checks the model transfer.
- **M0b rolling resistance, positive control:** steady tow (or drive) at 0.2 m/s on the flat with the ideal source.
  Total resistance force = C_rr · M · g within ±10 %, empty and full.
- **M0c rolling resistance, negative control:** the same run with μ_roll = 0. The resistance must drop to below 10 % of
  M0b's. This shows the effect comes from the contact parameter and nothing else (no hidden joint friction, no
  double counting).
- **M0d load following (the new evidence):** 5° start. The rolling torque on each wheel must follow its measured
  normal force (torque / (N · r) = C_rr within ±10 % on each wheel). In Gazebo this is impossible by construction.

If M0a–M0c fail, stop: no T-test is run, and the failure is reported with its data.

## 6. Pass rules (fixed before the runs, 2026-11-18)

The rules of VALIDATION_PLAN.md §5 and §11, unchanged:
- independent quantities within **±10 %** of the analytical model;
- the T4 traction threshold within **one μ step (0.02)** of the traction-only prediction;
- T9 DP_max and ΔN_r within ±10 %;
- numerical checks (C1–C3) change by less than **2 %**; C3 threshold within one μ step.

Labels as before:
- **independent**, **by construction**, **consistency**, **sizing value**.
- Quantities that were *by construction* in Gazebo because of the joint-friction rolling resistance (T3 flat cruise,
  T5 wheel torque, T7 motor torque) are re-labelled **independent** in MuJoCo and judged by the ±10 % rule.

**MuJoCo vs Gazebo:** reported for every quantity (difference in %), **not** a pass/fail gate. Differences above 10 %
are explained in the report (contact model, rolling resistance, friction combination).

## 7. Phase 3: the test matrix (same runs as Gazebo)

| Test | MuJoCo runs | Note |
|---|---|---|
| T1 static loads | empty, full × 0°, 5° | |
| T2 load transfer, 5° start | empty, full | |
| T3 required axle torque | flat cruise, flat start, 5° start, 5° steady; empty, full | flat cruise now independent |
| T4 traction threshold on 5° | μ 0.40 → 0.10 in 0.02 steps, empty, full (32 runs) | needs F4 |
| T5 paper E1, 120.8 s | SG775, empty, full, μ 0.4 | wheel torque now independent |
| T6 paper E2, constant motor torque | SG775 rated torque, μ 0.5 / 0.4 / 0.3 | a = (nηT/r − C_rr M g)/M now independent of how C_rr is applied |
| T7 SG775 operating points | flat cruise, 5° start and climb; empty, full | motor torque now independent |
| T8 open differential, low grip | full, μ_low 0.15 and 0.10, other tyre 0.5 | needs F4 (per-tyre μ) |
| T9 drawbar pull | ideal source μ 0.3/0.4/0.5, empty, full; SG775 μ 0.4 | rolling resistance under drawbar load transfer: new evidence |
| C1 step size | 0.5 ms vs 1 ms, 5° start, full | |
| C2 repeatability | 3 × 5° start, full | MuJoCo is deterministic: identical results expected; any spread is reported as a finding |
| C3 contact stiffness | ½ and 2 × the stiffness, T4 threshold, empty | |

Recorded per run: joint states (with effort), ground truth, wheel normal forces (F5), controller references, live
parameters, and the MJCF hash and git commit.

## 8. Phase 4: report and deliverables

- `sim_results/mujoco_base/`: summary JSON and figures (raw arrays ignored by git, as before).
- A report addendum, or a separate PDF built by a script (no hand-typed numbers):
  - a three-way table (model / MuJoCo / Gazebo), mirroring VALIDATION.md §6.13;
  - the M0 controls;
  - a section on what changed because rolling resistance now follows the load.
- Commits: this plan (pass rules) **before** the first run; the results after.

## 9. Known limitations (stated before the runs)

- **T10 is not repeated.** MuJoCo has no ODE force-dependent slip. MuJoCo's soft contact gives a different gradual-slip
  behaviour, which would need its own calibration to Brixius (a separate decision).
- **The rolling coefficient is still an input** (C_rr = 0.10, VALIDATION T11). MuJoCo changes *how* it acts (load
  following), not *what* it is. The field towing test remains the real validation.
- MuJoCo's soft contact and Gazebo's ODE contact differ. Disagreement between the two engines is evidence about the
  engines, not automatically about the robot.
- Tyre deformation, soil sinkage and bulldozing (Bekker) are modelled by neither engine.

## 10. Phase 0 answers (filled in during execution)

| # | Answer | Source | Date |
|---|---|---|---|
| F1–F6 | (open) | | |

## 11. Decisions needed from the student before Phase 1

1. **Install approval:** `ros-humble-mujoco-ros2-control` (apt, after `apt update`, or a source build) and the Python
   `mujoco` package (for the generator and offline checks).
2. **Rolling-coefficient mapping** μ_roll = C_rr · r = 0.0103 m (§4.3): accept?
3. **Fallback if F2 fails** (no chained effort controllers on Humble): port the controller logic to a standalone MuJoCo
   loop, or stop?
4. **T10:** skip, as planned, or plan a separate MuJoCo slip calibration?
