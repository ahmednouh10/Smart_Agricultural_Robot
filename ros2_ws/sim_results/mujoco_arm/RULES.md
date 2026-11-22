# MuJoCo arm tests: tests, metrics and pass criteria (fixed before the runs)

**Fixed:** 2026-11-22, BEFORE any MuJoCo arm run. Not to be changed after the results are known; any later change is
added as a dated amendment below, labelled as made after the results.
**Scope:** the arm only (lift_joint, shoulder_joint, elbow_joint, wrist_pitch_joint) in MuJoCo 4.0.1, Track A
(`mujoco_ros2_control`, its own `ros2_control_node`), reproducing the Gazebo arm tests (STAGE_A_PLAN.md,
COMPARISON_PLAN.md S3, singularity line-deviation checks) and adding step responses.
**Reference:** Modern Robotics (Lynch & Park) Ch. 4 (FK), 8 (dynamics), 9 (time scaling), 11 (control).

## 1. Model and controller under test (nothing retuned)

- **Plant:** MJCF from `greenhouse_robot_mujoco/scripts/generate_mjcf.py --track A --arm effort` (new opt-in flag):
  the CAD-only URDF (masses, inertias, joint damping, limits) with MuJoCo `motor` actuators on the four arm joints,
  force range = URDF effort limit (from motors.yaml). Shear: right blade held by its existing position actuator (not
  tested), left blade mimics it. Tanks empty (as Gazebo Stage A / S3), flat ground, tyre mu 0.5, C_rr 0.10.
- **Base:** free body on its wheels (realistic reactions of the arm on the base), ZERO drive command (rear-wheel and
  steering-nut actuators get 0 effort; no base controller runs). Project rule: the base stays parked while the arm
  works. The only resistance to base motion is the wheel-joint rolling resistance of the model. Base displacement is
  measured (/ground_truth) and reported; it is not corrected.
- **Controller:** `arm_controller` = joint_trajectory_controller (Humble 2.54), effort command, gains and
  constraints copied unchanged from `greenhouse_robot_bringup/config/controllers_effort.yaml` (APPROVED; not retuned),
  controller_manager 1000 Hz, MuJoCo timestep 1 ms. Only measurement change: `state_publish_rate` 1000 Hz (the
  published controller state; it does not enter the control law). If MuJoCo needs different gains, a proposal is
  reported, not applied.
- **Limits (sized envelope, kept):** 1.5 rad/s, 2.0 rad/s² (shoulder, elbow), 2.0 rad/s, 3.0 rad/s² (pitch),
  0.04 m/s, 0.1 m/s² (lift), from joint_limits.yaml / tools/arm_model.py MOTION.
- **Gates:** goal tolerance per joint (controllers_effort.yaml): lift 0.002 m, shoulder 0.00358 rad, elbow 0.00554 rad,
  pitch 0.01276 rad (= 2 mm at the TCP per joint lever; pitch ≤ 1°), goal_time 2.0 s, transit path tolerance not
  checked. Cut approach only: per-goal path tolerance lift 0.005 m, shoulder 0.00895, elbow 0.01384, pitch 0.0319 rad
  (5 mm per joint lever) and the same goal tolerances (cut_tolerances.yaml).

## 2. Measurement

- **Joint states:** `/joint_states` (joint_state_broadcaster, every controller update). Effort = MuJoCo
  `qfrc_actuator` of the joint, i.e. the applied actuator force after the force-range clip.
- **Reference and command:** `/arm_controller/controller_state` (reference = the controller's interpolated
  trajectory, output = commanded effort before the clip).
- **TCP:** forward kinematics of the measured joint positions (`tools/arm_ik.py`). Valid as ground truth because
  MuJoCo uses joint coordinates (no joint-constraint drift); this is proven by check V1 (below). Expressed in
  base_link / base_footprint as in Gazebo. **World-frame TCP** = /ground_truth base pose ∘ FK(q), compared with the
  target fixed in the world at the base pose at the start of that target's move: it includes base drift.
- **Motor-side torque** (Stage A rule, unchanged): steppers τ_m = |τ|/(i η) + J_r i |q̈_cmd| (lift: |F| lead/(2π η) +
  J_r (2π/lead) |ẍ_cmd|), effort low-passed at 20 Hz (2nd-order Butterworth, zero phase), J_r = 5.4e-6 kg m².
  Commanded motor speed from the commanded joint velocity.
- **Saturation:** time with |applied effort| ≥ 0.999 × URDF effort limit; also the peak |commanded| / limit.

## 3. Validity checks (must pass, otherwise the affected results are flagged invalid)

| # | Check | Pass |
|---|---|---|
| V1 | FK identity: MuJoCo `tcp` site in base_link vs `arm_ik.fk(q)` for 2000 random joint vectors (offline, MuJoCo 4.0.1 venv) | max position error ≤ 1e-9 m, pitch ≤ 1e-9 rad |
| V2 | Generator default unchanged: `--track A --tank-fill 1`, `--track A --world greenhouse`, `--track B --tank-fill 1` before vs after the change | byte-identical |
| V3 | Per-goal tolerance is enforced (positive control, as tools/checks/tol_positive_control.py): M3d-cal target 3 approach with real cut tolerances, then with an impossible 1e-5 path tolerance | real → 0 (SUCCESSFUL), impossible → −4 (PATH_TOLERANCE_VIOLATED) |
| V4 | Control rate: joint_state samples per simulated second during the runs | mean ≥ 990 Hz; real-time factor reported |

## 4. Tests, metrics, pass criteria

### T1 Step response per joint (characterisation of the closed loop)
- **Poses:** lift (0.20, 0, 0, 0); shoulder (0.20, 0, 0.2, 0) (arm extended); elbow (0.20, 0, 0, 0); pitch (0.20, 0, 0.5, 0).
- **Steps:** small = +5 mm (lift), +0.05 rad (revolute); large = +0.10 m (lift), +0.5 rad (revolute); each step out and back
  (16 steps). Reference: one trajectory point (positions only) at time_from_start = 1 ms (one control period: a step);
  4 s recorded per step.
- **Metrics:** rise time 10–90 %, percent overshoot, 2 % settling time (band 2 % of the step), steady-state error (mean
  of q − q_ref over the last 0.5 s), time to enter and stay in the goal tolerance, peak effort / limit, saturation time.
- **Pass (per step):** |steady-state error| ≤ the joint goal tolerance, AND the controller reports SUCCESSFUL (inside the
  goal tolerance within goal_time = 2.0 s). Rise time, overshoot and settling time are reported only (no project
  requirement exists). Large steps exceed the sized envelope on purpose: motor rules are NOT applied to steps.

### T2 Smooth trajectory tracking (= Gazebo A2 moves)
- **Moves:** the five Stage A moves (lift 0.02→0.40 m; shoulder −1.2→+1.2 rad; elbow −1.5→+1.5; pitch −1.2→+1.2; all four
  joints), synchronised trapezoid at the design limits, 20 ms samples with positions, velocities, accelerations; 3 s
  after the end. Added: the "all" move with a quintic time scaling (MR §9.2), duration per amendment A1 (§7).
- **Metrics:** peak and RMS tracking error (q − reference) during the move, final error (mean of the last 0.5 s),
  overshoot, 2 % settling after the end, peak motor-side torque (% holding / % stall, % rated), commanded rpm, peak effort
  vs the RNE model (`arm_model.inverse_dynamics` + URDF damping along the command).
- **Pass:** final error ≤ goal tolerance (every moving joint); steppers ≤ 50 % holding and ≤ 300 rpm commanded; MG995
  ≤ 80 % stall (Stage A rule A2). Model rule (as A2): |sim peak − model peak| ≤ max(10 % model peak, 2 % effort limit),
  reported PASS/FAIL per joint (it FAILED for the shoulder in Gazebo).

### T3 Static holding (= Gazebo A1, level cases)
- The six level poses of A1; 3 s settling, mean effort over 1.5 s vs `arm_model.inverse_dynamics(q, 0, 0, g)`.
- **Pass:** |τ_sim − τ_model| ≤ max(5 % |τ_model|, 1 % of the effort limit), all 24 joint checks. The six 5° tilt
  cases of A1 are NOT run (the base is free on the ground; a tilted gravity would move it). MG995 holding ≤ 50 % stall.

### T4 Tool to a point (= Gazebo A3)
- The same 12 targets (seed 3), analytic IK goal, synchronised trapezoid at the design limits, 3 s + 0.5 s settling.
- **Pass:** TCP error ≤ 2 mm and pitch error ≤ 1° for every target (base frame); per-joint final error ≤ goal tolerance
  reported. World-frame error (with base drift) reported.

### T5 Task set: cut approach and transit (= Gazebo comparison S3, replayed plans)
- **Trajectories:** the saved MoveIt plans of `sim_results/comparison/compare.json` (no re-planning):
  - **M2b.2** = MoveIt with the analytic IK plugin (default config): S1 move (OMPL + CHOMP, transit) + Pilz LIN
    approach (30 mm), all its 25 feasible targets;
  - **M3d-cal** = main method (analytic IK, OMPL + CHOMP move, calibrated DLS approach): all its 29 feasible targets,
    including the near-full-reach targets 0, 12, 18, 20.
- **Execution per target (as exec_compare.py):** home (trapezoid, 2 s settle) → move with the controller default
  tolerances (+1.0 s) → approach with the per-goal cut tolerances (+3.0 s). Positions, velocities, accelerations sent.
- **Metrics:** controller result per segment; final TCP and pitch error (mean of the last 0.1 s); per-joint final error;
  approach line deviation (max and RMS distance of the TCP from the line pre-cut → cut, as
  tools/singularity/gazebo_m1_target.py); TCP path error = |FK(reference) − FK(q)| (max, RMS) per segment; motor loads;
  base displacement; world-frame final error.
- **Pass per target:** both segments SUCCESSFUL, AND R4 (final TCP ≤ 2 mm, pitch ≤ 1°), AND every joint within its goal
  tolerance, AND R5 (Stage A motor rules). A method passes T5 if every executed target passes.
- **R3 in execution** (line deviation ≤ 1 mm): reported PASS/FAIL per target; not part of the T5 verdict, as in the
  Gazebo reports (the controller gate is 5 mm per joint; R3 is a planning requirement, Gazebo measured 3–4 mm near
  full reach).

### T6 Sequential transit (= comparison S2)
- M2b.2 S2: the 29 pre-cut(i) → pre-cut(i+1) transitions, executed in sequence (controller default tolerances, +1.0 s
  each), starting from pre-cut(0) reached by a trapezoid; transitions that were not found are bridged by a trapezoid and
  not scored.
- **Pass per transition:** SUCCESSFUL, every joint within the goal tolerance at the end, R5.

### T7 Torque and force vs motor limits (all tests)
- Per joint and test: peak motor-side torque in % of holding (steppers) / stall (servo) and in % of the rated value of
  motors.yaml, peak commanded effort / limit, saturation time.
- **Pass:** saturation time = 0 in the design-envelope motions (T2–T6); this follows from R5 (≤ 50 %) and is reported
  separately. Steps (T1): reported only.

### T8 Comparison with Gazebo
- Where a Gazebo number exists (stage_a.json A1/A2/A3; comparison/exec.json S3 targets 1–10 for M2b.2 and M3d-cal;
  singularity/gazebo_M3d-cal_targets.json targets 0, 12, 18, 20): both values, the difference, and whether the
  PASS/FAIL verdict is the same. Two different physics engines: no agreement threshold is set; the comparison is
  reported, not graded.

## 5. Outputs
- `results.json` (all numbers), `tables/*.csv` and `tables/*.tex` (booktabs, generated from results.json),
  `figures/*.pdf|png` (300 dpi), `SUMMARY.md`, raw traces `raw/*.npz`.
- Scripts: `ros2_ws/tools/mujoco_arm/`. Launch: `greenhouse_robot_mujoco/launch/arm_sim.launch.py`.

## 6. Not modelled (limits of this evidence)
- Stepper electromagnetics (pull-out curve, resonance, step loss), belt compliance, backlash, joint friction (zero in
  the URDF). The motor rule is a margin, not a step-loss simulation (as Stage A).
- Same URDF inputs as the RNE model: a match checks frames and solver chain, not the masses.
- Track A: the controller loop sleeps on simulation time while the physics thread paces itself; the update rate is
  therefore measured (V4), not assumed.

## 7. Amendments

**A1 (2026-11-22, BEFORE any run; found while writing the driver).** The quintic "all" move of T2 is NOT given the
trapezoid's duration: a quintic of that duration (8.65 s for the lift's 0.33 m) peaks at 1.875 Δ/T = 0.072 m/s on the
lift, 79 % above its 0.04 m/s limit (536 rpm commanded > 300 rpm), so it would fail R5 by construction. Its duration
is the shortest that keeps every joint within the sized velocity and acceleration limits:
T = max_j max(1.875 |Δ_j| / v_j, sqrt(5.7735 |Δ_j| / a_j)) (quintic peak velocity 1.875 Δ/T, peak acceleration
5.7735 Δ/T²). Everything else is unchanged.

**A2 (2026-11-22, after a FAILED first attempt, before any valid result).** First attempt (groups a1, steps, part of a2)
discarded as invalid: the Python recorder (three 1 kHz subscriptions) fell ~5 s behind the simulation, so the driver
started trapezoids and steps from a 5 s old joint state (the controller then jumped to that stale point), and ~1 % of
samples were dropped at the full subscriber queue. No metric of that attempt is used. Changes (measurement only; plant,
controller, gains, tests and pass criteria unchanged):
- the controller state is published at 100 Hz (state_rate:=100) instead of 1000 Hz; the reference is interpolated
  linearly between its 10 ms samples (error ≤ a h²/8 = 2.5e-5 rad at 2 rad/s², i.e. ≤ 0.014 mm at the TCP); the
  "peak |command| / limit" is therefore sampled at 100 Hz;
- /ground_truth is read raw and only every 10th message (100 Hz) is decoded;
- every goal and every state read first waits until the recorded joint state has caught up with the simulation clock
  (≤ 5 ms); the measured lag is saved with each group.
- V4 is evaluated as written (joint_state samples per simulated second); the number of samples missing from both
  joint_states and the controller state is no longer an upper bound of missed updates at 100 Hz, so missed updates are
  bounded by the 1 ms-gap analysis of joint_states alone.
