# Mobile base in MuJoCo: test rules (fixed 2026-11-22, before any run)

Scope: the mobile base as it runs in `teleop_sim.launch.py` (Track A: MuJoCo 4.0.1 + mujoco_ros2_control,
`ackermann_steering_controller` chained into `DifferentialEffortController`), steering `linkage` (CAD closed loop, one
stepper on the lead-screw nut), greenhouse soil μ 0.5, C_rr 0.10 (`joint_coulomb`), 5° ramp from x = 3 m.
Tank cases: empty (35.6 kg) and full (47.9 kg). Approved gains are used as they are; nothing is retuned.

These rules are written and committed before the runs. A rule is never changed after a run. Every result is reported
with its number, pass or fail.

## Sources of the predictions and limits

| id | source |
|---|---|
| [MM] | math model, `docs/Mathematical_Model_full.pdf` Eq. 1–2, Table 5 (= `VALIDATION_PLAN.md` §3): T_d = (M g sinθ + C_rr M g cosθ + M a) r; N_r = M g (cosθ (L − X)/L + sinθ H/L) + M a H/L |
| [T4] | sizing criteria, Mathematical_Model_full Table 4: continuous T_m ≤ rated (2.79 N·m); peak T_m ≤ 80 % of stall (0.8 × 11.6 = 9.28 N·m); motor ≥ 37.1 rpm at the continuous load; steering stepper ≤ 50 % of holding torque (0.26 N·m) |
| [SG] | SG775125000-60K line, `motors.yaml`: T ≤ 11.6 (1 − ω/8.69 rad/s) N·m at the gearbox output, n = 2, η = 0.85 |
| [V10] | the ±10 % rule of `VALIDATION_PLAN.md` §5 / `MUJOCO_BASE_PLAN.md` §7 for quantities the simulation computes itself |
| [ACK] | Ackermann kinematics (below) with L = 0.39 m, w = 0.28 m (`controllers_effort.yaml`) |
| [LK] | CAD linkage kinematics, `steering_linkage.py` / `tools/steering_linkage/linkage_analysis.json` |
| [CFG] | controller configuration: `max_wheel_accel` 3.88 rad/s² (= 0.4 m/s² / r), `reference_timeout` 0.5 s |
| [P] | **proposed** acceptance value. No project requirement exists; the value is set here, before the run, with its reason. The student may replace it. |

Ackermann [ACK]: a `/cmd_vel` (v, ω) gives the single-track angle δ = atan(ω L / v) and the commanded rear-axle radius
R_c = L / tan δ. Ideal wheel angles: tan δ_i = L / (R − w/2), tan δ_o = L / (R + w/2), i.e. cot δ_o − cot δ_i = w / L.
Measured radius: R = |v| / |ω| from `/ground_truth` (rear-axle frame) in the steady part of the turn.

## Tests, metrics and pass rules

Labels: **independent** = MuJoCo computes it (dynamics, contact); **by construction** = follows from an input, a
consistency check only; **reported** = no pass rule.

### A. Speed step response (flat; empty and full)
Why: the drive must reach and hold the row speed without overshoot (the arm cuts from a parked base, but the transit
between parking spots sets the cycle time), and the start-up acceleration is the sizing load of the math model.
Steps 0 → 0.2 m/s and 0 → 0.3 m/s forward, 0 → −0.2 m/s reverse (the row pattern reverses straight back).

| id | metric | pass rule | source | label |
|---|---|---|---|---|
| A1 | mean acceleration between 10 % and 90 % of the step | 0.4 m/s² ± 10 % | [MM], [V10] | independent (the reference ramp is [CFG], the tracking is not) |
| A2 | steady-state speed error (mean over the last 2 s of the hold) | ≤ 2 % of the command | [P]: half the ±5 % odometry budget E1 | independent |
| A3 | overshoot | ≤ 10 % | [P]: no requirement; 10 % keeps 0.3 m/s below the motor's no-load ground speed margin | independent |
| A4 | settling time to ±5 % of the command, from the step | ≤ ramp time v/a + 1.0 s | [P] | independent |
| A5 | rise time 10–90 % | reported (ideal ramp: 0.8 v / 0.4 m/s²) | | reported |
| A6 | mean axle torque while accelerating vs [MM] at the measured a | ± 10 % | [MM], [V10] | independent |
| A7 | rear axle load at rest, flat (FT sensors) | ± 10 % of [MM] (199.7 N empty, 336.3 N full) | [MM], [V10] | independent |

### B. 5° ramp climb (empty and full)
Why: the ramp is the peak load the motor was sized for, and the only case near the motor line.

| id | metric | pass rule | source | label |
|---|---|---|---|---|
| B1 | ground speed, steady climb (x 4.5–6.0 m) | 0.2 m/s ± 10 % | [SG] predicts 42 rpm > 37.1 rpm; [V10] | independent |
| B2 | axle torque, steady climb | ± 10 % of [MM] (6.72 / 9.04 N·m) | [MM], [V10] | independent |
| B3 | hill start (stop on the ramp, restart): mean axle torque while accelerating | ± 10 % of [MM] at the measured a | [MM], [V10] | independent |
| B4 | hill start: peak axle torque (50 ms mean) | ± 10 % of [MM] at a = 0.4 (8.19 / 11.02 N·m) | [MM] | consistency |
| B5 | every motor operating point (50 ms mean) below the SG775 line | T_m ≤ 11.6 (1 − ω_m/8.69) | [SG] | by construction (the controller clamps); reported as margin |
| B6 | peak motor torque | ≤ 9.28 N·m (80 % of stall) | [T4] | independent |
| B7 | continuous motor torque = flat cruise, full tanks | ≤ 2.79 N·m (rated) | [T4] | independent (the math model predicts 102 %: marginal) |
| B8 | motor speed at the continuous load | ≥ 37.1 rpm | [T4] | independent |
| B9 | rear axle load, static on the ramp and during the hill start | ± 10 % of [MM] (static 223.7 / 370.0 N; start at the measured a) | [MM], [V10] | independent |

### C. Rolling resistance, wheel loads, slip
Why: C_rr is the decisive unknown of the motor choice; the simulation must apply exactly the assumed C_rr, and slip
must stay small or the wheel odometry and the cut positions drift.

| id | metric | pass rule | source | label |
|---|---|---|---|---|
| C1 | axle torque, flat cruise 0.2 m/s | ± 10 % of C_rr M g r (3.60 / 4.84 N·m) | [MM] | by construction (joint Coulomb torque from the static loads) |
| C2 | slip s = 1 − v / (ω̄ r), flat cruise and steady climb | \|s\| ≤ 5 % | [P]: Gazebo T10 gave ≈ 3 % on the climb with Brixius-calibrated slip | independent |

### D. Ackermann steering (CAD linkage)
Why: the turning radius sets the row change in the headland; the linkage replaces ideal Ackermann, so its error
scrubs the tyres; the stepper must not lose steps; the right-turn dead point is a CAD limit.
Turns at 0.2 m/s, single-track command δ = ±5, ±10, ±15, ±20° (the ±20° inner-wheel envelope of the requirements),
plus ±30° (beyond the right-turn limit: tests the dead-point guard). Each turn: 8 s forward, then 8 s reversing on the
same arc (the robot returns near its start; reverse radius also measured).

| id | metric | pass rule | source | label |
|---|---|---|---|---|
| D1 | steady radius (ground truth) vs R_c = L / tan δ, \|δ\| ≤ 20°, left and right, forward and reverse | ± 10 % | [ACK], [V10] | independent |
| D2 | steady radius vs the radius of the measured kingpins (L / tan δ_bicycle) | reported (separates tyre slip from steering error) | | reported |
| D3 | kingpin angles in MuJoCo vs [LK] at the measured nut position | ≤ 0.5° | [P]: 0.5° = 1 % of R at 20° (the earlier check gave 0.01°) | independent (loop closure) |
| D4 | outer-wheel error of the linkage vs ideal Ackermann, \|δ_i\| ≤ 20° (analytic sweep and MuJoCo) | ≤ 1.0° | [P]: the best classical trapezoid of MASS_AND_DRIVETRAIN §6 reaches 1.18° at 20° | analytic + independent |
| D5 | steering step (0 → δ at 0.2 m/s): rise time 10–90 %, overshoot, settling time (±2 % or ±0.2°, whichever is larger) of the single-track angle | overshoot ≤ 5 %; settling ≤ t_profile + 0.3 s | [P]: t_profile = duration of the controller's trapezoidal nut reference (stepper speed/accel limits); 0.3 s ≈ 6 time constants of the 20 Hz loop | independent |
| D6 | nut tracking error vs the controller's trapezoidal reference (reconstructed offline with the same formulas) | reported in mm and in motor full steps (lead / 200) | the PD stands in for the stepper driver: its position error is not a step-loss predictor; step loss is judged by D7 | reported |
| D7 | stepper torque, peak over all steering steps: (a) F / (K η) (all through the screw, upper bound); (b) rotor inertia without screw loss: m_a a / K + (F − m_a a) / (K η) | (b) ≤ 0.26 N·m (50 % of holding) | [T4] | independent |
| D8 | dead-point guard: ±30° command | the nut never passes the coupler–crank dead point (16.10 mm right of straight ahead) and stays on the start branch (kingpins vs [LK] ≤ 0.5°); right-turn radius = [LK] radius at the stroke end ± 10 %; the left turn reaches 30° (radius ± 10 % of R_c) | [LK], [V10] | independent |

### E. Odometry (`/odom` of ackermann_steering_controller vs `/ground_truth`)
Why: the base parks per aisle area from odometry; the arm's targets are expressed from there.

| id | metric | pass rule | source | label |
|---|---|---|---|---|
| E1 | straight flat run (forward 0.2 and 0.3 m/s, reverse): position error / distance travelled | ≤ 2 % | [P]: within the slip budget C2 | independent |
| E2 | turn sequence (all D turns, ≈ 60 m of path): final position error / path length, final heading error | ≤ 5 % of path, heading reported | [P] | independent |
| E3 | ramp: odometry is planar, the climb shortens the projected path by cos 5° (0.4 %) | reported | | reported |

### F. Stopping
Why: the base must stop and stay stopped before the arm cuts (base-stays-still rule), also on the ramp and when the
command stream is lost.

| id | metric | pass rule | source | label |
|---|---|---|---|---|
| F1 | stop distance from 0.2 and 0.3 m/s with a zero command | ± 10 % of v²/(2 × 0.4) (0.050 / 0.1125 m) | [CFG] ramp, [V10] | independent |
| F2 | command loss (publisher goes silent at 0.2 m/s) | stops; time to \|v\| < 0.01 m/s ≤ 0.5 s timeout + v/0.4 + 0.5 s | [CFG] reference_timeout | independent |
| F3 | zero command on the 5° ramp for 4 s: roll-back | ≤ 5 mm | [P]: one tenth of the 50 mm cut approach margin of the look-then-move plan | independent |

### MuJoCo vs Gazebo (VALIDATION.md §6.13): reported, not a gate
T1 static loads, T2 start loads, T3 axle torques (flat start, 5° start mean and peak, steady climb), T7 speeds held.

## Run matrix
- `drive` scenario, tank empty and full: settle 3 s; reverse straight to make room; 0.2 m/s steps forward and
  back; 0.3 m/s steps; command-loss stop; climb at 0.2 m/s; stop and hold 4 s on the ramp at base_link x = 6 m (steady-climb window 4.5–6.0 m); hill start to x = 9 m; stop.
- `steer` scenario, tank full and empty: settle; for each δ: straight 1 s, turn forward 8 s, stop, reverse on the arc
  8 s, straight reverse 1 s, stop.
- Logged at the sim rate where published: `/ground_truth`, `/odom`, `/joint_states` (position, velocity, effort),
  `/ft/rear_*_wheel_joint`, `/ackermann_steering_controller/controller_state`, and the published `/cmd_vel`.

## Analysis conventions
- Times are sim time (`use_sim_time`). Motor torque T_m = axle torque / (n η); motor speed ω_m = n ω̄_wheel.
- Axle torque = sum of the two rear wheel joint efforts (actuator force), which excludes the wheel joints' own
  Coulomb rolling torque; the total resistance at the ground is checked in C1 against C_rr M g r because the
  controller's speed loop supplies it.
- Rear axle load from the FT sensors as in `tools/checks/mujoco_slip/ros_drive_check.py`.
- Every number in tables and in SUMMARY.md is generated from `results.json` by script.
