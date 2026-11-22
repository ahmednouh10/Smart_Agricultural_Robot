# Mobile base in MuJoCo: validation summary (2026-11-22)

Rules, metrics and pass criteria: `RULES.md` (fixed and committed before the runs). All numbers below are generated from
`results.json` by `tools/mujoco_base/make_tables.py`. Runs: 4 (drive and steer scenarios, tanks empty and full), MuJoCo
4.0.1 + mujoco_ros2_control, approved gains unchanged, real-time factor 1.000–1.000.
Model identity: the MJCF generated at launch is byte-identical between the drive and steer runs of each tank
(sha256 empty b9aa60c3689a, full 5f73cb95fa62…: identical); total mass 35.60 / 47.92 kg.
Result count: **230 PASS, 12 FAIL**, 99 reported values.

## Kinematics used (Ackermann, rear-axle reference)
- Command → single-track angle: δ = atan(ω L / v); commanded radius R_c = L / tan δ (L = 0.39 m).
- Ideal wheel angles: tan δ_i = L / (R − w/2), tan δ_o = L / (R + w/2), i.e. cot δ_o − cot δ_i = w / L (w = 0.28 m kingpin track).
- Measured radius R = |v_rear| / |ω_z| from the free-joint ground truth moved to the rear-axle centre.
- Controller inverse: (δ_L, δ_R) → single-track angle tan δ = 2 tan δ_L tan δ_R / (tan δ_L + tan δ_R) → nut position from the CAD linkage table
  → trapezoidal nut reference (stepper speed 8.34 mm/s, acceleration 1.14 m/s²) → PD nut force.

## Sizing check (math model Eq. 1–2, SG775 line, Table 4 rules)
- Axle torque T_d = (M g sin θ + C_rr M g cos θ + M a) r, motor torque T_m = T_d / (n η) with n = 2, η = 0.85.
- Continuous (full tanks, flat 0.2 m/s): model 2.85 N·m, MuJoCo 2.85 N·m = 102.1 % of the
  2.79 N·m rating (**FAIL**; the math model predicts 102.1 %; the motor line still allows 62.6 rpm at that torque).
- Peak (full, 5° hill start): 6.72 N·m = 57.9 % of the 11.6 N·m stall (rule ≤ 80 %), smallest
  margin to the motor line 0.120 N·m (estimated current 8.93 A).
- Steering stepper: peak 0.244 / 0.491 N·m (full / empty; rotor inertia without screw loss) against 0.26 N·m (50 % of holding);
  upper bound with everything through the screw 0.340 / 0.435 N·m.

## Criteria and results
| id | criterion (source in RULES.md; [P] = proposed, no project requirement) | result |
|---|---|---|
| A1 | start-up acceleration 0.4 m/s² ±10 % | PASS |
| A2 | steady-state speed error ≤ 2 % [P] | PASS |
| A3 | overshoot ≤ 10 % [P] | PASS |
| A4 | settling ≤ v/a + 1 s [P] | PASS |
| A6 | start-up axle torque vs model ±10 % | PASS |
| A7 | static rear load vs model ±10 % | PASS |
| B1 | 5° climb speed 0.2 m/s ±10 % | PASS |
| B2 | 5° climb axle torque vs model ±10 % | PASS |
| B3 | hill-start mean torque vs model ±10 % | PASS |
| B4 | hill-start peak torque vs model ±10 % (consistency) | PASS |
| B5 | operating points under the SG775 line | PASS |
| B6 | peak motor torque ≤ 80 % of stall | PASS |
| B7 | continuous torque ≤ rated (full tanks) | FAIL (1/1) |
| B8 | motor speed ≥ 37.1 rpm at continuous load | FAIL (2/2) |
| B9 | ramp rear loads vs model ±10 % | PASS |
| C1 | flat rolling torque = C_rr M g r ±10 % (by construction) | PASS |
| C2 | slip ≤ 5 % [P] | PASS |
| D1 | turn radius vs L/tan δ ±10 % (abs δ ≤ 20°) | PASS |
| D3 | kingpins vs analytic linkage ≤ 0.5° [P] | FAIL (4/20) |
| D4 | linkage Ackermann error ≤ 1° for δ_i ≤ 20° [P] | PASS |
| D5 | steering step: overshoot ≤ 5 %, settling ≤ t_profile + 0.3 s [P] | PASS |
| D7 | stepper torque ≤ 50 % of holding | FAIL (1/2) |
| D8 | dead-point guard (±30° command) | FAIL (2/12) |
| E1 | straight odometry error ≤ 2 % [P] | PASS |
| E2 | turn-sequence odometry error ≤ 5 % [P] | PASS |
| F1 | stop distance v²/2a ±10 % | FAIL (2/8) |
| F2 | command-loss stop within timeout + v/a + 0.5 s | PASS |
| F3 | roll-back on 5° ≤ 5 mm [P] | PASS |

## Key numbers
| quantity | empty | full | model / limit |
|---|---|---|---|
| rear axle load at rest [N] | 199.6 | 335.9 | 199.7 / 336.3 |
| start-up acceleration, 0.2 m/s step [m/s²] | 0.432 | 0.432 | 0.4 ± 10 % |
| rise / settling time, 0.2 m/s step [s] | 0.370 / 0.509 | 0.370 / 0.526 | ideal ramp 0.40 / 0.50 |
| flat cruise axle torque [N·m] | 3.60 | 4.84 | 3.60 / 4.84 |
| 5° climb: speed [m/s], axle torque [N·m] | 0.198, 6.73 | 0.199, 9.06 | 0.2; 6.72 / 9.04 |
| 5° hill start: peak axle torque [N·m] | 8.49 | 11.4 | 8.18 / 11.0 |
| slip, flat / climb [%] | 0.348 / 0.807 | 0.298 / 0.749 | ≤ 5 |
| stop distance from 0.2 m/s [m] | 0.053 | 0.056 | 0.050 |
| command-loss stop time [s] | 0.991 | 1.01 | ≤ 1.5 |
| roll-back on 5° with zero command [mm] | 0 | 0 | ≤ 5 |
| turn radius error, abs δ ≤ 20° [%] (worst) | 2.11 | 2.15 | ≤ 10 |
| linkage Ackermann error, δ_i ≤ 20° [°] (analytic) | 0.676 | | ≤ 1 |
| right-turn limit (stroke end): single-track angle [°] | -22.7 | | dead point -16.1 mm, nut min -15.1 mm |
| odometry error, turn sequence [% of path] | 0.069 | 0.066 | ≤ 5 |

Tables: `tables/*.tex` (booktabs, `\input`-ready), same content in `csv/`. Figures: `figures/*.pdf|png`. MuJoCo vs Gazebo:
`tables/tab_gazebo.tex` (reported, not a gate): 20 quantities (T1, T2, T3, T7), largest difference
1.40 %.

## Failures and findings
- **B8** empty: motor speed at the continuous load = 37.1 rpm (rule >= 37.1, ref. 37.1) — rounding: n·v/r = 37.08 rpm is the requirement before rounding to 37.1; the loop holds the commanded wheel speed and the motor line allows 67.8 rpm at that torque. No speed shortfall.
- **B7** full: continuous motor torque (flat cruise 0.2 m/s) = 2.85 N m (rule <= 2.79, ref. 2.79) — the math model predicts 102.1 % of rated: the known marginal choice of the SG775 (student, 2026-11-11).
- **B8** full: motor speed at the continuous load = 37.1 rpm (rule >= 37.1, ref. 37.1) — rounding: n·v/r = 37.08 rpm is the requirement before rounding to 37.1; the loop holds the commanded wheel speed and the motor line allows 62.6 rpm at that torque. No speed shortfall.
- **F1** full, +0.2 m/s: stop distance, zero command = 0.056 m (rule ±10 %, ref. 0.050) — the speed loop lags the 0.4 m/s² deceleration ramp with the heavier robot (a few mm beyond v²/2a).
- **F1** full, -0.2 m/s: stop distance, zero command = 0.056 m (rule ±10 %, ref. 0.050) — the speed loop lags the 0.4 m/s² deceleration ramp with the heavier robot (a few mm beyond v²/2a).
- **D3** full, -20 deg: kingpins vs analytic linkage at the measured nut (max) = 0.582 deg (rule <= 0.500) — peak during post_-20 (steering back to straight while reversing, near the right-turn stroke end); steady-turn value 0.056°. Pin-constraint compliance at a small coupler–crank transmission angle; not a branch flip (the nut stays ahead of the dead point).
- **D3** full, -30 deg: kingpins vs analytic linkage at the measured nut (max) = 1.19 deg (rule <= 0.500) — peak during post_-30 (steering back to straight while reversing, near the right-turn stroke end); steady-turn value 0.121°. Pin-constraint compliance at a small coupler–crank transmission angle; not a branch flip (the nut stays ahead of the dead point).
- **D8** full, -30 deg: branch kept: kingpins vs analytic linkage during the -30 deg block (max) = 1.19 deg (rule <= 0.500) — same compliance as D3; the nut never passes the dead point (D8 nut check PASS).
- **D3** empty, -20 deg: kingpins vs analytic linkage at the measured nut (max) = 0.598 deg (rule <= 0.500) — peak during post_-20 (steering back to straight while reversing, near the right-turn stroke end); steady-turn value 0.055°. Pin-constraint compliance at a small coupler–crank transmission angle; not a branch flip (the nut stays ahead of the dead point).
- **D3** empty, -30 deg: kingpins vs analytic linkage at the measured nut (max) = 1.13 deg (rule <= 0.500) — peak during post_-30 (steering back to straight while reversing, near the right-turn stroke end); steady-turn value 0.105°. Pin-constraint compliance at a small coupler–crank transmission angle; not a branch flip (the nut stays ahead of the dead point).
- **D7** empty: stepper torque peak, rotor inertia without screw loss = 0.491 N m (rule <= 0.260) — 2 logged samples (≤ 8.00 ms; the log has gaps of a few ms there) above 0.26 N·m, a 656.2 N nut-force spike in post_-30 at nut -14.0 mm (leaving the right-turn stroke end while reversing); within ±20° the peak is 0.235 N·m.
- **D8** empty, -30 deg: branch kept: kingpins vs analytic linkage during the -30 deg block (max) = 1.13 deg (rule <= 0.500) — same compliance as D3; the nut never passes the dead point (D8 nut check PASS).

## Observations (reported, no pass rule)
- **Ramp toe:** when the front wheels reach the ramp the speed sags to 0.180 m/s (full) / 0.183 m/s (empty)
  for 2.32 s / 2.10 s below 0.19 m/s, with the motor below its line (5.44 of 6.85 N·m): the approved speed PI
  (p 20, i 40) recovers slowly from the load step. Not retuned (approved gains); a larger integral gain would shorten it.
- **Steering at a stop:** with v = 0 the Ackermann controller commands δ = 0, so the wheels steer back towards straight at
  every stop (nut 20.8 → 8.34 mm in a 1.5 s stop). A
  stationary steering command through /cmd_vel is not possible.
- **Stepper torque peaks** within ±20° (0.239 N·m full, 0.235 N·m empty) occur at the end of the
  trapezoidal nut reference (peak time − profile end ≤ 4.00 ms), where the
  reference velocity drops to zero in one step; the median torque during a step is ≤ 0.0034 N·m.
- **Nut tracking error** (D6) is 10.3–25.2 µm
  = 1.64–4.03 motor full steps.
- The −30° step started 0.406° from straight (the return from +30° was still finishing).

## Limitations
- C_rr is an input (wheel-joint Coulomb torque from the static loads): C1 is a consistency check, not evidence of the real
  soil's resistance; the towing test decides the motor (Mathematical_Model §6, test 1).
- The speed reference is ramped at 0.4 m/s² by the controller, so A1 shows how well the loop follows the math-model
  acceleration, not an independent acceleration capability.
- The nut PD stands in for the stepper driver; its position error is not a step-loss predictor (D6 reported only).
  The trapezoidal reference is rebuilt offline from the controller's formulas and the logged Ackermann commands.
- The steering stepper torque is computed from the nut force through a constant screw efficiency (0.30); the armature
  carries the rotor inertia (see `tools/steering_linkage/README.md`).
- Odometry is planar (E3); motor heating, current and supply-voltage sag are not modelled; one soil (μ 0.5).
- The criteria marked [P] are proposals made before the runs; the student may set other values.

## Reproduce
```bash
# each case: own process group, ROS_DOMAIN_ID 65, private ROS_HOME; raw data -> sim_results/mujoco_base/raw/ (git-ignored)
ros2_ws/tools/mujoco_base/run_case.sh drive empty;  ros2_ws/tools/mujoco_base/run_case.sh drive full
ros2_ws/tools/mujoco_base/run_case.sh steer full;   ros2_ws/tools/mujoco_base/run_case.sh steer empty
cd ros2_ws/tools/mujoco_base && ~/venvs/mujoco4/bin/python analyse.py && ~/venvs/mujoco4/bin/python make_tables.py
```
