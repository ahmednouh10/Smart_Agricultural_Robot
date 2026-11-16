# Sizing and simulation-based validation of a single-motor open-differential drive for a greenhouse robot

*Study of 2026-11-11. The plan, fixed before any run, is `VALIDATION_PLAN.md`. It supersedes `VALIDATION_superseded_2026-11-09.md`.*

## Abstract

The mobile base of the greenhouse robot is driven by one DC motor through an open differential with a 2:1 final drive. We derived the drive requirements from a quasi-static force model, using the same mass, centre-of-mass, geometry and soil parameters as the earlier study:
- rated torque ≥ 2.85 N·m at ≥ 37.1 rpm;
- stall torque ≥ 8.1 N·m;
- ≥ 11 W continuous output.

We selected a motor from local Egyptian suppliers. We then tested the model's predictions in a multibody simulation (Gazebo 11, ODE). Before any run we classified each prediction as **independent**, **by construction** or **not modelled**, and fixed a pass rule of ±10 %:
- **Wheel normal forces, start-up torques, drawbar pull, distances and speeds:** 42 of 43 independent comparisons pass the ±10 % rule (largest passing difference 4.9 %). One fails exactly at the limit: the drawbar load-transfer slope of the empty robot at μ 0.3 (-10.0 %), where the pull range is shortest (section 6.10).
- **Traction limit on the 5° ramp:** the simulated limit lies within one sweep step (0.02) of the traction-only prediction.
- **Open differential with one wheel on low grip:** behaves as predicted.

The selected motor, SG775125000-60K (RAM Electronics, 1,950 EGP):
- holds 0.2 m/s on flat ground and on the 5° ramp with full tanks;
- uses 63 % of its estimated stall torque at the ramp start;
- with full tanks on flat ground runs at **102 % of its rated torque**. This is the one sizing rule it does not meet. The margin to the rule is smaller than the uncertainty of the assumed rolling resistance.

The 2:1 bevel gears pass a tooth-root check with safety factors ≥ 2.8.

**Traction criteria (addendum).**
- **Drawbar pull:** the drawbar-pull limit matches the model within 4.1 %.
- **Travel reduction (slip):** a calibrated gradual-slip contact gives 2.8–3.5 % travel reduction on the 5° climb. It leaves the traction thresholds unchanged.
- **Rolling resistance:** two independent soil models bracket the assumed 0.10, at 0.05–0.12 (Brixius) and 0.12–0.18 (Bekker). It remains the input that decides whether the SG775 is adequate, and it must be measured.

## 1. Introduction

**Question.** With the drive as built, what motor ratings does the base need, and does an affordable local motor meet them? The drive as built: one motor, one open differential, the wheels turning at half the motor speed with twice its torque.

**Approach.** In the style of the reference paper (Atwa et al.):
1. Predict with a closed-form force model.
2. Choose the motor from those predictions.
3. Test the predictions in a dynamic simulation.

A simulation can only test what it computes for itself. Every result below is therefore labelled:
- **independent:** Gazebo computes it from rigid-body dynamics and contact, so agreement is evidence;
- **by construction:** the quantity is an input of the simulation, so agreement only shows the setup is consistent;
- **not modelled:** neither the model nor the simulation can show it, and it needs a bench or field test.

**Scope.** The rear drive of the mobile base. Steering, the arm and perception are outside this study.

## 2. System and inputs

| Quantity | Value | Source |
|---|---|---|
| Mass, empty / full tanks | 35.6 / 47.9 kg | part estimate calibrated to the student's spreadsheet |
| CoM ahead of rear axle X; height H | 167 / 111 mm; 317 / 333 mm | URDF, empty / full |
| Wheelbase L, rear track, wheel radius r | 0.390 m, 0.440 m, 0.103 m | CAD |
| Final drive n (motor turns per wheel turn) | 2.0 | student, 2026-11-11 |
| Drivetrain efficiency η | 0.85 | ASSUMED |
| Rolling resistance C_rr | 0.10 | ASSUMED, soft soil |
| Slope θ | 5°, a short ramp crossed in a few seconds | student, 2026-11-11 |
| Speed V, start acceleration a | 0.2 m/s, 0.4 m/s² | earlier study / reference paper |
| Tyre–soil friction μ | 0.3–0.5 (paper); swept 0.10–0.40 | literature |
| Contact stiffness, damping | 500 kN/m, 3 kN·s/m | Yoo et al. 2021, as used in the paper |

## 3. Analytical model

**Axle loads (Eq. 6).** On slope θ while accelerating at a:

  N_f = M [g X cosθ − (g sinθ + a) H] / L,  N_r = M g cosθ − N_f

**Required axle torque (Eq. 5).** The sum of both rear wheels:

  T_axle = (M g sinθ + C_rr M g cosθ + M a) r

**Motor.** Torque T_m = T_axle / (n η) and speed ω_m = n V / r = 3.88 rad/s (37.1 rpm). The DC motor is modelled by its torque–speed line T ≤ T_s (1 − ω/ω₀). Its current is I = I₀ + T / k_t.

**Traction.** The rear wheels can drive as long as the friction they need is below μ. Two versions are used:
- **design** (the math model): all tractive force, including the driven wheels' own rolling resistance, over N_r;
- **traction-only:** the driven wheels' rolling resistance is a moment inside the wheel, not ground grip. This is what Gazebo models, because C_rr is applied as a wheel-joint friction torque.

The design value is the safe one for real soil, where rolling resistance comes from the soil deforming.

**Open differential, unequal grip.** Both rear wheels receive the same torque, so the wheel on low grip μ_low limits the total ground force to 2 μ_low N_r / 2.

**Constant-torque run (paper test E2).** M dv/dt = n η min(T_cmd, T_line(ω)) / r − C_rr M g, integrated numerically. The rotating inertia is neglected.

| Load case | T_axle [N·m] | T_m [N·m] | T_m [kg·cm] | motor power [W] | N_r [N] | μ needed: design / traction-only |
|---|---|---|---|---|---|---|
| empty, flat cruise | 3.60 | 2.12 | 21.6 | 8.2 | 200 | 0.17 / 0.07 |
| empty, flat, accelerating | 5.06 | 2.98 | 30.4 | 11.6 | 211 | 0.23 / 0.13 |
| empty, 5° steady climb | 6.72 | 3.95 | 40.3 | 15.3 | 224 | 0.29 / 0.19 |
| empty, 5° start | 8.19 | 4.81 | 49.1 | 18.7 | 235 | 0.34 / 0.24 |
| full, flat cruise | 4.84 | 2.85 | 29.0 | 11.1 | 336 | 0.14 / 0.04 |
| full, flat, accelerating | 6.82 | 4.01 | 40.9 | 15.6 | 353 | 0.19 / 0.09 |
| full, 5° steady climb | 9.04 | 5.32 | 54.2 | 20.7 | 370 | 0.24 / 0.14 |
| full, 5° start | 11.02 | 6.48 | 66.1 | 25.2 | 386 | 0.28 / 0.18 |

**Requirements.** The ramp is short, so the continuous load is flat cruise with full tanks.
- Rated torque ≥ **2.85 N·m**.
- Stall torque ≥ **8.1 N·m**, from the ramp peak 6.48 N·m with the rule peak ≤ 80 % of stall.
- Speed ≥ **37.1 rpm** under load.
- Output ≥ **11.1 W** continuous.

## 4. Motor selection

**Search.** On 2026-11-11 we surveyed the gear motors of Makers Electronics, RAM Electronics, Micro Ohm, Electrolik, Ekostra and Future Electronics. UGE refused automated access. The full list with links is in `VALIDATION_PLAN.md` §7.2.
- **None of the motors in stock meets the requirements.** The 36GP-555, JGB37 and JGA25 families are too weak in torque. The 32GP-31ZY 30 rpm is too slow at n = 2 (≈ 0.12 m/s loaded).
- Two RAM motors meet them: the PG45775126500-71.2K (2,950 EGP, comfortable margin) and the SG775125000-60K (1,950 EGP, marginal). Both were listed as out of stock.
- **The student selected the SG775125000-60K.**

**Data used for the SG775:**
- Store values: no-load 83 rpm / 0.5 A; rated 2.79 N·m at 63 rpm / 4 A; stall current 14 A; 20 W.
- The stall torque is not published. It is estimated from the current: k_t = 2.79 / (4 − 0.5) = 0.797 N·m/A, so T_s = 0.797 × (14 − 0.5) = **10.8 N·m**.
- The straight line through the no-load and rated points gives 11.6 N·m; the lower value is used.

| Check (model) | SG775125000-60K | Rule | Result |
|---|---|---|---|
| continuous torque, full, flat | 102 % of rated (76 % empty) | ≤ 100 % | **marginal (+2 %)** |
| peak torque, full, 5° start | 60 % of estimated stall | ≤ 80 % | pass |
| speed on the motor line, full | flat 61 rpm, ramp 42 rpm | ≥ 37.1 rpm | pass |
| current, full: flat / ramp / start | 4.1 / 7.2 / 8.6 A | driver ≥ 15 A | pass with a BTS7960 class driver |

**Gears.** The 2:1 straight bevel set (z15/z30, m = 2.5 mm, b = 12 mm) and the differential (z10/z16) were checked with the simplified ISO 10300 tooth-root method (`tools/gear_check_2to1.py`). The load is the full motor stall torque, 18.4 N·m at the axle. Safety factors are 2.81 and 3.89 (42CrMo4 QT), against 1.4 required. Details: `MASS_AND_DRIVETRAIN.md` §5.3.

## 5. Simulation method

**Model.** The robot is the URDF generated from the student's CAD; it contains only parts that are in the CAD. It runs in Gazebo 11.10.2 (ODE, 1 ms step) under ROS 2 Humble with gazebo_ros2_control 0.4.10.
- The rear wheels are effort-driven by `DifferentialEffortController`: one speed PI loop on the mean rear-wheel speed, an equal torque split (open differential), and the motor torque–speed line as a hard limit.
- The speed reference is ramped at 0.4 m/s².
- Rolling resistance is a Coulomb friction torque C_rr N_i r on each wheel joint.
- The slope is made by tilting gravity.

**Measurement.**
- Wheel normal forces come from force–torque sensors on the wheel joints, rotated by the wheel angle, plus the wheel weight.
- Torques come from the joint efforts; motor torque = (τ_L + τ_R) / (n η).
- Robot speed and position come from a ground-truth plugin.
- Slip is s = (ω r − v) / (ω r).
- Acceleration is measured between 10 % and 90 % of 0.2 m/s.

**Torque source.**
- T1–T4 and C1–C3 use an **ideal torque source** (`drive:=ideal`), so they test the requirements, not a motor.
- T5–T8 use the **SG775 line**.

**Pass rules, fixed before the runs:**
- independent quantities agree within ±10 %;
- the traction threshold is within one sweep step (0.02);
- numerical checks change by less than 2 %.

**Tests.**

| Test | What | Runs |
|---|---|---|
| T1 | static wheel loads, flat and 5° | empty, full |
| T2 | load transfer during the 5° start | empty, full |
| T3 | axle torque: flat cruise, flat start, 5° start and steady climb | empty, full |
| T4 | lowest μ that climbs 5° from rest | μ = 0.40 … 0.10 in steps of 0.02, empty and full (32 runs) |
| T5 | paper E1: wheel speed 2V/d = 111.25 °/s for 120.8 s | SG775, empty and full, μ 0.4 |
| T6 | paper E2: constant motor torque = rated (2.79 N·m) | SG775, empty, μ 0.5 / 0.4 / 0.3 |
| T7 | SG775 operating points: flat cruise, 5° start and climb | empty and full, μ 0.4 |
| T8 | open differential, rear-left tyre on low grip | SG775, full, μ_low = 0.15 and 0.10, rear-right 0.5 |
| C1 | step size 0.5 ms vs 1 ms | 5° start, full |
| C2 | repeatability | 3 runs of the 5° start, full |
| C3 | contact stiffness ½ and 2 × 500 kN/m | T4 threshold, empty |

## 6. Results

### 6.1 Wheel loads (T1, T2) — independent

![F9](sim_results/single_motor/figures/F9_normal_forces_parity.png)

*Figure F9. Axle normal forces, Gazebo vs Eq. 6: flat and 5° static, and the 5° start evaluated at the measured acceleration. The grey band is ±10 %.*

The static loads agree within 0.2 %, and the load transfer during the 5° start within 0.1 %. This confirms in one test the mass, the centre of mass and the force-sensor processing.

### 6.2 Required torque (T3)

![F1](sim_results/single_motor/figures/F1_required_torque.png)

*Figure F1. Required motor torque vs slope for 0, 50 and 100 % tank fill, steady (solid) and accelerating at 0.4 m/s² (dashed). Markers: Gazebo.*

- **Steady torques (flat, 5°): +0.0 to +0.3 %.** These are by construction: C_rr is an input, and the gravity term is exact.
- **Mean start torques: +1.9 to +3.1 % (independent).** They are compared with Eq. 5 at the *measured* acceleration (0.43 m/s²; the speed loop overshoots the 0.4 ramp slightly). The remaining difference is the wheels' rotational inertia, which Eq. 5 neglects.
- **Peak start torque (the sizing value): 5.1 % above Eq. 5 at a = 0.4**, for the same two reasons.

### 6.3 Traction limit on the 5° ramp (T4) — independent

![F8](sim_results/single_motor/figures/F8_distance_vs_mu.png)

*Figure F8. Distance climbed in 10 s from rest on 5° vs μ, with the traction-only (dashed) and design (dotted) thresholds of the model.*

![F7](sim_results/single_motor/figures/F7_slip_vs_time.png)

*Figure F7. Slip ratio and distance vs time (empty) for μ = 0.40, the lowest climbing μ, the highest failing μ, and μ = 0.10.*

**Thresholds.** The robot climbs from μ = **0.22** (empty) and **0.16** (full).
- The traction-only model predicts 0.24 and 0.18 for a start at 0.4 m/s².
- For a start with no acceleration it predicts 0.19 and 0.14.

**Behaviour in between.** The simulated thresholds lie between those two values. In that range the wheels slip at first (F7, μ = 0.22: slip peaks at 0.7), the robot accelerates more slowly than 0.4 m/s², and it then climbs at 0.2 m/s with no slip. Below the threshold the slip stays at 1 and the robot does not move.

**The design thresholds.** The design model gives 0.34 (empty) and 0.28 (full), which are higher. The gap is the driven wheels' own rolling resistance, which on real soil also needs grip; Gazebo cannot represent it (section 7).

### 6.4 Paper test E1: constant wheel speed for 120.8 s (T5)

![F3](sim_results/single_motor/figures/F3_E1_displacement_speed.png)

*Figure F3. Displacement and speed with the SG775, empty and full tanks, μ 0.4.*

![F4](sim_results/single_motor/figures/F4_E1_wheel_torque_speed.png)

*Figure F4. Rear-left wheel torque (the model's dashed line lies under the simulation) and angular speed.*

![F5](sim_results/single_motor/figures/F5_E1_normal_force.png)

*Figure F5. Normal force on the rear-left wheel.*

- **Distance:** the robot covers 24.10 m (empty) and 24.09 m (full) in 120.8 s. The model predicts 24.11 m: the paper's 24.16 m minus the 0.05 m lost during the acceleration ramp.
- **Lateral drift:** at most 35 mm.
- **Wheel torque and speed:** they match the model, but they are by construction.
- **Rear-left normal force:** 1.3–2.4 % above N_r/2. The FT sensor also carries the lateral load-sharing of the open differential.

### 6.5 Paper test E2: constant motor torque (T6) — independent

![F6](sim_results/single_motor/figures/F6_E2_constant_torque.png)

*Figure F6. Constant motor torque 2.79 N·m (rated), empty, μ = 0.5 / 0.4 / 0.3, with the model.*

- The robot accelerates until the motor line balances the rolling resistance, at **0.360 m/s** (model 0.360 m/s).
- It reaches 22.0 m after 61.8 s (model 22.03 m). The run was stopped there because the flat test world is 30 m long.
- The three friction values give the same result: on flat ground the friction needed is below every μ tested: at most 0.22 by the design model during the initial acceleration, 0.12 traction-only.

### 6.6 Operating points of the SG775 (T7)

![F2](sim_results/single_motor/figures/F2_motor_map.png)

*Figure F2. SG775 torque–speed line (grey band: range of the stall-torque estimate), rated point, the model's operating points, and the Gazebo operating points.*

| case | motor torque [N·m] | % of rated | % of est. stall | motor speed [rpm] | ground speed [m/s] | current, estimate [A] |
|---|---|---|---|---|---|---|
| empty, flat cruise | 2.12 | 76 | 20 | 37.1 | 0.200 | 3.2 |
| empty, 5° climb | 3.96 | 142 | 37 | 37.1 | 0.200 | 5.5 |
| empty, 5° start (peak) | 5.06 | 181 | 47 | — | — | 6.9 |
| full, flat cruise | 2.86 | 102 | 26 | 37.1 | 0.200 | 4.1 |
| full, 5° climb | 5.33 | 191 | 49 | 37.1 | 0.200 | 7.2 |
| full, 5° start (peak) | 6.81 | 244 | 63 | — | — | 9.0 |

- The motor holds 0.2 m/s in every case, and it never reaches its torque–speed limit (0 % of the time at the limit).
- With full tanks, flat cruise uses **102 % of the rated torque**. This is the motor's only shortfall.
- The 5° climb (5.33 N·m, 191 %) and the start (6.81 N·m, 63 % of the estimated stall) are short-time loads lasting a few seconds.

### 6.7 Open differential with one wheel on low grip (T8) — independent

![F10](sim_results/single_motor/figures/F10_unequal_grip.png)

*Figure F10. 5° start with full tanks; rear-left tyre μ = 0.15 (a) and 0.10 (b), rear-right tyre μ = 0.5.*

**μ_low = 0.15.**
- The grip available, 2 μ_low N_r / 2 = 56 N, exceeds the 51 N needed (traction-only).
- The low-grip wheel spins briefly (0.35 m/s wheel speed against 0.03 m/s ground speed at 0.5 s), the robot accelerates slowly, and after 4.3 s it climbs at 0.2 m/s.

**μ_low = 0.10.**
- 37 N of grip is not enough.
- The left wheel spins at twice the commanded speed, the right wheel stops, and the robot does not move. This is the classic open-differential failure.

**Both cases match the traction-only prediction.** The design model (88 N needed) predicts failure in both, so it is conservative here.

**Practical consequence.** One wheel on wet soil or plastic film can stop the robot on the ramp, whatever the motor's size. A limited-slip or lockable differential, or brake-based traction control, would remove this limit.

### 6.8 Numerical credibility (C1–C3)

![F12](sim_results/single_motor/figures/F12_numerical_checks.png)

*Figure F12. 5° start with full tanks: 1 ms reference, 0.5 ms step, and two repeats.*

- **Halving the step (C1):** the peak start torque changes by +1.6 % and the start normal force by +0.02 %.
- **Three repeats (C2):** they spread by 1.4 % (peak torque), 0.04 % (normal force) and 0.14 % (steady torque).
- **Contact stiffness (C3):** halving or doubling it leaves the traction threshold unchanged (0.22).

**The pre-start torque in F12** differs between runs because the wheel-joint friction used for C_rr (4.8 N·m with full tanks) can hold the robot on the 5° slope by itself. The motor torque at standstill is therefore not unique. After the start command all runs agree.

### 6.9 Sensitivity to the assumed inputs (analytical)

![F11](sim_results/single_motor/figures/F11_sensitivity.png)

*Figure F11. Required continuous (full, flat) and peak (full, 5° start) motor torque vs C_rr for η = 0.75 / 0.85 / 0.95.*

The SG775's continuous margin depends entirely on the two assumed inputs.
- **Continuous:** within the rating only if C_rr ≤ 0.098 at η = 0.85 (≤ 0.086 at η = 0.75, ≤ 0.110 at η = 0.95).
- **Peak:** below 80 % of the estimated stall up to C_rr = 0.176 at η = 0.85 (0.140 at η = 0.75).

### 6.10 Drawbar pull and travel reduction, stick/slide contact (T9) — independent

![F13](sim_results/single_motor/figures/F13_drawbar_pull_coulomb.png)

*Figure F13. (a) Drawbar pull vs travel reduction, μ = 0.3 / 0.4 / 0.5, empty (solid) and full (dashed). Thin lines: the model's pull limit (traction-only). (b) Rear normal force vs pull, Gazebo and the model.*

**The test.** The robot cruises at 0.2 m/s on flat ground. A rearward pull at the hitch (rear axle, 0.103 m high) then rises at 4 N/s until the robot stops. An unlimited torque source is used, so only grip limits the pull.

| fill | μ | DP_max model, traction-only [N] | DP_max Gazebo [N] | DP_max design model [N] | net traction ratio | dN_r/dDP (model 0.264) | TE near the limit |
|---|---|---|---|---|---|---|---|
| empty | 0.3 | 50.3 | 52.3 | 27.1 | 0.150 | 0.238 | 0.58 |
| empty | 0.4 | 74.8 | 75.4 | 50.3 | 0.216 | 0.251 | 0.66 |
| empty | 0.5 | 100.9 | 99.6 | 74.8 | 0.285 | 0.257 | 0.72 |
| full | 0.3 | 97.8 | 98.9 | 58.5 | 0.210 | 0.262 | 0.66 |
| full | 0.4 | 139.6 | 137.7 | 97.8 | 0.293 | 0.262 | 0.73 |
| full | 0.5 | 183.9 | 178.9 | 139.6 | 0.381 | 0.267 | 0.78 |

**Results.**
- **Pull limit:** matches DP_max = Mg[μ(L−X) − C_rr X] / (L − (μ + C_rr) h) within 4.1 %.
- **Load transfer:** the drawbar moves load onto the rear axle, as predicted (0.264 N per newton of pull, from h/L):
  - five of the six slopes are within 5 %;
  - the empty robot at μ 0.3 gives 0.238 (−10.0 %), which fails the rule at its edge. This run has the shortest pull range (0–52 N, so N_r changes by only about 13 N), which makes the fitted slope the least certain. It is reported as a failure, not adjusted.
- **Design limits:** the design-model limits (charging the driven wheels' rolling resistance to grip) are 27–140 N, 23–44 N below the traction-only values. On soft soil they are the ones to plan with.

**Travel reduction.** With Gazebo's default contact the wheels stick (s ≈ 0) until the pull reaches the limit, then slide (s → 1). This is the Coulomb idealisation. Real tyres on soil build their pull *through* slip (F13a vs Brixius in F14a).

![F14](sim_results/single_motor/figures/F14_ntr_te.png)

*Figure F14. (a) Net traction ratio DP/W vs slip: Gazebo (stick/slide, μ 0.4) and Brixius (CI 600 kPa). (b) Tractive efficiency TE = DP·v / (T_axle·ω) vs net traction ratio.*

**Net traction ratio.** The usable net traction ratio is 0.22 (empty) and 0.29 (full) at μ 0.4. Brixius, for a soft soil, predicts a much higher plateau (0.41–0.45 at 40 % slip): the empirical tyre equations and the friction values from the reference paper (μ 0.3–0.5) **disagree about how much grip the soil gives**. Only a field drawbar test can settle this (section 9).

**Tractive efficiency.** TE reaches 0.58–0.78 near the pull limit (0.66–0.73 at μ 0.4), close to Brixius's peak of 0.66–0.68.

### 6.11 Gradual slip, calibrated to Brixius (T10)

![F15](sim_results/single_motor/figures/F15_gradual_slip_vs_brixius.png)

*Figure F15. Drawbar pull vs travel reduction with gradual slip (solid) and stick/slide (dotted), with Brixius (CI 600 kPa).*

**Setup.** ODE's force-dependent slip was set so that each rear wheel's initial pull–slip slope equals Brixius's: k = V / [0.88(1 − e^(−0.1 Bn)) · 7.5 · W], 3.12e-04 (m/s)/N empty and 2.05e-04 full.

**Results.**
- The pull now rises with slip (F15) and reaches the same limit as before (T10 rows of the table, within 3.3 %).
- The limit is set by μ, not by the slip model.
- Beyond the start, the shape differs from Brixius. Brixius keeps rising to 40 % slip; the simulation saturates at μ.

![F18](sim_results/single_motor/figures/F18_sweep_slip_models.png)

*Figure F18. Distance climbed in 10 s on 5° vs μ, stick/slide and gradual slip.*

**Rerun traction sweep.** The thresholds are unchanged: 0.22 empty, 0.16 full. While climbing, the robot now runs at a steady **3.5 % (empty) and 2.8 % (full) travel reduction**, where stick/slide gave 0 %. It covers 1.87 m instead of 1.93 m in 10 s.

**Evidence.** The initial slope is calibrated, so it agrees by construction; only the change in the thresholds and the climbing slip are results.

### 6.12 Rolling resistance: independent estimate (T11, analytical)

![F17](sim_results/single_motor/figures/F17_rolling_resistance_estimates.png)

*Figure F17. Rolling resistance of the robot: Brixius (motion resistance at zero slip, 1/Bn + 0.04) vs soil cone index, Bekker rigid-wheel compaction resistance for two soils, the assumed 0.10, and the SG775 rating limit.*

| estimate | empty | full tanks |
|---|---|---|
| Brixius, CI 300 kPa (soft) | 0.090 | 0.118 |
| Brixius, CI 600 kPa (reference) | 0.065 | 0.079 |
| Brixius, CI 1500 kPa (firm) | 0.050 | 0.056 |
| Bekker, sandy loam (15 % moisture) (rear sinkage 9 / 14 mm) | 0.153 | 0.182 |
| Bekker, clayey soil (38 % moisture) (rear sinkage 6 / 9 mm) | 0.123 | 0.152 |
| assumed in this study | 0.100 | 0.100 |

**The two models.** They bracket the assumed 0.10:
- Brixius gives 0.05–0.12. It drops as the soil gets firmer.
- Bekker gives 0.12–0.18 for loose sandy loam and wet clay. It predicts 5–14 mm of sinkage under the 0.206 m wheels.

**Limits of both models.** The wheel is outside both models' calibrated range:
- Brixius was fitted to agricultural pneumatic tyres;
- Bekker's rigid-wheel formula loses accuracy below about 0.5 m diameter.

**What this means for the motor.** The SG775 stays within its rating only if C_rr ≤ 0.098 (full tanks). That holds for firm soil (Brixius, CI > 400 kPa) and fails for loose soil (Bekker). **Rolling resistance is the decisive unknown, and the analysis cannot resolve it.** The field towing test of section 9 can.

### 6.13 All comparisons

| test | quantity | model | Gazebo | difference | evidence | result |
|---|---|---|---|---|---|---|
| T1 | N_r flat, static, empty | 199.7 N | 199.4 N | -0.2 % | independent | PASS |
| T1 | N_f flat, static, empty | 149.5 N | 149.7 N | +0.1 % | independent | PASS |
| T3 | axle torque, flat cruise, empty | 3.60 N·m | 3.60 N·m | +0.0 % | by construction | (consistency) |
| T3 | axle torque, flat start (mean, a = 0.434 m/s²), empty | 5.19 N·m | 5.35 N·m | +3.1 % | independent | PASS |
| T1 | N_r 5°, static, empty | 223.7 N | 223.8 N | +0.0 % | independent | PASS |
| T2 | N_r 5° start (a = 0.432 m/s²), empty | 236.2 N | 236.5 N | +0.1 % | independent | PASS |
| T3 | axle torque, 5° start (mean, a = 0.432 m/s²), empty | 8.30 N·m | 8.47 N·m | +2.0 % | independent | PASS |
| T3 | axle torque, 5° start, peak (vs Eq. 5 at a = 0.4), empty | 8.19 N·m | 8.60 N·m | +5.1 % | sizing value | (consistency) |
| T3 | axle torque, 5° steady climb, empty | 6.72 N·m | 6.73 N·m | +0.2 % | by construction | (consistency) |
| T4 | lowest μ that climbs 5° from rest, empty | 0.24 (traction-only); 0.34 (design) | 0.22 (sweep step 0.02) | -0.02 | independent | PASS |
| T5 | E1 distance in 120.8 s, empty | 24.11 m | 24.10 m | -0.0 % | independent | PASS |
| T5 | E1 rear-left wheel torque (mean), empty | 1.80 N·m | 1.80 N·m | +0.0 % | by construction | (consistency) |
| T5 | E1 rear-left wheel speed (mean), empty | 111.3 °/s | 111.3 °/s | +0.0 % | by construction | (consistency) |
| T5 | E1 rear-left normal force (mean), empty | 99.8 N | 102.3 N | +2.4 % | independent | PASS |
| T7 | SG775 motor torque, flat cruise, empty | 2.12 N·m | 2.12 N·m | +0.1 % | by construction | (consistency) |
| T7 | SG775 ground speed reached, flat, empty | 0.200 m/s | 0.200 m/s | +0.0 % | independent | PASS |
| T7 | SG775 motor torque, 5° climb, empty | 3.95 N·m | 3.96 N·m | +0.2 % | by construction | (consistency) |
| T7 | SG775 ground speed reached, 5° climb, empty | 0.200 m/s | 0.200 m/s | +0.0 % | independent | PASS |
| T1 | N_r flat, static, full tanks | 336.3 N | 335.8 N | -0.2 % | independent | PASS |
| T1 | N_f flat, static, full tanks | 133.8 N | 134.0 N | +0.2 % | independent | PASS |
| T3 | axle torque, flat cruise, full tanks | 4.84 N·m | 4.86 N·m | +0.3 % | by construction | (consistency) |
| T3 | axle torque, flat start (mean, a = 0.435 m/s²), full tanks | 6.99 N·m | 7.19 N·m | +2.8 % | independent | PASS |
| T1 | N_r 5°, static, full tanks | 370.0 N | 370.0 N | +0.0 % | independent | PASS |
| T2 | N_r 5° start (a = 0.438 m/s²), full tanks | 387.9 N | 388.2 N | +0.1 % | independent | PASS |
| T3 | axle torque, 5° start (mean, a = 0.438 m/s²), full tanks | 11.20 N·m | 11.42 N·m | +1.9 % | independent | PASS |
| T3 | axle torque, 5° start, peak (vs Eq. 5 at a = 0.4), full tanks | 11.02 N·m | 11.59 N·m | +5.1 % | sizing value | (consistency) |
| T3 | axle torque, 5° steady climb, full tanks | 9.04 N·m | 9.06 N·m | +0.2 % | by construction | (consistency) |
| T4 | lowest μ that climbs 5° from rest, full tanks | 0.18 (traction-only); 0.28 (design) | 0.16 (sweep step 0.02) | -0.02 | independent | PASS |
| T5 | E1 distance in 120.8 s, full tanks | 24.11 m | 24.09 m | -0.1 % | independent | PASS |
| T5 | E1 rear-left wheel torque (mean), full tanks | 2.42 N·m | 2.42 N·m | +0.0 % | by construction | (consistency) |
| T5 | E1 rear-left wheel speed (mean), full tanks | 111.3 °/s | 111.3 °/s | +0.0 % | by construction | (consistency) |
| T5 | E1 rear-left normal force (mean), full tanks | 168.1 N | 170.4 N | +1.3 % | independent | PASS |
| T7 | SG775 motor torque, flat cruise, full tanks | 2.85 N·m | 2.86 N·m | +0.4 % | by construction | (consistency) |
| T7 | SG775 ground speed reached, flat, full tanks | 0.200 m/s | 0.200 m/s | +0.0 % | independent | PASS |
| T7 | SG775 motor torque, 5° climb, full tanks | 5.32 N·m | 5.33 N·m | +0.3 % | by construction | (consistency) |
| T7 | SG775 ground speed reached, 5° climb, full tanks | 0.200 m/s | 0.200 m/s | -0.0 % | independent | PASS |
| T6 | E2 constant torque 2.79 N·m, distance in 61.8 s, μ 0.5 | 22.03 m | 22.01 m | -0.1 % | independent | PASS |
| T6 | E2 constant torque, end speed, μ 0.5 | 0.360 m/s | 0.360 m/s | -0.0 % | independent | PASS |
| T6 | E2 constant torque 2.79 N·m, distance in 61.8 s, μ 0.4 | 22.03 m | 22.00 m | -0.1 % | independent | PASS |
| T6 | E2 constant torque, end speed, μ 0.4 | 0.360 m/s | 0.360 m/s | -0.0 % | independent | PASS |
| T6 | E2 constant torque 2.79 N·m, distance in 61.8 s, μ 0.3 | 22.03 m | 22.00 m | -0.1 % | independent | PASS |
| T6 | E2 constant torque, end speed, μ 0.3 | 0.360 m/s | 0.360 m/s | -0.0 % | independent | PASS |
| T8 | 5° start, full, rear-left μ 0.15, rear-right 0.5 | traction-only: climbs; design: does not climb | climbs (v 0.200 m/s; ω_L r 0.200, ω_R r 0.200 m/s) | - | independent | PASS |
| T8 | 5° start, full, rear-left μ 0.1, rear-right 0.5 | traction-only: does not climb; design: does not climb | does not climb (v -0.000 m/s; ω_L r 0.400, ω_R r -0.000 m/s) | - | independent | PASS |
| C1 | step 0.5 ms vs 1 ms: axle_peak | 11.59 | 11.77 | +1.63 % | numerical | PASS |
| C1 | step 0.5 ms vs 1 ms: Nr_accel_mean | 388.16 | 388.25 | +0.02 % | numerical | PASS |
| C2 | 3 repeats: axle_peak | 11.69 | 11.59 – 11.75 | 1.40 % spread | numerical | PASS |
| C2 | 3 repeats: Nr_accel_mean | 388.09 | 387.98 – 388.16 | 0.04 % spread | numerical | PASS |
| C2 | 3 repeats: axle_steady | 9.07 | 9.06 – 9.08 | 0.14 % spread | numerical | PASS |
| C3 | μ threshold (empty) at kp = 250000 N/m | 0.22 (kp 5e5) | 0.22 | +0.00 | numerical | PASS |
| C3 | μ threshold (empty) at kp = 1e+06 N/m | 0.22 (kp 5e5) | 0.22 | +0.00 | numerical | PASS |
| T9 | drawbar pull limit (stick/slide), μ 0.3, empty | 50.3 N | 52.3 N | +4.1 % | independent | PASS |
| T9 | drawbar load transfer dN_r/dDP, μ 0.3, empty | 0.264 | 0.238 | -10.0 % | independent | FAIL |
| T9 | drawbar pull limit (stick/slide), μ 0.4, empty | 74.8 N | 75.4 N | +0.8 % | independent | PASS |
| T9 | drawbar load transfer dN_r/dDP, μ 0.4, empty | 0.264 | 0.251 | -4.9 % | independent | PASS |
| T9 | drawbar pull limit (stick/slide), μ 0.5, empty | 100.9 N | 99.6 N | -1.3 % | independent | PASS |
| T9 | drawbar load transfer dN_r/dDP, μ 0.5, empty | 0.264 | 0.257 | -2.5 % | independent | PASS |
| T9 | SG775 pull held at ≥ 0.1 m/s, μ 0.4, empty (traction-limited) | 74.8 N | 75.0 N | +0.2 % | independent | PASS |
| T10 | pull at slip 0.05, gradual slip, μ 0.3, empty | 37.9 N (Brixius, CI 600 kPa) | 47.4 N | +25 % | calibrated | (report) |
| T10 | pull at slip 0.1, gradual slip, μ 0.3, empty | 73.8 N (Brixius, CI 600 kPa) | 48.7 N | -34 % | calibrated | (report) |
| T10 | drawbar pull limit, gradual slip, μ 0.3, empty | 50.3 N | 51.9 N | +3.3 % | independent | PASS |
| T10 | pull at slip 0.05, gradual slip, μ 0.4, empty | 37.9 N (Brixius, CI 600 kPa) | 49.7 N | +31 % | calibrated | (report) |
| T10 | pull at slip 0.1, gradual slip, μ 0.4, empty | 73.8 N (Brixius, CI 600 kPa) | 71.4 N | -3 % | calibrated | (report) |
| T10 | drawbar pull limit, gradual slip, μ 0.4, empty | 74.8 N | 74.7 N | -0.1 % | independent | PASS |
| T10 | lowest μ that climbs 5°, gradual slip vs stick/slide, empty | 0.22 (stick/slide) | 0.22 | +0.00 | comparison | (report) |
| T11 | rolling resistance, Brixius CI 300–1500 kPa, empty | 0.10 (assumed) | 0.050 – 0.090 | - | analytical | (report) |
| T11 | rolling resistance, Bekker sandy loam (15 % moisture), empty | 0.10 (assumed) | 0.153 | - | analytical | (report) |
| T11 | rolling resistance, Bekker clayey soil (38 % moisture), empty | 0.10 (assumed) | 0.123 | - | analytical | (report) |
| T9 | drawbar pull limit (stick/slide), μ 0.3, full tanks | 97.8 N | 98.9 N | +1.0 % | independent | PASS |
| T9 | drawbar load transfer dN_r/dDP, μ 0.3, full tanks | 0.264 | 0.262 | -0.7 % | independent | PASS |
| T9 | drawbar pull limit (stick/slide), μ 0.4, full tanks | 139.6 N | 137.7 N | -1.3 % | independent | PASS |
| T9 | drawbar load transfer dN_r/dDP, μ 0.4, full tanks | 0.264 | 0.262 | -0.7 % | independent | PASS |
| T9 | drawbar pull limit (stick/slide), μ 0.5, full tanks | 183.9 N | 178.9 N | -2.7 % | independent | PASS |
| T9 | drawbar load transfer dN_r/dDP, μ 0.5, full tanks | 0.264 | 0.267 | +1.2 % | independent | PASS |
| T9 | SG775 pull held at ≥ 0.1 m/s, μ 0.4, full tanks (motor-limited) | 91.4 N | 92.3 N | +1.0 % | by construction | (consistency) |
| T10 | pull at slip 0.05, gradual slip, μ 0.3, full tanks | 56.0 N (Brixius, CI 600 kPa) | 82.3 N | +47 % | calibrated | (report) |
| T10 | pull at slip 0.1, gradual slip, μ 0.3, full tanks | 110.2 N (Brixius, CI 600 kPa) | 94.9 N | -14 % | calibrated | (report) |
| T10 | drawbar pull limit, gradual slip, μ 0.3, full tanks | 97.8 N | 98.3 N | +0.5 % | independent | PASS |
| T10 | pull at slip 0.05, gradual slip, μ 0.4, full tanks | 56.0 N (Brixius, CI 600 kPa) | 81.9 N | +46 % | calibrated | (report) |
| T10 | pull at slip 0.1, gradual slip, μ 0.4, full tanks | 110.2 N (Brixius, CI 600 kPa) | 133.6 N | +21 % | calibrated | (report) |
| T10 | drawbar pull limit, gradual slip, μ 0.4, full tanks | 139.6 N | 137.0 N | -1.8 % | independent | PASS |
| T10 | lowest μ that climbs 5°, gradual slip vs stick/slide, full tanks | 0.16 (stick/slide) | 0.16 | +0.00 | comparison | (report) |
| T11 | rolling resistance, Brixius CI 300–1500 kPa, full tanks | 0.10 (assumed) | 0.056 – 0.118 | - | analytical | (report) |
| T11 | rolling resistance, Bekker sandy loam (15 % moisture), full tanks | 0.10 (assumed) | 0.182 | - | analytical | (report) |
| T11 | rolling resistance, Bekker clayey soil (38 % moisture), full tanks | 0.10 (assumed) | 0.152 | - | analytical | (report) |

## 7. Discussion

**What the simulation independently confirms:**
- the load distribution and load transfer of Eq. 6;
- the inertial part of the start torque (Eq. 5);
- the motion under a speed loop and under a constant torque with the motor line;
- the traction threshold for the traction-only friction model;
- the equal-torque behaviour of the open differential.

These agree within 4.9 % (forces, torques, pulls) and 0.1 % (distances, speeds). The exception is one drawbar load-transfer slope, at −10.0 % (section 6.10).

**What is agreement by construction:**
- the flat and steady-climb torques (C_rr is an input);
- the wheel speed in E1 (the speed loop);
- the motor line itself.

**What neither the model nor the simulation can show:**
- the true C_rr and μ of the greenhouse soil, and sinkage;
- motor heating and thermal time constant, and the true stall torque;
- voltage drop on the supply cable;
- gear wear and backlash;
- whether the gearbox holds the robot on the slope with the power off.

**The two traction models bracket reality.**
- *Traction-only* (Gazebo) is optimistic: it treats the driven wheels' rolling resistance as free of grip.
- *Design* (math model) is conservative: it charges all of it to grip.

On soft soil, where rolling resistance is mostly soil deformation, the design value (μ ≥ 0.34 empty, 0.28 full, for a 0.4 m/s² start on 5°) is the one to plan with.

**Traction criteria.**
- **Drawbar pull:** its limit and load transfer are independently confirmed for the friction model Gazebo uses.
- **Travel reduction:** it appears only with the calibrated gradual-slip contact, and it does not move the limits.
- **Rolling resistance:** it remains an input. The two soil models disagree with each other by a factor of two, and with the paper's friction values about the available grip.

The traction behaviour of this robot on greenhouse soil is therefore **bounded but not known**.

**Motor.** The SG775 meets every requirement except the continuous rating with full tanks, which it misses by 2 % (102 % of rated). That margin is smaller than the uncertainty of C_rr (F11).
- **What it means in use:** the motor will run warm on long full-tank rows. Once the tanks are partly empty it is inside its rating (76 % of rated when empty).
- **When it could overheat:** the motor would be loaded beyond its rating, and could overheat, if any of these occur:
  - C_rr > 0.10 is measured;
  - the 25 m supply cable is dragged (+1.04 N·m, i.e. 139 % of rated);
  - the 12 V supply sags (≈ 30 % at full load over 25 m of 6 mm² cable).
- **The alternative:** the PG45775126500-71.2K (5.2 N·m rated, 55 % load) removes this risk for 1,000 EGP more.

## 8. Limitations

1. **Tilted gravity.** The slope is simulated by tilting gravity on flat ground. Wheel–ground geometry and contact on a real ramp, including the transition at its foot, are not simulated.
2. **Single friction coefficient.** Gazebo/ODE uses one μ per contact (no static/kinetic difference) and a friction pyramid.
3. **Rolling resistance as joint friction.** C_rr is a joint friction torque, so it acts as a brake at standstill (section 6.8). It also does not consume grip, which is why the thresholds are traction-only.
4. **Linear 12 V motor.** The motor is a straight torque–speed line at a constant 12 V. Heating, current limiting by the driver, cable voltage drop and PWM effects are not modelled. Currents are estimates from I₀ + T/k_t.
5. **Stall torque.** The SG775 stall torque is an estimate (10.8–11.6 N·m). Measure it, or obtain the manufacturer's datasheet.
6. **Liquid.** The liquid in the tanks is rigid (no slosh).
7. **Traction models.**
   - Brixius coefficients are as quoted in the literature; check them against ASABE D497.
   - The cone index 600 kPa is assumed.
   - The gradual-slip coefficient is calibrated to Brixius's initial slope only.
   - ODE's friction pyramid still caps the pull at μN.
   - The drawbar pull is applied as a force at the hitch (the force plugin at the lumped body's centre of mass plus the equivalent moment).
8. **Wheel inertia.** The rotating inertia of the wheels is in the simulation but not in Eq. 5. This explains the +2–3 % in the start torques.

## 9. Conclusions and recommendations

1. The force model (Eqs. 5–6) is confirmed by an independent multibody simulation within 3.1 % for loads and torques. Its requirements for the 2:1 single-motor drive are: rated ≥ 2.85 N·m at ≥ 37.1 rpm, stall ≥ 8.1 N·m, ≥ 11 W continuous.
2. **SG775125000-60K: accepted with one documented shortfall.** It holds 0.2 m/s in every case simulated, including full tanks on the 5° ramp, but runs at 102 % of its rated torque during full-tank flat cruise.
3. **Measure before building:**
   - C_rr on the greenhouse soil (a towing test with a spring balance);
   - the motor's stall torque and current (locked-rotor test at 12 V);
   - its temperature rise over one full-tank row.

   If C_rr > 0.10 or the temperature rise is excessive, use the PG45775126500-71.2K.
4. **Electrical:**
   - use a driver rated ≥ 15 A (BTS7960 class) with a current limit of about 10 A;
   - fit a 15 A fuse;
   - put the supply cable on a reel or festoon;
   - consider 24 V with a DC-DC converter on the robot, to avoid the voltage sag.
5. **Traction:** the drive's limit on the ramp is grip, not the motor. The open differential lets one slippery wheel stop the robot (T8). Plan for μ ≥ 0.34 on the ramp, or add a limited-slip or lockable differential.
6. **Gears:** the 2:1 bevel gears and the differential are adequate (S_F ≥ 2.8 at full motor stall torque).
7. **Traction, measured on the real robot:** one half-day field session settles the remaining unknowns. Use the greenhouse soil, empty and full tanks, dry and wet.
   - **Towing test:** pull the unpowered robot at a steady walking pace with a spring or luggage scale. C_rr = force / weight.
   - **Drawbar test:** the powered robot drives at 0.2 m/s against a scale tied to a fixed post, with a weight or brake to raise the load. Record the pull, the wheel turns from the encoder, and the distance travelled, giving the drawbar pull vs travel reduction curve (s = 1 − distance / (wheel turns × 2πr)).
   - **Cone index:** a hand penetrometer, average of 0–150 mm, to place the soil on F17.

   Put the measured C_rr and the pull–slip curve into `single_motor_model.py` / `traction_model.py` and rerun. The PG45 motor is the fallback if C_rr > 0.10.

## 10. Reproducibility

| Item | Location |
|---|---|
| Plan (fixed before the runs) | `VALIDATION_PLAN.md` |
| Model / predictions | `tools/single_motor_model.py`, `tools/traction_model.py` (drawbar pull, Brixius, Bekker) |
| Simulation runs (52 + 34 traction, headless, resumable) | `tools/validate_single_motor.py` → `sim_results/single_motor/results.json`, `*.npz` |
| Figures and table | `tools/plot_single_motor.py` → `sim_results/single_motor/figures/F1–F12` (PNG 300 dpi + PDF), `results_table.md` |
| Gear check | `tools/gear_check_2to1.py` → `sim_results/single_motor/gear_check.json` |
| Motor data | `src/greenhouse_robot_bringup/config/motors.yaml` (`sg775`, `ideal`) |
| Software | Ubuntu 22.04, ROS 2 Humble, Gazebo 11.10.2 (ODE), gazebo_ros2_control 0.4.10, ros2_control 2.52.2, Python 3.10.12, NumPy 1.26.4, SciPy 1.8.0, Matplotlib 3.5.1 |

```bash
cd ros2_ws && source install/setup.bash && source /usr/share/gazebo/setup.sh
python3 tools/single_motor_model.py && python3 tools/traction_model.py && python3 tools/validate_single_motor.py && python3 tools/plot_single_motor.py && python3 tools/gear_check_2to1.py
python3 tools/build_validation_md.py      # regenerates this document from the results
```

**Deviations from the plan:**
- T8 was also run at μ_low = 0.10. The planned 0.15 lies between the two models' predictions, and 0.10 gives a case where both predict failure.
- T6 stopped at 22 m (61.8 s) because the flat world is 30 m long.
- C3 was run at three μ values around the threshold instead of a full sweep.
- T9–T11 were added after the first study, at the student's request. Their plan and pass rules were written before their runs (`VALIDATION_PLAN.md` §11).

## References

1. W. Atwa, Z. Ismail, M. Egela, M. G. Alkalla, "Teleoperated Mobile Robot for Pesticide Spraying and Greenhouse Navigation: Numerical Analysis," *Mansoura Engineering Journal*, 2026, doi:10.58491/2735-4202.3519.
2. S. Yoo et al., tyre stiffness and damping on agricultural soil, 2021 (as cited in [1]).
3. ISO 10300-3, Calculation of load capacity of bevel gears — Part 3: Calculation of tooth root strength (simplified method used).
4. RAM Electronics, SG775125000-60K and PG45775126500-71.2K product pages, ram-e-shop.com, read 2026-11-11.
5. J. Y. Wong, *Theory of Ground Vehicles*, 4th ed., Wiley, 2008; *Terramechanics and Off-Road Vehicle Engineering*, 2nd ed., Butterworth-Heinemann, 2010.
6. M. G. Bekker, *Introduction to Terrain-Vehicle Systems*, University of Michigan Press, 1969.
7. W. W. Brixius, "Traction prediction equations for bias ply tires," ASAE Paper 871622, 1987; ASABE Standard D497, *Agricultural Machinery Management Data*.
8. NASA TM-20250006958, *An Overview of Tire-Ground Contact Modeling Approaches* (Bekker–Wong soil constants).
9. W. L. Oberkampf and C. J. Roy, *Verification and Validation in Scientific Computing*, Cambridge University Press, 2010.
