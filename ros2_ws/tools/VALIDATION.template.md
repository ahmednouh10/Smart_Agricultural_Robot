# Sizing and simulation-based validation of a single-motor open-differential drive for a greenhouse robot

*Study of 2026-11-11. The plan, fixed before any run, is `VALIDATION_PLAN.md`. It supersedes `VALIDATION_superseded_2026-11-09.md`.*

## Abstract

The mobile base of the greenhouse robot is driven by one DC motor through an open differential with a 2:1 final drive. We derived the drive requirements from a quasi-static force model, using the same mass, centre-of-mass, geometry and soil parameters as the earlier study:
- rated torque ≥ 2.85 N·m at ≥ 37.1 rpm;
- stall torque ≥ 8.1 N·m;
- ≥ 11 W continuous output.

We selected a motor from local Egyptian suppliers. We then tested the model's predictions in a multibody simulation (Gazebo 11, ODE). Before any run we classified each prediction as **independent**, **by construction** or **not modelled**, and fixed a pass rule of ±10 %:
- **Wheel normal forces, start-up torques, drawbar pull, distances and speeds:** {{N_PASS}} of {{N_INDEP}} independent comparisons pass the ±10 % rule (largest passing difference {{MAX_PASS}} %). One fails exactly at the limit: the drawbar load-transfer slope of the empty robot at μ 0.3 ({{FAIL_DIFF}} %), where the pull range is shortest (section 6.10).
- **Traction limit on the 5° ramp:** the simulated limit lies within one sweep step (0.02) of the traction-only prediction.
- **Open differential with one wheel on low grip:** behaves as predicted.

The selected motor, SG775125000-60K (RAM Electronics, 1,950 EGP):
- holds 0.2 m/s on flat ground and on the 5° ramp with full tanks;
- uses 63 % of its estimated stall torque at the ramp start;
- with full tanks on flat ground runs at **102 % of its rated torque**. This is the one sizing rule it does not meet. The margin to the rule is smaller than the uncertainty of the assumed rolling resistance.

The 2:1 bevel gears pass a tooth-root check with safety factors ≥ 2.8.

**Traction criteria (addendum).**
- **Drawbar pull:** the drawbar-pull limit matches the model within 4.1 %.
- **Travel reduction (slip):** a calibrated gradual-slip contact gives {{FDS_SLIP_F}}–{{FDS_SLIP_E}} % travel reduction on the 5° climb. It leaves the traction thresholds unchanged.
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

{{REQ_TABLE}}

**Requirements.** The ramp is short, so the continuous load is flat cruise with full tanks.
- Rated torque ≥ **{{T_RATED_MIN}} N·m**.
- Stall torque ≥ **{{T_STALL_MIN}} N·m**, from the ramp peak {{T_PEAK}} N·m with the rule peak ≤ 80 % of stall.
- Speed ≥ **{{RPM_MIN}} rpm** under load.
- Output ≥ **{{P_CONT}} W** continuous.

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
| continuous torque, full, flat | {{CONT_PCT}} % of rated ({{CONT_PCT_E}} % empty) | ≤ 100 % | **marginal (+2 %)** |
| peak torque, full, 5° start | {{PEAK_PCT}} % of estimated stall | ≤ 80 % | pass |
| speed on the motor line, full | flat {{RPM_FLAT}} rpm, ramp {{RPM_RAMP}} rpm | ≥ 37.1 rpm | pass |
| current, full: flat / ramp / start | {{I_FLAT}} / {{I_RAMP}} / {{I_PEAK}} A | driver ≥ 15 A | pass with a BTS7960 class driver |

**Gears.** The 2:1 straight bevel set (z15/z30, m = 2.5 mm, b = 12 mm) and the differential (z10/z16) were checked with the simplified ISO 10300 tooth-root method (`tools/gear_check_2to1.py`). The load is the full motor stall torque, 18.4 N·m at the axle. Safety factors are {{SF_FINAL}} and {{SF_SPIDER}} (42CrMo4 QT), against 1.4 required. Details: `MASS_AND_DRIVETRAIN.md` §5.3.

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

**Thresholds.** The robot climbs from μ = **{{THR_E}}** (empty) and **{{THR_F}}** (full).
- The traction-only model predicts {{TO_E}} and {{TO_F}} for a start at 0.4 m/s².
- For a start with no acceleration it predicts {{TO_E0}} and {{TO_F0}}.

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

{{T7_TABLE}}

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

{{T9_TABLE}}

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

**Setup.** ODE's force-dependent slip was set so that each rear wheel's initial pull–slip slope equals Brixius's: k = V / [0.88(1 − e^(−0.1 Bn)) · 7.5 · W], {{K_E}} (m/s)/N empty and {{K_F}} full.

**Results.**
- The pull now rises with slip (F15) and reaches the same limit as before (T10 rows of the table, within 3.3 %).
- The limit is set by μ, not by the slip model.
- Beyond the start, the shape differs from Brixius. Brixius keeps rising to 40 % slip; the simulation saturates at μ.

![F18](sim_results/single_motor/figures/F18_sweep_slip_models.png)

*Figure F18. Distance climbed in 10 s on 5° vs μ, stick/slide and gradual slip.*

**Rerun traction sweep.** The thresholds are unchanged: 0.22 empty, 0.16 full. While climbing, the robot now runs at a steady **{{FDS_SLIP_E}} % (empty) and {{FDS_SLIP_F}} % (full) travel reduction**, where stick/slide gave 0 %. It covers 1.87 m instead of 1.93 m in 10 s.

**Evidence.** The initial slope is calibrated, so it agrees by construction; only the change in the thresholds and the climbing slip are results.

### 6.12 Rolling resistance: independent estimate (T11, analytical)

![F17](sim_results/single_motor/figures/F17_rolling_resistance_estimates.png)

*Figure F17. Rolling resistance of the robot: Brixius (motion resistance at zero slip, 1/Bn + 0.04) vs soil cone index, Bekker rigid-wheel compaction resistance for two soils, the assumed 0.10, and the SG775 rating limit.*

{{T11_TABLE}}

**The two models.** They bracket the assumed 0.10:
- Brixius gives 0.05–0.12. It drops as the soil gets firmer.
- Bekker gives 0.12–0.18 for loose sandy loam and wet clay. It predicts 5–14 mm of sinkage under the 0.206 m wheels.

**Limits of both models.** The wheel is outside both models' calibrated range:
- Brixius was fitted to agricultural pneumatic tyres;
- Bekker's rigid-wheel formula loses accuracy below about 0.5 m diameter.

**What this means for the motor.** The SG775 stays within its rating only if C_rr ≤ 0.098 (full tanks). That holds for firm soil (Brixius, CI > 400 kPa) and fails for loose soil (Bekker). **Rolling resistance is the decisive unknown, and the analysis cannot resolve it.** The field towing test of section 9 can.

### 6.13 All comparisons

{{RESULTS_TABLE}}

## 7. Discussion

**What the simulation independently confirms:**
- the load distribution and load transfer of Eq. 6;
- the inertial part of the start torque (Eq. 5);
- the motion under a speed loop and under a constant torque with the motor line;
- the traction threshold for the traction-only friction model;
- the equal-torque behaviour of the open differential.

These agree within {{MAX_PASS}} % (forces, torques, pulls) and 0.1 % (distances, speeds). The exception is one drawbar load-transfer slope, at −10.0 % (section 6.10).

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
