# Validation plan: single-motor rear drive (one motor, open differential, 2:1)

Status: **EXECUTED 2026-11-11.** Motor: SG775125000-60K (student's choice). Results: `VALIDATION.md`. Below is the plan as fixed before the runs, with the deviations listed in VALIDATION.md §10.

Original status: **PLAN.** Written 2026-11-11; updated the same day with the student's answer (the 5° slope is a short ramp) and the store survey (section 7). It replaces the twin-motor (2 × 36GP-555, 5:1) study in `VALIDATION.md`.

## 1. Purpose and scope

**Question.** With the drive as built (one motor, one open differential, the wheels turning at half the motor speed with twice its torque), what motor ratings does the mobile base need, and does a motor available in Egypt meet them?

**Method.** Predict from the math model first. Then test each prediction in Gazebo. A claim is made only where the simulation can test it independently (section 4).

**In scope:** the rear drive of the mobile base: required torque, speed and power, traction and friction limits, motion response, motor selection.
**Out of scope:** steering (NEMA 17, already validated, not affected), the arm, perception. Their existing results are kept as they are.

**Rule for the robot model:** only parts that are in the CAD. No joints, parts or sensors are added. Parameters may change.

## 2. Fixed inputs

No motor is assumed. Every input is the value used in the earlier study.

| Quantity | Value | Source |
|---|---|---|
| Mass, empty / full tanks | 35.6 / 47.9 kg | part estimate, calibrated to the student's spreadsheet |
| Centre of mass ahead of the rear axle, X | 167 / 111 mm | same |
| Centre of mass height, H | 317 / 333 mm | same |
| Wheelbase L, rear track | 0.390 m, 0.440 m | CAD |
| Wheel radius r | 0.103 m | CAD |
| Final drive ratio n (motor turns per wheel turn) | **2.0** | student, 2026-11-11 |
| Drivetrain efficiency η | 0.85 | ASSUMED (bevel pair + differential) |
| Rolling resistance C_rr | 0.10 | ASSUMED (soft soil); to be measured |
| Design slope θ | 5°, **a short ramp crossed in a few seconds** | student, 2026-11-11 |
| Cruise speed V, acceleration a | 0.2 m/s, 0.4 m/s² | student / reference paper |
| Tyre–soil friction μ | 0.5, 0.4, 0.3 (paper values); greenhouse soil 0.40 | literature |
| Contact stiffness, damping | 500 kN/m, 3 kN·s/m | Yoo et al. 2021 |

## 3. Predictions from the math model (n = 2)

Axle torque (Eq. 5): T_axle = (M g sinθ + C_rr M g cosθ + M a) · r. Motor torque: T_m = T_axle / (n η). Motor speed at 0.2 m/s: n V / r = 3.88 rad/s = **37.1 rpm** (wheel 18.5 rpm).

| Load case | T_axle [N·m] | T_m [N·m] | T_m [kg·cm] | Motor power [W] | Rear normal force [N] | μ needed: design / traction-only |
|---|---|---|---|---|---|---|
| empty, flat cruise | 3.60 | 2.12 | 21.6 | 8.2 | 200 | 0.17 / 0.07 |
| empty, flat, accelerating | 5.06 | 2.98 | 30.4 | 11.6 | 211 | 0.23 / 0.13 |
| empty, 5° steady climb | 6.72 | 3.95 | 40.3 | 15.3 | 224 | 0.29 / 0.19 |
| empty, 5° start | 8.19 | 4.81 | 49.1 | 18.7 | 235 | 0.34 / 0.24 |
| full, flat cruise | 4.84 | 2.85 | 29.0 | 11.1 | 336 | 0.14 / 0.04 |
| full, flat, accelerating | 6.82 | 4.01 | 40.9 | 15.6 | 353 | 0.19 / 0.09 |
| full, 5° steady climb | 9.04 | 5.32 | 54.2 | 20.7 | 370 | 0.24 / 0.14 |
| **full, 5° start (peak)** | **11.02** | **6.48** | **66.1** | 25.2 | 386 | 0.28 / 0.18 |

The two μ columns:
- **design** = total tractive force / rear normal force. This is the math model's value. It is the safe one for real soil.
- **traction-only** leaves out the driven wheels' own rolling resistance. This is what the Gazebo contact model can reproduce (explained in `VALIDATION.md`).

**Duty (student, 2026-11-11):** the 5° slope is a short ramp. So the continuous load is flat cruise with full tanks, and the ramp is a short-time load of a few seconds.

**Motor requirements that follow:**

| Rating | Requirement | From |
|---|---|---|
| Rated (continuous) torque | ≥ 2.85 N·m (29 kg·cm) | full tanks, flat cruise; rule: continuous load ≤ rated torque |
| Stall torque | ≥ 8.1 N·m (83 kg·cm) | ramp peak 6.48 N·m; rule: peak ≤ 80 % of stall |
| Short-time torque (ramp) | 5.32 N·m steady, 6.48 N·m peak, each below the gearbox's allowed torque if the datasheet states one | full tanks on the 5° ramp |
| Speed under load | ≥ 37.1 rpm at 2.85 N·m | 0.2 m/s on flat ground |
| Output power | ≥ 11.1 W continuous; 20.7 W on the ramp at full speed | T_m · ω_m |
| Current | rated and stall current set the driver and fuse size; reported for each candidate | datasheet |

Speed on the ramp is reported. It is not a pass criterion: a slower climb over a short ramp is acceptable.

## 4. What the simulation can and cannot validate

Each result in the report must carry one of these three labels.

| Label | Meaning | Quantities |
|---|---|---|
| **Independent** | Gazebo computes it from rigid-body dynamics and contact. Agreement with the math model is real evidence. | rear/front normal forces on flat, slope and under acceleration (Eq. 6); peak torque when starting on the slope (Eq. 5 inertia + gravity terms); slip onset against μ; open-differential behaviour on unequal grip; displacement, speed and time response under a motor torque–speed limit; climb speed with a given motor |
| **By construction** | The value is an input, so agreement proves only that the setup is consistent. | flat cruise torque (C_rr is applied as a wheel-joint friction torque); η; the motor torque–speed line itself |
| **Not modelled** | Gazebo cannot show it. It needs a bench or field test, or stays analytical. | the true C_rr and μ of the soil; sinkage; motor heating and current; voltage drop on the cable; gear tooth strength (analytical, ISO 6336); backlash; whether the gearbox holds the robot on the slope with power off |

## 5. Test matrix

Common setup: Gazebo Classic 11, ODE, 1 ms step, effort mode, `DifferentialEffortController` (one speed loop, equal torque split = open differential). Slope by tilted gravity. Flat world `flat_30m.world`. Each run records `/joint_states`, `/ground_truth`, and the wheel force-torque sensors.

Pass rule, fixed before running: independent quantities within **10 %** of the prediction. The actual difference is always reported.

Tests T1–T4 use an **ideal torque source** (no motor limit), so they test the requirement, not a motor. Tests T5–T8 use the selected motor's torque–speed line.

| Test | Objective | Prediction | Runs | Figures |
|---|---|---|---|---|
| **T1** Static wheel loads | Check mass and centre of mass in the model | Eq. 6 at θ = 0 and 5°, a = 0 | empty, full × 0°, 5° | F9 |
| **T2** Normal-force transfer | Eq. 6 under acceleration | N_r rises by M(g sinθ + a)H / L | 5° start, empty and full | F9 |
| **T3** Required torque | Eq. 5 | table in section 3 | flat cruise (by construction), 5° steady, 5° start; empty and full | F1 |
| **T4** Traction limit | Find the lowest μ at which the robot starts on 5° | traction-only: 0.24 empty, 0.18 full; design: 0.34, 0.28 | μ from 0.40 down to 0.10 in steps of 0.02, empty and full | F7, F8 |
| **T5** Constant speed (paper test E1) | Motion response with the selected motor | ω = 2V/d = 111.25 °/s for 120.8 s → 24.16 m | empty and full, μ 0.4 | F3, F4, F5 |
| **T6** Constant torque (paper test E2) | Response to a fixed motor torque; friction dependence | a = (n η T_m / r − C_rr M g) / M, capped by μ N_r | rated torque, μ 0.5, 0.4, 0.3 | F6 |
| **T7** Ramp with the selected motor | Operating point, margins, speed on the ramp, motor current (from torque) | intersection of the load torque with the motor line | 5° start and steady climb, empty and full, μ 0.4 | F2 |
| **T8** Open differential on unequal grip | One motor + open differential: the low-grip wheel limits the drive | total drive force ≤ 2 · μ_low · N_wheel; the low-grip wheel spins | left wheel μ 0.15, right wheel μ 0.5, 5° start, full | F10 |

Slip ratio: s = (ω r − v) / (ω r), with ω the mean rear wheel speed and v the ground-truth speed.

Notes for whoever runs it:
- **Ideal torque source (T1–T4):** a `motors.yaml` drive entry labelled IDEAL, with stall torque and no-load speed set far above the requirement, so the motor limit never acts.
- **T4 pass:** the simulated threshold is within one μ step (0.02) of the traction-only prediction.
- **T8 unequal grip:** add separate `mu_left` / `mu_right` arguments for the rear tyres in the Gazebo xacro (a parameter, not a part). Gazebo uses the lower of tyre μ and soil μ, so keep the soil at 0.5. The predicted limit uses N_wheel = N_r / 2.
- **Tank fill and rolling resistance:** `tank_fill:=0|1` and `crr:=0.10`, as in the earlier study.

**Numerical credibility (run once):**
- Step size: repeat the 5° full start at 0.5 ms. Peak torque and N_r must change by less than 2 %. (F12)
- Repeatability: run one case three times; report the spread.
- Contact stiffness: repeat T4's threshold with kp halved and doubled. The threshold must not move by more than one μ step.

**Analytical sensitivity (no simulation):** required motor torque against C_rr 0.05–0.15 and η 0.75–0.95, for the continuous and the peak case. (F11) This shows how much the two assumed inputs move the motor choice.

## 6. Figures

All figures: system matplotlib (3.5.1, do not upgrade), one style file, SI units on every axis, math model as lines and simulation as markers, colour-blind-safe colours, no titles inside the figure (the caption goes in the document), PNG at 300 dpi plus vector PDF, saved in `sim_results/single_motor/`.

| Fig. | Content |
|---|---|
| F1 | Required motor torque against slope 0–6° for 0, 50, 100 % tank fill, steady and with acceleration; simulation points |
| F2 | Motor torque–speed map: candidate motor lines, rated point and 80 % of stall, required operating points |
| F3 | T5: displacement and speed against time, prediction and simulation |
| F4 | T5: rear-left wheel torque and angular speed against time |
| F5 | T5: normal reaction force on one wheel against time, with the static prediction |
| F6 | T6: displacement and speed against time for μ 0.5, 0.4, 0.3 |
| F7 | T4: slip ratio and displacement against time for selected μ |
| F8 | T4: distance climbed in 10 s against μ, with both analytical thresholds marked |
| F9 | T1, T2: rear normal force, prediction against simulation |
| F10 | T8: left and right wheel speed and robot speed against time |
| F11 | Sensitivity of the required torque to C_rr and η |
| F12 | Step-size check |

## 7. Motor selection

### 7.1 Procedure
1. Take the requirements from section 3.
2. Search **local Egyptian stores only**. Record for each candidate: model, voltage, rated torque and speed, rated and stall current, power, price, stock, link, date checked.
3. Reject any candidate that fails a requirement. Among those that pass, weigh margin, current (driver and battery) and price. Do not change n, the mass or the requirements to make a motor pass.
4. For the selected motor: confirm its datasheet and its availability with the store, write its data into `motors.yaml`, regenerate the URDF limits, run T5–T8.
5. Report the margins: continuous torque as % of rated, peak as % of stall, speed reached on flat ground and on the ramp, currents.

### 7.2 Store survey (checked 2026-11-11)

Stores read: Makers Electronics (all 86 DC-motor listings), RAM Electronics (motor category, 9 pages), Micro Ohm, Electrolik, Ekostra (partly), Future Electronics (search results only; the site rate-limited the reader). UGE was not readable (HTTP 403). No store lists a wiper motor.

Values are the stores' own. *Italic* values are estimates from a straight torque–speed line through the no-load and rated points; they must be confirmed on the datasheet. The store pages were read through an automatic summary, so every number of the chosen motor must be checked on the page before buying.

| Motor (store, price, stock) | No-load speed | Rated torque @ speed, current | Stall torque, current | Rated output | Verdict against section 3 |
|---|---|---|---|---|---|
| **PG45775126500-71.2K**, 45 mm planetary + 775 (RAM, 2,950 EGP, **out of stock**) | 100 rpm, < 2 A | 5.2 N·m (53 kgf·cm) @ 83 rpm, < 8 A | *≈ 30 N·m*, *≈ 37 A* | *45 W* | **PASS, with margin.** Flat full = 55 % of rated; ramp 5.32 N·m ≈ rated; peak = *21 % of stall* |
| **SG775125000-60K**, spur gearbox + 775 (RAM, 1,950 EGP, **out of stock**) | 83 rpm, 0.5 A | 2.79 N·m (28.5 kg·cm) @ 63 rpm, 4 A | *≈ 11 N·m*, 14 A; the page also gives 87 kg·cm "at maximum efficiency" | 20 W | **MARGINAL.** Flat full = 102 % of rated (fails the rule by 2 %); flat empty = 76 %; peak = *59 % of stall*; speed is enough on flat ground and on the ramp |
| ZYT76-100R, 80 W (RAM, 5,950 EGP, out of stock) | 114 rpm, 2.1 A | max 8.78 N·m @ 100 rpm, 10–11 A | not stated | 80 W | Passes, but three times the price and far oversized |
| 32GP-31ZY 30 rpm (Makers, 1,250 EGP, in stock) | 30 rpm, 0.45 A | 3.34 N·m (34 kg·cm), 1.8 A | 12.2 N·m (124 kg·cm), 5 A | *9.5 W at most* | **FAIL on speed and power.** With n = 2 the robot reaches only about 0.12 m/s loaded; 9.5 W is below the 11.1 W needed |
| 36GP-555 60 rpm (Makers, 1,650 EGP, in stock) | 60 rpm, 0.4 A | torque not stated; 40 rpm, 1 A | torque not stated; 6 A | not stated | **Cannot be selected:** no torque data. 12 V × 1 A at the rated point is below the mechanical power needed |
| 5840-31ZY worm 60 rpm (Makers, 1,200 EGP, in stock) | 60 rpm | not stated | not stated | not stated | **Cannot be selected:** no torque data |
| 36GP-555 118 rpm (Makers, 1,500 EGP, in stock) | 118 rpm | 1.08 N·m (11 kg·cm) @ 96 rpm, 2 A | 3.63 N·m (37 kg·cm), 8 A | 11 W | **FAIL:** rated torque 38 % of the requirement, stall below the ramp torque |
| JGB37-545 70 rpm (Makers, 650 EGP, in stock) | 70 rpm | not stated; 58 rpm, ≤ 1 A | 3.4 N·m (35 kg·cm), 3.8 A | not stated | **FAIL:** stall below the ramp torque |
| JGA25-370, JGB37-520, GA25, N20 families (all stores, 250–950 EGP) | — | ≤ 1 N·m | ≤ 3 N·m | ≤ 5 W | **FAIL:** far too small |

Product pages (read 2026-11-11):
- PG45775126500-71.2K: https://www.ram-e-shop.com/shop/dc-pg455126000-71k-dc-planetary-geared-motor-12vdc-70-rpm-2-65-n-m-model-pg455126000-71k-6871
- SG775125000-60K: https://www.ram-e-shop.com/shop/dc-sg775125000-60k-dc-geared-motor-12vdc-83-rpm-2-79-n-m-model-sg775125000-60k-6873
- ZYT76-100R: https://www.ram-e-shop.com/shop/dc-zyt76-100r-80w-90mm-dc-geared-motor-high-torque-80-watt-100-rpm-8-78-n-m-model-zyt76-100r-90mm-6811
- 32GP-31ZY 30 rpm: https://makerselectronics.com/product/32gp-31zy-high-torque-planetary-reduction-dc-gear-motor-12v-30rpm-d-shape-7mm-with-mount-bracket/
- 36GP-555 60 rpm: https://makerselectronics.com/product/36gp-555-dc-gear-motor-12v-60rpm/
- 5840-31ZY 60 rpm: https://makerselectronics.com/product/5840-31zy-high-torque-worm-dc-gear-motor-12v-60rpm-d-shaft-8mm-with-bracket/
- 36GP-555 118 rpm: https://makerselectronics.com/product/36gp-555-motor-12v-118rpm-planetary-gearbox-stall-torque-37kg-cm/
- JGB37-545 70 rpm: https://makerselectronics.com/product/jgb37-545-high-torque-dc-gear-motor-12v-70rpm-35kg-cm-with-bracket/

**Finding.** No motor that is in stock today in the surveyed stores meets the requirements. The only motors that do are RAM's 775-class geared motors, and both were listed as out of stock on 2026-11-11.

### 7.3 Choice

**Recommended: PG45775126500-71.2K (RAM Electronics, 2,950 EGP).** It is the only candidate under 3,000 EGP that passes every rule.
- **Torque:** continuous load at 55 % of rated; the ramp at about rated torque for a few seconds.
- **Power:** about 45 W rated output against 11 W needed on flat ground and 21 W on the ramp.
- **Speed:** 100 rpm no-load is faster than the 37 rpm needed, so the speed loop holds 0.2 m/s by PWM, on the ramp too.
- **Current:** about 5 A on flat ground with full tanks, about 8 A on the ramp (estimates from the rated point). The driver needs ≥ 10 A continuous and a **current limit near 10 A** (about 7 N·m at the motor). Without a limit, the estimated stall torque would give 52 N·m at the axle, far above what the tyres can transmit and what the differential should carry.
- **Price:** 1,000 EGP more than the alternative below.

**Lower-cost alternative: SG775125000-60K (RAM, 1,950 EGP).** Its speed fits better (83 rpm no-load) and it draws less current (4 A rated, 14 A stall). But flat cruise with full tanks needs 102 % of its rated torque, so it has no continuous margin at full load, and C_rr is itself an assumed input.

**Before buying:** confirm with RAM that the motor can be ordered, and check the datasheet for stall torque, stall current and the gearbox's allowed torque.

**If neither can be obtained:** report that no local electronics-store motor fits the 2:1 drive. Do not test with a motor that fails section 3 and call the design validated.

## 8. Files to change and deliverables

| File | Change |
|---|---|
| `src/greenhouse_robot_bringup/config/motors.yaml` | one drive entry: one motor, `ratio: 2.0`, `shared_by: 2`; remove the `old`/`new` options |
| `tools/generate_body.py` → `greenhouse_robot_body.xacro` | regenerate the rear-wheel effort and velocity limits; motor mass only if the selected motor's mass differs |
| `launch/sim.launch.py`, `base_demo.launch.py`, `live_plot.py`, `compare_motors.py` | remove the `drive:=old|new` choice; keep `final_drive` |
| `tools/validate_base.py`, `hillstart_mu.py` | n = 2; add T4 sweep, T8, the credibility checks; one plotting module with the shared style |
| `tools/drivetrain_sizing.py` → `MASS_AND_DRIVETRAIN.md` §5 | bevel pair and differential gear check (ISO 6336) for 2:1 and the new torque |
| `VALIDATION.md` | rewritten in paper form: inputs, predictions, method, results with the three labels, discussion, limitations. The twin-motor study moves to a short "superseded" note |
| `docs/model_src/build_model_pdf.py` → `Mathematical_Model.pdf` | n = 2, new requirement table, new motor, new figures |
| `SIMULATION.md`, `URDF_ANALYSIS.md` changelog, memory | updated commands and the decision |

Not included unless asked: the PowerPoint.

## 9. Calls made in this plan (for the student to check)

1. **Continuous case = full-tank flat cruise.** Decided by the student (2026-11-11): the slope is a short ramp. The ramp is a short-time load.
2. **Speed target 0.2 m/s on flat ground.** The ramp speed is reported, not required.
3. **T8 (unequal grip) is added.** It was not in the earlier study. It follows directly from using one motor with an open differential.
4. **Pass rule stays at 10 %**, as in the earlier study.
5. **The PowerPoint is left out** of this round.
6. **Motor: PG45775126500-71.2K is recommended** (section 7.3). It needs the student's approval and a stock check with RAM before the tests T5–T8 use it.

## 10. Execution order

Use the `ros2` skill for the controller, launch and URDF changes, and the `matplotlib` skill for every figure.

1. Update `motors.yaml` to an ideal source with n = 2; regenerate; build; check the URDF.
2. Run T1–T4 and the credibility checks. Write the requirement results.
3. Confirm the motor with the student and the datasheet (section 7.3). The store survey is done.
4. Put the selected motor in; run T5–T8.
5. Gear check for 2:1.
6. Figures F1–F12.
7. Rewrite `VALIDATION.md`; update the PDF and the other documents.
8. Final check: clean build, all four URDF variants parse, every number in the documents traced to a results file.

## 11. Addendum (2026-11-11): traction criteria T9–T11

**Why.** Off-road traction is normally described by three criteria: drawbar pull, travel reduction (slip) and rolling resistance. The first study covered them only partly:
- rolling resistance was an assumed input;
- slip was only "grips or spins";
- drawbar pull was not tested.

The student asked to add all three. Requested 2026-11-11.

**Inputs.** As in section 2, plus:
- drawbar hitch at the rear axle, height 0.103 m;
- cone index CI 300–1500 kPa, reference 600 kPa (ASSUMED soft bed soil; measure with a penetrometer);
- rigid-wheel deflection ratio 0;
- Bekker soil constants from NASA TM-20250006958 (sandy loam; clayey soil).

**Models** (`tools/traction_model.py`):
- **Coulomb drawbar limit with drawbar load transfer:**
  - traction-only: DP_max = Mg[μ(L−X) − C_rr X] / (L − (μ + C_rr) h);
  - design: DP_max = Mg[μ(L−X) − C_rr L] / (L − μh).
- **Motor-limited pull:** DP = nηT_line(v)/r − C_rr M g.
- **Brixius (1987) / ASAE D497:** gross traction, motion resistance and net traction vs slip from the mobility number Bn. The coefficients are as quoted in the literature, to be checked against ASABE D497. The 0.206 m wheel is outside Brixius's data range.
- **Bekker:** rigid-wheel compaction resistance, z₀ = [3W/((3−n)(k_c + b k_φ)√D)]^(2/(2n+1)) and R_c = (k_c + b k_φ) z₀^(n+1)/(n+1). It loses accuracy below about 0.5 m wheel diameter.

| Test | What | Runs | Evidence |
|---|---|---|---|
| **T9** Drawbar pull, stick/slide contact | 0.2 m/s on flat ground. A rearward pull at the hitch rises at 4 N/s until the robot stops; record DP, slip, speed, wheel torque and N_r. Gives DP–slip, net traction ratio NTR = DP/W, tractive efficiency TE = DP·v/(T_axle·ω), DP_max, and load transfer ΔN_r = DP·h/L. | ideal source, μ 0.3/0.4/0.5, empty and full (6); SG775, μ 0.4, empty and full (2) | DP_max and ΔN_r: independent. DP vs speed with the SG775: motor line and C_rr are inputs, so consistency. |
| **T10** Gradual slip (ODE force-dependent slip) | Contact slip coefficient k = V / (Brixius initial slope), per fill, at CI = 600 kPa. Repeat the drawbar test, and repeat the 5° traction sweep for μ 0.10–0.30. | DP: μ 0.3/0.4, empty and full (4); sweep: 11 μ × 2 fills (22) | The slope is calibrated (by construction). The curve shape beyond the start, the saturation at μ, and the change of the ramp threshold are what is shown. |
| **T11** Rolling resistance, independent estimate | Analytical: Brixius MR at s = 0 vs CI, and Bekker R_c for two soils, compared with the assumed 0.10. Field procedure (towing test and drawbar test on the real robot) written out. | none | analytical; the measurement is the real validation |

**Pass rules (fixed before the runs):**
- DP_max within ±10 % of the traction-only prediction;
- ΔN_r within ±10 %;
- T10 is reported, not pass/fail, because the slip model is calibrated.

**Figures:**
- F13: DP–slip and N_r vs DP;
- F14: NTR and TE vs slip;
- F15: gradual-slip DP–slip vs Brixius;
- F16: SG775 drawbar pull vs speed, with the cable-drag load;
- F17: rolling resistance from Brixius and Bekker vs 0.10;
- F18: traction sweep, stick/slide vs gradual slip.

## 12. Amendment (2026-11-18): SG775 stall torque from the datasheet

**Change (student decision, 2026-11-18).**
- `motors.yaml` `sg775.torque`: **10.8 → 11.6 N·m** at the gearbox output.
- Source: the manufacturer datasheet `docs/datasheets/GF775125000_series_datasheet_103147.572.pdf`. Bare 775 motor:
  stall 264.4 mN·m, no-load 5000 rpm; gearbox 60.2:1 (5000 / 83 rpm); gearbox efficiency 0.73 (0.727 from the store's
  rated point, 0.729 from the datasheet's 3-stage −134K entry). Result: 11.58–11.61 N·m.
- The datasheet also confirms the linear torque–speed line: it predicts the rated torque within 3.8 %.
- The old value was an estimate from the store currents. The study already named 11.6 N·m as the alternative
  (VALIDATION.md §4, §8 item 5).

**Derived values updated the same day:**
- URDF rear-wheel effort limit 9.18 → 9.86 N·m (regenerated by `tools/generate_body.py`; only these two lines changed);
- `controllers_effort.yaml` `drive_motor.stall_torque`;
- the gear check (`tools/gear_check_2to1.py`, re-run → `sim_results/single_motor/gear_check.json`): design axle torque
  18.4 → 19.7 N·m; S_F final drive 2.81 → 2.62 (42CrMo4 QT), spider 3.89 → 3.62. Still ≥ 1.4 required. Half-shaft
  d_min 10.5 → 10.8 mm (CAD Ø25).

**Status of the existing results (not re-run):**
- `VALIDATION.md` and `sim_results/single_motor/results.json` were produced with **10.8 N·m**.
- The ideal-source tests (T1–T4, C1–C3) do not depend on it.
- The SG775 tests (T5–T9 SG775 runs, the motor-selection margins of §7) used the 7 % lower, conservative stall torque.
  The motor-line results are therefore conservative: margins are slightly better with the datasheet value, not worse.
- **Do not regenerate `VALIDATION.md` before the SG775 tests are re-run.** Its model predictions would use 11.6 N·m
  while its Gazebo results used 10.8.
- Re-running T5–T9 (SG775) with the new value is the open follow-up.
