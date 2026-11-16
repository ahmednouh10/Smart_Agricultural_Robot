# SUPERSEDED (2026-11-11): validation of the earlier drives (32GP-31ZY 1:1, twin 36GP-555 5:1)

> The student fixed the drive as built on 2026-11-11: ONE motor, open differential, final drive 2:1, motor SG775125000-60K. The current study is `VALIDATION.md`. This file is kept unchanged below as the record of the earlier study. Its drives are still in `motors.yaml` as `32gp31zy_30rpm` and `twin_36gp555`, so it stays reproducible.

# Validation of the mobile base: Gazebo (effort mode) vs the math model

Math model: `docs/Mathematical_Model.pdf` (`docs/model_src/build_model_pdf.py`). The simulation uses the same parameters:
M = 35.6 / 47.9 kg, X = 167 / 111 mm, H = 317 / 333 mm, L = 0.39 m, r = 0.103 m, C_rr = 0.10, θ = 5°, a = 0.4 m/s², n = 3, η = 0.85.
The slope is simulated by tilting gravity. **Scope: mobile base only** (the manipulator was left out on request).

Pass rules:
- **Agreement:** math and simulation within 10 %.
- **Motor margin:** DC motor ≤ 80 % of stall; steppers ≤ 50 % of pull-out (they have no feedback).

## Main table
| case | math model | simulation | difference % | motor capacity | margin | result |
|---|---|---|---|---|---|---|
| V1 flat 0.2 m/s, empty: axle torque (by construction) | 3.6 N m | 3.63 N m | +0.8 | - | - | PASS |
| V2 5° start, empty: peak axle torque (Eq. 5) | 8.19 N m | 8.61 N m | +5.2 | - | - | PASS |
| V2 5° steady climb, empty: axle torque (Eq. 5, a = 0) | 6.72 N m | 6.73 N m | +0.2 | - | - | PASS |
| V2 5° start, empty: rear normal force (Eq. 6, a = 0.4) | 235 N | 236 N | +0.4 | - | - | PASS |
| V2 5° steady, empty: rear normal force (Eq. 6, a = 0) | 224 N | 224 N | -0.0 | - | - | PASS |
| V3 drive motor torque T_d/(nη), empty | 3.21 N m | 3.38 N m | +5.2 | 14 | 24 % of cap (limit 80 %) | PASS |
| V3 drive motor speed n·v/r, empty | 5.83 rad/s | 5.83 rad/s | -0.0 | 10.5 | 55 % of cap (limit 80 %) | PASS |
| V2 5° start from rest, empty, μ 0.5: climbs? | math (μ≥0.34): climbs; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.4: climbs? | math (μ≥0.34): climbs; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.3: climbs? | math (μ≥0.34): slips; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.25: climbs? | math (μ≥0.34): slips; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.73 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.2: climbs? | math (μ≥0.34): slips; traction-only (μ≥0.24): slips | slips (v 0.00 m/s, slip 100 %, 0.00 m) | - | - | - | PASS |
| V1 flat 0.2 m/s, full: axle torque (by construction) | 4.84 N m | 4.85 N m | +0.2 | - | - | PASS |
| V2 5° start, full: peak axle torque (Eq. 5) | 11 N m | 11.5 N m | +4.5 | - | - | PASS |
| V2 5° steady climb, full: axle torque (Eq. 5, a = 0) | 9.04 N m | 9.06 N m | +0.2 | - | - | PASS |
| V2 5° start, full: rear normal force (Eq. 6, a = 0.4) | 386 N | 388 N | +0.4 | - | - | PASS |
| V2 5° steady, full: rear normal force (Eq. 6, a = 0) | 370 N | 370 N | -0.1 | - | - | PASS |
| V3 drive motor torque T_d/(nη), full | 4.32 N m | 4.52 N m | +4.5 | 14 | 32 % of cap (limit 80 %) | PASS |
| V3 drive motor speed n·v/r, full | 5.83 rad/s | 5.83 rad/s | +0.0 | 10.5 | 55 % of cap (limit 80 %) | PASS |
| V2 5° start from rest, full, μ 0.5: climbs? | math (μ≥0.28): climbs; traction-only (μ≥0.18): climbs | climbs (v 0.20 m/s, slip 0 %, 1.73 m) | - | - | - | PASS |
| V2 5° start from rest, full, μ 0.4: climbs? | math (μ≥0.28): climbs; traction-only (μ≥0.18): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, full, μ 0.3: climbs? | math (μ≥0.28): climbs; traction-only (μ≥0.18): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V5 steering at standstill: kingpin torque (Eq. 11) | 3.03 N m | 1.41 N m | -54 | 11.9 | 25 % of cap (limit 50 %), from Eq. 11 | NOT VALIDATABLE (point contact: no torsional scrub in ODE); motor OK on Eq. 11 |
| V6 tipping backward, full, arm worst pose (Eq. 12 with this pose; nominal 18.4°) | 17.3 deg | 17.5 deg | +1.4 | - | - | PASS |
| V6 tipping sideways, full, arm worst pose (Eq. 12 with this pose; nominal 33.5°) | 31.4 deg | 31.5 deg | +0.4 | - | - | PASS |

**Plots:**
- `sim_results/validation/V2_climb.png`: torque, speeds and rear load during the 5° start, for every μ.
- `sim_results/validation/V6_tipping.png`: uphill normal force vs tilt.
- `sim_results/run_wheels.png`: the 10 s flat drive after the fixes.

## The traction result (V2)
- The math model says the empty robot needs **μ ≥ 0.34** to start on 5°. In the simulation it still climbs at μ 0.3 and 0.25, and **slips completely at μ 0.2**: the wheels spin at 0.2 m/s while the robot stands still.
- Reason: in the simulation, rolling resistance is added as a friction torque **inside the wheel axle** (`crr`), so the driven rear wheels' own rolling resistance does not use up ground grip there.
- Without that term only gravity, acceleration and the front wheels' rolling resistance need traction: μ ≥ (M g sinθ + M a + C_rr N_f)/N_r = **0.24** (empty), **0.18** (full). The simulation matches this: it climbs at 0.25 and slips at 0.2, which confirms the traction equation itself.
- **On real soil the 0.24 is optimistic.** The rolling resistance of a driven wheel comes from the soil deforming under it, so the soil's shear grip must provide it too, as the math model assumes. **Use the math model's μ ≥ 0.34 as the design value.** The simulation's 0.24 is a lower bound caused by how rolling resistance is modelled.

## Validated independently vs. agreeing by construction

| result | status |
|---|---|
| Slip threshold (μ 0.25 climbs, 0.2 slips) | **independent**: emerges from the wheel-soil contact model |
| Rear normal forces on the slope and during acceleration (Eq. 6, ±0.4 %) | **independent**: from the FT sensors, i.e. masses, COM and load transfer |
| Tipping angles (Eq. 12, ±1.4 %) | **independent** (rigid-body statics) |
| Peak start torque (+4.5–5 %) | mostly by construction (the acceleration is commanded); the extra 5 % is PID overshoot plus wheel inertia |
| Flat and steady-climb axle torque (±0.8 %) | **by construction**: rolling resistance is an INPUT (`crr`, a wheel-joint friction torque C_rr·N_i·r), and gravity is exact |
| Drive-motor torque/speed (24–32 % of stall, 55 % of speed) | uses the motors.yaml PLACEHOLDERS (14 N·m stall, 100 rpm): replace them with the datasheet values |
| Steering torque (Eq. 11) | **partially validated**: with ODE torsional patch friction (added later, patch r 0.02 m) the standing kingpin torque is 2.21 N·m vs Eq. 11's 3.03 N·m (−27 %). Eq. 11 also counts the tyre sliding over the 79 mm scrub radius, which a sphere contact cannot reproduce. See "Base validation with chosen motors" |

## Fixes made before the runs
1. **Acceleration limit.** a = 0.4 m/s² is applied as a ramp in `differential_effort_controller` (`max_wheel_accel` 3.88 rad/s²).
2. **Wheel collisions** are spheres (r = 0.103). **The half-turn dips were caused by `<fdir1>1 0 0</fdir1>`**: it is given in the spinning wheel frame and points vertically every half turn. It is removed and friction is isotropic. The start spike is now the expected 0.5 s acceleration plateau.
3. **Rolling resistance** (`crr`, default 0.10) is a Coulomb friction torque on each wheel joint = C_rr·N_i·r, with N_i the static load of the load case.
4. **Lift motor** in motors.yaml is back to the student's NEMA 17, 0.4 N·m. The drive motor is unchanged (DC gearmotor, 7/14 N·m, n = 3, η 0.95, all PLACEHOLDER).

## How to reproduce
```bash
cd /home/ahmednouh/Assem6_urdf/ros2_ws && source install/setup.bash && source /usr/share/gazebo/setup.sh
python3 tools/validate.py --only=drive,slip,steer,tip    # runs the simulations (~20 min, headless)
python3 tools/validate.py --report --base-only           # table + plots from sim_results/validation/results.json
```


## Base validation with the chosen motors (32GP-31ZY 30 rpm + NEMA 17 17HS8401)

**Motors (motors.yaml).**
- Drive: 32GP-31ZY 12 V, 30 rpm version (262:1), Makers Electronics datasheet: rated 34 kg·cm (3.34 N·m), stall 124 kg·cm (12.16 N·m), 30 rpm no-load. It is modelled in `differential_effort_controller` as a DC motor with the linear limit |T| ≤ 12.16·(1 − ω/30 rpm), applied before the equal split of the open differential. Drivetrain efficiency is 0.85, as in the math model.
- Final drive: 1:1 and 3:1, both simulated (`sim.launch.py final_drive:=1|3`).
- Steering: 17HS8401, 0.52 N·m holding, with the proposed 176:1 screw linkage (η 0.30, not in the student's CAD) and a pull-out curve.
- Rolling resistance C_rr = 0.10 (input); μ = 0.5 / 0.4 / 0.3; slope by tilted gravity; 12 s per case.

**Results.** Pass rules: motor torque ≤ rated (continuous), speed ≥ 0.19 m/s, climbs = progresses > 0.2 m in 12 s, stepper ≤ 50 % of pull-out.

| case | math model | Gazebo | diff | motor limit | result | reason |
|---|---|---|---|---|---|---|
| D1 flat 0.2 m/s, 1:1, empty: motor torque | 4.23 N·m | 4.23 N·m | +0 % | rated 3.34, stall 12.16 | FAIL | 127 % of rated (thermal overload) |
| D1 flat, 1:1, empty: speed reached (cmd 0.2) | 0.200 m/s (motor limit 0.211) | 0.200 m/s @ 18.5 rpm | +0 % | 30 rpm no-load | PASS | holds 0.2 m/s |
| D2 5° from rest, 1:1, empty, μ 0.5 | start 9.63 N·m, steady 7.90 N·m → motor allows 0.113 m/s; traction needs μ≥0.34 | v 0.113 m/s, 1.33 m in 12 s, T_m 7.92 N·m, slip -0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.113 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 1:1, empty, μ 0.4 | start 9.63 N·m, steady 7.90 N·m → motor allows 0.113 m/s; traction needs μ≥0.34 | v 0.113 m/s, 1.32 m in 12 s, T_m 7.92 N·m, slip -0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.113 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 1:1, empty, μ 0.3 | start 9.63 N·m, steady 7.90 N·m → motor allows 0.113 m/s; traction needs μ≥0.34 | v 0.113 m/s, 1.32 m in 12 s, T_m 7.93 N·m, slip -0 % | -1 % (speed) | stall 12.16 N·m | PASS | climbs at 0.113 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D1 flat 0.2 m/s, 1:1, full: motor torque | 5.70 N·m | 5.70 N·m | +0 % | rated 3.34, stall 12.16 | FAIL | 171 % of rated (thermal overload) |
| D1 flat, 1:1, full: speed reached (cmd 0.2) | 0.172 m/s (motor limit 0.172) | 0.172 m/s @ 15.9 rpm | -0 % | 30 rpm no-load | FAIL | motor torque-speed limit (100 % of time at the limit) |
| D2 5° from rest, 1:1, full, μ 0.5 | start 12.96 N·m, steady 10.64 N·m → motor allows 0.040 m/s; traction needs μ≥0.28 | v 0.040 m/s, 0.47 m in 12 s, T_m 10.66 N·m, slip 0 % | -2 % (speed) | stall 12.16 N·m | PASS | climbs at 0.040 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 1:1, full, μ 0.4 | start 12.96 N·m, steady 10.64 N·m → motor allows 0.040 m/s; traction needs μ≥0.28 | v 0.039 m/s, 0.46 m in 12 s, T_m 10.68 N·m, slip -0 % | -3 % (speed) | stall 12.16 N·m | PASS | climbs at 0.039 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 1:1, full, μ 0.3 | start 12.96 N·m, steady 10.64 N·m → motor allows 0.040 m/s; traction needs μ≥0.28 | v 0.039 m/s, 0.46 m in 12 s, T_m 10.68 N·m, slip 0 % | -2 % (speed) | stall 12.16 N·m | PASS | climbs at 0.039 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D1 flat 0.2 m/s, 3:1, empty: motor torque | 1.41 N·m | 1.41 N·m | +0 % | rated 3.34, stall 12.16 | PASS | 42 % of rated |
| D1 flat, 3:1, empty: speed reached (cmd 0.2) | 0.095 m/s (motor limit 0.095) | 0.095 m/s @ 26.5 rpm | -0 % | 30 rpm no-load | FAIL | motor torque-speed limit (100 % of time at the limit) |
| D2 5° from rest, 3:1, empty, μ 0.5 | start 3.21 N·m, steady 2.63 N·m → motor allows 0.084 m/s; traction needs μ≥0.34 | v 0.084 m/s, 1.00 m in 12 s, T_m 2.64 N·m, slip 0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.084 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 3:1, empty, μ 0.4 | start 3.21 N·m, steady 2.63 N·m → motor allows 0.084 m/s; traction needs μ≥0.34 | v 0.084 m/s, 1.00 m in 12 s, T_m 2.64 N·m, slip -0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.084 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 3:1, empty, μ 0.3 | start 3.21 N·m, steady 2.63 N·m → motor allows 0.084 m/s; traction needs μ≥0.34 | v 0.084 m/s, 1.00 m in 12 s, T_m 2.64 N·m, slip -0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.084 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D1 flat 0.2 m/s, 3:1, full: motor torque | 1.90 N·m | 1.90 N·m | +0 % | rated 3.34, stall 12.16 | PASS | 57 % of rated |
| D1 flat, 3:1, full: speed reached (cmd 0.2) | 0.091 m/s (motor limit 0.091) | 0.091 m/s @ 25.3 rpm | +0 % | 30 rpm no-load | FAIL | motor torque-speed limit (100 % of time at the limit) |
| D2 5° from rest, 3:1, full, μ 0.5 | start 4.32 N·m, steady 3.55 N·m → motor allows 0.076 m/s; traction needs μ≥0.28 | v 0.076 m/s, 0.90 m in 12 s, T_m 3.55 N·m, slip 0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.076 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 3:1, full, μ 0.4 | start 4.32 N·m, steady 3.55 N·m → motor allows 0.076 m/s; traction needs μ≥0.28 | v 0.076 m/s, 0.90 m in 12 s, T_m 3.56 N·m, slip 0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.076 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| D2 5° from rest, 3:1, full, μ 0.3 | start 4.32 N·m, steady 3.55 N·m → motor allows 0.076 m/s; traction needs μ≥0.28 | v 0.076 m/s, 0.90 m in 12 s, T_m 3.56 N·m, slip 0 % | -0 % (speed) | stall 12.16 N·m | PASS | climbs at 0.076 m/s (below 0.2: motor at its torque-speed limit 100 % of time) |
| S1 steering ±20° standing: kingpin torque per wheel | 3.03 N·m (Eq. 11, standing) | 2.21 N·m | -27 % | - | PASS | torsional patch friction only (patch r 0.02 m); Eq. 11 also counts sliding over the 79 mm scrub radius |
| S1 steering ±20° standing: stepper torque / missed steps | 0.115 N·m | 0.040 N·m (pull-out 0.28), missed steps 0.0 % of time | -65 % | 0.52 N·m holding, ≤ 50 % | PASS | 14 % of pull-out |
| S1 steering ±20° rolling: kingpin torque per wheel | - | 2.11 N·m | - | - | PASS |  |
| S1 steering ±20° rolling: stepper torque / missed steps | - | 0.037 N·m (pull-out 0.51), missed steps 0.0 % of time | - | 0.52 N·m holding, ≤ 50 % | PASS | 7 % of pull-out |

**What agrees and why.** Gazebo matches the math model to within 0–3 % in every drive case. The motor curve (Fig. `sim_results/base_motors/drive_motor.png`) shows every steady operating point lying on the 32GP-31ZY torque-speed line. **The robot is limited by the motor's power, not by traction.** No wheel slipped in any case, even at μ = 0.3, because the motor cannot accelerate the robot hard enough to need more grip.

**Why no gear ratio fixes it (power check).**
- Maximum output power of the motor = T_stall·ω₀/4 = 12.16 × 3.14 / 4 = **9.6 W** (at 15 rpm). At its rated torque it gives about **7.6 W** continuously.
- Power needed at 0.2 m/s (axle torque × wheel speed / η):

| case | power needed | vs 7.6 W rated | vs 9.6 W max |
|---|---|---|---|
| flat, empty | 8.2 W | over (108 %) | OK |
| flat, full | 11.1 W | over (146 %) | **impossible** |
| 5° climb, empty | 15.4 W | over | **impossible** |
| 5° climb, full | 20.7 W | over | **impossible** |

- A gearbox only trades speed for torque; it cannot raise power. So **no final-drive ratio lets this motor drive the robot continuously at 0.2 m/s**, even empty on flat ground.

**Verdict.**
- **1:1:** reaches 0.2 m/s only empty on flat ground, at 127 % of rated torque (it will overheat on long rows). Full tanks: 0.17 m/s at 171 % of rated. The 5° climb works but crawls (0.11 m/s empty, 0.04 m/s full at 88 % of stall).
- **3:1:** stays within rating on the flat (42–57 % of rated) and climbs 5° easily, but the top speed is **0.09–0.095 m/s**, half the working speed.
- **Steering (NEMA 17):** PASS. Peak 0.040 N·m (14 % of pull-out) standing, 7 % rolling, no missed steps.
- **Options:**
  1. Keep the 32GP-31ZY with a **~1.5:1 final drive** and accept a working speed of **~0.15 m/s** (math model: 0.17 m/s at 85 % of rated empty, 0.15 m/s at 114 % full). This suits a stop-and-inspect robot, but it is slower than the paper's 0.2 m/s.
  2. Keep 3:1 and accept **~0.09 m/s** with a comfortable thermal margin.
  3. Keep 0.2 m/s and pick a drive motor with **≥ 17 W continuous output** (11.1 W × 1.5), e.g. rated ≈ 3.3 N·m at ≈ 55–60 rpm with a 3:1 final drive. That is about twice the power of the 32GP-31ZY.

**Limitations.** The motor model is the datasheet's linear torque-speed line at 12 V, with no voltage drop over the 25 m cable and no thermal model. C_rr = 0.10 is an input to be measured on the real soil. The steering result depends on the proposed 176:1 linkage.

**Visual demo.**
```bash
cd /home/ahmednouh/Assem6_urdf/ros2_ws && source install/setup.bash && source /usr/share/gazebo/setup.sh
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=ramp drive:=old final_drive:=1     # or final_drive:=3, tank_fill:=1, mu:=0.3; drive:=new for the approved motors
# scenario:=flat (forward/reverse row pattern) | steer (steering sweeps) | manual (teleop_twist_keyboard)
```
It uses a real 5° ramp (worlds/ramp_5deg.world: flat x = 0–3 m, ramp x = 3–11 m) and a live 6-panel plot: speed, motor torque vs rated/stall, the operating point on the torque-speed curve, rear normal forces, slip, and steering torque vs pull-out.

**Reproduce the batch:** `python3 tools/validate_base.py` (about 25 min headless; resumes skipped cases) or `--report` (table and plots only).


## Motor comparison: 32GP-31ZY vs twin 36GP-555 (paper procedure)

**Setups (motors.yaml `drive_options`, `sim.launch.py drive:=old|new`).** Both use the same open differential, η = 0.85 and the linear DC limit |T_m| ≤ T_stall·(1 − ω_m/ω_0), applied before the torque split.
- **OLD (rejected):** one 32GP-31ZY 30 rpm. Stall 12.16 N·m, rated 3.34 N·m, no-load 30 rpm. Final drive 1:1 (its best speed setup; the 3:1 results are in the section above).
- **NEW (approved):** two 36GP-555 118 rpm on the differential input, modelled as one motor. Stall 7.26 N·m, rated 2.16 N·m, no-load 118 rpm, motor→wheel 5:1.

**Procedure (reference paper, sections 4.1–4.2, Figs. 10–11, Table 2).**
- World `flat_30m.world`. Contact kp = 500 kN/m, kd = 3 kN·s/m (Yoo et al. 2021, the sim.launch.py defaults). C_rr = 0.10.
- The row is 24.16 m, so 0.2 m/s for 120.8 s; d = 0.206 m gives ω = 2V/d = 1.942 rad/s = 111.25 deg/s.
- **E1, constant wheel angular velocity:** /cmd_vel 0.2 m/s → wheel reference 111.25 deg/s through the speed PID. The motor curve still limits it. μ 0.5, empty and full tanks.
- **E2, constant torque:** `drive_input:=torque motor_torque:=<rated>`. The controller gives the motor's RATED torque open loop (no speed PID), still clamped by the torque-speed line. μs = 0.5 / 0.4 / 0.3, empty tanks.
- Signals as in the paper: rear-left normal force (FT sensor rotated out of the spinning wheel frame), displacement and linear velocity (ground truth), rear-left wheel torque and angular velocity. Raw data plus a 2nd-order low-pass at 1 Hz (= the paper's scaled cut-off 0.02 at 100 Hz).

### E1: constant wheel angular velocity 111.25 deg/s, 120.8 s, μ 0.5

| drive | tanks | distance in 120.8 s (vs 24.16 m) | mean speed [m/s] | mean / peak wheel torque [N·m] | motor torque, % of rated | mean normal force RL [N] | mean wheel ang. vel. [deg/s] |
|---|---|---|---|---|---|---|---|
| OLD 32GP-31ZY, 1:1 | empty | 24.10 m (−0.3 %) | 0.200 | 1.80 / 2.46 | 4.24 N·m = **127 %** | 102.3 | 111.0 |
| NEW 2× 36GP-555, 5:1 | empty | 24.10 m (−0.2 %) | 0.200 | 1.80 / 2.46 | 0.85 N·m = 39 % | 102.2 | 111.0 |
| OLD 32GP-31ZY, 1:1 | full | **20.71 m (−14.3 %)** | 0.171 | 2.42 / 3.11 | 5.70 N·m = **171 %** | 170.4 | 95.4 |
| NEW 2× 36GP-555, 5:1 | full | 24.10 m (−0.3 %) | 0.199 | 2.43 / 3.31 | 1.14 N·m = 53 % | 170.6 | 111.0 |

- Empty, both drives cover the row like the paper (24.10 m vs the paper's 24.102 m). The wheel torque and normal force are the same because the load is the same. The difference is inside the motor: the old one runs at 127 % of its rated torque and will overheat on a long row, while the new pair runs at 39 %.
- With full tanks the old motor hits its torque-speed line. It falls to 0.171 m/s (95 deg/s) and stops 3.4 m short of the row end. The new pair holds 0.2 m/s at 53 % of rated.
- The peak wheel torque is the 0.5 s start-up (a = 0.4 m/s² ramp).

### E2: constant RATED motor torque, 120.8 s, empty (format of the paper's Table 2)

| drive | μs (sim μ) | displacement [m] | max linear velocity [m/s] | normal force [N] | wheel torque [N·m] | angular velocity [deg/s] |
|---|---|---|---|---|---|---|
| OLD 32GP-31ZY, 1:1, T_m = 3.34 N·m | 0.5 | 0.03 | 0.000 | 102.5 | 1.419 | 0.1 |
| OLD 32GP-31ZY, 1:1, T_m = 3.34 N·m | 0.4 | 0.03 | 0.001 | 102.5 | 1.419 | 0.1 |
| OLD 32GP-31ZY, 1:1, T_m = 3.34 N·m | 0.3 | 0.03 | 0.002 | 102.4 | 1.419 | 0.1 |
| NEW 2× 36GP-555, 5:1, T_m = 2.16 N·m | 0.5 | 27.15 | 0.235 | 102.2 | 1.803 | 125.0 |
| NEW 2× 36GP-555, 5:1, T_m = 2.16 N·m | 0.4 | 27.15 | 0.235 | 102.3 | 1.803 | 125.0 |
| NEW 2× 36GP-555, 5:1, T_m = 2.16 N·m | 0.3 | 27.15 | 0.235 | 102.3 | 1.803 | 125.0 |

- **Old:** its rated torque gives an axle torque of 3.34 × 0.85 = 2.84 N·m. Rolling on soil (C_rr 0.10, empty) needs 3.6 N·m, so **the robot does not move** (3 cm of creep in 120.8 s). It only drives above rated torque, i.e. in thermal overload.
- **New:** the robot accelerates (peak 0.235 m/s) until the motor curve balances the load. It then cruises at 0.225 m/s (125 deg/s) with the motor at 0.85 N·m (39 % of rated). It covers 27.15 m, 12 % beyond the row end.
- This confirms the paper's point: a pure constant torque gives no speed regulation, so the speed loop (E1) is needed. In the paper the robot sped up to 8 m/s. Here the DC motor's own torque-speed line caps the speed near no-load (0.254 m/s).
- **μ has no effect** (as in the paper's Table 2, where the cases differ by < 2 %). No wheel slips, because the traction needed (≈ 35 N) is well below μ·N_rear (≥ 60 N at μ 0.3). The small lateral drift (≤ 0.16 m over 27 m) is the only visible change.

### When the new motor dominates, and why

Figure `dominance.png`: the math model (lines) for tank fill 0–100 % and slope 0 / 2.5 / 5°, with the simulation points overlaid (dots = E1 flat, squares = a 15 s 5° climb with tilted gravity, run after each E1 case).

| drive | tanks | 5° climb, sim speed [m/s] | model [m/s] | sim motor torque, % of rated | model |
|---|---|---|---|---|---|
| old | empty | 0.113 | 0.113 | 237 % | 237 % |
| old | full | 0.040 | 0.040 | 319 % | 319 % |
| new | empty | 0.199 | 0.199 | 73 % | 73 % |
| new | full | 0.180 | 0.180 | 99 % | 99 % |

**Conclusion.**
- The old 32GP-31ZY delivers only **≈ 8–10 W at its shaft**: 7.6 W at rated torque, 9.5 W peak (T_stall·ω₀/4). The "21 W" on its datasheet is the 12 V × 1.8 A electrical input, not output.
- Driving at 0.2 m/s needs **8.2 W** (flat, empty) to **20.7 W** (5°, full).
- So the old motor is over its rating in every case, even empty on flat ground (127 %). It loses speed as soon as the load grows: 0.171 m/s full on flat, 0.04–0.11 m/s on 5°. In E1 full it runs at 9.5 W, exactly its peak power.
- The twin 36GP-555 gives **≈ 22 W**: datasheet rated point 2 × 1.08 N·m at 96 rpm = 21.7 W, peak 22.4 W. It **dominates at every load**: 39–53 % of rated on flat ground, and it holds 0.2 m/s on 5° empty (73 %).
- Its only limit is the worst case, 5° with full tanks. On the linear model it slows to 0.18 m/s at 99 % of rated.
- The datasheet's rated point (96 rpm at 11 kg·cm) lies above the straight stall/no-load line used here, so the real motor is probably slightly better than simulated. A bench test of its torque-speed curve would settle this.

### Figures (sim_results/motor_comparison/)
- `E1_empty.png`, `E1_full.png`: Fig. 10 style, OLD and NEW overlaid. The 5 signals, raw plus filtered, with a summary panel.
- `E2_mu0.5.png`, `E2_mu0.4.png`, `E2_mu0.3.png`: Fig. 11 style.
- `dominance.png`: speed held, % of rated torque, and power available vs needed, against tank fill.
- `motor_comparison_gazebo.mp4`: Gazebo camera following the robot, E1 full tanks, old | new side by side with both robots on one top-down lane, 4× speed, 30 s.
- `motor_comparison_plots.mp4`: animated plots, 4× speed. Top-down positions and speed for E1 full and E2 μ 0.5.
- `results.json`, `tables.md`, and one `*.npz` per run (raw time series).

### What is an input and what is a result
| item | status |
|---|---|
| C_rr = 0.10 (Coulomb friction torque C_rr·N_i·r on each wheel joint) | **INPUT**, assumed; measure it on the real soil. It sets the cruise torque, so the flat-ground motor loads (E1, E2) follow from it by construction |
| kp = 500 kN/m, kd = 3 kN·s/m | **INPUT** from the paper (Yoo et al. 2021, rubber tractor tyres on agricultural soil); they hardly change the results here |
| μ | **INPUT, one coefficient only.** Gazebo ODE has a single Coulomb μ, so the paper's μd (0.4/0.3/0.2) cannot be modelled separately; μ = μs is used. Without slip, μ does not change the results anyway |
| motor curves | **INPUT**: datasheet stall / no-load / rated values on a straight line, 12 V, no cable voltage drop, no thermal model. The two 36GP-555 are assumed to share the load equally |
| distance, speed, normal force, operating point, 5° speeds | **RESULTS** of the simulation. They agree with the math model within 0–1 % because the same equations (Eq. 5, Eq. 6, motor line) govern both. The simulation confirms the model; it is not an independent measurement |
| E2 old: no motion | **RESULT**, directly from rated torque × η < C_rr·M·g·r. It depends on the assumed C_rr: the old motor would start at rated torque only if C_rr < 0.079 |

### Reproduce
```bash
cd /home/ahmednouh/Assem6_urdf/ros2_ws && source install/setup.bash && source /usr/share/gazebo/setup.sh
python3 tools/compare_motors.py            # 10 runs of 120.8 s, headless (~35 min, resumes) + tables, plots, animation
python3 tools/compare_motors.py --report   # tables + plots + animated-plot MP4 only
python3 tools/compare_motors.py --video    # Gazebo camera video (needs a display: DISPLAY=:0 + XAUTHORITY), ~8 min
```
**Visual demo** (Gazebo window + live plot of the paper's 5 signals):
```bash
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=e1 drive:=old tank_fill:=1
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=e1 drive:=new tank_fill:=1
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=e2 drive:=old      # constant rated torque: does not move
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=e2 drive:=new
```
