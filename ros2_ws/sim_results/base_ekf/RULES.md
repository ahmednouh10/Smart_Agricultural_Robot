# Step 6b, stop on the fused position estimate: pass rules

**Fixed 2026-12-18, before any simulation run of this step** (only the unit tests of `gyro_zero_logic`, `drive_logic` and `row_drive` had run). Later changes are dated amendments that keep the original verdict visible.

**Tested:** wheel speed (`/odom`) + gyro (`/imu/data`, bias removed while standing by `gyro_zero`) -> `robot_localization` -> `/odometry/filtered`; `row_drive` stops on it (`along_row`), and watches both inputs.
**Not changed:** controller gains, drive profile, stop window, firmware, default launch (`use_ekf:=false`). Simulation with the simulated ESP32 (`deployable_sim`), flat floor, empty tank.
*truth* = `/ground_truth`. All IMU errors are ASSUMED values (`motors.yaml`, gyro bias 1 deg/s). The steering zero error of 1 deg is ASSUMED.

**Runs** (each: 60 s parked, 3 x 1.8 m forward, 1.8 m back, 8 s pause after each, then the lost-gyro test): `zero` steering calibrated; `plus`, `minus`: both steering encoders zeroed +1 / -1 deg off.

| # | Check | Pass | Source |
|---|---|---|---|
| V | Run validity | real time, link integrity, clock sync as in step 3 (V4, V6, V7) | [REC] |
| E1 | True distance along the row at the stop minus 1.8 m, every segment | <= 20 mm | [REC] integrated mission C3 |
| E2 | Estimate minus truth over each segment, sideways | <= 20 mm | [REC] C3 |
| E3 | Estimate minus truth over each segment, heading | <= 0.5 deg | [P] 0.5 deg gives 8 mm sideways on average over the next 1.8 m, under half of the 20 mm |
| E4 | Estimate while parked, last 50 s: heading change, position change | <= 0.05 deg, <= 1 mm | [P] the robot stands most of the mission |
| E5 | `/odometry/filtered` | >= 45 Hz, longest gap <= 100 ms; exactly one publisher of odom -> base_footprint | [P] filter runs at 50 Hz |
| E6 | `gyro_zero` killed while driving | drive ends with ODOM_LOST within 0.8 s, last command zero, base stands | [P] 0.5 s timeout + 2 periods + 0.2 s |

**Positive control PC1:** in `plus` and `minus` the wheel-only estimate (`/odom`, heading from the steering encoders) must FAIL E3. If it passes, the test cannot show what the gyro is for.
**Reported, no limit:** true sideways drift and heading change per segment (the estimate SEES the drift, nothing corrects it in this step), errors added up over the whole run, learned bias.
**Expected weak point, stated before the runs:** with 1 deg of steering error the robot really drives a curve: several degrees and several cm per segment. E1 to E3 judge only the stop and the estimate, not the drift.

## Log
- 2026-12-18 19:20, first start of `zero`: no run, no data. The simulated ESP32 still called itself "all boards" after the change back to one ESP32, and the robot's driver refused it. Fixed with a
  regression test (`test_mujoco_loop`). Rules unchanged.
- 2026-12-18 19:25, `zero`, first complete run: **INVALID** (V4: one 1 s window with 21.5 ms lag, limit 20, other work ran on the laptop; V7 could not be computed). First verdicts: E1-E4, E6 pass, **E5 FAIL
  22.9 Hz**. Cause of both open points is the test tool: the recorder slept 20 ms per round because the new topics did not count as arrivals (all topics, also `/odom`, came in at 23 Hz with up to 1 s
  delay), and the clock check looked for two boards. Tools corrected, run repeated, limits unchanged. The run is kept as `ekf_zero_first`.
- 2026-12-18 19:28, first complete set (`zero`, `plus`, `minus`): 18 of 23 checks, all three runs **INVALID** by V4 (single stalls of 20.5 to 37 ms, limit 20). Verdicts kept in `SUMMARY_set1.md`, runs as
  `*_set1`. Three findings, no limit changed:
  1. **E2 FAIL in `plus` (25.4 mm) is a real error in our configuration.** The wheel odometry is the speed of the rear axle; the filter took it as the speed of `base_footprint`, 0.20 m ahead. Sideways
     error / heading change = 170 to 224 mm in all 8 segments that turned. Fix: `/odom` is labelled `rear_axle` and that frame is published (real.launch.py, `use_ekf:=true`). Regression test
     `test_ekf_rear_axle.py`: passes with the fix, 97 mm wrong without it.
  2. **V4:** stalls at multiples of 5 s = the disk journal; the simulator writes its log inside the real-time loop. The log now stays in memory during the run and is moved afterwards.
  3. **E5 FAIL in `plus`:** one 201 ms gap 3 s after the recording began, `/odom` stalled at the same moment (323 ms). Cause not proven; the repeat decides.
- All three runs are repeated after these changes.
- 2026-12-18 19:38, second set: all three runs valid, **23 of 23 checks pass** (`SUMMARY.md`). Largest stall 4.4 ms, longest gap of the estimate 48 ms: the 201 ms gap did not return (cause still not proven).
  Open points seen in these runs, no rule for them:
  1. The estimate counts about 6.5 mm too much per 1.8 m drive (0.36 %), in all runs: wheel radius 103 mm in the settings against the rolling radius in the simulation. On the real robot the rolling radius has to be measured.
  2. Knowing is not steering: with 1 deg steering zero error the robot really leaves the row by 0.62 to 0.70 m over 5.4 m. `row_drive` only stops; nothing corrects the heading.
