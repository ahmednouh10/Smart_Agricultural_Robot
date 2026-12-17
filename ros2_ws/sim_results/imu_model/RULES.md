# Step 4, IMU model: pass rules

**Fixed 2026-12-16, before any code or run.** Design: `docs/rnd/2026-12-16/STEP4_IMU_DESIGN.md`. Later changes are dated amendments that keep the original verdict visible.
*truth* = MuJoCo state. *reported* = `/imu/data`. Expected values are computed by the test from `motors.yaml`, never typed in.

| # | Check | Pass |
|---|---|---|
| I0 | Nothing else changed | default MJCF files and the mock and Gazebo URDF byte-identical to the commit before; hardware and simulator tests pass as before (only the known clamp replay may fail) |
| I1 | Ideal sensor (all errors 0), robot parked | specific force along world-up 9.81 m/s2 within 0.5 %, each rate below 0.02 deg/s mean over 5 s |
| I2 | Ideal sensor, left turn, then right turn | rate z positive, then negative; the integral equals the true yaw change within 1 % or 0.2 deg, whichever is larger |
| I3 | Ideal sensor on the ramp | pitch from the accelerometer equals the true pitch within 0.3 deg while the robot stands |
| I4 | Configured noise | standard deviation of each axis at rest (after the filter, before quantisation) within 15 % of the value computed from density and filter |
| I5 | Configured constant bias and scale | recovered from the output within 2 % of the configured value (noise off) |
| I6 | Saturation and quantisation | output never beyond the range; steps are whole counts |
| I7 | Repeatable | same seed gives identical output, another seed does not |
| I8 | End to end through the serial path | `/imu/data` at 95 to 105 Hz, frame `imu_link` known to TF, orientation marked unavailable, no gap above 50 ms in 60 s |
| I9 | Right board | the values come from the base board; with the base link silent no new sample is passed on as fresh |
| I10 | Delay | truth to `/imu/data` stamp, from the cross-correlation of rate z in a turn: at most 30 ms (reported in ms) |

**Positive controls.** PC1: flipping the sign of the z axis must make I2 fail. PC2: setting the filter to 5 Hz without telling the test must make I4 fail.

**Reported, no limit:** heading drift of the raw gyro over 60 s parked (shows why step 6 needs the zero-velocity update); vibration seen by the IMU while the arm moves.
