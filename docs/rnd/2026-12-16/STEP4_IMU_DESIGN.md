# Roadmap step 4: the IMU as a measured sensor (design note, 2026-12-16)

**Goal.** The Pi gets `/imu/data` with the errors a cheap IMU has, through the same serial link as on the robot. Step 6 needs it for the heading.
**Go:** student, 2026-12-16 ("when you finish step 3 report back and advance to the next step"). Measurement-only IMU in MuJoCo: approved 2026-11-26.
**The other half of step 4, the D405 camera model, was built earlier** (`d405_sim_camera`, used by the perception tests) and is not changed here.

## Signal path

MuJoCo gyro and accelerometer (exact) -> `ImuModel` (errors) -> base board STATE frame (fields exist since protocol 1) -> `GreenhouseRobotSystem`
-> new ros2_control sensor `imu` -> `imu_sensor_broadcaster` (stock package) -> `/imu/data`, frame `imu_link`.

## Decisions

1. **MuJoCo.** One massless site and two sensors on `base_link`, written only with `--actuation firmware`. The default model files must not change.
2. **URDF.** `imu_link` is a fixed frame without mass, only in the real-robot mode. The mock and Gazebo descriptions must not change.
3. **Orientation.** The sensor gives rates and accelerations, no orientation. `/imu/data` says so the standard way (REP 145): `orientation_covariance[0] = -1`. The values are NaN, so no
   consumer can mistake them for "level".
4. **No filter and no bias removal here.** The zero-velocity bias update and the EKF belong to step 6. Step 4 only delivers an honest raw signal.
5. **Error model,** applied at 1 kHz in this order: mounting angle, scale error, bias (constant plus random walk), white noise, saturation, low-pass filter, quantisation.
   A fixed random seed makes a run repeatable.
6. **Time.** The sample is taken in the firmware tick that builds the STATE frame. Link delay and the 100 Hz cadence are real and are measured, not hidden.

## Parameters (`motors.yaml`, `sim_plant.imu`): ALL ASSUMED

The part is unknown. Defaults are for an MPU-6050-class sensor; the datasheet figures are from memory and must be checked against the real part.

| Parameter | Value | Reason |
|---|---|---|
| position on `base_link` | origin | mounting place unknown |
| mounting error | 1 deg about each axis | hand-mounted board |
| gyro range, resolution | +-250 deg/s, 131 counts per deg/s | lowest range |
| gyro noise density | 0.005 deg/s/sqrt(Hz) | typical |
| gyro bias, constant | 1 deg/s | before calibration it can be much larger |
| gyro bias, random walk | 0.002 deg/s/sqrt(s) | slow thermal drift |
| accelerometer range, resolution | +-2 g, 16384 counts per g | lowest range |
| accelerometer noise density | 400 ug/sqrt(Hz) | typical |
| accelerometer bias | 50 mg | typical zero-g offset |
| scale error | 1 % | conservative |
| low-pass filter | 42 Hz | below half of the 100 Hz frame rate |

## Questions for the student (not blocking)

IMU part, where it is mounted and which way its axes point.
