# Physics simulation (Gazebo Classic, effort mode)

In `mode:=effort` every actuated joint is driven by a **torque/force**, limited by the real motor (from
`greenhouse_robot_bringup/config/motors.yaml`), so Gazebo computes and reports the joint torques and wheel loads.
`mode:=position` is the old kinematic simulation: it is faster, but computes no torques.

| part | how it is simulated |
|---|---|
| rear drive | `differential_effort_controller` (package `greenhouse_robot_controllers`): ONE speed PID on the mean rear-wheel speed, the torque split equally between the two rear wheels (open differential) |
| steering | the same controller: one position PID → kingpin torque per front wheel |
| base kinematics + `/odom` | `ackermann_steering_controller`, chained into the controller above |
| arm (lift, shoulder, elbow, wrist) | `arm_controller` (JointTrajectoryController) with effort PID gains |
| shear | `blade_controller` (effort GripperActionController) |
| sensors | `/ft/<joint>` wrench at the 4 wheel joints, the lift and the wrist; `/ground_truth` (true pose and speed of base_footprint) |

## Default test environment: the tomato greenhouse

`sim.launch.py` and `base_demo.launch.py` now start in `worlds/greenhouse.world` by default. The validation scripts
(`tools/validate*.py`, `compare_motors.py`) still use the flat world, and `hillstart_mu.py` the ramp world, so their results
do not change.

| item | value | source |
|---|---|---|
| house | single-span plastic tunnel, 9 m wide x 3.2 m high, 13.7 m long section | ASSUMED (common plastic-house section); real houses are about 40 m long, shortened for rendering |
| beds | 5 raised beds, 0.90 m wide x 0.15 m high, black plastic mulch, drip line per plant line | data checklist: bed 90-100 cm |
| aisles | 4 aisles, 0.70 m wide; the robot's aisle is y = 0 | data checklist: 70-80 cm |
| plants | 2 staggered lines per bed, 0.60 m apart (0.15 m from the bed edge), plants 0.45 m apart: 235 plants, 2.78 plants/m2 | data checklist: 40-50 cm, 2.5-3 plants/m2 |
| plant height | 0.50-0.66 m above the bed: tallest point 0.81 m above the aisle floor | limited by the robot (see below) |
| headland | 1.5 m front (the robot spawns here, at the origin), 1.2 m rear | data checklist: 120-150 cm |
| soil friction | mu = 0.40 | rubber on sandy loam / clay loam, 0.38-0.40 (Varghese et al. 2012, via the reference paper) |
| tyre-soil contact | stiffness 500 kN/m, damping 3 kN s/m (on the tyres: `kp:=`, `kd:=`) | Yoo et al. 2021, via the reference paper |
| rolling resistance | C_rr = 0.10 (`crr:=`) | ASSUMED |

- **Friction:** Gazebo uses the smaller of the tyre mu (`mu:=`, default 0.5) and the soil mu, so the greenhouse runs at 0.40 and
  `mu:=` only has an effect below 0.40. None of the soil values was measured on Egyptian greenhouse soil: measure mu and
  C_rr with a towing test and put them in `tools/make_greenhouse.py` (`soil_mu`) and `crr:=`.
- **Why the plants are short:** the cutting point reaches 0.858 m above the floor (lift 0.42 m, wrist level; 0.96 m with the
  wrist pitched up 45 deg). The plants are therefore tomato about 6-8 weeks after transplanting. Mature trellised
  greenhouse tomato grows to 2-2.5 m; the robot would reach only its lower part.
- **Why aisle 0.70 m and lines 0.15 m from the bed edge:** the arm reaches 0.557 m to each side of the aisle centre.
  With these values the stems are 0.50 m away. With a 0.80 m aisle, or lines 0.25 m in, the stems are out of reach.
- **Collisions:** the soil and the raised beds collide; the plants, strings and the structure are visual only.
- **Infected leaves:** about 4 % of the leaves are yellow-brown; their positions are in
  `models/greenhouse/meshes/crop_info.json` (ground truth for later perception and cutting tests).

Checked in simulation (`tools/greenhouse_shots.py`, results and stills in `sim_results/greenhouse/`):

| check | result |
|---|---|
| reach left / right at full lift (cutting point, world frame) | 0.554 m / 0.558 m from the aisle centre vs plant line 0.500 m: +54 / +58 mm |
| cutting-point height at full lift | 0.857 m vs tallest plant 0.810 m: +47 mm |
| straight drive down the aisle, 10.9 m, no steering correction | 0.200 m/s, lateral drift 7 mm, heading 0.12 deg (clearance 105 mm per side) |
| at rest on the soil | stable (z = -1.2 mm) |

```bash
python3 tools/make_greenhouse.py     # rebuild after changing PARAMS (Blender in the background: 1 to 15 min), then colcon build
python3 tools/check_reach.py         # arm reach vs the layout (fails if a plant line or the plant top is out of reach)
python3 tools/greenhouse_shots.py    # the simulation checks above + still images (needs a display)
python3 tools/leaf_cut_test.py       # cut the reachable infected leaves (needs a display for the stills)
python3 tools/make_greenhouse.py --worlds-only   # rewrite only the worlds (e.g. after changing cut_force), no Blender
```

## Cutting infected leaves (breakable stalks)

Each infected leaf in the greenhouse is its own small model (`infected_leaf_N`), held to its plant by a fixed joint, the
"stalk", with a 6 mm stalk collision. One world plugin, `LeafCutPlugin` (package `greenhouse_robot_gazebo`), reads the
contacts on every stalk; when **both** shear jaws press on a stalk with at least the cut force (33 N per jaw since 2026-11-14, the measured tomato pedicel value; was 20 N, ASSUMED:
measure it on real tomato leaf stalks) for 20 ms, it breaks the joint and the leaf falls. Each cut is published on
`/leaf_cut`. Gazebo cannot simulate the material failing: the cut force is an input, and the simulation checks that the
shear can deliver it from both sides, in the right place.

Changes this needed on the robot model:
- shear jaw collisions are 8 mm strips along the closing faces (the old bounding boxes overlapped and left no gap);
- `blade_controller` has an integral term, so a blocked shear builds up to the servo stall torque (about 21 N per jaw on
  a stalk) instead of squeezing with about 2 N.

Result (`python3 tools/leaf_cut_test.py`, `sim_results/leaf_cut/`): the robot drives beside the leaf, tilts the shear
60 deg nose-down over the stalk, aligns the open jaws to the cut point in closed loop (on the robot this step needs the
eye-in-hand camera; the effort controllers alone stop up to 15 mm off), lowers and closes the shear:

| leaf | jaw alignment | jaw forces | result |
|---|---|---|---|
| infected_leaf_17 (aisle y = 1.6) | 0.8 mm | 20.8 / 20.9 N | cut, fell 0.46 m onto the bed |
| infected_leaf_41 (aisle y = -1.6) | 0.5 mm | 20.9 / 21.1 N | cut, fell 0.25 m onto the bed |

**Design finding: only 2 of the 44 infected leaves next to an aisle can be cut.** The jaws close in the wrist's plane,
so they cut a stalk only when that plane crosses it. Tomato leaf stalks are nearly horizontal and point in all directions
around the stem. With lift + two vertical joints + wrist pitch, the shear's heading is fixed by where the arm reaches, so
at the plant line it can only cross stalks that point roughly towards the aisle. Height is not the limit (50 of 59 cut
points are in the jaw height range). A wrist roll joint (rotation about the shear's approach axis) would let the jaw plane
be turned across any stalk direction.

## Watch the robot (Gazebo window + live plots)

```bash
cd /home/ahmednouh/Assem6_urdf/ros2_ws && source install/setup.bash && source /usr/share/gazebo/setup.sh
ros2 launch greenhouse_robot_bringup base_demo.launch.py                   # greenhouse row: lift up, drive the aisle, reach both sides at 6 stations, reverse back
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=manual  # greenhouse, then drive it yourself:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=ramp tank_fill:=1          # real 5 deg ramp
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=hillstart mu:=0.15 tank_fill:=1   # stop and restart on the slope
ros2 launch greenhouse_robot_bringup base_demo.launch.py scenario:=e1                         # paper tests e1 / e2 on the flat world (SG775 drive)
```

The live plot window shows the last 20 s: speed (commanded, true, wheel), drive-motor torque against its rated and stall
lines, the operating point on the motor curve, rear wheel loads, slip, and steering torque. Both windows open after about 25 s.

## How to run

```bash
cd /home/ahmednouh/Assem6_urdf/ros2_ws
  source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash
  source /usr/share/gazebo/setup.sh

# physics simulation, headless, in the greenhouse (add gui:=true to see it; world:=<path to flat_30m.world> for the flat world)
ros2 launch greenhouse_robot_bringup sim.launch.py mode:=effort

# drive / move the arm
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [lift_joint, shoulder_joint, elbow_joint, wrist_pitch_joint], points: [{positions: [0.2, 0.5, -0.5, 0.3], time_from_start: {sec: 2}}]}}'
```

**Wheel–soil contact.** The launch args are friction `mu`, contact stiffness `kp` [N/m] and contact damping `kd` [N·s/m]. The defaults (0.5, 500000, 3000) come from the reference paper:
```bash
ros2 launch greenhouse_robot_bringup sim.launch.py mu:=0.3 kp:=500000 kd:=3000     # wet soil
```
Other launch args:
- `tank_fill:=0..1`: liquid in all 4 tanks;
- `world:=<file>`: another world;
- `enable_camera:=true`: the depth camera (needs a display).

**Monitor:**
- `ros2 topic echo /joint_states` (the `effort` field holds the joint torques/forces);
- `ros2 topic echo /ft/rear_left_wheel_joint`;
- `ros2 run rqt_plot rqt_plot /joint_states/effort[0]`.

**Record and plot a run.**
```bash
ros2 bag record -o my_run /joint_states /ground_truth /odom /cmd_vel \
  /ft/rear_left_wheel_joint /ft/rear_right_wheel_joint /ft/front_left_wheel_joint /ft/front_right_wheel_joint
python3 tools/plot_run.py my_run            # writes run_motion.png and run_wheels.png and prints the summary table
```
`plot_run.py` produces:
- the displacement and speed from ground truth;
- per wheel: the normal force (the FT force rotated from the spinning wheel frame, plus the wheel's weight), the wheel torque and the wheel speed.

Everything is 2nd-order low-pass filtered (5 Hz by default; set it with a third argument).

**Checks (with the effort sim running):** `python3 tools/check_arm_effort.py <robot.urdf> sim_results` (step response + gravity cross-check), `python3 tools/check_wheel_loads.py` (static wheel normal forces vs M·g and the front/rear split).

**Drive motor.** One DC motor, open differential, final drive 2:1 (student, 2026-11-11). `drive:=sg775` (default:
SG775125000-60K) or `drive:=ideal` (a torque source with no practical limit, for testing requirements), from
`drive_options` in `config/motors.yaml`. The superseded drives (`twin_36gp555`, `32gp31zy_30rpm`) remain there only to
reproduce the earlier study. `drive_input:=torque motor_torque:=2.79` replaces the speed PID with a constant motor torque
(the paper's Fig. 11 test; still clamped by the motor curve). `mu_rear_left:=` / `mu_rear_right:=` give one rear tyre its
own friction (unequal-grip test). `wheel_slip:=<k>` turns on ODE force-dependent slip of the tyres, [(m/s)/N]. It gives a gradual
traction–slip curve instead of stick/slide; the calibrated values are in `tools/traction_model.py`.

**Validation of the drive** (VALIDATION.md, plan in VALIDATION_PLAN.md):
```bash
python3 tools/single_motor_model.py          # math-model predictions and the motor check
python3 tools/validate_single_motor.py       # Gazebo tests T1-T8 + numerical checks C1-C3 (headless, ~45 min, resumable)
python3 tools/plot_single_motor.py           # figures F1-F12 + results_table.md in sim_results/single_motor/
python3 tools/gear_check_2to1.py             # 2:1 bevel + differential tooth-root check
python3 tools/traction_model.py              # drawbar-pull limits, Brixius and Bekker rolling resistance, slip calibration
python3 tools/validate_single_motor.py T9 T10   # drawbar-pull tests and the gradual-slip runs only
```

**Change a motor.** Edit `config/motors.yaml` (torque, ratio, efficiency, speed), then regenerate the URDF limits:
```bash
python3 tools/generate_body.py /home/ahmednouh/Assem6_urdf src/greenhouse_robot_description && colcon build --symlink-install
```
The PID gains are in `config/controllers_effort.yaml`.
- After a motor change, check the step response: `sim_results/arm_step_response.png` shows the current tuning.
- Command trajectories that respect the motor speed limits. A command that saturates the motor makes the effort chatter between its limits.

## Results so far (2026-11-09, flat world, empty tanks, mu 0.5)

| check | result |
|---|---|
| interfaces | 9 effort command interfaces, 12 effort state interfaces; 5 controllers active (incl. the chain) |
| lift force vs m·g (1.183 kg moving) | 11.59 N vs 11.61 N (−0.1 %) in 3 poses |
| wrist torque vs m·g·d (0.283 kg) | −0.1312 vs −0.1313, −0.1406 vs −0.1408, −0.0897 vs −0.0897 N·m (≤ 0.1 %) |
| wheel normal forces | sum 349.0 N vs M·g 349.3 N; front 149.5 N vs M·g·X/L 149.6 N; rear 199.5 vs 199.7 N |
| arm steps (lift 0.05 m, others 0.3 rad) | settle (5 %) in 0.46 / 0.18 / 0.05 / 0.05 s, overshoot 0–13 %, no steady error |
| 10 s at 0.2 m/s | see `sim_results/run_motion.png` and `sim_results/run_wheels.png`; bag `sim_results/drive_0p2_bag` |

Known limits:
- There is no rolling resistance in ODE, so the cruise wheel torque (0.19 N·m) is only joint damping. Real soil needs C_rr·N·r ≈ 1–2 N·m per wheel; see MASS_AND_DRIVETRAIN.md.
- There is a small periodic dip in wheel speed (about every 1.6 s), likely a contact artifact.
- Effort chatters during motor saturation (see the note above).
