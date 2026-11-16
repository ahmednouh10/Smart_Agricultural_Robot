# Greenhouse robot: URDF analysis, cleanup and ROS 2 Humble setup

Source: SolidWorks SW2URDF export `/home/ahmednouh/Assem6_urdf` (left untouched).
Result: workspace `/home/ahmednouh/Assem6_urdf/ros2_ws` with three packages:

| package | contents |
|---|---|
| `greenhouse_robot_description` | sanitized meshes, xacro (body, ros2_control, Gazebo, materials), `display.launch.py`, RViz config |
| `greenhouse_robot_bringup` | `controllers.yaml`, `mock.launch.py`, `sim.launch.py` (Gazebo Classic), world |
| `greenhouse_robot_moveit_config` | SRDF, position-only `kinematics.yaml`, `joint_limits.yaml`, `moveit_controllers.yaml`, OMPL, `move_group.launch.py`, `mock_moveit.launch.py` |

`ros2_ws/tools/` holds the scripts used for the analysis: `analyze_urdf.py`, `generate_body.py` (writes
`greenhouse_robot_body.xacro` + meshes), `verify_reframe.py`, `render_export.py`, `fit_wrist_axis.py`,
`wrist_mesh_sweep.py`. The `COLCON_IGNORE` file keeps colcon from building them.

> **Revision 2 (2026-11-06)** applies the student's decisions and the independent review (`docs/REVIEW.md`). The
> wrist is now a **pitch** joint, the lift limit is set from the CAD, the camera is corrected, and `use_ekf` and
> `real.launch.py` are added. See **section 8, Changelog**. Sections below are updated to revision 2.

---

## 1. Simulator choice

| checked | result |
|---|---|
| Gazebo Classic | `gzserver` 11.10.2 + `gazebo_ros2_control` 0.4.10 installed |
| Ignition Fortress | `ign gazebo` 6.17 + `ros_gz_sim` / `ros_gz_bridge` installed |
| `gz_ros2_control` / `ign_ros2_control` | **not installed** (apt candidate 0.7.21 exists) |

**Chosen: Gazebo Classic + `gazebo_ros2_control`.** Fortress is the preferred Humble pairing, but without
`gz_ros2_control` ros2_control can't run inside Fortress on this machine. With Classic, the gazebo_ros
sensor plugins publish ROS topics directly, so no `ros_gz_bridge` is needed. To move to Fortress later:
`sudo apt install ros-humble-gz-ros2-control`, add a `sim_mode == 'gz'` branch
(`gz_ros2_control/GazeboSimSystem` + the `gz_ros2_control-system` plugin), port the sensors to gz-sim
sensors, and bridge `/camera/*`, `/imu`, `/clock` with `ros_gz_bridge`.

---

## 2. Analysis of the export

### 2.1 Kinematic tree (as exported, CAD pose)

| joint (exported name) | type | parent -> child | origin xyz [m] | axis | limits (lower, upper, effort, vel) |
|---|---|---|---|---|---|
| `RR WHEEL joint ` | continuous | base_link -> RR WHEEL | -0.200 -0.219 -0.120, rpy 1.5708 0 0 | 0 0 1 (= base -y) | - |
| `RL WHEEL JOINT ` | continuous | base_link -> RL WHEEL | -0.200 0.219 -0.120, rpy 1.5708 0 0 | 0 0 -1 (= base +y) | - |
| `PRISMATIC JOINT` | prismatic | base_link -> PRISMATIC | 0.034 -0.002 0.300 | **0 0 0** | 0, 25, 0, 0 |
| `R11 JOINT ` | revolute | PRISMATIC -> R1 | 0.111 0.000 0.012 | **0 0 0** | -24, 24, 0, 0 |
| `R2 JOINT ` | revolute | R1 -> `R2 ` | 0.183 0.075 -0.032 | **0 0 0** | -25, 25, 0, 0 |
| `R3 JOINT ` | revolute | `R2 ` -> `R3 ` | 0.200 -0.060 -0.066, rpy 0.039 0.009 -0.216 | **0 0 0** | -25, 25, 0, 0 |
| `RIGHT BLADE JOINT` | revolute | `R3 ` -> `RIGHT BLADE ` | 0.125 -0.066 0.008 | **0 0 0** | 0, 10, 0, 0 |
| `LEFT BLADE JOINT` | revolute | `R3 ` -> LEFT BLADE | 0.125 -0.050 0.007 | **0 0 0** | -10, 0, 0, 0 |
| `left_steering_hinge joint ` | fixed | base_link -> left_steering_hinge | 0.19 0.14 -0.142 | - | - |
| `right_steering_hinge joint` | fixed | base_link -> right_steering_hinge | 0.19 -0.14 -0.135 | - | - |
| `steering joint ` | prismatic | base_link -> `Steering ` (rack nut) | 0.262 0.009 -0.124, rpy 1.5708 0 0 | 0 0 1 | 0, 5, 0, 0 |
| `SJ1 JOINT ` | revolute | Steering -> `SJ1 ` (steering rod) | ... | **0 0 0** | 0, 25, 0, 0 |
| `SJ M1 JOINT ` / `SJ M2 JOINT ` | revolute | SJ1 -> SJ M1 / SJ M2 (tie rods) | -0.12 0 -0.032 | **0 0 0** | 0, 25 / 0, 5 |
| `SJ L JOINT ` / `SJ R JOINT` | revolute | SJ M1 -> SJ L / SJ M2 -> SJ R (knuckles) | ... | **0 0 0** | 0, 5 |
| `FL WHEEL JOINT ` | continuous | SJ L -> FL WHEEL | ... | 0.632 0 0.775 (skewed) | - |
| `FR wheel joint ` | continuous | SJ R -> FR wheel | ... | 0.446 0 0.895 (skewed) | - |

Grouping:
- **Base:** RR/RL drive wheels; front steering = rack (`Steering`) -> rod (`SJ1`) -> tie rods (`SJ M1/M2`) -> knuckles (`SJ L/R`) -> FL/FR wheels. `left/right_steering_hinge` are extra fixed links.
- **Arm:** PRISMATIC (lift carriage) -> R1 -> R2 -> R3: a vertical lift, two vertical revolute joints (R1, R2: SCARA plane) and a
  **horizontal wrist-pitch joint** (R3), decided by the student in revision 2 on the mesh evidence in 2.4.
- **End-effector:** R3 holds the cutter assembly (servo, gear pushers, rotating gears) **and the `realsense_d405`**. RIGHT/LEFT BLADE are the grip arm + linkage of each shear half.

### 2.2 Problems found (computed by `tools/analyze_urdf.py`)

| # | problem | evidence | severity |
|---|---|---|---|
| 1 | **12 of 15 movable joints have axis `0 0 0`** | `export.log`: "Creating joint ... failed" for every joint; no reference axes in the assembly | blocker (invalid URDF semantics) |
| 2 | Limits in **degrees / arbitrary units**, effort = velocity = 0 | prismatic 0..25 "m", revolute +/-24..25 "rad", blades 0..10 | blocker for controllers / MoveIt |
| 3 | Names with spaces, trailing spaces, uppercase | 16 links + 18 joints, e.g. `'R2 '`, `'RR WHEEL joint '` | breaks ros2_control/YAML |
| 4 | Package `Assem6_urdf` uses catkin, ROS 1 launch files, uppercase name | `package.xml`, `package://Assem6_urdf/...` | invalid for ament (names must be lowercase) |
| 5 | Mesh filenames with spaces / trailing spaces | `"R3 .STL"`, `"Steering .STL"`, `"RIGHT BLADE .STL"`, `"SJ1 .STL"` | fragile URIs |
| 6 | **Closed kinematic loop** in steering (rack -> rod -> 2 tie rods -> knuckles, which pivot on the chassis) | exported as an open chain hanging off the rack | URDF can't represent it |
| 7 | Exported in a **steered pose** (front wheels 39.2 deg / 26.5 deg left) | front wheel axes skewed in the knuckle frames | wrong zero configuration |
| 8 | `left/right_steering_hinge` duplicate the knuckle geometry (same SW components `wheel_custamized`, `KBLM_06...`), fixed to the chassis | CSV "SW Components" | double geometry, +77 g mass |
| 9 | Rear wheel axes opposite (`+z` vs `-z`), all wheel frames rotated 90 deg | | inconsistent wheel sign convention |
| 10 | Full-detail STL collisions | base 290k triangles (14 MB), R2 107k, wheels 30k each | slow / unstable contacts |
| 11 | No `base_footprint`; base_link 0.2231 m above ground | lowest wheel point z = -0.2231 | nav stack / spawn convention |
| 12 | No camera / optical / tool0 / TCP / nozzle frames | D405 is buried inside the R3 mesh | perception + MoveIt need them |
| 13 | Spray nozzle **not modelled** in the CAD | tank, pump, solenoid valves, hoses are in base_link; no nozzle part anywhere | placeholder needed |
| 14 | `R3` frame tilted 2.2 deg (roll 0.039, pitch 0.009) relative to R2 | joint rpy | CS placement slop; kept in the visuals |
| 15 | CSV export error | `CSVImportExport.cs: The following columns were not written to the CSV: Link.Joint.ChildLink.link` | cosmetic |

Mesh units are **metres** (base 0.70 x 0.51 x 0.97 m, wheel diameter 0.206 m), so no scale is needed.

### 2.3 Inertia check (eigenvalues and triangle inequality; all links)

All 19 exported inertia tensors are positive-definite and satisfy the triangle inequality, so none are broken.
Notes: `R1` has large products of inertia only because the link runs diagonally in its frame (this goes away
after re-framing). Blades (14 g), steering rod and tie rods (13-15 g) have principal moments below 1e-6 kg m2. These are
physically correct, and in sim the blades are position-driven, so they were kept. The exported total is 32.54 kg; after
dropping the duplicate hinges and the rack/tie-rod masses the URDF totals **32.39 kg**.

| link | mass [kg] | principal moments [kg m2] | verdict |
|---|---|---|---|
| base_link | 25.682 | 0.285 0.311 0.376 | OK (includes tank, pump, valves, tower) |
| wheels (x4) | 1.357-1.366 | 0.0039 0.0039 0.0072 | OK (matches solid disc 0.5 m r^2 = 0.0073) |
| PRISMATIC (lift) | 0.470 | 0.00058 0.00059 0.00060 | OK |
| R1 / R2 | 0.234 / 0.281 | 4.8e-5 1.32e-3 1.36e-3 / 5.3e-5 1.39e-3 1.43e-3 | OK |
| R3 (wrist + cutter + D405) | 0.156 | 6.8e-5 1.2e-4 1.2e-4 | OK, but **a D405 alone is ~60 g; check the CAD material assignment** |
| blades | 0.014 | 6.0e-7 4.8e-6 5.1e-6 | OK (tiny) |
| knuckles SJ L/R | 0.048 | ~1.1e-5 | OK |

### 2.4 Geometry recovered from the meshes

| quantity | value | how |
|---|---|---|
| wheel radius / tyre width | 0.103 m / 0.050 m | STL vertices with r > 0.09 |
| wheelbase | **0.390 m** | rear axle x = -0.20, kingpins x = +0.19 |
| rear track (tyre mid-planes) | **0.440 m** | |
| kingpin-to-kingpin | **0.280 m** | knuckle frames at y = +/-0.14 |
| front contact track (straight) | 0.439 m | wheel centres y = +0.2187 / -0.2203 |
| CAD steering angles | FL 39.17 deg, FR 26.52 deg (left turn) | from the wheel axes; consistent with Ackermann: cot 26.5 - cot 39.2 = 0.78 vs track/wheelbase = 0.72 |
| link lengths (pivot to pivot) | L1 = 0.1975 m, L2 = 0.2088 m | |
| ground clearance of chassis | 0.048 m | |
| D405 | face centre at R3 (0.0255, -0.0568, 0.0638); lenses 20 mm apart at z = 0.064; looks along +x toward the blades | lens circles in the R3 mesh |
| blade pivots | pin holes at R3 (0.1164, -0.0699) / (0.1164, -0.0481); tips meet at x = 0.158 | hole-centre fit |
| blade state in CAD | closed (tips touch at y = -0.058, not crossed) | |

**R3 axis (revision 2: pitch).** `tools/fit_wrist_axis.py` fits the NEMA11 face on R2's tip. In the R3 frame, the slab at
y = -0.030 is a perfect plane (PCA planarity 0.000) centred on the R3 origin (x = 0, z = -0.0003), with normal
**(0, 0.9992, -0.0389)**. In base_link that is **(0.2140, 0.9768, 0.0000)**: exactly horizontal and **85.7 deg from the forearm**
(the reviewer measured about 86 deg), so it is a pitch axis. The -0.0389 component exactly cancels the +0.0389 roll of the R3
coordinate system. The shaft is level, and the cutter itself is mounted **rolled 2.23 deg** about the forearm in the CAD. Pitch
can't remove that roll; it remains as a residual at q = 0 (fix it in the CAD or confirm it on the robot).

---

## 3. What was changed and why

### 3.1 Method
`tools/generate_body.py` gives every link a clean frame **at the CAD configuration**, then sets each mesh and
inertial origin to `inv(T_new) * T_old` (inertia rotated, `R I R^T`) and each joint origin to
`inv(T_parent) * T_child * inv(motion(q_cad))`. The CAD geometry is therefore preserved exactly, while
`q = 0` becomes a clean home pose. **Verified:** with the joints set to the CAD values, every mesh vertex of the new
URDF coincides with the export to within **0.0009 mm** (`tools/verify_reframe.py`).

### 3.2 New structure (REP-103, `q = 0`: wheels straight, arm stretched along +x, shear closed)

| joint | type | parent -> child | axis | limits (PLACEHOLDER unless noted) | CAD-pose value |
|---|---|---|---|---|---|
| base_footprint_joint | fixed | base_footprint -> base_link | - | z = +0.2231 | |
| rear_left/right_wheel_joint | continuous | base_link -> rear_*_wheel_link | 0 1 0 | effort 20 Nm, 10 rad/s | |
| front_left/right_steering_joint | revolute | base_link -> front_*_steering_link (knuckle mesh) | 0 0 1 | +/-0.70 rad, 10 Nm, 1.5 rad/s | 0.6837 / 0.4628 |
| front_left/right_wheel_joint | continuous (passive) | front_*_steering_link -> front_*_wheel_link | 0 1 0 | 20 Nm, 10 rad/s | |
| lift_joint | prismatic | base_link -> lift_link | 0 0 1 | **0 .. `lift_upper` = 0.42 m** (CAD, see below), 200 N, 0.05 m/s | 0 |
| shoulder_joint | revolute | lift_link -> arm_link1 | 0 0 1 | +/-1.57, 5 Nm, 1.5 rad/s | 0.3914 |
| elbow_joint | revolute | arm_link1 -> arm_link2 | 0 0 1 | +/-2.50, 5 Nm, 1.5 rad/s | -0.6813 |
| **wrist_pitch_joint** | revolute | arm_link2 -> wrist_link (cutter + D405) | **0 1 0** (horizontal, fitted from the CAD; +q = nose down) | +/-1.57, 1 Nm, 2 rad/s | 0.0085 |
| right_blade_joint | revolute | wrist_link -> right_blade_link | 0 0 -1 (+q opens) | 0 .. 0.1745 (SW "10" read as deg) | 0 (closed) |
| left_blade_joint | revolute, **mimic** right x1 | wrist_link -> left_blade_link | 0 0 1 (+q opens) | 0 .. 0.1745 | 0 |
| tool0_joint | fixed | wrist_link -> tool0 | | wrist axis origin, x forward | |
| tcp_joint | fixed | wrist_link -> tcp | | cutting point, blade mid-plane, 70 % pivot->tip (**estimate**); z = approach | |
| camera_joint | fixed | wrist_link -> camera_link | | D405 face from CAD (measured) | |
| camera_{color,depth}_joint + _optical_joint | fixed | camera_link -> camera_*_frame -> camera_*_optical_frame | | **coincident with camera_link** (rev. 2; refine with hand-eye calibration); optical rpy (-pi/2, 0, -pi/2) | |

Other changes:
- **Steering loop:** modelled as two independent kingpin revolute joints (vertical axes through the knuckle pivots), driven by
  `ackermann_steering_controller`. The rack, rod and tie rods are kept as **visual-only** meshes on base_link, frozen at the CAD
  pose (`steering_linkage_visuals:=false` hides them). They don't follow steering, and their ~75 g mass is neglected. The duplicate
  `*_steering_hinge` links were dropped.
- **Frame roll removed (rev. 3):** blade, camera, tcp and tool0 frames are level in the wrist frame (rpy 0, tcp (0, pi/2, 0)).
  The reviewer found the cutter and D405 are level in the CAD; the 2.23 deg roll came only from the exported R3 coordinate system and a
  mis-mated NEMA11. The wrist axis is unchanged. Meshes are untouched (CAD geometry preserved). This supersedes the
  "cutter rolled 2.23 deg" statements in 2.4 and the wrist-zero bullet below.
- **Wrist zero pose (rev. 2):** the wrist frame is y = the fitted shaft axis and z = as vertical as that axis allows. q = 0 is the
  pitch at which the blade-plane normal (projected perpendicular to the axis) is vertical, i.e. **blades level at q = 0** (only the
  2.23 deg CAD roll remains). The CAD pose is q = +0.0085 rad. The joint origin is xyz (0.2088, 0, -0.0657), rpy (0, 0, 0.0743): the
  fixed 4.26 deg yaw of the wrist relative to the forearm line.
- **Lift limit (rev. 2, student: keep the CAD height):** `lift_upper` xacro arg, default **0.42 m**. Derivation:
  the guide-shaft tops are at z = 0.7925 in base_link (1.016 m above ground) and the carriage top is at 0.3509 at q = 0, so **0.4415 m**
  of travel takes the carriage top to the shaft tops (the reviewer's 0.442). Beyond that the linear bearings start leaving the
  shafts. A voxel sweep of the carriage mesh against the base mesh (3 mm voxels) shows no new interference up to 0.450 m and the first
  contact with the tower-top bracket by 0.459 m, which confirms the bound. 0.4415 - **20 mm margin** (end-stop switch, nut
  over-travel) = **0.42 m**. At 0.42 the TCP is 0.858 m above ground. The design figure of 1.35-1.40 m does not fit this CAD; the
  student decided to keep the CAD.
- **Drive train vs CAD (rev. 2):** the student decided on **two independent rear motors** (two traction joints in
  `ackermann_steering_controller`). **The CAD still contains a rear mechanical differential** (`rear_differential-1` with
  `diff_center_body`, `Diff_large_gear`, housings), two `transimission_shaft`s, `rear_bearing_housing` and a single `motor_mount`. That
  matches one motor plus a differential, not two motors. **Update the CAD** (two motor mounts, no differential) so masses, inertias and
  collision geometry match the real drive train.
- **Collisions:** wheels are cylinders (r 0.103, w 0.050). The base is 5 boxes from a z-slab analysis of its mesh (under-body,
  chassis, tank deck, rear structure, tower). Arm links, wrist and blades use their bounding boxes (+3 mm). Knuckles have no collision.
  Visuals keep the full STL.
- **Meshes** were renamed: `base_link.stl, rear_left_wheel.stl, rear_right_wheel.stl, front_left_wheel.stl, front_right_wheel.stl,
  front_left_knuckle.stl, front_right_knuckle.stl, lift_carriage.stl, arm_link1.stl, arm_link2.stl, wrist_cutter.stl,
  right_blade.stl, left_blade.stl, steering_rack_nut.stl, steering_rod.stl, steering_link_left.stl, steering_link_right.stl`.
- **Joint dynamics:** small damping on all joints, damping 50 on the lift.
- **`sim_mode` xacro arg** (`mock | gazebo | real`) selects `mock_components/GenericSystem`, `gazebo_ros2_control/GazeboSystem`
  or `$(arg hardware_plugin)`. `use_ros2_control:=false` gives a pure description.

### 3.3 ros2_control / controllers (`greenhouse_robot_bringup/config/controllers.yaml`)

| controller | type | joints / interfaces |
|---|---|---|
| joint_state_broadcaster | `joint_state_broadcaster/JointStateBroadcaster` | all |
| ackermann_steering_controller | `ackermann_steering_controller/AckermannSteeringController` (Humble 2.53 parameter names checked in the installed `*_parameters.hpp`) | traction: rear wheels (velocity); steering: front kingpins (position); lists ordered **[right, left]** |
| arm_controller | `joint_trajectory_controller/JointTrajectoryController` | lift, shoulder, elbow, wrist_pitch (position cmd; pos+vel state) |
| blade_controller | `position_controllers/GripperActionController` | right_blade_joint; left blade follows via the ros2_control `mimic` param (mock and gazebo_ros2_control both support it) |

Topic conventions (identical in mock and Gazebo): `/cmd_vel` (`geometry_msgs/Twist`, Humble `use_stamped_vel: false`),
`/odom`, odom TF on `/tf` (`odom -> base_footprint`). The front wheels are exported as **state-only** joints so
robot_state_publisher always has their TF.

**Track parameter (rev. 3).** In Humble 2.53 `front_wheel_track` is declared but unused, and `rear_wheel_track` sets the
inner/outer steering angles and the rear-wheel speed split. **Correction:** revision 2 claimed odometry yaw came from the rear speed
difference. The reviewer read the Humble source: **odometry yaw comes from the steering angles**. (The revision 2 mock check was
circular, because mock wheel speeds are the controller's own commands.) A Gazebo A/B arc gave yaw error **+1.2 % at 0.28** vs
+3.9 % at 0.44. **Decision: `rear_wheel_track: 0.28` (kingpin track)**, which gives exact Ackermann angles and better odometry. The cost:
the rear speed split is computed for a 0.28 track instead of the real 0.44 (about 7 % at R = 1 m).

**Odom TF owner:** `use_ekf` launch arg (mock, sim, real; default false). When it is true, the ackermann spawner loads
`config/ekf_odom_tf_off.yaml` (`enable_odom_tf: false`), so robot_localization can own `odom -> base_footprint`. Verified: with
`use_ekf:=true`, `ros2 param get` returns False, `tf2_echo odom base_footprint` reports that `odom` does not exist, and `/odom` is still published.

**Shear result semantics:** `allow_stalling: true` means a shear that stalls on a stem returns SUCCEEDED with
`stalled=true, reached_goal=false`. The BT cut check must read those fields.

### 3.4 Gazebo (`greenhouse_robot.gazebo.xacro`)
- `libgazebo_ros2_control.so` with `<ros><remapping>` for `/cmd_vel`, `/odom`, `/tf` (the controller manager runs inside gzserver).
- Tyre contact: mu 1.0, kp 1e6, kd 100, minDepth 1 mm (PLACEHOLDER).
- D405 depth camera **on `camera_color_frame`** (the same frame its images are stamped in, so no built-in extrinsic error): **848x480**
  (16:9) at 15 Hz, HFOV 87 deg (VFOV about 57 deg), clip 0.07-1.0 m (D405 optimal 7-50 cm), frame `camera_color_optical_frame` ->
  `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/points`, `/camera/camera_info`. Needs a display/GL:
  `enable_camera:=false` on GPU-less machines.
- `sim.launch.py` builds the URDF with xacro's Python API and **strips XML comments**. Without this, gazebo_ros2_control 0.4.x fails
  with "Couldn't parse parameter override rule: --param robot_description:=..." (observed, then fixed).

---

## 4. Placeholders the student must replace

| item | current value | source of the real value |
|---|---|---|
| Masses / inertias | SolidWorks values as exported | SW *Mass Properties* with **correct materials**; weigh the robot (CAD total 32.4 kg). Check whether the battery and electronics are modelled |
| Drive wheel effort / velocity | 20 Nm, 10 rad/s | rear motor + gearbox datasheet |
| Steering limits / effort / speed | +/-0.70 rad, 10 Nm, 1.5 rad/s | mechanical stops, steering motor (lead-screw rack) |
| Lift travel / force / speed | 0..0.42 m (`lift_upper`, CAD 0.4415 - 20 mm), 200 N, 0.05 m/s | end-stop position on the robot; NEMA 23 + lead-screw pitch |
| Shoulder / elbow / wrist-pitch limits | +/-1.57, +/-2.50, +/-1.57 rad; 5/5/1 Nm | cable routing, hard stops, NEMA17/NEMA11 + belt ratios (SW "limits" of 24/25 look like degrees). The CAD mesh sweep shows the cutter clears the forearm over +/-1.6 rad of pitch |
| Cutter roll | 2.23 deg residual roll of the cutter in the CAD | check on the robot; fix the CAD mate |
| Spray tanks | CAD: one `Tank-1` | **student confirmed four separate tanks, one per pesticide: update the CAD** (mass, COM, collision) |
| Drive train | 2 traction joints (student decision) | **update the CAD**: it still has a rear differential and one motor mount |
| Blade opening / effort | 0..0.1745 rad, 2 Nm | servo spec + linkage ratio |
| TCP (cutting point) | 70 % from pivot to tip, blade mid-plane | measure where the peduncle should sit |
| Camera mount | D405 face centre measured from the CAD; colour/depth frames coincident with `camera_link` | hand-eye calibration (`easy_handeye2`) on the real robot. Run `realsense2_camera` with **`publish_tf:=false`** (`real.launch.py camera:=true` does this) because the URDF owns `camera_link`/`camera_*_frame`/`camera_*_optical_frame` |
| Nozzle | not modelled (not in the CAD; removed 2026-11-11) | add the nozzle to the CAD, then to the URDF |
| IMU | not modelled (not in the CAD; removed 2026-11-11) | add it to the CAD if the robot gets one |
| Tyre friction / contact | mu 1.0, kp 1e6 | tune against real driving |
| Joint damping | 0.05-0.5 (lift 50) | identification |
| Collision boxes | coarse boxes | replace with simplified CAD collision meshes if they are too conservative |

---

## 5. Verification, revision 1 (performed 2026-11-05/06, ROS_DOMAIN_ID=77, clean env: only `/opt/ros/humble` + this workspace)

> Revision 1 had the wrist as **yaw**, lift 0..0.40 and the 640x480 camera. The revision 2 re-verification is in section 8.

| check | command | result |
|---|---|---|
| xacro + URDF parse | `xacro greenhouse_robot.urdf.xacro sim_mode:={mock,gazebo,real}` then `check_urdf` | all 3 "Successfully Parsed XML"; also `colcon test`: 3 tests, 0 failures |
| CAD reproduction | `tools/verify_reframe.py` | max vertex deviation **0.0009 mm**; lowest vertex at home z = 0.0000 m |
| Build | `colcon build --symlink-install` | 3 packages, no warnings |
| Mock controllers | `ros2 control list_controllers` | joint_state_broadcaster, ackermann_steering_controller, arm_controller, blade_controller: all **active** |
| Mock interfaces | `ros2 control list_hardware_interfaces` | 11 command interfaces claimed, 24 state interfaces |
| Arm trajectory (mock) | `ros2 action send_goal /arm_controller/follow_joint_trajectory ...` | SUCCEEDED |
| Blade (mock) | `ros2 action send_goal /blade_controller/gripper_cmd '{command: {position: 0.15}}'` | SUCCEEDED; left_blade_joint = 0.15 (mimic) |
| Base (mock) | `ros2 topic pub /cmd_vel '{linear: {x: 0.3}, angular: {z: 0.3}}'` | steering L 0.4636 / R 0.3094 rad, rear wheels 2.27 / 3.55 rad/s, `/odom` and `odom->base_footprint` TF advancing |
| Joint directions (mock, tf2 base_footprint->tcp) | +0.1 lift / +0.3 shoulder / +0.3 elbow / +0.5 wrist (rev. 1 yaw wrist) | TCP dz = +0.0999 / dy = +0.166 / +0.108 / +0.077 with dz = 0 for all revolutes, so the axes are vertical and positive = counter-clockwise from above |
| Gazebo spawn and stability | `sim.launch.py` (gzserver only) + `gz model -m greenhouse_robot -p` | spawned; settles at z = -1.3 mm (contact), roll/pitch < 0.002 rad, steady over 10 s: no explosion or sinking |
| Gazebo controllers | `ros2 control list_controllers` | all 4 active |
| Gazebo arm | FollowJointTrajectory to (0.2, 0.5, -0.8, 0.3) | SUCCEEDED; TCP z 0.437 -> 0.637 |
| Gazebo drive | `/cmd_vel` x = 0.3 for 6 s | ground truth x = 1.647 m; `/odom` x = 1.636 m (0.7 %); yaw drift 0.003 rad |
| Gazebo sensors | `ros2 topic hz` | `/clock` 10 Hz, `/camera/image_raw` 15 Hz, `/camera/depth/image_raw` 15 Hz, `/camera/points` 14.9 Hz, frame `camera_color_optical_frame` (camera needs `DISPLAY`) |
| move_group | `mock_moveit.launch.py` | "You can start planning now!" |
| IK | `/compute_ik` position-only, target (0.45, 0.20, 0.50) | success |
| Plan + execute | `/move_action` to the IK solution | SUCCESS, TCP reached (0.4502, 0.1997, 0.4994) |
| Collision model | `/check_state_validity` | home, cad_pose, stow valid; arm folded into the tower is correctly **invalid** |

Not verified: display.launch.py / RViz rendering (no interactive display was used; only headless checks), the `real` hardware
branch (only parsed), long-duration Gazebo driving / turning dynamics, the Gazebo blade action, and MoveIt with Gazebo
(`move_group.launch.py use_sim_time:=true sim_mode:=gazebo` is provided but untested).

---

## 6. MoveIt 2 notes
- Groups: `arm` = chain `base_link -> tcp` (lift, shoulder, elbow, **wrist_pitch**); `end_effector` = blades; end effector `shear`.
- **Task space (rev. 2):** TCP position (x, y, z) + **tool pitch**. Tool yaw is coupled: yaw = q_shoulder + q_elbow + 0.0743.
  KDL position-only (active fallback) solves x, y, z and leaves pitch arbitrary. pick_ik could not be installed (`apt` needs sudo,
  `sudo -n` asks for a password); the swap block in `kinematics.yaml` is ready for the new chain. **The student's analytic IK should
  solve (x, y, z, pitch)**: the pitch fixes the tool offset in the wrist's vertical plane, the lift takes the z residual, and the
  shoulder/elbow pair is a planar 2R (L1 = 0.1975, L2 = 0.2088) whose summed angle also sets the plane of the wrist offset (coupled
  closed form or a short 1-D iteration). There are two elbow solutions.
- **Demo planning (rev. 3):** position-only plans drive `wrist_pitch_joint` to its +/-1.57 limit. Use a pitch path constraint
  (JointConstraint wrist_pitch_joint = 0 +/- 0.2) or joint goals until the analytic IK exists (comment in `kinematics.yaml`).
- Collision re-check for the pitch wrist: the CAD mesh sweep (`tools/wrist_mesh_sweep.py`) shows the cutter + blades clear `arm_link2` over
  +/-1.6 rad, so the adjacent-pair disable is safe. The blades vs `arm_link2` pairs are now **enabled** (no longer "Never"). The MoveIt
  sweep over elbow -2.5..2.5 x pitch +/-1.57 finds wrist/blade contacts only when the elbow is folded back (|elbow| >= 1.5) into
  lift_link, base_link or arm_link1, and MoveIt detects all of them. Named states were re-validated, and `stow` changed to (0, 1.4, -2.4, 0).
  Named states: `home`, `cad_pose`, `stow`, `open`, `closed`. No virtual joint (the arm plans in base_footprint; add a planar
  virtual joint for whole-body planning).
- (Rev. 1 IK note for a yaw wrist superseded: see the task-space bullet above for the (x, y, z, pitch) analytic IK.)
- Disabled collisions were hand-derived (Adjacent / Never / Default). Re-run the MoveIt Setup Assistant self-collision sampling
  once the collision geometry is final.
- `moveit_controllers.yaml` maps to `arm_controller` (FollowJointTrajectory) and `blade_controller` (GripperCommand).

---

## 7. Build and run

```bash
cd /home/ahmednouh/Assem6_urdf/ros2_ws
# NOTE: ~/.bashrc also sources other harvester workspaces; open a clean shell or at least make sure
# this workspace is sourced LAST.
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# inspect the model (sliders + RViz)
ros2 launch greenhouse_robot_description display.launch.py

# mock hardware + controllers (+ RViz)
ros2 launch greenhouse_robot_bringup mock.launch.py rviz:=true
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}, angular: {z: 0.2}}'
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [lift_joint, shoulder_joint, elbow_joint, wrist_pitch_joint], points: [{positions: [0.1, 0.4, -0.7, 0.0], time_from_start: {sec: 2}}]}}'
ros2 action send_goal /blade_controller/gripper_cmd control_msgs/action/GripperCommand '{command: {position: 0.17}}'

# Gazebo Classic (headless by default; gui:=true for gzclient)
source /usr/share/gazebo/setup.sh
ros2 launch greenhouse_robot_bringup sim.launch.py gui:=true

# EKF owns odom->base_footprint (controller TF off): add use_ekf:=true to mock/sim/real launches
ros2 launch greenhouse_robot_bringup mock.launch.py use_ekf:=true
# real robot template (needs your hardware plugin); camera:=true starts realsense2_camera with publish_tf:=false
ros2 launch greenhouse_robot_bringup real.launch.py hardware_plugin:=<pkg>/<Class> camera:=true
# different lift travel
#   lift_upper is a xacro arg of greenhouse_robot.urdf.xacro, e.g. xacro ... lift_upper:=0.40

# MoveIt with mock hardware
ros2 launch greenhouse_robot_moveit_config mock_moveit.launch.py rviz:=true
# MoveIt with Gazebo (untested): sim.launch.py, then
ros2 launch greenhouse_robot_moveit_config move_group.launch.py use_sim_time:=true sim_mode:=gazebo

# regenerate the body after changing axes/limits/frames
python3 tools/generate_body.py /home/ahmednouh/Assem6_urdf src/greenhouse_robot_description
```

---

## 8. Changelog

### Revision 2 (2026-11-06): student decisions + independent review (`docs/REVIEW.md`)
| change | files | reason |
|---|---|---|
| `wrist_yaw_joint` -> **`wrist_pitch_joint`**, axis `0 1 0` in a wrist frame whose y is the **fitted NEMA11 shaft axis** (base (0.2140, 0.9768, 0.0000), 85.7 deg from the forearm); q = 0 = blades level; limits +/-1.57 | `tools/generate_body.py`, `tools/fit_wrist_axis.py`, regenerated `greenhouse_robot_body.xacro`, `greenhouse_robot.ros2_control.xacro`, `controllers.yaml`, SRDF, `joint_limits.yaml`, `moveit_controllers.yaml` | student decision 1, review B-1 |
| SRDF: `cad_pose` wrist 0.0085, `stow` = (0, 1.4, -2.4, 0), blades vs arm_link2 collisions re-enabled | `greenhouse_robot.srdf` | pitch range re-check |
| `kinematics.yaml`: documents the (x, y, z, pitch) task space and coupled yaw; KDL position-only kept; pick_ik block corrected (rotation_scale guidance) | `kinematics.yaml` | decision 1, review B-3/B-15 |
| Lift: `lift_upper` xacro arg, default **0.42 m** = CAD 0.4415 - 20 mm (voxel sweep: first tower contact between 0.450 and 0.459) | top-level xacro, body, ros2_control xacro | decision 3, review B-2 |
| Ackermann: keep `rear_wheel_track: 0.44`, documented why (odometry uses rear speed difference / track; 0.28 would give +57 % yaw-rate error); Gazebo arc test +3.9 % yaw | `controllers.yaml`, 3.3 | decision 2, review B-5 |
| CAD-vs-decision note: rear differential in the CAD vs two motors | 3.2, 4 | decision 2, review B-4 |
| Camera: removed the 10 mm frame offset; Gazebo sensor on `camera_color_frame`; 848x480, 87 deg HFOV, 0.07-1.0 m | body (via generator), `greenhouse_robot.gazebo.xacro` | review B-8 |
| `real.launch.py` (template) with optional `realsense2_camera` include, **`publish_tf:=false`** | `greenhouse_robot_bringup/launch/real.launch.py` | review B-9 |
| `use_ekf` launch arg (mock/sim/real) -> `ekf_odom_tf_off.yaml` (`enable_odom_tf: false`) | `mock.launch.py`, `sim.launch.py`, `real.launch.py`, `config/ekf_odom_tf_off.yaml` | review B-7 |
| Shear stall semantics documented | `controllers.yaml`, 3.3 | review B-6 |
| `tool0` comment fixed | generator | review B-12 |
| Leftover domain-77 ros2 daemon stopped; all test processes killed by PID | - | review B-14 |

### Revision 2 verification (clean env: `env -i HOME=$HOME PATH=/usr/bin:/bin bash -lc 'source /opt/ros/humble/setup.bash && source install/setup.bash'`, ROS_DOMAIN_ID=77; `AMENT_PREFIX_PATH` = this workspace's 3 packages + `/opt/ros/humble` only)
| check | result |
|---|---|
| `colcon build --symlink-install` | 3 packages finished |
| `xacro ... sim_mode:={mock,gazebo,real}` + `check_urdf` | all 3 "Successfully Parsed XML"; `lift_upper:=0.30` propagates to the URDF limit and the ros2_control `max` |
| CAD reproduction (`tools/verify_reframe.py`, CAD wrist pitch 0.0085) | max vertex deviation **0.0008 mm**; home lowest vertex z = 0.0000 m; total 32.391 kg |
| Wrist/forearm mesh sweep (`tools/wrist_mesh_sweep.py`) | constant 9-12 overlap voxels (shaft/coupling) from -1.6 to +1.6 rad: no interference |
| mock: `ros2 control list_controllers` | 4/4 active |
| mock: FollowJointTrajectory `[0.42, 0.4, -0.7, 0.3]` | SUCCEEDED |
| mock tf2 `base_footprint -> tcp` direction check | home approach axis (0.997, 0.074, **0.000**) = blades level. lift +0.1: dz +0.100. shoulder/elbow +0.3: dy +0.166/+0.108, dz 0, approach stays horizontal (yaw rotates). **wrist_pitch +0.5: approach (0.875, 0.065, -0.479), TCP dz -0.0697; -0.5: approach z +0.479, dz +0.0696**, so the rotation is about a horizontal axis and +q = nose down |
| mock `use_ekf:=true` | `enable_odom_tf` = False; `odom` frame absent; `/odom` published |
| MoveIt `/compute_ik` position-only (0.45, 0.20, 0.50) | error_code 1, q = (0.065, -0.689, 1.955, 0.022) |
| MoveIt `/move_action` plan + execute | SUCCESS, TCP (0.4501, 0.2001, 0.5006) |
| `/check_state_validity` | home, cad_pose, stow (4 candidates), pitch +/-1.57 valid; folded-into-tower invalid (expected) |
| Gazebo (gzserver only) stability | z -1.28 mm, roll -2.3e-5, pitch 1.5e-3 rad, steady over 6 s (x creep 0.1 mm/s); 4/4 controllers active |
| Gazebo arm worst case (lift 0.42, shoulder 1.57 sideways, pitch 0.8) | SUCCEEDED; roll unchanged; TCP (0.196, 0.510, 0.754) |
| Gazebo blade 0.15 | SUCCEEDED |
| Gazebo arc odometry (track 0.44) | yaw error +3.9 %, distance error -1.7 % vs ground truth |
| Gazebo camera (DISPLAY=:0) | `/camera/image_raw` 14.9 Hz, `/camera/depth/image_raw` 15.0 Hz, 848x480, frame `camera_color_optical_frame` |
| `real.launch.py --show-args` | parses; not run (no hardware plugin, `realsense2_camera` not installed) |
| Cleanup | every launched process killed by PID; `ros2 daemon stop` (domain 77 and 0); no ROS processes or daemons left |

### Revision 3 (2026-11-06): quick fixes
| change | reason |
|---|---|
| `rear_wheel_track` 0.44 -> **0.28**; rationale in 3.3 corrected (odometry yaw comes from the steering angles) | reviewer source read + Gazebo A/B (+1.2 % vs +3.9 %) |
| Blade, camera, tcp and tool0 frames levelled (2.23 deg exported-CS roll removed); wrist axis unchanged | reviewer: cutter/D405 level in the CAD |
| Pitch path-constraint recommendation for demos | position-only plans hit the +/-1.57 pitch limit |
| Note: four pesticide tanks (student) vs one tank in the CAD | CAD update needed |

Verified: `colcon build` OK, `check_urdf` (mock) OK, mock bringup with 4/4 controllers active; processes killed and `ros2 daemon stop` run.

### Revision 4 (2026-11-09): realistic mass properties, drivetrain and steering sizing
| change | files | reason |
|---|---|---|
| **Drivetrain decision reversed:** ONE rear motor + open mechanical differential (as in the CAD), replacing "two independent rear motors". The sim keeps two velocity-commanded rear wheels (a valid kinematic model of an open differential); the real plugin commands one motor at the mean speed; the effort mode must split torque equally | `controllers.yaml` comment, `MASS_AND_DRIVETRAIN.md` §7 | student decision |
| All link masses, COMs and inertias replaced by a calibrated bottom-up model: 82 CAD shells of the base mesh × materials (Al 6061 frame, mild-steel sheets, PLA 0.55 effective for the end-effector), catalog buy-in parts, 61 assembly parts missing from the export, parallel-axis composite inertias; arm links scaled to the spreadsheet masses | `tools/shells.py`, `tools/mass_model.py` → `tools/mass_model.json`, `tools/generate_body.py` (reads it), regenerated `greenhouse_robot_body.xacro` | student materials and data |
| Calibration: total 35.6 kg (sheet-metal factor k = 0.20); COM matched to the spreadsheet under "interpretation C" (origin at rear chassis end, axle height), residual ≤ 7.4 mm; Sheet-2 frame infeasible (needs ~30 kg ballast) | `mass_model.py` | spreadsheet calibration targets |
| 4 pesticide-tank liquid links (`tank_N_liquid_link`, fixed), xacro args `tank_fill_1..4` (0..1, 3 L each), `sim.launch.py tank_fill:=` | body xacro (generator), `greenhouse_robot.urdf.xacro`, `sim.launch.py` | student: four tanks (CAD has one, not exported) |
| Drive: 19.8 N·m axle design torque, i = 3 straight bevel final drive (m 2.5, 12/36), spider/side gears 10/16, bending S_F ≥ 3.5 (42CrMo4); 12 V DC planetary gearmotor ≥ 7 N·m @ 85 rpm; traction is the binding limit (empty, 5°, C_rr 0.15 needs μ ≥ 0.49) | `tools/drivetrain_sizing.py`, `MASS_AND_DRIVETRAIN.md` §5 | sizing request |
| Steering: δ_o = 16.1° at δ_i = 20°, R = 1.21 m; NEMA 17 + 2:1 belt on the self-locking M8 screw; aisle reversing clearance 95–145 mm/side; headland row change ≈ 7 forward/reverse segments at 1.2 m (feasible, tight) | same, §6 | student manoeuvre (no U-turn) |
| Verification: check_urdf ×3 modes + full tanks, inertia sanity, mock 4/4 controllers, MoveIt home/stow valid, gzserver stable empty and full | `tools/check_mass_urdf.py` | |

### Revision 5 (2026-11-09): physics (effort) simulation
- New `sim_mode:=gazebo_effort` (launch `sim.launch.py mode:=effort`, now the default). All actuated joints take an effort command, and every joint exports a position, velocity and effort state.
- Joint effort/velocity limits now come from `greenhouse_robot_bringup/config/motors.yaml` (via `tools/generate_body.py`). Joint damping was lowered to plausible values.
- New package `greenhouse_robot_controllers` with `DifferentialEffortController`: one speed PID with an equal torque split for the open differential, plus kingpin position PIDs. `ackermann_steering_controller` is chained into it.
- `config/controllers_effort.yaml` holds the gains.
- Gazebo additions: wheel-soil contact args `mu`/`kp`/`kd`, FT sensors on the 4 wheel joints plus lift and wrist, ground truth via p3d, implicit damping on the light blade and wrist joints, and the `flat_30m.world` world.
- `tools/plot_run.py` plots recorded runs. How to run: `SIMULATION.md`.

### Revision 6 (2026-11-09): mobile-base validation vs the math model
- Wheel collisions are spheres. The `fdir1` in the spinning wheel frame, which caused dips every half turn, is removed.
- Rolling resistance is a wheel-joint Coulomb friction torque C_rr·N_i·r (sim.launch.py `crr`, default 0.10).
- The speed reference is ramped at 0.4 m/s² (`max_wheel_accel`). The lift motor is back to NEMA 17 at 0.4 N·m.
- New: `tools/validate.py`, `VALIDATION.md`, `sim_results/validation/`.
- Live viewer: `base_demo.launch.py` (Gazebo window + `live_plot.py` + `base_scenario.py`).

### Revision 7 (2026-11-11): only parts that are in the CAD
The student's rule: the model must match the physical robot. Any joint or part we added that is not in the CAD is removed. Tuned parameters stay: masses, friction (μ), joint limits, gains and motor data.
- **Removed:**
  - `nozzle_link`: placeholder; there is no nozzle in the CAD.
  - `imu_link` and the Gazebo IMU sensor (`/imu/data`): placeholder; there is no IMU in the CAD.
  - A wrist roll joint, added and removed on 2026-11-10 (it never reached a revision here).
- **Kept, because they are not added parts:**
  - massless reference frames `base_footprint`, `tool0`, `tcp` and the D405 camera frames (the D405 is in the CAD mesh);
  - the 4 `tank_N_liquid_link` liquid masses (the student confirmed 4 tanks);
  - measurement-only Gazebo plugins (FT sensors, ground truth). They do not change the physics.
- **Steering:** the CAD's rack + linkage (`steering joint`, `SJ1`, `SJ M1/M2`, `SJ L/R`) is a closed chain that URDF cannot represent. It is still modelled as two kingpin joints, the same as before.

### Revision 8 (2026-11-11): single-motor drive, final drive 2:1
- The student fixed the drive as built: ONE motor → open differential, final drive 2:1. The SG775125000-60K (RAM Electronics) was selected (VALIDATION.md).
- `motors.yaml` `drive_options`:
  - `sg775`: the default;
  - `ideal`: a test source;
  - `twin_36gp555` and `32gp31zy_30rpm`: superseded, kept for reproducibility.
- The regenerated rear-wheel limits are effort 9.18 N·m per wheel (10.8 N·m stall × 2 × 0.85 / 2) and velocity 4.345 rad/s (83 rpm / 2).
- New xacro/launch args `mu_rear_left`, `mu_rear_right`: optional per-tyre friction for the unequal-grip test. They are parameters only; no part was added.
- No joints or links were changed. The masses are unchanged: the total is still calibrated to 35.6 kg.
- (same day, traction addendum) New xacro/launch arg `wheel_slip`: ODE force-dependent slip of the four tyres [(m/s)/N], default 0 (stick/slide, as before). It is a contact parameter only, used for the gradual-slip runs (VALIDATION.md T10).

### Revision 9 (2026-11-14): final arm motors (design/CAD unchanged)
- `motors.yaml` arm entries now hold the selected motors (`docs/Arm_Model_and_Motor_Sizing.pdf`, `tools/arm_model.py`):
  - lift, shoulder and elbow: 17HS8401S NEMA 17 (0.52 N·m holding), with the CAD's T8 × 8 mm screw and 3:1 belts;
  - wrist pitch: MG995 (1.18 N·m at 6 V);
  - shear: FT5835M (3.48 N·m at 7.4 V). It drives both blades, so `shared_by: 2` and η 0.9 give 1.57 N·m per blade.
- Regenerated joint limits:

  | Joint | Effort | Velocity |
  |---|---|---|
  | Lift | 261 N | 0.04 m/s |
  | Shoulder, elbow | 1.48 N·m | 10.5 rad/s |
  | Wrist pitch | 1.18 N·m | 6.55 rad/s |
  | Each blade | 1.57 N·m | 5.45 rad/s |

  Effort = full holding/stall torque through the transmission, as the physical cap; the sizing rules (50 %/80 %) are checked in the report.
- `blade_controller` `i_clamp`/`max_effort` = 1.566 N·m, and `leaf_cut_test.py` `max_effort` = 1.566.
- `LeafCutPlugin` cut force 20 → **33 N per jaw** (tomato pedicel, Agronomy 14:2274, 2024): `make_greenhouse.py` PARAMS; worlds regenerated with `--worlds-only`.
