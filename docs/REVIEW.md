# Independent review: architecture review (A) and ROS 2 workspace (B)

Reviewer date: 2026-11-06. Scope: `docs/system_architecture_review.md` (A) and `ros2_ws/` (B), checked against the three
PNG diagrams, `urdf/Assem6_urdf.urdf`, `meshes/` and `export.log`. I did not modify A's or B's files. B was built and run
from a **copy** in my scratchpad, so `ros2_ws/build|install|log` are untouched.

Evidence tags used below:
- **[RUN]**: verified by running something (commands and outputs in §4).
- **[READ]**: judged by reading the files, diagrams or installed headers only.

---

## 1. Verdicts

| product | verdict |
|---|---|
| **A: architecture review** | **Accept with revisions.** The diagram transcription is accurate. I found no invented labels and the E-stop and compute claims match the PNG. Most Humble package, message and action names exist [RUN]. The safety, BT and perception critique is sound. Four things need revising. (1) The tip-over finding (M-1) is rated CRITICAL, but the CAD masses don't support that; it is a "verify" item, not a blocker. (2) Its lift and height numbers contradict each other (1.35 m travel vs. "base_link + 0.30 + 1.40" vs. "about 1.7 m"). (3) The revised BT XML has three logic defects (§2, A-4…A-6) and needs BT.CPP v4 plus `behaviortree_ros2`; on this machine only BT.CPP **v3** is installed, and `behaviortree_ros2` has no Humble apt package. (4) A's proposed names, topics and frames don't match what B built (§5). |
| **B: ROS 2 workspace** | **Accept for simulation; not yet a faithful model of the robot.** Every reproduction claim I re-ran holds: the build, the three xacro modes, the mock controllers, the arm, blade and base, Gazebo stability, blade mimic in both mock and Gazebo, and position-only IK. My independent re-derivation confirms that the re-framing reproduces the CAD to ≤0.0009 mm, and that COM and inertia are preserved too. The open problems are modelling ones. The mesh evidence says the wrist (R3) is a **pitch** joint, not yaw (§6b). The lift is 3× shorter than the student's mission YAML (§6a). KDL position-only IK leaves the shear yaw arbitrary (median 35° off) [RUN]. The CAD contains a **rear mechanical differential**, which conflicts with "2× rear motors" and the two-traction-joint Ackermann setup. |

---

## 2. Findings

Severity: blocker / major / minor / nit. Line numbers refer to the file named.

| ID | Sev | Prod | Location | Issue | Evidence | Suggested fix |
|---|---|---|---|---|---|---|
| B-1 | **major** | B | `greenhouse_robot_body.xacro:377-383`, `URDF_ANALYSIS.md:118-121` | The wrist is modelled as yaw (`axis 0 0 1`). The meshes say the R3 motor shaft is **horizontal**, perpendicular to the forearm, i.e. a pitch joint. | [RUN] In the R3 joint frame, R2's NEMA11 shows concentric circles and the 4-hole NEMA11 bolt square (±11.5 mm = 23 mm pitch) in the **x-z** plane, centred on the joint origin. The motor body extends along +y, and R3 carries a ~25 mm-radius swept circle in x-z about the origin. R3's local y in base = (0.214, 0.976, 0.039), which is 86° from the forearm direction. R1 and R2, by contrast, show pulley and bearing circles in **x-y** (vertical axes, so SCARA there is confirmed). | Show the student the evidence (§6b). If R3 pitches, set `wrist_*_joint` to `axis 0 1 0` in `tools/generate_body.py`, rename it `wrist_pitch_joint`, and change the planned analytic IK to (x, y, z, pitch) with yaw = q1+q2. |
| B-2 | **major** | B/A | lift limit `body.xacro:355` vs flowchart config note | The CAD lift travel is 0.44 m, but the student's mission YAML (flowchart) says `z_start 0.05, z_step 0.15, z_max 1.40 m`. The CAD cannot reach that whether z means lift travel or height above ground. | [RUN] Tower (guide shaft) top is z = 0.7925 in base_link = **1.016 m** above ground. The carriage top is 0.351, so travel ≤ 0.442 m. TCP height above ground is 0.437 m at lift 0 and ~0.84 m at lift 0.40. | See ruling §6a. Keep 0.40 for simulation, make it a xacro arg (`lift_travel`), and have the student state the real tower height. Note that with z = height above ground, `z_start 0.05` is also unreachable (the shear can't go below 0.43 m). |
| B-3 | **major** | B | `kinematics.yaml:22-26` | KDL `position_only_ik` "works", but the 4th DOF (wrist) is redundant for a 3-D position goal, so the shear's approach yaw is arbitrary. That is unusable for cutting a petiole at a chosen angle. | [RUN] 25/25 random reachable targets were solved, with position error ≤ 0.009 mm. The approach-axis yaw differed from the generating configuration by a **median of 34.6° and a maximum of 92.5°**. Log line: "Using position only ik". | Fine for the demo. For cutting: install `ros-humble-pick-ik` (apt candidate 1.1.2 exists) with a non-zero `rotation_scale`, or write the planned analytic plugin. With a pitch wrist (B-1) the controllable set is (x, y, z, pitch), not yaw. |
| B-4 | **major** | B/A | `controllers.yaml:24-31`; A §2.4 B-3 | The CAD has a **rear mechanical differential** plus two transmission shafts, and no second drive motor. That suggests one drive motor. The architecture diagram says "2x BTS7960 rear motors", and B models two independent velocity-commanded rear wheels. | [READ] `export.log` components: `rear_differential-1`, `transimission_shaft-1/-2`, a single `motor_mount-1`. [RUN] The rear-wheel meshes span y = 0.030…0.246, which includes the half-shafts. | Ask the student. With one motor plus a differential, use `bicycle_steering_controller` (or tricycle with the two wheel commands averaged in the hardware interface), and drop A's "electronic differential" claim. |
| B-5 | minor | B | `controllers.yaml:29-31`, `URDF_ANALYSIS.md:187-189` | The reported quirk is real: Humble 2.53.1 steers with `rear_wheel_track` (0.44), not the kingpin track (0.28). | [RUN] At v = 0.3, ω = 0.3 (R = 1 m): steer L 0.4636 / R 0.3094 rad, rear wheels 2.272 / 3.553 rad/s. Ackermann with T = 0.44 gives exactly 0.4636 / 0.3094. With T = 0.28 it gives 0.4256 / 0.3294, so the inner wheel is +2.2° over and the outer −1.1° under. [READ] `front_wheel_track` is declared in the generated params, but the steering output doesn't depend on it. | Acceptable in simulation. Alternatives: (a) `rear_wheel_track: 0.28` gives exact steering angles but splits the rear-wheel speeds for the wrong track (~7 % at R = 1 m). Odometry should not change, because Humble odom uses the mean traction speed and the steer angle [READ, not verified in source]. (b) For the real robot (one steering servo plus a linkage), **`tricycle_steering_controller`** (installed) matches the hardware's single steering command. Keep two kingpins only in simulation. Also consider `reduce_wheel_speed_until_steering_reached: true`, which exists in 2.53. |
| A-1 | **major** | A | §0 item 5 (l.25), M-1 (l.304), BT-6 (l.274) | Tip-over is rated CRITICAL, but B's CAD masses give a large static margin. The height reasoning is also internally inconsistent: "travels about 1.35 m", "base_link + 0.30 + 1.40 m" (≈1.92 m above ground) and "about 1.7 m". | [RUN] See §6c. The worst case (lift 0.40, arm sideways) still has a 212 mm lateral margin and a 33° static tip angle. Gazebo with lateral gravity didn't tip until 34–38°. | Downgrade to IMPORTANT/"verify". Rerun with real masses (battery, tank liquid, mast), and use one consistent height definition. |
| A-2 | **major** | A | §3.4 (l.476-484), §3.3 topics, §3.2 | Names and topics don't match B's implementation (full list in §5). Examples: `arm_joint_1..3`, `cut_tcp`, `spray_nozzle`, `shear_controller`, `/imu_sensor_broadcaster/imu`, `enable_odom_tf: false`, lift 0..1.35. | [READ] vs [RUN] topic list | Adopt B's names in A (B is the implemented artefact), or record an explicit mapping table. |
| A-3 | **major** | A | §4.2 XML (l.639), node map (l.818, 822) | The XML is v4 (`BTCPP_format="4"`, `Script`, `_autoremap`) and the nodes are `behaviortree_ros2`. On this machine only `ros-humble-behaviortree-cpp-v3` 3.8.7 is installed. v4 is an apt candidate (4.10.0), but `behaviortree_ros2` has **no Humble apt package** (source build). Groot2Publisher needs v4. | [RUN] `dpkg -l`, `apt-cache policy` | State the install step (`ros-humble-behaviortree-cpp`) and the source build of BehaviorTree.ROS2. Don't mix the v3 and v4 libraries in one executable. |
| A-4 | **major** | A | §4.2 `RowLoopOrRowEnd` (l.669-684) | The fix for BT-1 still reports a failure as "row complete" when the failure happens at the last station. If `StowArm` (or anything after `Station`) fails while `station_index` is at the row end, the second `RowEndReached` returns SUCCESS and `HandBackToOperator summary="row_complete"` runs with the arm unstowed. | [READ] Fallback semantics | Latch a `row_end` flag only on the success path (e.g. `<Script code="row_end:=true"/>` right after the Inverter check fails) and test that flag instead of re-evaluating `RowEndReached`. |
| A-5 | **major** | A | l.677-679 | `RetryUntilSuccessful(2)` around `DriveSegment distance="{station_spacing}"` with a relative-distance action: a retry after a partial drive (ERR_BLOCKED at 0.3 m) drives a full segment again and overshoots the station. | [READ] `DriveSegment.action` has `distance_m` only (l.1075) | Make the goal absolute in the `row` frame (`target_x_row = (k+1)·spacing`), or retry with the remaining distance. |
| A-6 | minor | A | l.667, 804 | `needs_homing` is only written by SafeStop. On the first mission `HomeArmIfNeeded needs_homing="{needs_homing}"` reads a missing blackboard entry, which makes `getInput` fail, while the flowchart says "always home at mission start". Nothing resets it to false. | [READ] | Initialise it with `<Script code="needs_homing:=true"/>` in Brain, and have HomeArm write `false` on success. |
| A-7 | minor | A | l.272 (BT-4) vs revised l.730-733 | The revised tree keeps the BT-4 defect A itself criticised: if `InspectWindow` fails twice, Vantage fails, which aborts Repeat and drops every higher level on that side. | [READ] | Wrap the inspect in a Fallback that logs and continues to the next level. |
| A-8 | minor | A | §3.4 l.513 | "The moveit_config's virtual joint is fixed base_footprint → base_link" is wrong: that is already a URDF joint. A virtual joint connects a world/odom frame to the URDF root (`base_footprint`). B has no virtual joint, so the planning frame is `base_footprint`. With an octomap stored in `odom` that is an issue unless the octomap is cleared per station (A does clear it). | [READ] + B SRDF | Either a fixed virtual joint `odom → base_footprint` (updated per station) or keep planning in `base_footprint` and clear the octomap per station. |
| A-9 | minor | A | §2.5 S-2 (l.330), §1.1 l.74 | The CAD already contains `Pump-1`, **five** solenoid valves (`Janatics-Solenoid VALVE-1,2,3,4,7`) and **one** `Tank-1` with an enclosure. A recommends "4 tanks + flush tank" and lists "no pump" as a gap without noting the CAD has one. | [READ] `export.log` | Base S-2 on the CAD: one tank (premix?) plus 5 valves. Ask how four pesticides are stored. |
| A-10 | nit | A | P-3 (l.290) | It discusses buying a D435, but the CAD already has `realsense_d405-1`. | [READ] export.log | Say the D405 is already chosen. |
| A-11 | nit | A | §1.1 l.43 | "contact state … from the E-stop/contactor": in the PNG the dotted line starts at the **Hardwired E-stop** box, not the contactor. | [READ] PNG crop | Minor wording. |
| B-6 | minor | B | `controllers.yaml:82` | `allow_stalling: true` makes a stalled shear (stem not cut) return **SUCCEEDED**. The BT/MoveIt side must check `result.reached_goal` / `stalled`. | [READ] gripper_action_controller params; [RUN] the result fields exist | Keep it, but document that the cut check must read `stalled`, or set `false` and treat an abort as "not cut". |
| B-7 | minor | B/A | `controllers.yaml:44`, launch remaps | `enable_odom_tf: true` plus remap to `/tf` makes the controller the `odom → base_footprint` publisher. A's architecture gives that TF to the EKF. Running both gives two publishers of the same TF. | [RUN] TF advancing in mock | When the EKF is added, set `enable_odom_tf: false` (A's B-3). |
| B-8 | minor | B | `greenhouse_robot.gazebo.xacro:85-110` | The depth camera sensor sits on `camera_link`, but the images are stamped `camera_color_optical_frame`, which is offset +10 mm in y, so a 10 mm extrinsic error is built into the simulation. HFOV 87° at 640×480 (4:3) gives a 71° VFOV; the real D405 is 87×58° (16:9). | [READ] | Put the sensor on `camera_color_frame`; use 848×480 or 640×360. |
| B-9 | minor | B | URDF camera frames | B's frame names (`camera_link`, `camera_color_frame`, `camera_*_optical_frame`) equal realsense2_camera's defaults. On the real robot the driver will **also** publish them unless `publish_tf:=false`. | [READ] | Document `publish_tf:=false`, or prefix the URDF frames. |
| B-10 | minor | B | URDF masses | CAD masses are plausible-looking but incomplete: no battery component, tank modelled empty. Arm links of 0.23 and 0.28 kg are light if a NEMA17 (~0.3 kg each) rides on them; their location wasn't checked. | [READ] export component list | Weigh the parts, and fill in materials in SolidWorks. This matters for §6c only through the battery and liquid (both low, so stabilising). |
| B-11 | minor | B | `verify_reframe.py:12,58` | The verification uses B's own `urdf_tools.fk` for **both** sides, so it isn't independent, and it checks visuals only, not inertials or collisions. | [READ] | Done independently here (§4, step 4): it passes, including COM (≤0.001 mm) and world-frame inertia (rel. error ≤ 2.6e-7). |
| B-12 | nit | B | `body.xacro:406` | The `tool0` comment says "wrist **pitch** axis origin" while the joint is modelled as yaw. | [READ] | Fix the comment (or the joint, see B-1). |
| B-13 | nit | B | SRDF | The disables were hand-derived. Reasons seem right: `lift_link`/`arm_link2` fold is correctly in collision [RUN]. Auto-sampling is still advisable after the collision boxes are final, as B notes. | [RUN] home, stow, cad_pose valid | Run the MSA sampling later. |
| B-14 | nit | B | mock | The front wheels are state-only, so they never rotate in mock (cosmetic). The domain-77 `ros2-daemon` (PID 24554) left by B's tests is still running. | [RUN] | Ignore, or kill PID 24554. |
| B-15 | nit | B | `kinematics.yaml` pick_ik block | The parameter names match the pick_ik README (`mode`, `position_scale`, `rotation_scale`, `position_threshold`, `orientation_threshold`, `cost_threshold`, `minimal_displacement_weight`, `gd_step_size`). | [READ] only. pick_ik isn't installed, so this was not run. | Re-test after `apt install ros-humble-pick-ik`. |

Confirmed correct (no finding): A's transcription of all three diagrams [READ, spot-checked with crops at full resolution]. A's executive claims #1 (bucks bypass the E-stop) and #7 (MoveIt on the Pi, YOLO on the Jetson) match the PNG. Every Humble type and package A names exists, except BT v4/BT.ROS2 as noted in A-3 [RUN: `ros2 interface show` on 15 types, `ros2 pkg list`, apt policy]. All Ackermann and gripper parameter names B uses exist in the installed generated headers [RUN grep]. A's BT-1, BT-2, BT-3 and BT-8 semantics are correct.

---

## 3. What I re-derived independently (B's frames)

From the export alone, with my own STL reader and FK (`scratchpad/rv/geo.py`), no B code:
- Ground: lowest wheel vertex z = −0.22309 in base_link, so `base_footprint` at −0.2231 ✓.
- Wheel radius 0.103 ✓. Rear contact y ±0.2201 (track 0.440) ✓. Front contact x = 0.19 ✓, y +0.2187/−0.2203 ✓. Wheelbase 0.39 ✓.
- Joint axes after re-framing (world, q = 0): lift, shoulder, elbow, wrist, kingpins all +z. Rear wheels +y (positive = forward roll ✓). Blades ∓(0.011, −0.038, 0.999), tilted 2.2° with R3 ✓.
- Re-framed URDF at the CAD pose vs. the export: max vertex deviation **0.0009 mm**, COM deviation ≤ 0.001 mm, world inertia rel. error ≤ 2.6e-7, masses identical. Total **32.39 kg** ✓.
- Inertias: all positive-definite; B's eigenvalue table matches.
- Limits: all placeholders and labelled as such. Lift 0..0.40 is consistent with the CAD (travel ≤ 0.442).

---

## 4. Reproduction log (all in a clean env: `env -i HOME=$HOME PATH=/usr/bin:/bin bash -c 'source /opt/ros/humble/setup.bash; source <copy>/install/setup.bash; ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1'`)

The workspace was copied to `/tmp/claude-1000/-home-ahmednouh-Assem6-urdf/8227c2b3-948f-4137-bf67-853f6e1b8239/scratchpad/ws`. `AMENT_PREFIX_PATH` contained only that copy and `/opt/ros/humble` (verified).

| # | command | result |
|---|---|---|
| 1 | `colcon build --symlink-install` | 3 packages finished, no warnings ✓ |
| 2 | `xacro greenhouse_robot.urdf.xacro sim_mode:={mock,gazebo,real}` + `check_urdf` | all three "Successfully Parsed XML", root `base_footprint` ✓. `sim_mode:=bogus` → exit 2 (guard works) ✓ |
| 3 | `ros2 launch greenhouse_robot_moveit_config mock_moveit.launch.py` (headless, background) | "You can start planning now!"; `list_controllers`: all 4 **active** ✓. 11 command / 24 state interfaces ✓. Expected warnings only (no octomap sensor, knuckles without collision). |
| 4 | `ros2 action send_goal /arm_controller/follow_joint_trajectory … [0.1, 0.4, -0.7, 0.3]` | SUCCEEDED; `/joint_states` = commanded ✓ |
| 5 | `ros2 action send_goal /blade_controller/gripper_cmd '{command:{position:0.15,max_effort:1.0}}'` | SUCCEEDED, reached_goal true; `left_blade_joint` = 0.15 (mimic) ✓ |
| 6 | `ros2 topic pub /cmd_vel '{linear:{x:0.3},angular:{z:0.3}}'` | steer R 0.30941, L 0.46365; rear wheels L 2.2718, R 3.5534 rad/s; `/odom` twist (0.3, 0.3); odom→base_footprint TF advancing ✓ (quirk confirmed, B-5) |
| 7 | `/compute_ik` ×25 (script `rv/ik_test.py`, targets from my FK) | 25/25, pos err ≤ 0.009 mm; yaw median 34.6°, max 92.5° (B-3) |
| 8 | `/check_state_validity` | home, stow, cad_pose valid; lift 0.4 + elbow 2.5 fold INVALID (lift_link–arm_link2) ✓ |
| 9 | `source /usr/share/gazebo/setup.sh; ros2 launch greenhouse_robot_bringup sim.launch.py enable_camera:=false` | gzserver up; "left_blade_joint is mimicking right_blade_joint"; 4 controllers activated ✓ |
| 10 | `gz model -m greenhouse_robot -p` ×2 over 4 s | z −1.29 mm, roll −2.3e-5, pitch 1.5e-3 rad, steady ✓ |
| 11 | Arm to worst case [0.40, 1.57, 0, 0] in Gazebo | SUCCEEDED; roll unchanged (−2.3e-5) ✓ |
| 12 | Blade 0.15 in Gazebo (B listed this as untested) | SUCCEEDED; right 0.14999, left 0.15000 → **mimic works in Gazebo** ✓ |
| 13 | `gz physics -g 0,g·sinθ,−g·cosθ` (lateral slope toward the arm, θ = 5…38°) | 5°: roll −6e-5; 25°: −5e-4; 30°: −1.4e-3; 34°: −1.9e-3 with slight creep; **38°: roll −0.072 and z +16 mm (wheel lifting)**. Gravity restored afterwards. |
| 14 | Cleanup | killed every process I started by explicit PID (launch, RSP, ros2_control_node, move_group, gzserver, my domain-88 daemon). Final `pgrep -f 'gz|ros2|move_group|controller_manager|robot_state_pub'` shows only B's old domain-77 daemon (PID 24554) and VS Code. |

Not reproduced: `colcon test`, MoveIt plan+execute via `/move_action`, the Gazebo camera (needs a display), Gazebo driving accuracy, RViz/display.launch.

---

## 5. A ↔ B mismatch list

| item | A (proposal) | B (implemented) |
|---|---|---|
| lift joint / range | `lift_joint` 0..1.35 m | `lift_joint` 0..0.40 m |
| arm joints | `arm_joint_1/2/3` | `shoulder_joint`, `elbow_joint`, `wrist_yaw_joint` |
| arm links | `arm_link_1/2/3` (flange) | `lift_link`, `arm_link1`, `arm_link2`, `wrist_link` |
| blade joints | `blade_left_joint` master, `blade_right_joint` mimic ×−1 | `right_blade_joint` master, `left_blade_joint` mimic ×+1 (axis flipped) |
| blade links | `blade_left_link`/`blade_right_link` | `left_blade_link`/`right_blade_link` |
| TCP frame | `cut_tcp`, **+X = approach** | `tcp`, **+Z = approach** (rpy 0, π/2, 0) |
| flange | `arm_link_3` | `tool0` (at wrist axis), `wrist_link` |
| nozzle | `spray_nozzle` | `nozzle_link` (placeholder) |
| camera mount joint | `camera_mount_joint` (xacro arg from hand-eye) | `camera_joint` (fixed CAD value) |
| LiDAR | `laser_link`, `/scan` | absent |
| optical frame | `camera_color_optical_frame` | same ✓ |
| `base_footprint`, `odom`, `imu_link` | ✓ | ✓ |
| odom TF owner | EKF (`enable_odom_tf: false`) | ackermann controller (`enable_odom_tf: true` → `/tf`) |
| base command topic | `twist_mux` → `/ackermann_steering_controller/reference_unstamped` | remapped to `/cmd_vel` |
| odometry topic | `/ackermann_steering_controller/odometry` → EKF → `/odometry/filtered` | remapped to `/odom` |
| IMU | `imu_sensor_broadcaster` → `/imu_sensor_broadcaster/imu` | Gazebo plugin → `/imu/data` (no ros2_control IMU interface; none in mock) |
| gripper controller | `shear_controller` → `/shear_controller/gripper_cmd` | `blade_controller` → `/blade_controller/gripper_cmd` |
| other controllers | `imu_sensor_broadcaster`, `agri_io_controller` | absent (expected at this stage) |
| arm/JSB/ackermann controller names | `arm_controller`, `joint_state_broadcaster`, `ackermann_steering_controller` | same ✓ |
| camera topics | `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` | sim: `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info`, `/camera/points` |
| SRDF groups / tip | `arm` tip `cut_tcp`, group `shear` | `arm` tip `tcp`, group `end_effector`, EE `shear` |
| named states | `stow`, `safe_left`, `safe_right` | `home`, `cad_pose`, `stow`, `open`, `closed` (no `safe_left/right`) |
| virtual joint / planning frame | "fixed base_footprint→base_link", frame `base_link` | none; root `base_footprint` |
| IK | pick_ik first, then analytic | KDL position-only active, pick_ik commented |
| levels | `n_levels` = 10 (0.05/0.15/1.40) | at most 3 levels fit 0..0.40 |
| wrist semantics | "SCARA, yaw, confirm in CAD" | yaw, flagged as possibly pitch |
| simulator | Fortress + `ign_ros2_control` | Gazebo Classic + `gazebo_ros2_control` (gz_ros2_control not installed) |

---

## 6. Rulings on the open conflicts

### 6a. Lift reach: A (1.35–1.40 m) vs B (tower top 1.016 m, lift 0..0.40 m)
**B is right about the CAD, and A's number is not invented, but it describes the design intent, not the model.**
- [RUN] The base mesh's highest vertex (guide-shaft tops, x −0.028…0.047, y −0.07…0.06) is at z = 0.7925 in base_link, which is **1.016 m above ground**. The carriage spans z 0.177–0.351, so the mechanical travel is ≤ 0.442 m. B's 0.40 is a sound, slightly conservative choice.
- [READ] The 1.40 m comes from the student's own flowchart config note (`z_max 1.40 m`, `z_start 0.05`), so it is a stated design value. A's "travels about 1.35 m" is z_max − z_start, which assumes z is lift travel. A then mixed this with "base_link + 0.30 + 1.40" (≈1.92 m above ground) and "about 1.7 m", which are inconsistent.
- Neither interpretation of the YAML fits the CAD. As lift travel, 1.35 m is about 3× the CAD. As height above ground, z_max needs about 0.96 m of travel, and z_start 0.05 m is below the shear's lowest reach (0.437 m).
- **Ruling:** simulate with B's 0..0.40 (it must match the meshes), expose it as a parameter, and have the student confirm whether the tower in the CAD is a scaled prototype. A should remove its "1.7 m" and "+0.30+1.40" figures.

### 6b. Is R3 a pitch joint?
**Most likely yes. The mesh evidence is strong; it overrides the label "SCARA" for the last joint only.** [RUN]
- In the R3 joint frame, the NEMA11 on R2's tip shows its 23 mm bolt square and shaft circles in the x-z plane, centred exactly on the joint origin. The motor body runs along +y. R3 has a swept circle (r ≈ 25 mm) in x-z about the same origin. The student placed the joint origin on the shaft centre, so the motor drives directly about local y.
- Local y is horizontal (z component 0.039) and 86° from the forearm, so the axis is a **pitch** axis. R1 and R2 show concentric pulley and bearing circles in x-y, so they are vertical; SCARA holds for them.
- So the arm is lift + 2 vertical revolutes + wrist pitch. Its task space is (x, y, z, pitch), and the shear yaw is q1+q2, not free. A belt or bevel stage to a vertical output would change this, but none is visible at R3, and the GT2 pulleys sit at R1/R2.
- **Ruling:** show the student these plots before tuning IK. If confirmed, change one axis in `generate_body.py`. KDL position-only still solves position, and the analytic IK must change.

### 6c. Static stability (B's masses and geometry) [RUN]
Support polygon (contacts, wheels straight): x ∈ [−0.200, 0.190], y ∈ [−0.220, 0.220]. Total 32.39 kg; the arm plus tool is only ~1.15 kg.

| case | COM (x, y, z above ground) [m] | min lateral margin | static tip angle (lat / long) | COM shift at 5° slope | lateral accel to tip |
|---|---|---|---|---|---|
| lift 0, arm sideways (+y, 0.55 m reach) | (−0.024, 0.009, 0.310) | 212 mm | 34.3° / 29.6° | 27 mm | 6.7 m/s² |
| **lift 0.40 (CAD max), arm sideways** | (−0.024, 0.009, 0.325) | **212 mm** | **33.1° / 28.5°** | **28 mm** | **6.4 m/s²** |
| lift 1.35 (hypothetical, no extra mast mass) | (−0.024, 0.009, 0.359) | 212 mm | 30.5° / 26.2° | 31 mm | 5.8 m/s² |
| lift 0.40, sideways, +2 kg at TCP | (−0.011, 0.040, 0.355) | 180 mm | ~27° | 31 mm | ~5 m/s² |

- At 5° slope plus 0.2g lateral acceleration, the COM moves about 28 + 66 = 94 mm, against a 212 mm margin. Gazebo confirms this: the robot only started lifting a wheel between 34° and 38° of equivalent lateral tilt with the arm at the worst case. That is a little higher than the analytic 33° because the wheel-cylinder outer edge widens the polygon.
- A hand estimate for a real 1.4 m mast (+3 kg at 1.2 m) plus a 2 kg tool load still gives a tip angle of about 20°.
- **Ruling:** on these numbers, tip-over is **not CRITICAL**. The longitudinal margin (rear edge, 176 mm) is now the smaller one. Keep A's advice to check it with real masses (battery, liquid in the tank, the real mast), plus dynamic braking with the arm out. Those inputs are missing from the CAD.

---

## 7. Prioritized fix list

1. **Student decision on R3 (pitch vs yaw)**, using §6b's evidence, then change the axis in `generate_body.py` and the IK plan accordingly (B-1).
2. **Student decision on the tower height and the z definition** (lift travel vs height above ground). Parameterise `lift_travel` and align the YAML z_start/z_step/z_max (B-2, 6a).
3. **Drive train:** one motor plus a differential, or two motors? Pick the steering controller to match (B-4, B-5: tricycle or bicycle for real hardware, Ackermann acceptable in simulation).
4. **Unify names and topics between A and B** (§5). Adopt B's names in A's tables and BT node map. Plan `enable_odom_tf: false` once the EKF exists (B-7).
5. **Fix the revised BT** (A-4 row-end latch, A-5 absolute DriveSegment target, A-6 `needs_homing` init, A-7 inspect failure). Install BT.CPP v4 and build BehaviorTree.ROS2 from source (A-3).
6. **IK for cutting:** install pick_ik with an orientation weight, or write the analytic plugin. Position-only KDL is OK only for demos (B-3).
7. **Downgrade A's M-1** to "verify with real masses"; fix its height arithmetic (A-1).
8. Minor fixes: camera sensor frame and FOV (B-8), realsense `publish_tf:=false` (B-9), shear stall semantics (B-6), A's fluidics/D405 notes against the CAD (A-9, A-10), the tool0 comment (B-12).

---
---

# Revision 2 re-review (2026-11-06)

Inputs: A, revision 2 (`docs/system_architecture_review.md`, new §7), and B, revision 2 (`ros2_ws/`, changelog `URDF_ANALYSIS.md` §8), plus three student decisions: (1) R3 is a pitch joint; (2) two independent rear motors, keep `ackermann_steering_controller`; (3) the lift follows the CAD. I did not modify either product. B was copied to scratchpad workspaces (`ws2` = revision 2 as delivered, `ws3` = the same with `rear_wheel_track: 0.28` for an A/B test). Tags as before: **[RUN]** = executed, **[READ]** = judged by reading.

## R2.1 Verdicts

| product | verdict |
|---|---|
| **A** | **Accept with minor revisions.** All 11 A-findings are addressed and the three BT fixes trace correctly by hand. Remaining problems: a new resume bug in the drive goal (R2-3), a few stale or contradicting numbers versus B (lift 0.40 vs 0.42, wrist ±2.0 vs ±1.57, P-5 still describes the camera defect B has already fixed), and loose port and field naming. |
| **B** | **Accept for simulation.** Everything I re-ran passes (§R2.7): build, `check_urdf` ×3, the mock wrist-pitch direction check, MoveIt plan+execute, and Gazebo stability. Two technical claims in the changelog are **wrong** and should be corrected before they go into the thesis. (a) The "cutter rolled 2.23°" explanation: the 2.23° lives only in the export coordinate system, and B now propagates it into the camera and blade frames (R2-1). (b) The odometry rationale for keeping `rear_wheel_track: 0.44`: Humble odometry does not compute yaw from the rear speed difference, and my Gazebo A/B run favours 0.28 for yaw (R2-2). |

## R2.2 Status of the original findings

| ID | status | note |
|---|---|---|
| B-1 wrist yaw→pitch | **fixed** | `wrist_pitch_joint`, horizontal axis 85.7° from the forearm [RUN]. The supporting evidence and the 2.23° explanation are partly wrong (R2-1). |
| B-2 lift vs YAML | **fixed** | `lift_upper` xacro arg, default 0.42 [RUN: `lift_upper:=0.30` propagates]. A adopts z = lift travel. A still states 0.40 in §1.5 (R2-5). |
| B-3 IK yaw/pitch arbitrary | **open (accepted limitation)** | KDL position-only kept and documented. [RUN] The MoveIt position-only plan to (0.45, 0.20, 0.70) ended with the wrist pitch at **1.569 rad**, i.e. pinned at its limit, nose down. The free DOF is still arbitrary. A's partial rejection is valid (§R2.4). |
| B-4 rear differential | **rejected, valid reason** | Student decision 2. The CAD must be updated, and both documents say so. |
| B-5 steering quirk / track | **rejected, reason invalid** | Keeping the Ackermann controller is the student's call (valid). The stated reason for keeping 0.44 is wrong (R2-2). |
| B-6 stall semantics | **fixed** | Documented; A's `CloseShear` fails on `stalled` or `!reached_goal`. |
| B-7 double odom TF | **fixed** [READ] | `use_ekf` overlay `enable_odom_tf: false` in mock, sim and real. I didn't run `use_ekf:=true`. |
| B-8 sim camera | **fixed** [READ] | The sensor is on `camera_color_frame` and the frames are coincident. 848×480 at 87° HFOV gives a 56.5° VFOV (D405: 58°). A's P-5 still describes the old defect (R2-5). |
| B-9 realsense `publish_tf` | **fixed** [READ] | `real.launch.py:60` `publish_tf: false`. |
| B-10 masses | **open** | Placeholders, as documented; acceptable. |
| B-11 verify not independent | **fixed by this review** | [RUN] At the revision-2 CAD pose (wrist pitch 0.0085), my own FK/STL code gives ≤ 0.005 mm vertex and ≤ 0.004 mm COM deviation on the wrist and blades. |
| B-12 tool0 comment | **fixed** | |
| B-13 SRDF | **fixed/improved** | Blade vs `arm_link2` collisions re-enabled for the pitching wrist. |
| B-14 leftover daemon | **fixed** | No domain-77 daemon at the start of this run. |
| B-15 pick_ik block | **unverified** | Still not installed. The block's comment is now accurate (§R2.4). |
| A-1 tip-over | **fixed** | Downgraded; uses the measured numbers. |
| A-2 names | **mostly fixed** | Residual mismatches in §R2.5. |
| A-3 BT v4 / BT.ROS2 | **fixed** | Install notes added. |
| A-4 last-station failure | **fixed** [READ, traced] | §R2.6 |
| A-5 drive retry overshoot | **fixed, new bug on resume** | §R2.6, R2-3 |
| A-6 `needs_homing` | **fixed** [READ, traced] | Requires `HomeArmIfNeeded` to declare `needs_homing` as an InOut port (R2-6). |
| A-7 inspect failure aborts side | **fixed** | A `Fallback{Vantage, EnsureArmSafe+LogWindowFailed}` per level. |
| A-8 virtual joint | **fixed** | No virtual joint; planning frame `base_footprint`. |
| A-9 fluidics vs CAD | **fixed** | §R2.5 (CAD check). |
| A-10 D405 | **fixed** | |
| A-11 contact-state origin | **fixed** | A l.55 |

## R2.3 Wrist-pitch axis fit and the 2.23° roll [RUN]

Method: my own STL reader and FK (no B code). R2's mesh is expressed in the export R3 joint frame, and planar loops near the joint are fitted.

| feature (R2 mesh) | points | axis in base_link | elevation | angle to forearm (horizontal) |
|---|---|---|---|---|
| B's fit: small face/ring at y = −0.028 (`fit_wrist_axis.py` l.39-40) | 46 / 94 | (0.214, 0.977, 0.000) | 0.00° | 85.7° |
| **NEMA11 body**: 13 cross-section loops of the 28.2 mm square body, y = +0.0105…+0.0235 | ~600 each | ≈ (0.215, 0.976, 0.04) | **+2.2…+2.7°** | 85.8° |
| motor shaft, PCA of points within 2.6 mm of the axis | 626 | (0.216, 0.974, 0.063) | +3.6° (noisy) | 85.9° |
| 4 bolt holes, PCA | 113–5890 | azimuth 84.6–87.2° | −0.1…+1.8° | |
| export R3 coordinate system y-axis | — | (0.214, 0.976, 0.039) | +2.23° | 85.8° |

Cutter (R3 mesh), area-weighted normal of its near-horizontal faces (369 cm², 32 % of the surface): (0.008, −0.002, 1.000). That is **roll +0.04°** about the forearm and pitch +0.49° (≈ the 0.0085 CAD pitch).

Ruling:
- **The azimuth is confirmed**: 85.7–85.9° from the forearm, so it is a pitch axis.
- **The horizontal choice is right, but not for the reason B gives.** In the CAD, the NEMA11 body (the actual shaft axis) is tilted about 2.3° against a level bracket face. That is a mate error in the CAD. The cutter itself is **level**. B's claim (URDF_ANALYSIS §2.4) that "the shaft is level and the cutter itself is mounted rolled 2.23° … a residual at q = 0" is the wrong way round: the cutter is level, and the 2.23° roll exists only in the student's R3 coordinate system (and in the misaligned motor body).
- **Consequence (R2-1):** B gives `camera_joint` and both blade joints `rpy 0.038911` [RUN: at home, the `camera_link` z-axis is (0.003, −0.039, 0.999) and the blade axes are tilted the same way]. So the simulated camera image is rolled 2.2° and the shear plane tilted 2.2° relative to the CAD geometry. The visuals are correct, because they are verified against the export.

## R2.4 Rulings on the two partial rejections

**(a) A on pick_ik (B-3): the reasoning is sound, with one imprecision. Ruling: A is right.**
With a pitch wrist, the reachable orientations at a given TCP position are restricted: roll = 0, yaw = q1 + q2 + 0.0743 (one of two elbow branches), and pitch is free. pick_ik's rotation cost is a single angular distance, so it cannot express "constrain pitch, ignore yaw". To get a pitch-correct solution you must give it a yaw that is consistent with the position, and computing that yaw is already the analytic IK. That makes the analytic solver the real fix, as A says.
The imprecision: with `orientation_threshold` set, pick_ik doesn't silently "trade position accuracy". It fails the frame test and returns no solution (unless approximate solutions are requested). The conclusion stands either way. A MoveIt `OrientationConstraint` on the tool axis (tight about the pitch axis, ±π about z) together with KDL is a usable interim alternative.
My original suggestion ("pick_ik with a non-zero `rotation_scale`") was too naive for this arm.

**(b) B on `rear_wheel_track: 0.44` (B-5): the decision is acceptable for simulation, but the justification is wrong. Ruling: correct the rationale. On the evidence, 0.28 is the better default for odometry.**

Source (ros2_controllers, `humble` branch, `ackermann_steering_controller.cpp` `configure_odometry` and `steering_odometry.cpp`) [READ, fetched from GitHub; the installed 2.53.1 matches its behaviour]. With `front_steering: true`, `set_wheel_params(rear_wheels_radius, wheelbase, rear_wheel_track)`, and the single `wheel_track_` is used in four places:

| use | code | physically correct track |
|---|---|---|
| steering commands | `get_commands` ACKERMANN: `wheel_track_ * sin(phi)` in the inner/outer angle | kingpin 0.28 |
| traction split | `Wr = Ws*(R + wheel_track_/2)/R` | rear 0.44 |
| odometry: steer → centre angle | `update_from_velocity(4 args)`: `atan(L·tan δ / (L ∓ wheel_track_/2·tan δ))`, averaged L/R | kingpin 0.28 |
| odometry: linear speed | `get_linear_velocity_double_traction_axle`: `vel·R/(R ± wheel_track_/2)` | rear 0.44 |

**Yaw rate is `tan(phi_centre)·v/L`. It is never Δv/track.** So B's "0.28 would inflate odometry yaw by 0.44/0.28 = +57 %" is incorrect. B's mock "evidence" ((3.553 − 2.272)·0.103/0.44 = 0.300) only reproduces the controller's own speed split.

**Gazebo A/B test** [RUN] (v = 0.3, ω = 0.3, 8 s, ground truth from `gz model -p`):

| `rear_wheel_track` | yaw error | chord error |
|---|---|---|
| 0.44 (B) | **+3.9 %** (matches B's own number) | −1.8 % |
| 0.28 | **+1.2 %** | −2.4 % |

B's "0.28 did not move the robot" was a test artefact; with a plain config change it drives normally.

**Recommendation.** The single parameter cannot be right for both front and rear. On straight rows both values are fine. Use 0.28 if odometry yaw matters (it also makes the commanded kingpin angles geometrically exact), or keep 0.44 with an honest note. Either way, delete the "+57 %" argument. On hardware, the reported steer angles come from the mechanical linkage (kingpin geometry), which again argues for 0.28 in the odometry inversion. The EKF with the IMU will dominate yaw anyway.

## R2.5 A ↔ B consistency (remaining mismatches)

Joint, link, frame, controller and topic names now match: `lift/shoulder/elbow/wrist_pitch_joint`, `arm_link1/2`, `wrist_link`, `tcp` (+Z approach), `tool0`, `nozzle_link`, `camera_link`/`camera_color_optical_frame`, `base_footprint`, `odom`, `imu_link`, `arm_controller`, `blade_controller`, `ackermann_steering_controller`, `/cmd_vel`, `/odom`, `/imu/data`, `/camera/*` (sim), `/arm_controller/follow_joint_trajectory`, `/blade_controller/gripper_cmd`. These remain:

| # | item | A | B | fix |
|---|---|---|---|---|
| 1 | lift range | §1.5 table: `0..0.40 m … final value pending`; M-2 "for a 0.40 m limit" | `lift_upper` default **0.42** | A: say 0.42 (n_levels is still 4: 0/0.13/0.26/0.39) |
| 2 | TCP band | M-2: "cuttable band 0.34–0.94 m" (lift 0.40, pitch ±45°) | §3.2: "TCP 0.858 m at lift 0.42" (wrist level) | Both are right under their own assumptions. [RUN] Pitch ±45° with lift 0.42 gives **0.335–0.961 m**; the full ±1.57 pitch gives **0.293–1.003 m** (TCP 1.0028 m at lift 0.42, pitch −1.57). Both documents should quote the same definition. |
| 3 | wrist limits | §1.5: `±2.0 (placeholder)` | ±1.57 | A: ±1.57 |
| 4 | sim camera | P-5: "sensor on camera_link, +10 mm, 4:3 FOV, built-in extrinsic error" | fixed (coincident frames, 848×480) | A: delete the caveat. Add the 2.23° roll instead (R2-1). |
| 5 | named states | `safe_left`, `safe_right` (marked "to add to SRDF") | not in SRDF (home, cad_pose, stow, open, closed) | B: add them, or A: map them to MODE_JOINT |
| 6 | `laser_link`, `/scan`, `imu_sensor_broadcaster` | proposed (marked) | absent | OK as marked |
| 7 | BT port vs action field | `DriveSegment target_x_row / max_speed` | action `target_x_row_m / max_speed_mps` | Align names (nit) |
| 8 | | `SprayDose dose_ml` | result `dose_ml_est` | nit |
| 9 | | `MoveToStandoff/ApproachCut pitch, branch` | MoveArm `pitch_rad`, `elbow_branch`; results `pitch_rad_used`, `elbow_branch_used` | Declare `pitch`/`branch` as **outputs** of MoveToStandoff (they are otherwise read before any write, R2-6) |
| 10 | | `InspectWindow side="LEFT"` (string) | action `uint8 side` | conversion in the node (nit) |
| 11 | odometry track | "quirk documented, harmless" | 0.44 with a wrong rationale | see R2.4(b) |

**CAD claims (item 5) [READ: `export.log` component list, the meshes, the PNGs]:**
- **D405: confirmed.** The component `realsense_d405-1` is in `export.log`. The R3 mesh contains a ~42 mm square body with two lens circles (B §2.4; my R3 front view shows the rounded square). Link membership comes from the mesh geometry: `export.log` and the URDF don't list components per link, and there is no CSV in the export.
- **Spray system: the component counts are confirmed; the interpretation is not.** `Tank-1` (+ `tank_enclousere-1`, `tank_mount-1`), `Pump-1`, **five** `Janatics-Solenoid VALVE-1,2,3,4,7` (the numbering gap suggests deleted instances), plus piping (`custimized_pipe-1..5`, `pipeupdated-2,3,7,8,9`, `twisted_pipe-1`, `hoses_to_valves-1`, `valve_to_pumb-1`). **No nozzle part exists.** "4 products + 1 flush" is A's inference ("map naturally"). The CAD cannot show what each valve switches, the plumbing topology, or the number of products. The architecture PNG only says "Spray valve(s) + nozzle" (on the arm) and shows no tank or pump. A labels this correctly as a decision for the student.

## R2.6 Revised BT XML (A §4.2) [READ + parsed]

- **Well-formed** [RUN]: Python `ElementTree` parses it; root `BTCPP_format="4"`, `main_tree_to_execute="Brain"`. All 8 SubTree IDs resolve, and every leaf node appears in the §4.3 map. It could not be loaded in BT.CPP v4: only v3 is installed.
- **Last-station failure (A-4)**, traced. `Station` OK → `Inverter(RowEndReached)` fails at the last station → `Script row_end:=true; AlwaysFailure` → the loop ends → `ScriptCondition row_end == true` → SUCCESS. If `Station` (including `StowArm`) fails at the last station, the loop fails **before** the flag is set → the condition is false → Mission fails → `SoftAbortIfSafe` → `AbortRow`. ✓ `row_end := false` is re-armed per mission. ✓
- **Drive retry (A-5)**: the absolute `target_x_row = (k+1)·spacing`, so a retry drives only the remainder ✓. **New bug R2-3:** on a resume, `WaitForOperatorAck` sets `station_index = k`, and `LatchRowFrame` then latches the `row` origin at the current pose (station k), per B-2 (2) and the Mermaid note "latched at operator ack". The first goal `(k+1)·spacing` is then measured from station k, so the robot overshoots by k·spacing. Fix: on resume, keep the original row frame (persist it), or compute `next_x := (station_index + 1 − resume_station)·spacing`.
- **`needs_homing` (A-6)**: initialised once in Brain (outside `KeepRunningUntilFailure`). SafeStop sets it to true first; HomeArm writes false. ✓ This requires `HomeArmIfNeeded` to declare `needs_homing` as an InOut (`BidirectionalPort`). The §4.3 map lists it as a plain `RosActionNode`. With `_autoremap` the write reaches Brain's entry because the key already exists there ✓.
- **Other v4 points** [READ]:
  - `Script` with `;` and `+=`, `ScriptCondition`, `AlwaysFailure`, literal SubTree ports with `_autoremap`, and `Timeout msec="{…}"` are valid v4.
  - `ReactiveSequence` children: one condition plus one async child ✓.
  - `station_index` is reset only by Brain's one-time Script, so `WaitForOperatorAck` must **always** write `resume_station` (0 for a new row). Otherwise the second row starts at the previous row's last index (R2-6).
  - `cut_pitch`/`elbow_branch` are never written before `MoveToStandoff` reads them unless they are outputs (mismatch 9).

## R2.7 Reproduction log (clean env: `env -i HOME=$HOME PATH=/usr/bin:/bin`, `/opt/ros/humble` + the scratch copy only; `ROS_DOMAIN_ID=89`, `ROS_LOCALHOST_ONLY=1`)

| # | command | result |
|---|---|---|
| 1 | `colcon build --symlink-install` (ws2) | 3 packages finished ✓. `AMENT_PREFIX_PATH` = ws2 ×3 + `/opt/ros/humble` |
| 2 | `xacro … sim_mode:={mock,gazebo,real}` + `check_urdf`; `lift_upper:=0.30` | 3× "Successfully Parsed XML"; 0.3 appears in the limit and in the ros2_control `max` ✓ |
| 3 | independent re-framing check at the CAD pose (wrist pitch 0.0085) | ≤ 0.005 mm vertices, ≤ 0.004 mm COM; wrist axis in base (0.2140, 0.9768, 0.0000) ✓ |
| 4 | `mock_moveit.launch.py` | 4 controllers activated; "start planning now" ✓ |
| 5 | FJT + tf2 `base_footprint→tcp` (`rv/mock2_test.py`) | home approach (0.997, 0.074, 0.000). Pitch +0.5: dTCP (−0.017, −0.001, **−0.070**), approach elevation −28.6°, heading change 0.00°. Pitch −0.5: dz **+0.070**, +28.6°. So the axis is horizontal and +q = nose down ✓ (matches B). Lift 0.42: TCP z 0.858 ✓. Lift 0.42 + pitch −1.57: TCP z 1.003. |
| 6 | MoveIt `/move_action`, position-only goal (0.45, 0.20, 0.70) in `base_footprint`, plan+execute | error_code 1 (SUCCESS); final TCP (0.4512, 0.1992, 0.7001), 1.4 mm off (2 mm goal sphere). Joints (0.408, 0.039, 1.284, **1.569**): the pitch ended at its limit (B-3 still open). |
| 7 | `sim.launch.py enable_camera:=false` (ws2), `gz model -p` over 4 s | z −1.28 mm, roll −2.3e-5, pitch 1.5e-3, x creep 0.13 mm/s ✓ (matches B) |
| 8 | Gazebo arc, track 0.44 (ws2) | ground truth chord 1.880 m / Δyaw 2.253 rad; odom 1.847 / 2.342 → **yaw +3.9 %, chord −1.8 %** (reproduces B) |
| 9 | Gazebo arc, track 0.28 (ws3; `ros2 param get` = 0.28) | ground truth 1.876 / 2.278; odom 1.831 / 2.306 → **yaw +1.2 %, chord −2.4 %**; drives normally |
| 10 | cleanup | Every launch, `gzserver`, RSP, `ros2_control_node`, `move_group` and the domain-89 daemon killed by explicit PID; `ros2 daemon stop` on domain 89. Final `ps` shows no `gzserver`, `ros2 launch`, RSP, `move_group`, `ros2_control_node` or `ros2-daemon`. |

Not reproduced: `use_ekf:=true`, the Gazebo camera (needs `DISPLAY`), `real.launch.py`, `wrist_mesh_sweep.py`, and `/check_state_validity` at pitch ±1.57.

## R2.8 New findings, ranked

| ID | Sev | Prod | Location | Issue | Fix |
|---|---|---|---|---|---|
| R2-2 | **major** | B (A echoes it) | `URDF_ANALYSIS.md` §3.3 "Track parameter trade-off"; `controllers.yaml:31-34` | The odometry rationale is false. Humble's yaw is `tan(φ_c)·v/L`, with φ_c from the steer angles inverted using `wheel_track_`; it is not Δv/track. The "+57 %" figure is wrong, and the Gazebo A/B shows 0.28 gives less yaw error (+1.2 % vs +3.9 %). | Rewrite the paragraph with the four-use table (§R2.4b). Choose 0.28 or 0.44 on the measured trade-off. |
| R2-1 | **minor** | B | `body.xacro` `camera_joint` and blade joints `rpy 0.038911`; §2.4 "cutter rolled 2.23°" | The cutter and D405 are level in the CAD (roll +0.04°). The 2.23° is the export coordinate system plus a misaligned NEMA11 body. B propagates it into the camera optical frames and blade axes, so the simulated image is rolled 2.2°. | Set the camera and blade joint roll to 0 in `generate_body.py`; correct the text. Tell the student to fix the NEMA11 mate in the CAD. |
| R2-3 | **minor** (major if resume is used) | A | §4.2 Mission: `LatchRowFrame` + `next_x` | Resume overshoot by k·spacing (§R2.6). | Persist the row frame, or offset by `resume_station`. |
| R2-4 | minor | B | `kinematics.yaml` / MoveIt | Position-only plans drive the wrist pitch to its limit (1.569) [RUN]. The shear would cut nose-down. | For demos, add an `OrientationConstraint` (pitch tolerance small, yaw ±π) or a joint constraint on `wrist_pitch_joint`, until the analytic IK exists. |
| R2-5 | minor | A | §1.5, M-2, P-5 | Stale numbers: lift 0.40 / pending, wrist ±2.0, the camera defect already fixed in B. | Update to B revision 2. |
| R2-6 | minor | A | §4.2/4.3 | Port contracts: `needs_homing` must be InOut; `cut_pitch`/`elbow_branch` must be outputs of `MoveToStandoff`; `WaitForOperatorAck` must always write `station_index`; port names differ from action fields (mismatches 7–10). | Add a port-declaration table per custom node. |
| R2-7 | nit | B | `lift_upper` 0.42 | The bound comes from carriage top vs. guide-shaft top. The real travel also depends on lead-screw length and bushing engagement, which aren't modelled. | Confirm on the hardware. |
| R2-8 | nit | B | `fit_wrist_axis.py` | The cited fit rests on a 46/94-point feature; the 600-point motor-body loops disagree by 2.3°. | Report both, as in §R2.3. |

## R2.9 Prioritized fix list (revision 3)

1. B: correct the track rationale; decide 0.28 vs 0.44 on the measured A/B (R2-2).
2. B: drop the 2.23° roll from the camera and blade frames; fix the §2.4 text; student fixes the NEMA11 mate (R2-1).
3. A: fix the resume/row-frame logic and the port contracts (R2-3, R2-6).
4. A: sync the stale numbers with B revision 2 and quote one TCP-band definition (R2-5, §R2.5 #1-4).
5. B: add `safe_left`/`safe_right` to the SRDF and a pitch constraint for demo planning (§R2.5 #5, R2-4).
6. Later: the analytic (x, y, z, pitch) IK plugin; BT.CPP v4 + BehaviorTree.ROS2 build to load-test the XML.
