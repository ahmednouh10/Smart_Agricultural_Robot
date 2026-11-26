# R&D report C: autonomy, perception, embedded deployment and sim-to-real tooling

**Author:** researcher C (R&D team: A = arm control/planning/optimisation, B = base/navigation/state estimation).
**Date:** 2026-11-26. **Scope:** software only. The hardware design is frozen; hardware items are listed separately in §5.
**Method:** I read the repo (paths below) and searched the web (sources at the end of each item and in §8). I did not run any simulation, build or inference.

Evidence tags:

- **[V]** verified in this session, from a file, a read-only command or a fetched page.
- **[I]** my inference or engineering judgement.

Project rules respected:

- The base stays parked per area.
- MuJoCo is the only simulator.
- System Python 3.10 is not touched.
- Gains are not changed without the student's approval.

---

## (a) Diagnosis: where the system stands for a real deployment

### a.1 What is solid

- **[V] The motion and cut layer is validated in MuJoCo.** Run `aisle3` cut 12/12 leaves across 3 areas, with 0 collateral cuts and C1 to C5 all PASS. The cut cycle is 9.05 to 10.04 s per leaf, at RTF 1.0.
  - Evidence: `ros2_ws/sim_results/mujoco_integrated/SUMMARY.md`.
  - The pass rules were fixed before the run, which is good practice: `RULES.md`.
- **[V] The mission is checked by an automatic edge-table oracle.** `ALLOWED` in `ros2_ws/tools/mujoco_mission/mission.py` lists the allowed state transitions, and `analyze.py` checks them (C1). Any future executive can reuse this oracle.
- **[V] The leaf-cut plugin is pure MuJoCo with no ROS.** It runs in Track A and Track B and has positive and negative controls (`tools/tomato_aisle/cut_test.py`, N0/N1/N2/P).
- **[V] The aisle manifest already holds the full ground truth that a 2-keypoint perception model needs.** Each target has `petiole_base_world`, `petiole_dir_world`, `cut_point_world`, `approach_dir_world` and `jaw_plane_normal_world`.
  - Evidence: `src/greenhouse_robot_mujoco/config/tomato_aisle_manifest.json`, keys printed in this session.
- **[V] The analytic (x, y, z, pitch) IK exists in two forms:** Python (`tools/arm_ik.py`, about 36 µs per solve) and a C++ MoveIt plugin (`src/greenhouse_arm_ik_plugin`). Look-then-move correction is therefore computationally free.
- **[V] The deployment versions are available as Humble apt packages.** `apt-cache policy` on this machine shows:
  - `ros-humble-behaviortree-cpp` 4.11.1
  - `ros-humble-rosbag2-storage-mcap` 0.15.17
  - `ros-humble-rmw-cyclonedds-cpp` 1.3.6
  - `ros-humble-rmw-zenoh-cpp` 0.1.11
  - `ros-humble-realsense2-camera` 4.59.2 (already installed)

  BT.CPP **v3 3.8.7** is the only BT library installed.

### a.2 Gaps that block or endanger the real robot (my areas)

| # | Gap | Evidence | Severity for deployment |
|---|---|---|---|
| G1 | **Perception is not in any loop.** `InspectWindow` and `RefineTargetAtStandoff` are ground-truth stand-ins. | [V] `SUMMARY.md` timeline: `"source": "ground truth (manifest), stand-in for D405 re-detection"`; `RULES.md` §1. | CRITICAL |
| G2 | **The MuJoCo robot has no wrist camera.** The camera frames are converted to `<site>`s, and the only `<camera>`s are 16 world cameras for offline video. These are disabled in the mission launch (`auto_register_cameras false`). | [V] `grep '<camera'` on `~/.ros/greenhouse_mujoco_mission/robot_mission.xml`: 16 world cameras, and `camera_color_optical_frame` is a site; `mission_sim.launch.py` passes `cameras=arg("world") != "tomato_aisle"`. | CRITICAL (no sim test of perception is possible today) |
| G3 | **The keypoint is defined at the wrong place for the cut, and the thesis is inconsistent about it.** The annotation puts the single keypoint "at the leaf's stem attachment to the branch". The validation text calls it "pose estimation (lesion localization)" and the "center keypoint of small lesions". The sim cuts **60 mm out along the petiole** (`cut_distance: 0.060`). A single node keypoint gives no petiole direction, so the cut point cannot be placed 60 mm out. Aiming the shear at the node itself risks cutting the **main stem**. | [V] `docs/overleaf/main.tex` l.1877 (annotation), l.2064 and l.2165 (lesion wording); `config/tomato_aisle.yaml` `cut_distance: 0.060`. | CRITICAL |
| G4 | **The reported YOLO metrics are probably optimistic.** "Augmentation was applied prior to partitioning", so augmented copies of one raw image can land in train and in val/test. Model selection and the confidence cutoff used the validation set, and no held-out test result is reported. The images are Kaggle plus greenhouse photos, not D405 close-range frames from the wrist. The keypoint metric is OKS-based P/R/F1 (0.74 F1), with no error in pixels or mm. | [V] `main.tex` l.1790, l.2068–2086, l.2188–2204. | IMPORTANT (decides whether the cut works) |
| G5 | **Latency figures are from a desktop/laptop GPU, not the Jetson.** The thesis gives 45 ms (workstation) and 51.7 ms (RTX 3050 Ti laptop). Ultralytics lists YOLO26l (detect) on Orin Nano Super at 17.4 ms FP16 and 11.8 ms INT8 (inference only). | [V] `main.tex` l.2086, l.2204; Ultralytics Jetson guide. | NICE-TO-HAVE (latency is not the bottleneck, see R1) |
| G6 | **The executive is a sequential Python script, not the BT.** BT.CPP v4 is not installed, and the thesis describes a BT that has not run. | [V] `mission.py` docstring; `dpkg -l`; `main.tex` l.288–311. | IMPORTANT |
| G7 | **The sim validates the controllers that will *not* run on the robot.** The sim arm uses effort-JTC PIDs with approved gains (`controllers_effort.yaml`). The real arm is open-loop steppers on position interfaces (`controllers.yaml`, `open_loop_control: false`), where state = command. No sim mode exercises the real position/step pipeline or step loss. | [V] `RULES.md` setup; `src/greenhouse_robot_bringup/config/controllers.yaml`; memory note on step loss. | IMPORTANT (shared with A) |
| G8 | **There is no hardware interface, and the micro-ROS double hop is still in the thesis.** `real.launch.py` is a template, and `greenhouse_robot_hardware/GreenhouseRobotSystem` does not exist. The thesis (§1.x l.233) still says "micro-ROS client". | [V] `real.launch.py` docstring; `main.tex` l.233. | IMPORTANT |
| G9 | **There are no automated tests or CI.** No `test/` directory exists in any package, and only `greenhouse_robot_description` mentions `BUILD_TESTING`. There is no `.github/` and no git remote. The checks are standalone scripts. | [V] `find src -name test`; `git remote -v` is empty. | IMPORTANT |
| G10 | **Analysis is sim-specific.** `analyze.py` reads custom `*_mission.json`, `*_ros.npz` and the plugin's `.bin` ground-truth recording, and no rosbag is recorded. The same script cannot score a real run. | [V] `analyze.py` header. | IMPORTANT |
| G11 | **Repeatability is one deterministic run.** The world seed is fixed at 11, and there is no randomisation of stop error, petiole pose, perception error, calibration error or step loss. | [V] `tomato_aisle.yaml` `seed: 11`; `SUMMARY.md` (one run). | IMPORTANT |
| G12 | **The architecture review is stale in places.** It still assumes two rear motors (B-3), a "lift lead screw servo driver", a steering servo, and Gazebo (C-4, H-5). The thesis TODO at l.240 says the same. Firmware and the SystemInterface must follow the **current** design: one SG775 motor and differential, a stepper on the steering nut with the linkage table, and a stepper lift. | [V] `system_architecture_review.md` §1.1, §2.4, §2.7; `main.tex` l.240–245; `motors.yaml`. | NICE-TO-HAVE (documentation), but it matters for the firmware spec |

### a.3 The number that drives my whole report: the lateral cut budget

[V] Inputs:

- Jaw opening at the TCP: 9.8 mm (`tomato_aisle.yaml`).
- Assumed petiole diameter: 5 mm. Real petioles are 4–8 mm.
- The TCP lies on the camera's viewing axis direction (`tcp_joint` rpy 0 1.5708 0, so tcp z = wrist x = camera x).

[I] Derived (computed in this session from the URDF origins):

- **Capture half-width ≈ (9.8 − 5)/2 = 2.4 mm** across the jaw plane. For an 8 mm petiole it is 0.9 mm. Everything lateral must fit inside it: keypoint error, depth error, camera-to-TCP calibration, arm error over the last 30 mm, and stalk motion.
- Image scale of the D405 colour stream (848 px over 87°):
  - 0.22 mm/px at 10 cm
  - **0.34 mm/px at 15 cm** (the pre-cut look distance is about 0.16 m)
  - 0.67 mm/px at 30 cm

  A 5 px keypoint error at the look distance is about 1.7 mm, which is most of the budget.
- Depth error, from Intel's ±2 % at 50 cm, scaled with z²: about 0.9 mm at 15 cm. At pre-cut the target lies about 22° below the optical axis, so roughly 0.37 of the depth error appears laterally and the rest along the approach, which the 30 mm straight approach tolerates. **Depth precision is therefore not the critical quantity. 2D keypoint precision and the camera→TCP transform are.**
- The TCP is 0.134 m from the camera and **26.9° below the optical axis**. The D405's half vertical FOV is about 29°, so the **blade tips are probably visible at the bottom edge of the image**. This is inferred from CAD and must be checked on a render or the first real frame. If true, it enables image-based camera→TCP calibration and visual cut verification (R5).

---

## (b) Ranked recommendations

The ranking is by deployment value. R1–R5 are my top 5.

### R1. Make the cut point a measured, uncertainty-gated quantity (perception redesign for the cut)

**What:**

1. **Relabel to a 2-keypoint YOLO26-pose model**, using the same Ultralytics toolchain and `kpt_shape: [2, 3]`.
   - Keypoint 0 = petiole–stem node. Keypoint 1 = a point on the petiole about 4–6 cm out (the intended cut point), or the rachis start.
   - The box should cover the **whole compound leaf** (or petiole + leaf), not only the lesion area. Disease class stays per box.
   - The cut point becomes `p_node + d·û`, where û comes from the two keypoints (3D after deprojection) and d is `cut_distance` (0.06 m, the same parameter as the sim manifest). û also sets the wrist pitch and elbow branch choice (review M-3/M-4).
2. **Fix the evaluation protocol before trusting any number:**
   - **group split by source image** (and by plant), *then* augment;
   - a frozen test split that is never used for selection;
   - a new **"D405-on-wrist" test set**: 200–500 frames at 10–30 cm in the Menoufia greenhouse, captured with the real camera and `realsense2_camera` profile 848×480;
   - report the keypoint error in **px and mm** (median, 95th percentile) and the miss and false-positive rate per class, besides mAP/OKS.
3. **"Keypoint seeds, geometry refines" at the stand-off look:**
   - **[I]** Run the model on a full-resolution ROI crop around the target. At 640 px input, an 848 px frame is downscaled, which wastes about 25 % of the resolution.
   - Then refine laterally with depth geometry. Take a foreground depth cluster (nearest mode of the depth histogram in a disk around keypoint 1, which rejects the leaves behind). Fit the petiole as a 3D line by RANSAC or PCA over 3–5 mm of stalk. The cut point is the line point nearest the keypoint ray.
   - This gives a sub-pixel lateral centre and the petiole direction even when the network is off by a few px.
4. **Uncertainty estimate and gate:**
   - Per target, fuse the K frames (the N-of-M already in the BT) into a mean and a sample covariance.
   - Add a model term: pixel σ mapped to lateral mm through z/f, and σ_z(z) = a·z² from a bench measurement.
   - Calibrate the pixel σ with **split conformal prediction** on the D405 test set: the 95 % quantile of the keypoint error gives a radius r95 with a coverage guarantee (Angelopoulos & Bates 2021).
   - **Go/no-go:**
     - if the lateral r95 plus the calibration and arm budget is at most 2.4 mm, go;
     - otherwise re-look once from a second wrist pitch (the other elbow branch is a planner choice, A's area);
     - if it still fails, blacklist with reason `PERCEPTION_UNCERTAIN`.

**Why for this robot:**

- The jaw capture margin is millimetric (§a.3).
- Arm accuracy in the sim is already 0.2–1 mm, so perception and calibration now dominate the error budget.
- A single node keypoint cannot produce the 60 mm-offset cut point the mechanics were designed for, and it risks cutting the main stem (G3).

**Sim-to-real impact:** highest. It turns "the robot will cut what YOLO points at" into "the robot cuts only when the measured uncertainty fits the jaw". Misses become logged blacklists instead of stem damage.

**Effort:** L.

- Relabelling about 16 k instances with a second keypoint is the bulk. Use the current model as a pre-annotator and correct by hand in CVAT or Label Studio.
- Geometry refinement and the gate: M.

**Risks:**

- Occluded petioles (keypoint visibility 1) can be labelled but give no depth. The gate will reject them, so expect a lower attempt rate and report it honestly.
- D405 depth on a 4–8 mm stalk at 15 cm has edge "flying pixels". Keep the spatial and temporal filters off, as the review says in P-3, and rely on the nearest-mode clustering.
- Relabelling time competes with thesis writing.

**Validate:**

- **MuJoCo:** R2 provides a synthetic camera with ground-truth keypoints. Inject the measured px and depth error model and check that the success rate vs the lateral error tracks the Monte Carlo prediction (R6). Check that the gate rejects exactly the targets whose true error exceeds 2.4 mm, which gives a positive and a negative control.
- **Bench:**
  - Measure the depth error on a 5 mm dowel at 10, 15, 20 and 30 cm (σ_z(z)).
  - Measure the keypoint error on potted plants against a ruler or a second camera.
  - Do cut trials on real petioles, reporting the success rate vs the predicted r95.

**Sources:**

- YOLO pose format and training: https://docs.ultralytics.com/tasks/pose/
- YOLO26 paper: https://arxiv.org/abs/2509.25164
- TomatoPoseNet (2D keypoints + depth for stem cut points, PCK@0.05 = 82.5 %): https://www.mdpi.com/2073-4395/14/12/3027
- AHPPEBot (peduncle and petiole keypoints): https://arxiv.org/abs/2405.06959
- WUR peduncle pose from keypoints + point clouds: https://edepot.wur.nl/659737
- Priva Kompano (commercial tomato de-leafer, stereo vision, petiole grip-and-cut): https://futurefarming.com/tech-in-focus/field-robots/priva-kompano-worlds-first-leaf-cutting-robot
- D405 spec (7–50 cm, ±2 % at 50 cm, min-Z 7 cm at 480p): https://www.intelrealsense.com/depth-camera-d405/
- Conformal prediction tutorial: https://arxiv.org/abs/2107.07511

### R2. Close the perception loop in MuJoCo with a wrist D405 that publishes the real driver's topic names

**What:**

1. **Add a MuJoCo `<camera>` at `camera_color_optical_frame`** in `generate_mjcf.py`. This is a sensor model of the existing CAD part, not a new part.
   - Use fovy 58°, resolution 848×480, and the MuJoCo-to-ROS optical frame rotation; MuJoCo cameras look along −z with y up.
   - Publish it with the `mujoco_ros2_control_plugins/CameraPlugin`, remapped to the **real** names:
     - `/camera/camera/color/image_raw`
     - `/camera/camera/aligned_depth_to_color/image_raw`
     - `/camera/camera/color/camera_info`

     [V] The plugin publishes colour, depth and camera_info with configurable `frame_name` and topic names, and supports headless EGL.
   - Keep the 16 world cameras unregistered as today. Publish the wrist camera **only at look time**: low `camera_publish_rate`, or a "look" trigger. This keeps the GPU and CPU load down on the laptop.
2. **Perception backends behind one interface.** The same `leaf_perception` node handles deprojection, N-of-M, the world model and the R1 gate. The source of 2D keypoints is chosen by parameter:
   - (a) `oracle`: today's manifest stand-in, kept as the regression baseline;
   - (b) `synthetic`: project the manifest's `petiole_base_world` and `cut_point_world` through the camera model at the image stamp. Set visibility from MuJoCo's **segmentation render**, so that occlusion by leaves is real. Add the measured px, depth, miss and false-positive noise. Use the **rendered depth** with a D400-style noise and hole model;
   - (c) `yolo`: the real TensorRT model, used on MuJoCo renders only as a pipeline smoke test.
3. **Do not train the deployed model on MuJoCo renders.** The renderer has no PBR, the leaf meshes are simple, and the lighting is simple. Synthetic-only YOLO training underperforms because of the domain gap, and synthetic data helps only when mixed with real data. If synthetic data is wanted, use it only for the petiole-geometry keypoint (mixed with ≥ 70 % real images), with domain randomisation of textures, lighting and background, and evaluate on the D405 real test set only.

**Why for this robot:**

- G1 and G2 block any test of look-then-move, which is the planned way to absorb real-world errors (memory: look-then-move plan).
- With the real topic names, the perception node, TF-at-image-stamp, deprojection, gate and BT branches run **unchanged** on the robot. Only the image source changes.

**Sim-to-real impact:** very high for the software chain (geometry, frames, timing, fault branches such as "target lost"). Low for YOLO accuracy itself, by design. That is measured on real data (R1).

**Effort:** M. Camera element + plugin config: S. Synthetic backend with segmentation visibility: M.

**Risks:**

- GPU rendering on the laptop whose NVIDIA driver hangs. Mitigations:
  - render only a few frames per look;
  - `tools/tomato_aisle/replay.py` already supports a Mesa `--software` EGL path;
  - run heavy batches in CI instead (R6).
- MuJoCo depth is ideal, so the noise model must come from the bench (R1).

**Validate:**

- **MuJoCo:**
  - Positive control: the oracle and synthetic backends with zero noise must give identical cut points (< 0.1 mm).
  - Error-injection test from the look-then-move memory: inject 5–20 mm error into the coarse detection and show that the stand-off re-look removes it.
  - Run the `aisle3` mission with the `synthetic` backend and compare C2 against the oracle run.
- **Hardware:** the same launch with `realsense2_camera` (`publish_tf:=false`). Compare the deprojected cut point against a ruler-measured target on the bench.

**Sources:**

- mujoco_ros2_control CameraPlugin: local doc `~/mujoco_ws/src/mujoco_ros2_control/mujoco_ros2_control_plugins/doc/plugins.rst` [V]
- RealSense ROS driver: https://github.com/IntelRealSense/realsense-ros
- Domain randomisation: https://arxiv.org/abs/1703.06907
- Leaf segmentation with synthetic data: https://arxiv.org/abs/1807.10931
- Real vs synthetic vs hybrid YOLO (fruit, 2026): https://arxiv.org/abs/2603.28670
- MuJoCo + RealSense-style depth noise practice: https://arxiv.org/abs/2503.19893
- Reality-gap review: https://arxiv.org/abs/2510.20808

### R3. Replace the sequential executive with BT.CPP v4 + BehaviorTree.ROS2, running the same XML in sim and on hardware

**What:**

1. **Install** `ros-humble-behaviortree-cpp` (4.11.1, apt). **Build** `BehaviorTree.ROS2` (`humble` branch, which needs BT.CPP ≥ 4.6) from source. Keep v3, but never link v3 and v4 into one binary (review §2.1).
2. **Thin BT, fat skill servers.** Port the review's §4.2 XML as is; it already fixes BT-1..BT-16. Turn the functions in `mission.py` into ROS 2 **action servers**:
   - `drive_to` → `DriveSegment` (B's area);
   - `cut_leaf` → `CutLeaf` sub-actions on `/arm_skills/move_arm`;
   - `hold_chassis` → `HoldChassis`;
   - `InspectWindow` → the perception node of R2.

   The BT nodes are `RosActionNode` and `RosServiceNode` wrappers, which cancel on halt. **Sim and real differ only in launch parameters** (perception backend, hardware plugin), never in the XML.
3. **Make faults first-class.** One fault table, each row with a BT path and a test:

| Fault | Detected by | BT response |
|---|---|---|
| Detection lost at stand-off | `RefineTarget` FAILURE (`TARGET_LOST`) | `EnsureArmSafe` (retreat along the stored approach path), then `UpdateTarget(CUT_FAILED)`, then re-inspect |
| Uncertainty gate fails (R1) | `RefineTarget` FAILURE (`PERCEPTION_UNCERTAIN`) | one re-look at another pitch, then blacklist |
| IK infeasible / plan fails | `MoveToStandoff` error code | blacklist (no base move: project rule) |
| Cut stalled (`stalled` or `!reached_goal`) | `CloseShear` | open the shear, retreat, `CUT_STALLED` and count the attempt |
| Step loss suspected (position-valid flag cleared, or homing-switch mismatch at stow) | SystemInterface GPIO state into `safety_supervisor` | DEGRADED: finish nothing new, `StowArm`, re-home (`needs_homing := true`) |
| E-stop | ESP32 ISR, then a hardware status bit | STOP: `SafeStop`; the arm is *not* moved, re-homing is required |
| Empty tank *i* | level bit | WARN: skip product *i* only (S-5) |
| Perception stale (Jetson heartbeat) | QoS liveliness / deadline | DEGRADED: no new cuts, stow, hand back |
| Serial link timeout | SystemInterface plus the ESP32 watchdog | STOP |

4. **Logging that keeps the existing analysis.**
   - `BT::Groot2Publisher` for live view.
   - `BT::FileLogger2` (`.btlog`) for Groot2 replay. Check which replay features are in the free Groot2.
   - A custom `StatusChangeLogger` that publishes `/mission/state` in **the same schema as `mission.py`'s `state_log`**, so the `ALLOWED` edge oracle (C1) scores BT runs and real runs alike.

**Why for this robot:**

- The thesis claims a BT. The sequential script cannot express reactive pre-emption (E-stop during a move), and it cannot be shown in Groot2.
- The review's fault semantics (BT-1..BT-16) exist only on paper.

**Sim-to-real impact:** high. On hardware the faults happen; in the sim they never did ("never triggered intentionally", `RULES.md`).

**Effort:** M (about 2–3 weeks):

- the XML exists;
- the skill servers are mostly refactors of `mission.py`;
- the BT nodes are boilerplate on BehaviorTree.ROS2.

**Risks:**

- Humble has no apt package for BehaviorTree.ROS2, so it is built from source.
- Python skill servers add latency, but it is irrelevant at these rates.
- Scope creep: start with the `CutLeaf` + `Vantage` subtrees, keeping `mission.py` as a fallback.

**Validate:**

- **Unit:** gtest with mock nodes, one test per fault-table row, including tick-then-halt (BT-16), last-station failure (BT-1), and absolute-drive retry (BT-12).
- **MuJoCo:**
  - `aisle3` with the BT must reproduce C1–C5 PASS.
  - Fault-injection runs:
    - kill the perception node;
    - force an IK failure on one target;
    - set the position-valid flag false;
    - call a sim E-stop service that zeroes the actuators;
    - set one tank empty.

    Each must follow its table path, checked by the edge oracle.
- **Hardware:** the same XML on the bench (HIL, R4), then on potted plants.

**Sources:**

- BehaviorTree.ROS2: https://github.com/BehaviorTree/BehaviorTree.ROS2 (needs BT.CPP ≥ 4.6, Humble or newer [V])
- BT.CPP docs: https://www.behaviortree.dev/
- Groot2: https://www.behaviortree.dev/groot
- Colledanchise & Ögren, *Behavior Trees in Robotics and AI*: https://arxiv.org/abs/1709.00084

### R4. Embedded: custom ros2_control SystemInterface over serial, structured ESP32 firmware, and firmware-in-the-loop

**What:**

1. **Drop micro-ROS from the control path** (review H-1). Write `greenhouse_robot_hardware/GreenhouseRobotSystem`, a `hardware_interface::SystemInterface`:
   - USB-CDC, COBS framing, CRC-16, sequence numbers, 100 Hz.
   - A **dedicated I/O thread** with lock-free buffers, so `read()` and `write()` never block the controller loop.
   - A protocol-version + firmware-git-hash handshake in `on_activate`; refuse to activate on mismatch.
   - At configure, push the parameters from **one source**: `motors.yaml` (steps/rad, limits) and `steering_linkage.yaml` (nut table).
   - Expose `position_valid`, E-stop, tank levels, pump, valves and fault codes as `<gpio>` interfaces. A small custom IO controller is needed, because Humble has no `gpio_command_controller`.
2. **ESP32 firmware (ESP-IDF 5.x, FreeRTOS):**
   - **Core 1, motion task at 1 kHz:**
     - setpoint interpolation;
     - step generation in hardware (RMT or MCPWM/PCNT, e.g. FastAccelStepper, up to 200 kSteps/s) for lift, shoulder, elbow and the steering nut;
     - LEDC PWM for the MG995 and FT5835M;
     - MCPWM for the SG775 drive;
     - PCNT for the wheel encoder(s);
     - IMU over I2C.
   - **Core 0:** comms and diagnostics.
   - **Robustness to Linux jitter (important with the inertia ratio of 1888:1):**
     - the Pi sends (q, q̇) with a timestamp each cycle;
     - the ESP32 buffers 1–2 cycles and interpolates with its own acceleration limit, so a late packet never causes a step-rate jump.

     [I] This is the software mitigation for step loss that the inertia-mismatch memory asks for.
   - **Report the steps actually emitted** as the joint position, and say in the docs that this is *commanded truth*, not a measurement.
   - **Safety in firmware:**
     - an E-stop GPIO ISR that disables step outputs and driver ENABLE, closes the valves and commands the shear OPEN, latched until an explicit reset with the E-stop released;
     - a 200 ms command timeout that decelerates at the maximum deceleration, then holds (H-4);
     - `esp_task_wdt` on both tasks, plus brown-out detection;
     - any of these clears `position_valid`, which forces re-homing;
     - spray interlocks (S-3/S-4).
3. **Firmware-in-the-loop (FIL) and HIL ladder.** Put the interpolator, protocol codec and safety state machine in a **portable C++ library** that compiles for the ESP32 and the host.
   - **L1, host unit tests:** codec, CRC and COBS fuzzing, interpolator limits, watchdog timing.
   - **L2, fake ESP32 on a pseudo-terminal pair** in CI: the real SystemInterface + real controllers run against the host-compiled firmware. Inject CRC errors, dropped frames and timeouts.
   - **L3, "stepper mode" in MuJoCo (with A):** joint position commands go through the same interpolator into high-gain position actuators, with optional **step-loss injection** (a slip when the load torque exceeds the pull-out torque, or a forced offset). The real `controllers.yaml` (position) is then exercised in sim, not only `controllers_effort.yaml` (closes G7).
   - **L4, bench HIL:** the real ESP32, drivers and motors (arm unloaded, then loaded), using the same launch with `sim_mode:=real`. Compare commanded vs emitted steps vs home-switch re-check positions.

**Why for this robot:**

- No joint encoders means the firmware's step accounting *is* the joint state. The control path must be deterministic and testable without the robot.
- micro-ROS adds a second DDS hop, agent processes and XRCE session faults, with no benefit for 100 Hz setpoints.

**Sim-to-real impact:** high. The most likely bring-up failures (framing, timeouts, jitter-induced step loss, a wrong steps/rad) become CI failures instead of field failures.

**Effort:** L. SystemInterface: M. Firmware: M–L. FIL library and pty CI: M.

**Risks:**

- USB-CDC disconnects under motor EMI. Mitigations: ferrites and shielded cables (hardware note), and in software, auto-reconnect plus STOP on timeout.
- A single ESP32 runs out of pins or channels. Four steppers fit the RMT/MCPWM budget [V FastAccelStepper wiki], but verify the chosen IDF version's driver support.

**Validate:**

- **MuJoCo:** L3 stepper mode, where `aisle3` must still pass. A step-loss injection of N steps on the shoulder must be caught by the home-switch check at stow and lead to re-homing, not a silent mis-cut.
- **Hardware:**
  - L4 bench: 1000 lift/shoulder/elbow cycles with a home-switch re-check every 10 cycles, logging the step error.
  - Pull the USB cable and confirm the motors decelerate and stop within 200 ms + decel.
  - Press the E-stop and confirm the outputs are disabled (scope on STEP/ENABLE).

**Sources:**

- Writing a ros2_control hardware component: https://control.ros.org/humble/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html
- Example 14 (actuators without state feedback): https://control.ros.org/humble/doc/ros2_control_demos/example_14/doc/userdoc.html [V]
- Dynamixel serial SystemInterface pattern: https://index.ros.org/r/dynamixel_hardware/
- FastAccelStepper (ESP32 RMT/MCPWM/PCNT): https://github.com/gin66/FastAccelStepper/wiki [V]
- micro-ROS: https://micro.ros.org/
- ROSCon 2025 ros2_control drivers workshop: https://control.ros.org/master/_downloads/facbcb9c9cc446bc58379564f481ee37/ROSCon2025-Workshop_Fun_with_Robot_Drivers.pdf

### R5. Calibrate what the cut actually needs: camera→TCP first, full hand-eye second; time sync made non-critical by stop-and-look

**What:**

1. **Recognise the error structure.** [I]
   - The final correction happens at the stand-off, 30 mm from the target, after a look from the stationary arm.
   - The FK error over a 30 mm move is tiny, because the joints barely move.
   - The residual lateral error is therefore dominated by **camera→TCP** (`T_tcp_cam`, rigid on `wrist_link`) and by perception, **not** by arm kinematics or by base pose.
   - Global hand-eye accuracy matters only for the coarse pre-cut move, which the re-look corrects anyway.
2. **Eye-in-hand calibration** (`T_wrist_cam`, AX = XB):
   - **Board and poses:**
     - use a ChArUco board 15–30 cm from the camera;
     - take ≥ 15 poses that vary the summed yaw (shoulder + elbow) **and** the wrist pitch (±30°). The motions need ≥ 2 non-parallel rotation axes: a pure SCARA-like set (vertical axes only) leaves the translation along z unobservable, so the pitch is essential;
     - home first, approach every pose from the same direction (belt backlash), and settle.
   - **Solve:** OpenCV `calibrateHandEye` (Park, Tsai, Daniilidis; compare them), then a joint nonlinear refinement over reprojection error.
   - **Tool:** `easy_handeye2` (source, not in Humble apt [V]) or a 150-line script.
   - **Where the result goes:** write it into the URDF `camera_joint` origin through a YAML/xacro argument (review P-5, `real.launch.py` note).
   - **Bonus:** the per-joint residuals estimate backlash and belt compliance, which A can use.
3. **Camera→TCP check and residual correction.**
   - If the blade tips are in view (§a.3: TCP 26.9° below the axis, half vFOV about 29°), detect the blade tips or a small marker on the blade in the image. This measures `T_cam_tcp` directly, with no arm kinematics.
   - Otherwise use a "needle test": the camera measures a fixed needle tip, the arm brings the TCP to it, and the residual is measured with calipers. The mean residual folds into the `tcp_joint` origin. That origin is currently an ESTIMATE ("70 % from pivot to tip").
4. **Time sync:**
   - Run chrony (the Pi as server, the Jetson as client, `makestep`), and alarm in `/diagnostics` when the offset exceeds 2 ms.
   - The D405 driver's global time maps the device clock to the host.
   - More importantly, **accept look frames only after the arm-settled flag** (`|q̇| = 0` for ≥ 300 ms, which the `SettlePose` dwell already provides). Then a 10 ms clock error moves nothing. TF-at-stamp correctness becomes a logging and debugging property, not a cut-accuracy property.

**Why for this robot:**

- It is open-loop and 4-DOF, and the cut budget is 2.4 mm.
- Calibrating the transform that enters the budget directly is cheaper and more accurate than perfecting the global kinematics.

**Sim-to-real impact:** high. An uncalibrated CAD camera pose is typically several mm and about 1° off. At 15 cm, 1° alone is 2.6 mm, which is more than the whole budget.

**Effort:** M.

**Risks:**

- With step loss or backlash during calibration, the hand-eye result absorbs kinematic errors. Re-home before and after the session, and reject the session if the home-check differs.
- The camera may not see the blades. Fall back to the needle test.

**Validate:**

- **MuJoCo:** perturb `T_wrist_cam` in the synthetic camera (R2) by 1 mm / 1°. Run the calibration procedure on rendered ChArUco images (a board texture in MJCF) and check that it recovers the perturbation. This is a positive control of the whole calibration code.
- **Hardware:** hold-out poses, reporting the predicted board-corner error in mm (target < 1 mm at 20 cm). Then cut trials on dowels of known position.

**Sources:**

- OpenCV `calibrateHandEye`: https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html
- easy_handeye (ROS 1/2): https://github.com/IFL-CAMP/easy_handeye, https://github.com/marcoesposito1988/easy_handeye2
- MoveIt 2 calibration fork: https://github.com/RIF-Robotics/moveit2_calibration
- chrony: https://chrony-project.org/
- realsense-ros: https://github.com/IntelRealSense/realsense-ros

### R6. Monte Carlo error-budget campaign plus CI with headless MuJoCo regression

**What:**

1. **Per-cut Monte Carlo in Track B** (offline Python MuJoCo, no ROS, faster than real time; builds on `tools/tomato_aisle/cut_test.py`).
   - Sample per trial:
     - stop error ±2 cm / ±2°;
     - petiole azimuth, rise and radius 2–4 mm;
     - petiole stiffness and cut force 20–35 N;
     - perception error (px σ, depth σ(z), outliers) from R1;
     - `T_wrist_cam` error;
     - step loss on one joint.
   - Use N = 300–1000 cuts per configuration.
   - Output: **success probability with a Wilson 95 % CI**, and the **error-budget boundary**, i.e. the lateral error at which success drops below 95 %.
   - This number then justifies the R1 gate threshold, which is better than 2.4 mm from geometry alone.
2. **Full-stack Monte Carlo in Track A:** N ≈ 20 seeded `aisle` variants (randomised manifest seed and stop errors) through the BT (R3). Report C1–C5 pass rates with CIs instead of one run.
3. **CI** (needs a GitHub remote; none exists today [V]):
   - **On push:** `colcon build` + `colcon test`:
     - ament lint;
     - gtest for the IK plugin, codec and BT nodes;
     - pytest for `arm_ik.py` and the perception geometry;
     - `launch_testing` that brings up `mock.launch.py` and checks the controllers become active;
     - the R4 L2 pty fake-ESP32 test.
   - **Nightly:** headless MuJoCo (CPU physics; software EGL only if cameras are used) running `cut_test.py` controls + one `aisle` mission + a small Monte Carlo batch, scored by `analyze.py`, with JSON results as artefacts and gates from `RULES.md`.
   - Use `ros-tooling/setup-ros` + `action-ros-ci`, or `industrial_ci`. `mujoco_ros2_control` must be built in CI from the same commit as `~/mujoco_ws`; its repo ships Docker/pixi files.

**Why for this robot:**

- One deterministic run proves feasibility, not repeatability.
- The laptop overheats and its NVIDIA driver hangs, so moving long batches to CI runners also protects the dev machine. [I]

**Sim-to-real impact:**

- Medium-high: the budget numbers decide the gate and the calibration targets.
- CI stops regressions when hardware code lands.

**Effort:** M (MC scripts: S–M; CI: M).

**Risks:**

- GitHub minutes for private repos.
- MuJoCo RTF on 2-core runners. Mitigation: Track B MC is faster than real time, and Track A runs only nightly.
- Flaky timing tests: use sim time and generous timeouts.

**Validate:** the MC must reproduce the deterministic `aisle3` result at zero injected error (positive control). Then compare the MC-predicted success rate with the first 30 real bench cuts.

**Sources:**

- `action-ros-ci`: https://github.com/ros-tooling/action-ros-ci
- `industrial_ci`: https://github.com/ros-industrial/industrial_ci
- launch_testing tutorial: https://docs.ros.org/en/humble/Tutorials/Intermediate/Testing/Integration.html
- MuJoCo: https://mujoco.readthedocs.io/

### R7. One logging format and one analysis path for sim and real (rosbag2 MCAP), plus a data flywheel

**What:**

1. **Record MCAP** (`ros-humble-rosbag2-storage-mcap`, apt [V]) with a fixed topic profile, identical in sim and real:
   - `/joint_states`, `/tf`, `/tf_static`
   - `/cmd_vel`, `/odom`, `/imu/data`
   - the controller states and hardware status GPIO
   - `/perception/raw_targets`, `/world/targets`
   - `/mission/state` (R3), `/safety/state`, `/diagnostics`

   The sim additionally records `/ground_truth`, `/leaf_states` and the plugin events, tagged sim-only.
2. **Refactor `analyze.py` into loaders + metrics.** The loader reads MCAP with the `mcap` / `mcap-ros2-support` Python packages, which need no ROS. Ground-truth metrics are marked sim-only. Real equivalents:
   - **cut success** from the BT's post-cut re-inspect (target no longer detected) plus an operator tick in the HMI;
   - **stop accuracy** from marks on the floor.
3. **Look snapshots instead of continuous video.** At every `InspectWindow` and `RefineTarget`, save colour JPEG + 16-bit depth PNG + camera_info + TF + the detections. This costs a few MB per row.
   - These frames are the **D405-domain dataset** the thesis says is missing (l.2429).
   - Low-confidence and gate-rejected looks go to the labelling queue first (active learning).
4. **Digital-twin replay.** Feed a real bag's `/joint_states` and the look poses into the MuJoCo model (like `replay.py` does for the sim recordings) to visualise real runs and compare the real camera frames with rendered ones from the same pose, a direct sim-to-real gap check.

**Why for this robot:** the thesis needs sim-vs-real comparisons with the same metrics, and today's analysis cannot read a real run (G10).

**Sim-to-real impact:** medium-high. It is what makes every other recommendation measurable on hardware.

**Effort:** M.

**Risks:**

- SD-card wear and space on the Pi. Record to USB SSD or to the Jetson's NVMe.
- No images in the continuous bag. Keep only the snapshots.

**Validate:** analyse one MuJoCo run both ways (old npz path and new MCAP path) and require identical C1–C5. Then a bench bag.

**Sources:**

- rosbag2 MCAP storage: https://github.com/ros2/rosbag2/tree/humble/rosbag2_storage_mcap
- MCAP Python + ROS 2: https://mcap.dev/guides/python/ros2
- Foxglove (MCAP viewer): https://foxglove.dev/

### R8. Deployment architecture: compute split, middleware, QoS, containers, kernel, TensorRT

**Compute split.** [I] Keep the student's split (Pi = ros2_control + BT + MoveIt; Jetson = D405 + YOLO), with two changes:

- (a) Run the **target world model** (deprojection, N-of-M, R1 gate) **on the Jetson**, next to the images. Only `LeafTarget` messages with covariance (in `base_footprint`) cross the link. The Jetson subscribes to `/tf` and `/joint_states`, which are small.
- (b) **Do not run an octomap on the Pi.** Use a static scene, plus per-target collision objects or boxes that the Jetson computes and sends as compact `CollisionObject`s (geometry, not pixels).

This removes the review's C-1 objection (depth on the Jetson, MoveIt on the Pi) without moving MoveIt. Make the split a launch-time choice, and measure CPU and RAM. If the Pi is short, everything except the SystemInterface host can move to the Jetson unchanged.

**The Pi model matters.** Ubuntu 22.04 (the Humble Tier-1 OS) is not officially supported on a Raspberry Pi 5 (review C-2). On a Pi 5, run Humble in Docker on Raspberry Pi OS.

**Middleware:**

- Use **CycloneDDS** on both hosts (apt, 1.3.6 [V]), bound to the wired interface, with the same `ROS_DOMAIN_ID` and no raw images across hosts.
- `rmw_zenoh` 0.1.11 exists for Humble [V]. It is the better long-term answer for Wi-Fi HMI links, but it is younger on Humble. [I] Do not adopt it for the thesis unless DDS discovery over Wi-Fi becomes a problem.
- No DDS on the MCU at all (R4).

**QoS starting points** [I], following the skill's QoS guidance:

| Data | QoS |
|---|---|
| Images (intra-host only) | best effort, depth 1 |
| Detections and targets | reliable, depth 10 |
| `/safety/state` | reliable + transient local, with a 0.2 s **deadline** and liveliness so that staleness is an event, not a poll |
| `/joint_states`, `/tf` | default reliable |

**Containers:**

- Two images, `pi-humble` (arm64) and `jetson-humble`:
  - Jetson base: JetPack 6 / L4T r36, from `dustynv/jetson-containers` or NVIDIA's base images.
  - Build the TensorRT engine **on the device** at first start, into a cache volume. The engine is tied to the TensorRT version.
- Built by CI with `docker buildx`, with pinned apt versions and a `.repos` file for the source deps (BehaviorTree.ROS2, mujoco_ros2_control for sim images).
- Runtime: a udev rule gives a stable `/dev/esp32` and `/dev/d405`; `--network host`; `--cap-add SYS_NICE` with an rtprio ulimit for `ros2_control_node`.

**Kernel:** [I] PREEMPT_RT is **not needed**. Step timing lives in ESP32 hardware, and the R4 buffered interpolation absorbs Linux jitter of several ms at 100 Hz. Use `SCHED_FIFO` for the controller thread and measure the cycle jitter on the Pi. Revisit only if the measured jitter exceeds about 5 ms.

**TensorRT:**

- Export ONNX with fixed shape (`dynamic=False`; the pose engines have had dynamic-shape build failures), then build FP16.
- Lock the clocks (`nvpmodel` MAXN Super, `jetson_clocks`) and watch thermal throttling with `jtop` at greenhouse temperatures.
- INT8 only if needed, calibrated on device with D405 frames, and only after checking that the keypoint error in px does not grow.
- [I] The latency budget is not binding: settle 300 ms + K = 5 frames at 30 fps (167 ms) + about 5 × 20 ms inference (pipelined) is about 0.5 s per look, against a 9–10 s cut cycle.
- Evaluate `yolo26m-pose` and `yolo26s-pose` too. On the thesis table, L vs X differ by less than 0.01 F1, so a smaller model may lose nothing on the mm metric.

**Effort:** M. **Risks:** Jetson RAM (8 GB shared) if MoveIt moves there; container device access for the RealSense (USB 3 and udev).

**Validate:**

- **Bench:** end-to-end look latency (shutter to `LeafTarget` on the Pi) via the stamps, the chrony offset, and the Pi controller jitter histogram.
- **MuJoCo:** the same containers run the sim images in CI (R6).

**Sources:**

- Ultralytics on Jetson (YOLO26 on Orin Nano Super: L 17.4 ms FP16 / 11.8 ms INT8; JetPack 6; engine is device-specific) [V]: https://docs.ultralytics.com/guides/nvidia-jetson/
- jetson-containers: https://github.com/dusty-nv/jetson-containers
- rmw_zenoh: https://github.com/ros2/rmw_zenoh
- CycloneDDS: https://github.com/ros2/rmw_cyclonedds
- ROS 2 QoS: https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html

### R9. Software safety layer (complements the hard-wired E-stop; it never replaces it)

**What:**

- A lifecycle `safety_supervisor` that aggregates:
  - firmware status (E-stop, `position_valid`, watchdog);
  - heartbeats (BT, perception, SystemInterface; QoS liveliness);
  - tank and battery state.

  It publishes the graded `STOP / DEGRADED / WARN` levels (BT-7) and the twist_mux lock.
- Arm rules:
  - **Safe retract:** after any non-E-stop fault inside the canopy, retreat along the **stored approach path in reverse**, never a fresh joint move through the plant.
  - **Speed limits:** keep the approved 1.5 rad/s, 2.0 rad/s² envelope, and a ≤ 0.2 m/s base speed (review B-1).
  - **Interlocks in firmware and mirrored in the BT:** spray only with the chassis held, the shear idle and the arm still. Drive only with the arm stowed.
- **Operating concept for the thesis:** *supervised autonomy*, i.e. an operator within reach of the E-stop. There is no person or obstacle sensing (hardware out of scope), so ISO 18497-1:2024's autonomous-machine requirements cannot be met by software alone. State this as a residual risk.
- Software cannot achieve a Performance Level under ISO 13849-1 without a validated architecture. The PL-rated function remains the contactor E-stop.
- ISO 10218-1/-2 (industrial robots) apply only as design guidance here, and ISO 13482 (personal care robots) does not apply.

**Why:** the E-stop only opens the motor contactor; the 6 V servos and 12 V valves stay powered (review S-1, hardware). Firmware must therefore actively command the shear open and close the valves on E-stop.

**Effort:** M. **Risks:** over-triggering SafeStop. Use the graded levels.

**Validate:**

- **MuJoCo:** the fault-injection suite of R3.
- **Bench:** measured stop times (E-stop to step outputs off; command timeout to standstill) on a scope, with authorised, restrained tests only.

**Sources:**

- ISO 18497-1:2024: https://www.iso.org/standard/82684.html [V]
- ISO 13849-1 and ISO 13850 are already cited in the thesis (l.474, l.801) [V]
- ISO 10218-1:2025 (3rd edition, Feb 2025) [V]: https://www.iso.org/standard/73933.html

---

## (c) Interior-point methods (IPM) in my areas: honest verdict

**Background.** An IPM solves a constrained convex (or locally a nonlinear) program by following a barrier-smoothed central path; IPOPT is the standard NLP implementation. It pays off for medium and large constrained problems with many inequality constraints, solved offline or at moderate rates.

| Area | What is used today / state of the art | Could an IPM appear? | Verdict |
|---|---|---|---|
| Hand-eye and camera calibration (R5) | Closed-form AX = XB (Tsai, Park, Daniilidis), then nonlinear least squares by Levenberg–Marquardt (OpenCV, Ceres) or trust-region-reflective with bounds (`scipy.optimize.least_squares`). | A bounded calibration could be posed in IPOPT, e.g. with the camera offset constrained to the CAD envelope. | **Not worth it.** The problem is small, smooth and unconstrained in practice. LM/TRF is the standard, faster and better documented. Bounds can be handled by TRF. |
| Camera intrinsics | Factory calibration of the D405; OpenCV `calibrateCamera` (LM). | No. | Not applicable. |
| MoveIt planners | TrajOpt = sequential convex optimisation with ℓ1 penalties. **[V]** The original TrajOpt solves its QP subproblems with **BPMPD, a primal-dual interior-point LP/QP solver** (Mehrotra predictor-corrector); Tesseract's newer trajopt uses OSQP (ADMM). TrajOpt is not a MoveIt 2 Humble planner. CHOMP = covariant gradient descent; STOMP = stochastic sampling; Pilz = analytic profiles; TOTG for time parameterisation. | An IPM is already "inside" TrajOpt-class planners. It would also appear if A builds an offline direct-collocation optimiser (e.g. CasADi + IPOPT) for the cut trajectory. | A's call. From my side: **not in the deployed loop**. The analytic IK + 30 mm line needs no optimiser, and an IPM on the Pi adds runtime variability. |
| Leaf ordering inside a window | 1–4 targets per window (2 per side per area in the sim). | A MILP/TSP formulation would use LP relaxations, where solvers may use barrier (IPM) internally. | **Not worth it.** Enumerate all permutations (4! = 24) with cost = joint-space travel time + a "top-down first" precedence (`mission.yaml`: falling leaves must not hit other targets). Exact, microseconds, explainable in the thesis. Use OR-Tools only if a window ever holds more than about 8 targets. |
| Spray dose | A table: product → pulse ms × pulses (S-3), bounded by the product label. | An LP/QP "minimum chemical subject to coverage" could be solved by an IPM. | **Not worth it.** The dose is a regulated, label-driven constant per window, and the decision is binary (spray product *i* or not). No coverage model or flow sensing exists to make an optimisation meaningful. |
| Perception fusion | Mean and covariance over K frames; RANSAC line fit (R1). | A constrained robust fit (e.g. petiole radius bounds) could be an NLP. | Not worth it. RANSAC + least squares is closed-form and robust. |
| Embedded / ESP32 | Trapezoid/S-curve interpolation. | Never; no IPM belongs on an MCU here. | No. |
| MPC (B's area, for reference) | acados uses **HPIPM**, an interior-point QP solver, for real-time MPC. | Possibly for row following. | B's call. The base is parked during cuts, so it does not affect my areas. |

**Bottom line [I]:** in perception, autonomy and deployment, IPM is **not worth adopting**. The problems are tiny, discrete, or already solved better by LM, RANSAC or enumeration. The honest thesis statement is: "IPM is the standard solver class for large constrained NLPs (IPOPT); our calibration and scheduling problems are small enough for closed-form, LM or exhaustive methods, which are faster and deterministic on the Raspberry Pi." The only defensible IPM uses in the project are offline trajectory optimisation (A) or MPC (B).

**Sources:**

- IPOPT: https://coin-or.github.io/Ipopt/
- TrajOpt (Schulman et al. 2014): https://rll.berkeley.edu/trajopt/ijrr/2013-IJRR-TRAJOPT.pdf
- TrajOpt BPMPD interface: https://rll.berkeley.edu/trajopt/doc/dox_build/bpmpd__interface_8hpp_source.html
- CHOMP: https://www.ri.cmu.edu/pub_files/2009/5/icra09-chomp.pdf
- STOMP: https://ieeexplore.ieee.org/document/5980280
- MoveIt planners: https://moveit.picknik.ai/humble/doc/examples/examples.html
- HPIPM: https://github.com/giaf/hpipm
- Ceres: http://ceres-solver.org/
- OR-Tools: https://developers.google.com/optimization

---

## (d) Open questions

**For A (arm control / planning):**

1. Will you own the MuJoCo **stepper mode** (R4 L3: position interface, step-loss injection) so that the real `controllers.yaml` is exercised in sim? I can supply the interpolator/firmware library.
2. With a 2-keypoint petiole direction û available, does your cut-pose selection (pitch φ, elbow branch) use û? What lateral error does your 30 mm approach contribute in the worst case (input to the R1 gate budget)?
3. Is the `tcp_joint` origin (an ESTIMATE, "70 % from pivot") something you want re-identified from the R5 camera→TCP measurement?

**For B (base / state estimation):**

1. The mission's stops use **ground truth** (`RULES.md` C3). What is the plan for odometry/IMU-only stopping, and what stop-error distribution should my Monte Carlo sample (R6)?
2. A memory note says "no IMU", the brief says there is one, and the architecture review assumes per-wheel encoders. Which encoders and IMU exist in the firmware spec (R4)?
3. Do you want the base's IMU and encoder data inside the same serial protocol and SystemInterface (my recommendation), or a separate path?

**For the student:**

1. **The keypoint definition (G3):** is the labelled keypoint the petiole–stem node or the lesion centre? The thesis says both. Are you willing to relabel with a second petiole keypoint and to capture a D405 test set in the greenhouse?
2. Which **Raspberry Pi model** is it (4 or 5)? This decides native Ubuntu 22.04 vs Docker on Raspberry Pi OS.
3. Can the repo get a **private GitHub remote** for CI (R6)?
4. Is a printed **ArUco tag** on the robot frame acceptable? It is not a part; it would allow a visual step-loss check of the arm at the stow pose and in-field hand-eye re-checks. If not, the home-switch check at every stow is the software-only fallback.
5. What is the expected **petiole diameter range** in your greenhouse? Above about 7 mm, the 9.8 mm jaw opening leaves under 1.5 mm lateral margin.
6. Are look snapshots (colour + depth) acceptable to store from the farm for retraining (data permission)?

---

## (e) Needs hardware (out of scope; listed for completeness, not proposed as solutions)

- Person and obstacle sensing for autonomous driving (review B-1): cannot be solved in software with a wrist-only camera.
- E-stop removal of servo and valve power (review S-1). Software can only command a safe state.
- Joint encoders or closed-loop steppers (H-3). Software mitigations are in R4.
- Shear current sensing for cut confirmation (M-8). The software proxy is the vision re-inspect.
- Jaw opening vs real petiole diameters (§a.3), if field petioles are thick.

---

## (f) Suggested order of work [I]

1. **Week 1–2:** R2 camera + synthetic backend; R6 Track B Monte Carlo (it gives the error budget everything else needs). In parallel, the student fixes the dataset split and starts the D405 capture (R1).
2. **Week 2–4:** R3 BT port with skill servers and the fault suite; R7 MCAP logging.
3. **Week 3–6:** R4 SystemInterface + firmware library + pty CI; R5 calibration code validated on rendered ChArUco.
4. **Hardware bring-up:** R4 L4 bench HIL, then R5 on the robot, then R1 bench depth/keypoint error, then potted-plant cuts with R7 logging and the R9 checks.

## 8. Repo evidence index

- `docs/system_architecture_review.md`: P-1..P-11, H-1..H-6, C-1..C-7, BT-1..BT-16, §4.2 XML (read fully).
- `docs/overleaf/main.tex`:
  - l.172, l.227–245: architecture and micro-ROS
  - l.1729–1757: cut model and deprojection
  - l.1788–1808: dataset
  - l.1877–1890: annotation
  - l.2064–2090: model comparison
  - l.2188–2204: re-evaluation
  - l.2429: future dataset work
- `ros2_ws/sim_results/mujoco_integrated/{RULES.md,SUMMARY.md,results.json}`
- `ros2_ws/tools/mujoco_mission/{mission.py,mission.yaml,analyze.py}`
- `ros2_ws/tools/tomato_aisle/{cut_test.py,replay.py,rtf_trackA.py}`
- `ros2_ws/src/greenhouse_robot_mujoco/{launch/mission_sim.launch.py,config/tomato_aisle.yaml,config/tomato_aisle_manifest.json,scripts/generate_mjcf.py}`
- `ros2_ws/src/greenhouse_mujoco_plugins/src/leaf_cut.cpp`
- `ros2_ws/src/greenhouse_robot_bringup/{launch/real.launch.py,config/controllers.yaml,config/controllers_effort.yaml,config/motors.yaml,config/cut_tolerances.yaml}`
- `ros2_ws/src/greenhouse_robot_description/urdf/greenhouse_robot_body.xacro` (tcp_joint l.416, camera_joint l.423)
- `~/mujoco_ws/src/mujoco_ros2_control/mujoco_ros2_control_plugins/doc/plugins.rst` (CameraPlugin)
- No YOLO dataset or weights for this project were found under `~` (light search). The only YOLO folders are unrelated (`~/Downloads/Waste.v1i.yolov8`, `~/moveit2_obb`).
