# Greenhouse Tomato-Leaf Trimming Robot: System Overview

*Status as of 5 December 2026. Sources: final presentation deck, `docs/architecture/ros_system_diagram.dot`, controller configs,
perception branch `perception-d405` (design note `docs/rnd/2026-12-04/PERCEPTION_DESIGN.md`, `ros2_ws/sim_results/perception/`).
Legend: ✅ implemented and validated in simulation · 🟡 implemented, partly validated · 🔵 planned · ❌ tried and rejected.*

---

## 1. The robot

| Part | Description |
|---|---|
| **Mobile base** | Ackermann (car-like, front-steered). Wheelbase 0.39 m, wheel radius 0.103 m, 35.6–47.9 kg. One SG775 DC gearmotor drives the rear wheels via an open 2:1 differential. Steering: one NEMA 17 stepper turns an M8 lead screw; the nut drives the CAD steering linkage. |
| **Manipulator (4-DOF, P-R-R-R)** | Lift (T8 screw, 0–0.42 m, **0.04 m/s**) · shoulder and elbow (vertical axes, NEMA 17 + GT2 belt 3:1, ±90° / ±143°) · wrist pitch (MG995 servo, ±90°) · shear (FT5835M servo, two blades). Reach 0.51–0.56 m, cut height 0.44–0.86 m. |
| **Sensor** | Intel RealSense D405 depth camera on the wrist, above the shear (simulated: 640×360, 87×58° FOV, depth 0.07–0.50 m). |
| **Computers** | Raspberry Pi 4 (ROS 2 control) · ESP32 (1 kHz motor firmware) · perception computer running the AI model (student decision D4: a **laptop** with an NVIDIA GPU; see open issue 8.4). |
| **Actuator electronics** | 4× TB6600 → NEMA 17 (lift, shoulder, elbow, steering nut) · BTS7960 → SG775 · servo PWM · wheel and arm encoders · IMU (I²C) · hard-wired E-stop. |

---

## 2. System architecture

### 2.1 Layers: decide → interpolate → actuate

```
┌──────────────────────── PERCEPTION COMPUTER (laptop, NVIDIA GPU — D4) ────────────────────────┐
│  realsense2_camera / d405_sim_camera ──image+depth──► leaf_detector (YOLO best.pt, CUDA)        │
│                                    └──depth─────────► petiole_estimator (Option B geometry)     │
│                                        /detections ─┘        │                                 │
└──────────────────────────────────────────────────────────────┼─────────────────────────────────┘
                                                  /cut_targets │ (Detection3DArray)
┌──────────────────────────── RASPBERRY PI 4 — ROS 2 Humble, CycloneDDS ──────────────────────────┐
│  mission executive (today: mission.py; planned: BehaviorTree.CPP v4 + safety_supervisor)        │
│     │ MoveGroup / ExecuteTrajectory            │ GripperCommand           │ DriveSegment [planned]  │
│     ▼                                          ▼                          ▼                       │
│  move_group (MoveIt 2: analytic IK plugin,  blade_controller        row_drive (Stanley / pure     │
│  OMPL + CHOMP, Pilz LIN) + DLS timing          │                    pursuit) → twist_mux [planned] │
│     │ FollowJointTrajectory                    │                          │ /cmd_vel              │
│  ┌──▼──────────── ros2_control controller_manager @ 100 Hz ─────────────▼──────────────────────┐ │
│  │ arm_controller (JTC, PID) · blade_controller · ackermann_steering_controller ·               │ │
│  │ joint_state_broadcaster · imu_sensor_broadcaster [planned]                                   │ │
│  │ resource manager ◄──read()/write() every 10 ms──► GreenhouseRobotSystem (hardware plugin)    │ │
│  └───────────────────────────────────────────────────────────┬─────────────────────────────────┘ │
│  robot_state_publisher (URDF → /tf) · robot_localization EKF [planned]                          │
└──────────────────────────────────────────────────────────────┼─────────────────────────────────┘
                     USB serial 921.6 kbaud · COBS + CRC-16 · 100 Hz each way · clock sync, t_exec = now + 30 ms
┌──────────────────────────────── ESP32 FIRMWARE (1 kHz core) ───▼────────────────────────────────┐
│ firmware_core.hpp (shared with sim + fake ESP32): set-point queues + Hermite interpolation ·    │
│ v/a limiter + clamp counter · drive speed PID + feed-forward · step-loss re-base from encoders · │
│ watchdog 200 ms · E-stop rules        hardware shell (step pulses, PWM, encoders) [not written]  │
└──────────────────────────────────────────────────────────────┬─────────────────────────────────┘
                                                               ▼
        TB6600 + NEMA 17 (lift, shoulder, elbow, steering nut) · BTS7960 + SG775 · MG995 wrist ·
        FT5835M shear · encoders · IMU · E-stop (cuts driver power, lift keeps holding)
```

### 2.2 ROS 2 nodes, topics and actions

| From → To | Interface | Type | Status |
|---|---|---|---|
| camera → leaf_detector | `/camera/color/image_raw` | sensor_msgs/Image | ✅ sim |
| camera → petiole_estimator | `/camera/aligned_depth_to_color/image_raw` + `/camera/color/camera_info` | Image, CameraInfo | ✅ sim |
| petiole_estimator → camera | `/camera/depth_request` (depth on demand, A1) | std_msgs/Int32 | ✅ sim |
| leaf_detector → petiole_estimator | `/detections` | vision_msgs/Detection2DArray | ✅ sim |
| petiole_estimator → mission | `/cut_targets` (cut point, petiole direction, confidence, classes) | vision_msgs/Detection3DArray | 🟡 |
| perception ↔ mission | `/perception/area_request`, `/area_done`, `/drive_request`, `/drive_done`, `/status` | std_msgs/String | 🟡 |
| mission → move_group | MoveGroup / ExecuteTrajectory | action | ✅ |
| move_group → arm_controller | `/arm_controller/follow_joint_trajectory` | control_msgs/FollowJointTrajectory | ✅ |
| mission → blade_controller | `/blade_controller/gripper_cmd` | GripperCommand action | ✅ |
| row_drive / teleop → base | `/cmd_vel` → ackermann_steering_controller | geometry_msgs/Twist | ✅ (row_drive 🔵) |
| joint_state_broadcaster → all | `/joint_states` (50 Hz) | sensor_msgs/JointState | ✅ |
| robot_state_publisher → all | `/tf`, `/tf_static` (arm + camera frames) | TF | ✅ |
| ackermann controller → EKF | `/odom` | nav_msgs/Odometry | ✅ (EKF 🔵) |
| sim only | `/ground_truth`, `/leaf_states`, `/clock` | Odometry, FreeJointStateArray, Clock | ✅ sim |

### 2.3 Simulation architecture (same code as the robot)

```
MuJoCo physics (tomato aisle, leaf-cut plugin, closed-loop steering linkage,
stepper pull-out / servo dead-band / DC-motor models)
   └── mujoco_esp32_sim behind a pty  ◄── serial ──►  unchanged real.launch.py on ROS 2
                                                       (GreenhouseRobotSystem, controllers, MoveIt)
Mirror renderer (separate process, same MJCF): poses itself from /joint_states, /ground_truth,
/leaf_states → renders the D405 colour + depth on the NVIDIA GPU (EGL) → camera topics
```

- **One source of numbers:** `motors.yaml` → simulation actuator models and the firmware header `hw_config.hpp`.
- Plant leaves use real PlantVillage leaf photos as textures (CC BY-SA 3.0), so the model detects them.

---

## 3. System pipeline (what the robot does, end to end)

### 3.1 Mission level

```
 for each work area along the aisle:
   1. DRIVE      row driving to the area's stop pose (P-law today; Stanley / pure pursuit planned)
   2. PARK       base holds still (≤ 2.1 mm drift measured) — NO base movement while the area is handled
   3. SCAN       arm to a scan pose, D405 frame → YOLO → diseased-leaf candidates (both sides as needed)
   4. PLAN       order targets bottom→top in 5 cm height bands, one side at a time, nearest leaf next
   5. per leaf → leaf pipeline (3.2)
   6. RETRY      leaves skipped in step 5 get one more try (leaves above them are gone by now)
   7. LOG        leaves still left are logged for a worker; arm to stow
```

### 3.2 Leaf pipeline: agreed fast design (A5, discussed 2026-12-05, not yet written or committed)

```
 coarse 3-D estimate from the scan (YOLO box + depth → stem cylinder + petiole cylinder, RANSAC)
   │
   ▼
 LOOK POSE from a direct rule (camera above the coarse cut point, looking down; analytic IK, no search)
   │  collision check of the move
   ▼
 ONE close-up frame ──► YOLO again (right leaf? any diseased leaf missed by the scan?)
   │                └─► re-fit stem axis + petiole axis on the close-up depth
   ▼
 confident?  (petiole inliers, visible length, cut point 4–5 cm from stem, ≥ 26 mm stem clearance)
   ├─ yes ──► CUT POINT ──► approach with visual servoing WHILE MOVING (last 30 mm) ──► shear closes
   │                                                     ──► verify leaf detached ──► retract
   └─ no  ──► ONE backup view (pre-set tilted pose) ── still not confident ──► skip → retry at end of area
```

**Time budget per leaf** (counted from the previous leaf): target **≤ 10 s**, up to **15 s** when the extra time buys accuracy.

| Phase | Estimate |
|---|---|
| Arm from previous leaf to the look pose | 2–3 s |
| Close-up frame + YOLO + fits | < 0.5 s |
| Look pose → pre-cut (camera sits on the shear) | ~1 s |
| Servoing on the last 30 mm, while moving | 1–2 s |
| Shear close + retract | 1.5–2.5 s |
| **Total** | **~6–9 s** |

### 3.3 Arm motion pipeline (every move)

```
target (x, y, z, wrist pitch) → closed-form IK (exact, 36–41 µs) → MoveIt: OMPL + CHOMP collision-free path
→ Jacobian + damped least squares decide joint speeds along the path (deterministic, bounded near singularity)
→ Pilz-style 30 mm straight approach → JointTrajectoryController (PID) → hardware interface → ESP32
→ Hermite interpolation + v/a limiter → stepper / servo
```

---

## 4. Software frameworks and tools

| Framework / tool | Role |
|---|---|
| **ROS 2 Humble** (Ubuntu 22.04, CycloneDDS) | middleware: nodes, topics, actions, TF |
| **ros2_control** (100 Hz robot, 1 kHz sim) | controller_manager, Ackermann steering, trajectory and gripper controllers, custom drive controller (sim) |
| **MoveIt 2.5.10** | OMPL + CHOMP paths, Pilz LIN, **custom analytic C++ IK plugin** (exact pitch, 41 µs) |
| **MuJoCo** | the only simulator now (Gazebo used earlier, agreed within 1.4–4.9 %); leaf-cut plugin |
| **Pinocchio** | RNEA, CRBA, ABA dynamics from the MJCF |
| **Python + SymPy** | symbolic Newton–Euler and Lagrange, sizing, analysis tools |
| **C++ on ESP32** | shared firmware core, COBS/CRC-16 serial protocol |
| **Ultralytics YOLO + PyTorch (CUDA)** | runs the AI model `best.pt` |
| **RViz2** | MoveIt panel with live Pinocchio torques and motor-load bars |
| **Planned** | BehaviorTree.CPP v4 + Groot2, robot_localization EKF, twist_mux, Ruckig jerk limits |

---

## 5. Mathematical models

| Model | Used for | Key result |
|---|---|---|
| Ackermann single-track model (forward / inverse kinematics, Ackermann condition, no-slip limit) | odometry, steering commands | turning-radius error ≤ 2.15 % |
| Steering-linkage loop closure (two circle intersections per side) | nut travel → wheel angle table | Ackermann error ≤ 0.68°; dead point at −16.1 mm → soft limit 17.8°, R_min 1.21 m |
| Drive dynamics (axle loads, traction, DC-motor line, differential) | motor sizing | SG775 chosen (continuous 102 % of rated, accepted) |
| DH model + closed-form forward kinematics | arm pose | DH = PoE = URDF to 6×10⁻¹⁶ m |
| Closed-form inverse kinematics (pitch → lift → planar 2R) | exact joint targets | 0 failures in 20 000 random poses |
| Jacobian + singularity analysis | approach planning | stretched elbow (0.559 m) only reachable singularity |
| Newton–Euler, Lagrange, Pinocchio | torques, motor loads | agree to 10⁻¹⁵; tool force dominates (τ = Jᵀf) |
| Actuator models (stepper pull-out, servo dead-band, DC motor + diff) | honest simulation | in MuJoCo |
| Pinhole D405 camera model (depth → 3-D points) | perception | reprojection error 0.69 px (P1) |

---

## 6. Controllers (approved gains — unchanged)

### 6.1 Mobile base
| Loop | Controller | Gains / limits |
|---|---|---|
| Drive speed (sim / Pi) | PI + 0.4 m/s² ramp + motor-line torque clamp | Kp 20, Ki 40 |
| Drive speed (ESP32) | PID by pole placement + voltage and acceleration feed-forward | triple pole 6 rad/s: Kp 3.29, Ki 6.59, Kd 0.319 |
| Steering | linkage table (δ → nut) → trapezoid (≤ 8.3 mm/s) → nut PD | P 2.75×10⁶, D 8.76×10⁴ |
| Navigation | park-then-manipulate + P-law along the row | Stanley / pure pursuit planned; MPC/NMPC/MPPI and Nav2 ❌ |

Results: rise time 0.37 s, settling 0.51 s, 0 % overshoot, 230/242 base checks pass (12 explained), odometry error 0.07–0.38 %.

### 6.2 Manipulator
| Joint | Kp | Ki | Kd | Goal tolerance |
|---|---|---|---|---|
| Lift | 3000 | 1000 | 150 | 2 mm |
| Shoulder | 60 | 2 | 4.63 | 3.58 mrad |
| Elbow | 30 | 5 | 1.72 | 5.54 mrad |
| Wrist | 8 | 20 | 0.15 | 12.8 mrad |

- **Damped least squares (DLS)**: decides joint speeds for every motion (MoveIt supplies only the path); feasible reach 0.512 m.
- **Motion planning M3d-cal** (selected from 7 methods): analytic IK goals + OMPL/CHOMP path + 30 mm straight approach + calibrated DLS.
- Cut cycle without camera: 21/24 leaf cycles ≤ 4 s (median 2.84 s); lift speed is the limit for band changes.

### 6.3 Firmware (ESP32, 1 kHz)
Set-point queue + Hermite interpolation · velocity/acceleration limiter · step-loss re-base from encoders · position-error clamp 0.1 rad · 200 ms watchdog.

---

## 7. Perception

### 7.1 Settled
| Item | Decision |
|---|---|
| AI model (D1, final) | `best.pt` = YOLO26-L pose; classes Early Blight, Healthy, Late Blight, Powdery Mildew, Septoria; one keypoint = base of each **leaflet**; 57 ms on GPU |
| What to cut (D2, D3) | only leaves marked not healthy; the **whole leaf at the petiole** |
| Where it runs (D4) | laptop with NVIDIA GPU (not the Pi 4) |
| Option B | model decides **which** leaf (Q4: ≥ 1 detection, score-weighted majority diseased); depth decides **where**: RANSAC stem cylinder ø 8–13 mm, petiole cylinder ø 3–7 mm |
| Cut point | clearest petiole point **4–5 cm from the stem** (approved 2026-12-04), **≥ 26 mm** from the stem (B8) |
| Shear capture | the petiole is caught only within **2.39 mm** (A-P7) |
| Simulator fix | drawn petiole = physical petiole (was 3.6–4.8 mm apart) |
| Priority | leaving a diseased leaf is worse than cutting a healthy one → disease rule NOT made stricter |
| Agreed (A5, not yet written) | one stop per area, no base movement · look pose by direct rule, no search · first good view → cut · one backup view, then retry at end of area · YOLO on the close-up · servoing while moving · ≤ 10 s (max 15 s) per leaf |

### 7.2 Methods tried
| Method | Outcome |
|---|---|
| Synthetic (drawn) leaves | ❌ model detected almost nothing → photo textures |
| Leaflet keypoints → petiole line → cut point | ❌ too few leaflet points inside a plant (P3 8/83, P5 3/12) |
| Option B, one stop, camera fixed in the cut direction | ❌ end-on views (B1 8/12, B4 0/12) |
| Option B, 3 parking stops per area (A3) | ❌ rejected: base must not move (B1 12/12, B4 0/12) |
| A4 stage 1: view search + up to 4 views + re-look | 🟡 accurate (B4 10/12, median 1.33 mm) but 2.5–3 min per leaf |
| One-leaf physics demo (a2_L2) | ✅ leaf cut and fell; 0.2 mm from the petiole axis, but 54 mm from stem (stem estimate 13 mm off) |
| Stage 2 drafts (servoing, approach collision check, ROS node) | stopped, uncommitted, kept for A5 |

---

## 8. Open issues to resolve before A5 is written

1. **4 s vs 10 s.** The original requirement is ≤ 4 s per leaf (hard maximum); the new perception budget is 10 s (max 15 s). Does it replace the 4 s rule once the camera is included?
2. **Lift speed (0.04 m/s).** Looking down from ~12 cm above the cut point costs ~3 s each way. Options: a lower tilted look pose, grouping leaves by height, or the faster lift (0.084 m/s) already listed as an open decision.
3. **Collision check uses the simulator's plant geometry.** A real robot must build it from D405 depth (e.g. MoveIt octomap).
4. **Perception computer.** The architecture diagram shows a Jetson Orin Nano (TensorRT FP16); the deck says the Pi 4; decision D4 is a laptop. One choice must be fixed and the diagram/deck updated.
5. **Wrong cuts.** The model marks many healthy leaves as diseased (23 in A4); accepted by priority 7.1, but the close-up YOLO check should at least confirm the petiole belongs to the targeted leaf.
6. **Sim-to-real gaps.** Ideal depth (no D405 noise), no leaf swing when touched, simulated lighting.

---

## 9. Working rules
- Pass rules (`RULES.md`) written **before** any run; changes are dated amendments that keep old verdicts.
- Generated numbers only (no hand-typed results).
- CAD-only: no new parts (second camera rejected).
- Approved gains unchanged.
- No new roadmap step without the student's go.
- Laptop safety: thermal limits, NVIDIA GPU only (never the AMD iGPU).
- Visualizations: a command for the live MuJoCo viewer, not a video (unless a video is asked for).
