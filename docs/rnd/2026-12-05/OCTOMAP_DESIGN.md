# OctoMap collision world for the A5 leaf pipeline: design note (Phase 1)

Date 2026-12-05 · Branch `a5/octomap` (from `a5-integration` e8fb0a8) · Author: implementer O · Status: **DRAFT for the student. Documents and drafts only.**
Nothing was run in simulation, nothing was built, nothing under `ros2_ws/src/` or any existing config was edited. Phase 1 ends here.

Decision already taken by the student (INTERFACES.md section 1): **stock MoveIt OctoMap** (`moveit_ros_perception` 2.5.10, `occupancy_map_monitor/DepthImageOctomapUpdater`). No custom mapping code.

Evidence labels used in this note:
**[V]** verified in a file or binary on this machine (path given) · **[U]** read in the upstream `moveit2` `humble` source on GitHub (not installed here, the 2.5.10 binaries match its names) · **[S]** computed by a script in `drafts/octomap/` · **[I]** inferred, to be tested in Phase 2 · **[A]** ASSUMED design value.

## 0. Summary for the student

1. **What it is.** The D405 depth image goes into MoveIt. MoveIt turns it into small cubes (voxels) that mark "something solid is here". `move_group` then refuses plans that hit those cubes. This replaces the stand-in that today checks the arm against the simulator's own petiole shapes (`collision.py`, ground truth).
2. **It works with the names we already have.** Plugin, parameters, services and the ACM name were all checked in the installed 2.5.10 files (section 11).
3. **Three things the earlier diagrams did not know:**
   - The depth updater needs **`/camera/aligned_depth_to_color/camera_info`**. The simulated camera does not publish it. Fix without touching the sim: a one-line remap on `move_group` (section 1.5).
   - The self filter draws the robot with **OpenGL**. `move_group` therefore needs an X display (a virtual one on the Pi). On the laptop it must use the CPU renderer, never the AMD iGPU (section 1.6).
   - `octomap_frame` is **ignored** in 2.5.10. The map lives in `base_footprint`. This suits a parked base (section 1.2).
4. **Self filter.** With the default padding the shear blades would leave 32-38 % of their visible pixels in the map **[S]**. A padding of 10 mm removes all of them. No hardware change and no URDF change (section 2).
5. **Stroke.** Recommended: allow contact between `<octomap>` and the two blade links only, for the 30 mm stroke and the retract, restored in every exit path (section 4). B already has the exact entry (board O1).
6. **Clear.** `/clear_octomap` at every Station (mandatory). Not per leaf (section 3).
7. **Planning time.** Baseline (no octomap, 74 simple objects): OMPL+CHOMP wall time median 0.64 s, max 0.82 s **[S]**. The octomap cost is unknown until Phase 3. A gate is proposed (section 10).

## 1. DepthImageOctomapUpdater configuration

Draft file: `drafts/octomap/sensors_3d_d405.yaml`. Draft launch change: `drafts/octomap/move_group_octomap_snippet.py`. Both are off by default.

### 1.1 Parameters

| Parameter | Proposed | Upstream default | Reason |
|---|---|---|---|
| `sensor_plugin` | `occupancy_map_monitor/DepthImageOctomapUpdater` | none | name in `share/moveit_ros_perception/depth_image_octomap_updater_plugin_description.xml` **[V]** |
| `image_topic` | `/camera/aligned_depth_to_color/image_raw` | `depth` | contract topic. Encodings: **16UC1 is read in millimetres (x 1e-3), 32FC1 in metres, anything else is dropped** **[U]**. The sim and the real driver send 16UC1 (`d405_sim_camera.py`, `msgs.image_msg(..., "16UC1")`) **[V]** |
| `near_clipping_plane_distance` | **0.08 m** [A] | 0.3 | D405 minimum depth is 0.07 m (SYSTEM_OVERVIEW). My ray cast against the real wrist mesh shows a lip of the wrist visible at **70.2 to 73.5 mm** in rows 306-312 (666 pixels). 0.08 clips it. 0.07 would stamp it **[S]** |
| `far_clipping_plane_distance` | 0.50 m | 5.0 | the sim writes depth beyond 0.50 m as 0, so a larger value gains nothing. A real D405 reading above 0.5 m would clear free space along its ray, which is useful **[U]** |
| `shadow_threshold` | **0.01 m** [A] | 0.04 | points up to this far behind the robot's padded surface are treated as "robot" and their voxels are forced free **[U]**. The default 0.04 is tuned for Kinect noise. D405 noise is 0.1-0.5 mm at 10-15 cm (PERCEPTION_DESIGN 15.4), so 10 mm is generous |
| `padding_offset` | **0.01 m** [A] | 0.02 | section 2 |
| `padding_scale` | 0.0 | 0.0 | the scale term is `scale * 0.00317 * z^2` (StereoCameraModel **[U]**): 0.8 mm at 0.5 m, not worth a parameter |
| `max_update_rate` | 4.0 Hz | 0 (off) | flood guard only. Frames that arrive closer than 0.25 s are dropped **[U]**. The sim sends 2 Hz |
| `skip_vertical_pixels` / `skip_horizontal_pixels` | 4 / 6 | 4 / 6 | defaults, border pixels unused **[U]** |
| `queue_size` | 5 | 5 | **not used** by the 2.5.10 subscription **[U]** |
| `filtered_cloud_topic` | unset (debug only) | empty | despite the name it publishes the **filtered depth image** (16UC1 mm) **[U]**. Turn on only to look at what the self filter removed |

Subscription QoS is `rmw_qos_profile_sensor_data` (BEST_EFFORT), transport hint `raw` **[U]**. The sim camera publishes with `qos_profile_sensor_data` (`d405_sim_camera.py`) **[V]**, so the two match. A RELIABLE publisher would also match a BEST_EFFORT subscriber.

### 1.2 Frame: `octomap_frame` does nothing

`PlanningSceneMonitor::startWorldGeometryMonitor` builds the monitor with `scene_->getPlanningFrame()` **[U]**. The monitor reads the parameter `octomap_frame` only if that argument is empty **[U]**. The planning frame is the root link of the robot model. The URDF root is `base_footprint` (`greenhouse_robot_body.xacro` line 22) and the SRDF has no virtual joint **[V]**.

Consequences:
- The map is in `base_footprint`. The TF chain from the camera to `base_footprint` comes from `robot_state_publisher`. **No `odom` frame is involved.**
- While the base is parked this is a fixed world. When the base drives, the map drives with it, so old voxels are wrong. Hence **clear at every Station** (section 3) and **no depth frames while driving** (section 1.4).
- Phase 2 check [I]: the `header.frame_id` of the octomap in `/monitored_planning_scene` must read `base_footprint`.

The updater looks up TF at the **image stamp** and retries about 5 ms steps; if it fails the frame is dropped **[U]**. With joint speeds up to 1.5 rad/s and a reach of 0.5 m, a clock offset of 5 ms moves the TCP by about 4 mm **[S arithmetic]**. For the real robot the laptop and the Pi clocks must agree to a few ms (chrony over the cable) [A].

### 1.3 Resolution

`octomap_resolution` is read from the `move_group` node parameters. If it is absent, 0.1 m is used with a warning **[U]**.

| Resolution | Occupied voxels per frame, plane filling the view at 0.15 / 0.30 / 0.50 m | Ray-voxels per frame (free-space tracing), same ranges |
|---|---|---|
| 20 mm | 118 / 473 / 1 315 | 887 / 7 101 / 32 876 |
| **10 mm** | 473 / 1 893 / 5 260 | 7 101 / 56 810 / 263 009 |
| 5 mm | 1 893 / 7 574 / 21 040 | 56 810 / 454 480 / 2 104 078 |
| 2.5 mm | 7 574 / 30 298 / 84 163 | 454 480 / 3 635 847 / 16 832 628 |

(All from `budget_estimates.py` **[S]**. A flat plane is a simple model; real foliage is rougher, so these are lower bounds for the voxel count.)

Reasons for **10 mm [A]**:
- **Not limited by the sensor.** The pixel pitch is 0.44 mm at 150 mm and 0.89 mm at 300 mm **[S]**, far finer than any voxel.
- **Limited by compute.** The free-space updater traces one ray to every occupied voxel **[U]**. On a Pi 4 the 5 mm and 2.5 mm columns are heavy. The updater drops a batch when the previous one is still running **[U]**, so overload costs map freshness, not a crash.
- **The map is not used for aiming.** Aiming uses the depth fit of the estimator and Servo. The shear capture region is 2.39 mm (A-P7). A voxel of 10 mm is 4 times larger, so the map must never be asked to resolve it. That is why the stroke needs the ACM (section 4).
- **Quantisation vs the jaw-stem clearance.** Worst case a voxel centre is 8.7 mm (half of the cube diagonal) away from the real surface. The minimum jaw-stem clearance is 26 mm (B8). The error is one third of it.
- **Thin petioles become 10 mm blobs.** A petiole of 3-7 mm becomes at least one cube of 10 mm. This is conservative.

5 mm is kept as a sensitivity case (section 9). Whether the Pi can sustain it is measured in Phase 3.

### 1.4 How the depth reaches move_group on the Pi

Decision D4: the camera and the YOLO/estimator run on the **laptop**. `move_group` runs on the **Pi 4**. The depth image therefore crosses the network (CycloneDDS).

**Size and rate [S]** (`budget_estimates.py`): one frame is 640 x 360 x 2 bytes = 460 800 bytes.

| Rate | 1 Hz | 2 Hz | 5 Hz | 10 Hz | 15 Hz | 30 Hz |
|---|---|---|---|---|---|---|
| Mbit/s | 3.7 | 7.4 | **18.4** | 36.9 | 55.3 | 110.6 |

**Risk on a lossy link [A]:** with a DDS fragment size of 1 344 bytes (CycloneDDS default, from memory, not checked here) one frame is 343 fragments. In BEST_EFFORT a frame is lost if any fragment is lost. At 0.1 % packet loss only 71 % of frames survive, at 1 % only 3 %. On a clean cable this is a non-issue. **Over Wi-Fi it is a real problem.** The earlier deployment report (`docs/rnd/2026-11-26/C_autonomy_perception_deployment.md`, line 501) says "CycloneDDS bound to the wired interface ... and no raw images across hosts". That advice was written for perception on the Pi side. With the laptop (D4) one raw depth stream must cross; I keep it small with the on-request gate and name this change of advice here so the student can accept or reject it (Q-O5).

**Proposal.**
1. **Wired Gigabit between the laptop and the Pi** (question Q-O5).
2. **Depth only on request, at most 5 Hz.** The sim camera already works like this: it publishes depth only for N frames after an `Int32 N` on `/camera/depth_request` (`d405_sim_camera.py`, amendment A1) **[V]**. For the real camera I propose the **same topic and meaning** with a tiny relay node on the laptop (about 30 lines of Python, it only forwards images, it contains no mapping): the driver publishes `/camera/depth/image_rect_raw` internally and the relay publishes `/camera/aligned_depth_to_color/image_raw` for N frames after each request, capped at 5 Hz. The same relay is a natural place for the cap.
   - Advantage 1: sim and real behave the same, so Phase 3 sim results transfer.
   - Advantage 2: while the base drives or the arm is stowed no depth crosses the cable and the map is not smeared.
   - Alternative R2: leave the stream always on and lower the driver frame rate (for example `depth_module.profile:=640x360x5`). **[A]** that the D405 offers 5 fps at 640 x 360. Simpler, but 18.4 Mbit/s all the time, and the map keeps updating while driving.
3. **Who asks.** `leaf_detector` already requests one depth frame after every processed colour frame (`leaf_detector.py`, `request_depth()`) **[V]**. So during every look the octomap gets frames for free. The BT must also request K frames after `ClearOctomap` and at each look pose (the scan window `InspectWindow` does this implicitly).
4. **Do not gate the colour stream** (YOLO needs it on the laptop only; colour never has to reach the Pi).

### 1.5 What must be true for the first frame to arrive (checklist for Phase 2)

| # | Condition | Status |
|---|---|---|
| 1 | Topic name and type `/camera/aligned_depth_to_color/image_raw`, `sensor_msgs/Image` 16UC1, `frame_id camera_color_optical_frame` | **[V]** in `d405_sim_camera.py` |
| 2 | QoS: updater BEST_EFFORT, camera BEST_EFFORT | **[V]/[U]** |
| 3 | **`/camera/aligned_depth_to_color/camera_info` exists.** image_transport derives the info topic as `<namespace of image_topic>/camera_info` (`image_transport.hpp`: "info topic is named camera_info in the same namespace as the base image topic") **[V]**. The sim publishes only `/camera/color/camera_info`. Aligned depth has the colour intrinsics, so remap `/camera/aligned_depth_to_color/camera_info:=/camera/color/camera_info` on `move_group` (sim launch only). The real realsense driver with `align_depth` publishes the aligned info itself [I]. Remap not tested [I] | **GAP, fix in launch** |
| 4 | TF `base_footprint` <- `camera_color_optical_frame` at the image stamp. The sim stamps images with the mirrored `/joint_states` stamp and `use_sim_time` is needed on `move_group` (the launch has the argument) | **[V]** |
| 5 | A GL context for the self filter (section 1.6) | **GAP, fix in launch** |
| 6 | Plugin and `sensors` list loaded: log line "List of sensors is empty!" must be absent | check in Phase 2 |

### 1.6 The self filter needs an OpenGL display (new risk)

`libmoveit_mesh_filter.so.2.5.10` links `libglut`, `libGLEW`, `libGLX`, `libX11` **[V]** (`ldd`). Its `GLRenderer` calls `glutInit` and `glutCreateWindow("mesh_filter")` **[U]** with no check for a display. So `move_group` needs `DISPLAY`.
- **Laptop (SUPERSEDED 2026-12-05 by the reviewer correction, see section 13): default is NVIDIA GLX, the CPU renderer is the fallback.** `DISPLAY=:0` exists. The project rule is "never the AMD iGPU" (a lock-up crashed the laptop on 2026-12-04). Run `move_group` with `LIBGL_ALWAYS_SOFTWARE=1` (Mesa llvmpipe, CPU). The workload is a few boxes in a 640 x 360 image, trivial for the CPU [A]. Not tested [I].
- **Pi 4 (headless):** needs a virtual X server, for example `xvfb-run -a`. `Xvfb` is not installed on the laptop (`which Xvfb` empty) [V]; on the Pi it would be an OS package, not a hardware part (question Q-O4).
- The draft snippet sets `LIBGL_ALWAYS_SOFTWARE=1` only when `octomap:=true`.

## 2. Self filter

### 2.1 Which geometry does it use?

- **Collision geometry, not visual meshes.** `excludeRobotLinksFromOctree` iterates `getLinkModelsWithCollisionGeometry()` and uses `link->getShapes()` **[U]**; attached bodies and world objects use their own shapes. The symbols exist in `libmoveit_planning_scene_monitor.so.2.5.10` **[V]**.
- **Link padding of the planning scene is not applied** (raw shapes are passed) **[U]**. The only padding is the updater's `padding_offset`/`padding_scale`, which moves every vertex along its normal **[U]**. So the filter padding **does not change planning**.
- Which side of a surface is drawn: the mesh pass draws with `glEnable(GL_CULL_FACE); glCullFace(GL_FRONT)` and the vertex shader flips y **[U]/[V shader string]**. I read this as "only faces that look at the camera are drawn" [I]. **Consequence [I]: the camera sits inside the wrist collision box and sees nothing of it** (no back faces drawn), so that box neither hides the scene nor filters anything. If the reading is wrong, the map would be empty beyond about 77 mm (the box front face is 77.4 mm ahead of the lens **[S]**). This is an easy first test in Phase 2.
- Rule of the shader **[V]** (string in `libmoveit_mesh_filter.so.2.5.10`): a depth pixel becomes an occupied voxel only if it is **nearer than the rendered robot surface along its ray, or no robot surface is on its ray**. Pixels on or behind the surface are ignored, and those within `shadow_threshold` behind it are also forced free **[U]**.

### 2.2 The problem: small blade boxes

The URDF blade collision is a box 37.6 x 8 x 10 mm per blade (`greenhouse_robot_body.xacro`, "shear jaw: 8 mm strip"). The real blade is a thicker plate. In the camera view the blades sit at the bottom edge, rows 321-357, depth 103-130 mm **[S]**. Parts of the plate that stick out of the 8 x 10 mm box would be mapped as obstacles stuck to the robot. They would then collide with the blade links in every later plan (a self-collision with a ghost) and leave a trail of ghosts as the arm moves.

### 2.3 Measurement [S] (`self_filter_check.py`, `self_filter_check.json`, `..._near008.json`)

Method: cast the 640 x 360 pixel rays (every third pixel, areas scaled back) from the camera pose of the URDF against the **real visual STL meshes** of both blades and the wrist, and against the **collision boxes inflated by the padding**. A visible-mesh pixel is "stamped" if its surface is nearer than the inflated box along the same ray. The camera is rigid on the wrist, so the result holds for **every arm pose**. Other links (lift carriage, forearm, base) are not in the view of a forward-looking wrist camera; that is checked in Phase 2 with random poses.

| Padding | Blade pixels visible / stamped (closed) | stamped (open 10 deg) | Image masked | Cut point at 30 mm standoff hidden behind the padded blade box? |
|---|---|---|---|---|
| 0 mm | 2 934 / 1 116 (38 %) | 918 of 2 871 (32 %) | 0.8-0.9 % | no |
| 5 mm | 54 (1.8 %) | 45 (1.6 %) | 1.9-2.5 % | closed yes, open no |
| **10 mm** | **0** | **0** | 3.6-4.2 % | yes |
| 20 mm | 0 | 0 | 8.8-9.0 % | yes (also at 80 and 120 mm) |
| 30 mm | 0 | 0 | 17.0-17.4 % | yes |

Wrist mesh: 666 pixels at 70.2-73.5 mm are stamped at any padding up to 20 mm with `near = 0.07`. With `near = 0.08` the count is **0** **[S]**.

### 2.4 Proposal (no hardware change, no URDF change)

- `padding_offset = 0.01 m`, `padding_scale = 0`, `near_clipping_plane_distance = 0.08 m`, `shadow_threshold = 0.01 m`. Result: **0 leaked blade or wrist pixels** in the analysis.
- A **filter-only shape** (a bigger invisible box that the filter uses but planning does not) does not exist in stock MoveIt: the filter takes the link's collision shapes, which planning also uses. Changing the blade collision box would change planning and the proven cut-cycle tests. **Not needed** with padding 10 mm. I only propose it as a fallback if Phase 2 finds leakage in other poses.

### 2.5 Side effects, stated plainly

1. **Blind cone behind the blades.** Everything on a camera ray that passes through the padded blade boxes is ignored, up to and beyond the box. At 10 mm this is 3.6-4.2 % of the image, bottom centre. The **target petiole at the 30 mm standoff lies in that cone** (table, last column). So the map will **not** contain the target petiole at the pre-cut pose. This is harmless for the stroke (the ACM allows the blades anyway) and it means the stroke is not blocked by a voxel of the target. But anything else standing exactly in front of the blade tips is also invisible at that moment. It is seen earlier from farther poses (section 5, "scan from farther first").
2. `shadow_threshold` 0.01 m also makes the filter force-free the voxels within 10 mm behind the padded blade surface each frame **[U]**. These are inside the blade's neighbourhood.
3. Planning geometry is untouched.
4. The measurement uses a uniform inflation of the box. The real filter moves vertices along normals, so box corners round slightly differently [I]. The numbers are an estimate; Phase 2 repeats the measurement with the real node (rule O1).

## 3. `clear_octomap`

- **Service:** `/clear_octomap`, type `std_srvs/srv/Empty`. Name in `include/moveit/move_group/capability_names.h` (`CLEAR_OCTOMAP_SERVICE_NAME = "clear_octomap"`) **[V]**. The service template argument is `std_srvs::srv::Empty` in `libmoveit_move_group_default_capabilities.so.2.5.10` **[V]**.
- **Capability:** `move_group/ClearOctomapService` is in `default_capabilities_plugin_description.xml` **[V]** and compiled into the `move_group` default list (the string is in the binary) **[V]**. Our launch sets `capabilities: ""` and `disable_capabilities: ""` (builder default, `moveit_configs_builder.py` line 111) **[V]**, so the default list loads. **No launch change is needed for this service.** Phase 2 check: `ros2 service list | grep clear_octomap` while the launch runs [I].
- **What it does:** removes the world object `<octomap>` from the scene and clears the octree under a write lock (`PlanningSceneMonitor::clearOctomap`, warning text "Unable to clear octomap since no octomap monitor has been initialized" is in the library) **[V]/[U]**. The next depth frame builds a new map.
- **Voxel life [S]** (octomap defaults, assumed unchanged): one hit makes a voxel occupied (hit +0.85 log-odds, occupancy threshold 0). A voxel hit 5 times is saturated (3.5) and needs **9 misses to clear**. A single hit needs 3 misses. Free-space clearing only happens where a ray passes through a voxel and hits something **farther** on the same ray; depth 0 (beyond 0.5 m or inside 0.07 m) carves nothing **[V shader]**. So old voxels do not disappear by themselves.

**When to clear:**

| Moment | Verdict | Argument |
|---|---|---|
| **Station start** (base parked, arm stowed) | **Mandatory** | The map is anchored to `base_footprint`. After the base moves, every old voxel is at the wrong place (section 1.2). This is what the contract says |
| **Per leaf** | **No** | It wipes the whole map and the rebuild needs at least one fresh frame (about 0.5 s at 2 Hz) plus the lost knowledge of everything outside the new view. That is about 5 % of the 10 s camera budget per leaf, for a small benefit |
| **Per band (start of `Vantage`)** | Option, **decide with Phase 3 data** | Cut leaves leave "phantom" voxels (a leaf is about 14 x 6 cm). They persist for the reasons above and may block the next approach. The scan `InspectWindow` that follows rebuilds the map at no extra cost. The price is forgetting what the earlier band saw |
| **On planning failure** ("start/goal in collision") | Option, cheap | `ClearOctomap`, one scan frame, replan once. Costs nothing when it is not needed |

Phase 3 runs station-only against station + per band (sensitivity case S3) and reports phantom-voxel failures (rule O9).

## 4. The target petiole and the final 30 mm stroke

**The problem.** At the pre-cut pose the shear is 30 mm in front of the cut point. The petiole is in the map (10 mm cubes around it, if the camera sees it from the sides; at the pre-cut standoff it is in the blind cone of section 2.5 but earlier scans put it there). The Pilz LIN and the retract move the blades **into** those voxels. Without a change MoveIt would reject the path as a collision.

### 4.1 Options

| | (a) ACM: allow `<octomap>` vs the shear links during the stroke | (b) remove or carve the voxels around the petiole |
|---|---|---|
| Stock in 2.5.10? | Yes: `/get_planning_scene` + `/apply_planning_scene` **[V]** (project precedent: `acm_allow()` in `ros2_ws/tools/comparison/run_compare.py` does exactly this for a `target_leaf` box and `SHEAR_LINKS`) | **No region-clear service exists** in 2.5.10. `/clear_octomap` wipes all. The only other stock tools are `save_map`/`load_map` files (custom editing = custom mapping code) and a trick: add a keep-out `CollisionObject` around the petiole, because the updater **excludes world objects from the octomap** (`excludeWorldObjectsFromOctree`) **[U]**. The new object then needs its own ACM entry, and the carving only happens on new frames. The pre-cut pose has the target in the blind cone, so frames would not even see it [S] |
| Moving parts | 2 service calls before, 1 after | object add/remove + ACM + a wait for frames + object size (radius at least one voxel) |
| What stays protected during the stroke | wrist, forearm, lift, base keep checking against **everything** in the map. The blades are not checked against the map | everything except the carved cylinder, including the blades against the stem |
| What is lost | blade vs stem/other leaf collision is not checked for 60 mm of motion (30 in + 30 out) | nothing of that, but complexity and a dependency on frames |

### 4.2 Recommendation: (a), with two safety nets

**(a)**, because it uses only stock calls with a proven precedent, the failure modes are simple, and the stem is protected by geometry (B8: jaw-stem clearance at least 26 mm) and by Servo alignment (error at most 1.5 mm). Option (b) is kept as a fallback if Phase 3 shows false rejections or a stem collision.

Exact entry (also sent to B on the board, message O1):
- **Object name:** `<octomap>` (literal, with angle brackets). `PlanningScene::OCTOMAP_NS = "<octomap>"` **[U]**, string present in `libmoveit_planning_scene.so.2.5.10` **[V]**.
- **Links allowed (default):** `right_blade_link`, `left_blade_link` (the two jaw boxes). **Not** `wrist_link`: its collision box front face is 42 mm behind the TCP (box front at x = 103 mm, TCP at x = 145 mm in the wrist frame, `greenhouse_robot_body.xacro`) **[V]**. So the wrist body stays 42 mm or more from the cut point and keeps being checked. The older M3d-cal helper allowed all three links (`SHEAR_LINKS` in `run_compare.py`); I list `wrist_link` as a sensitivity case (S5), because the AABB wrist box (130 x 76 x 129 mm) is much bigger than the jaw and may meet leaflets near the cut.
- **Read-modify-write is required.** In a diff message a non-empty `allowed_collision_matrix` **replaces the whole matrix** (`PlanningScene::setPlanningSceneDiffMsg`) **[U]**. Steps: `/get_planning_scene` with `components = ALLOWED_COLLISION_MATRIX (128)`; set the two pairs (add `<octomap>` as a new row and column if it is not there); `/apply_planning_scene` with `is_diff = true`. Sketch (a test oracle, not for the robot): `drafts/octomap/scoped_allow_octomap_sketch.py`.
- **When set:** after `stop_servo` (Servo and planned motion never overlap) and **before** the Pilz LIN. **When restored:** after the 30 mm linear retract finished, **and on every exit** of the decorator: SUCCESS, FAILURE, `halt()`, destructor. The restore sends the saved original ACM back. Single writer: only `ScopedAllowOctomap` may change the ACM.
- **Failure path.** The matrix lives inside `move_group`. If `move_group` died, a restarted one reloads the SRDF matrix (clean). The dangerous case is a **live `move_group` whose restore call failed**: the BT logs it, retries once in `SafeStop`, and treats a second failure as a fault (no more strokes until the operator resets). Rule O6 fails if it ever happens. B decided (board B3) to restore **asynchronously** on halt, because `halt()` can run on the timeout timer thread. That is acceptable only with a check afterwards: at every Station start and in `SafeStop` the BT re-reads the ACM and, if any `<octomap>` entry is true, re-applies the saved matrix and logs a fault (proposed on the board, O3).
- **Safety net 1 (before relaxing):** ask `/check_state_validity` (`moveit_msgs/srv/GetStateValidity`, in the default capabilities) for the planned cut-end state and read the `contacts` list **[V]** (`valid`, `contacts[]` in the srv text). Only contacts between `<octomap>` and the blade links may appear. Any contact of the wrist, forearm or lift with the map means: do not cut, blacklist the leaf.
- **Safety net 2:** the wrist and arm links stay checked during the stroke because they are not in the ACM.

**To test in Phase 2 [I]:** the ACM entry survives the octomap being cleared and re-created (the project helper comment says MoveIt drops ACM entries when an object is *removed*; the octomap is removed by `clear_octomap`, but the set/restore happens inside a stroke, where no clear occurs).

## 5. The D405 blind zone below 70 mm

- **What the updater does with depth 0 or a value under the near plane [V shader string, U cpp]:** the filter shader gives a pixel with depth value `<= 0` the label "near clip" (label 2). The updater only inserts labels 0 (occupied) and labels `>= 3` (far clip and robot, used for free-space rays) **[U]**. Label 2 is **ignored: no voxel is set, nothing is cleared.** The same holds for depth that the camera marks as 0 because it is closer than 0.07 m. Beyond the far plane the pixel is "far clip" and acts as a free-space ray **[U]**.
- **Consequence:** a leaf closer than 70 mm to the lens is invisible and the map keeps its old state there. The sim writes invalid depth as 0 (`depth_to_mm16`), so sim and real behave alike.
- **What is at risk:** the camera cube and wrist body, directly around the lens. The blades are 103-130 mm from the lens, outside the blind zone, and appear in the image.
- **Mitigations (no hardware change):**
  1. **Scan from farther first.** The look poses keep the leaf at 150-250 mm (A1). Everything the arm will reach is seen at 80 mm or more before the wrist gets there. This is already the plan; the pass rule O10 measures the first-appearance distance.
  2. **Keep the map within the Station** (do not clear between leaves). Section 3 allows per-band clearing only if the data says so; a per-band clear removes what was seen from farther away.
  3. **Padding:** do not grow the wrist box (planning change). Instead the wrist AABB already overstates the camera cube (130 x 76 x 129 mm around it) [V].
- A leaf swinging into the blind zone after being touched is the known sim-to-real gap (SYSTEM_OVERVIEW 8.6). Reported, not solved here.

## 6. Planner use

- **OMPL + CHOMP (M3d-cal, MoveGroup plan-only).** Collision checks in OMPL use the planning scene's FCL world, which holds the `<octomap>` object as an octree. The pipeline `ompl_chomp` has the request adapters listed in `ompl_chomp_planning.yaml` (`FixStartStateCollision`, `chomp/OptimizerAdapter` and others) **[V]**. CHOMP builds its own distance field from the world. How it handles an octree and what it costs I could **not** verify [I]. It is the main planning-time risk. `FixStartStateCollision` can move a start that sits in a ghost voxel but cannot be relied on.
- **Pilz LIN.** The sequence is requested through `move_group` and checks the path states against the same scene and ACM [I]. That is why the stroke needs the ACM (section 4). Pilz uses the monitored scene at request time.
- **Servo (S).** `servo_node` keeps its own planning-scene monitor, fed by `/monitored_planning_scene` [I]; its collision check (parameters owned by S) would see the octomap and the ACM. Keep `publish_geometry_updates` and `publish_planning_scene` **true** (the launch already does, `planning_scene_monitor(...)` default **[V]**) or Servo is blind. Raised to S on the board.
- **Message cost.** With `publish_geometry_updates: true` every map change is republished (the octomap is part of the scene diff), at the scene publishing rate (default 4 Hz [I]). This only matters for RViz. It is the first knob if the Pi is loaded.
- **Baseline planning times (no octomap)** [S] (`planning_times.py`, from `sim_results/stage_b/b2_plan.json` and `comparison/compare.json`; 30 targets, 74 boxes and cylinders, MoveIt 2.5.9, this laptop). `plan_time` is what MoveIt reports, `wall` is the whole service call:

| Method | plan_time median / p95 / max (ms) | wall median / p95 / max (ms) |
|---|---|---|
| OMPL RRTConnect | 14.9 / 17.2 / 18.7 | 23.6 / 30.7 / 32.2 |
| OMPL + CHOMP | 156.4 / 161.9 / 235.8 | 643.6 / 706.3 / 824.1 |
| M3d-cal S1 move (OMPL+CHOMP) | 148.9 / 158.2 / 161.3 | 655.2 / 704.1 / 761.0 |
| Pilz LIN 30 mm (kdl pitch-lock) | 0.5 / 0.6 / 0.8 | 8.0 / 10.4 / 10.8 |

- **Expected impact:** unknown. Hypotheses [I]: OMPL grows with the number of occupied voxels near the arm (FCL octree vs box); CHOMP grows through its distance field; the wall time of CHOMP already shows 0.5 s of overhead over `plan_time`. Phase 3 measures plan time against the number of voxels and gates the result (rule O5). **The Pi 4 will be slower than this laptop; the factor is unknown [A], not gated before Pi measurements exist.**

## 7. Simulation path, and what Phase 2 and 3 would test

### 7.1 Does the mirror renderer already publish what is needed? **Almost.**

| Need | Present? | Source |
|---|---|---|
| `/camera/aligned_depth_to_color/image_raw` 16UC1 mm | yes, only for N frames after `/camera/depth_request` | `d405_sim_camera.py` **[V]** |
| Frame `camera_color_optical_frame`, in the URDF | yes | `greenhouse_robot_body.xacro` **[V]** |
| Stamp = sim time of the mirrored `/joint_states` message, so TF exists at that time | yes | `d405_sim_camera.py` **[V]** |
| BEST_EFFORT QoS | yes | **[V]** |
| `/camera/aligned_depth_to_color/camera_info` | **no** | fix by remap on `move_group`, no sim change (section 1.5) |
| Depth beyond 0.50 m or under 0.07 m = 0 | yes | `camera_model.py` **[V]** |
| Depth noise | none (ideal) | known gap, roadmap step 6 |

If the remap does not work in Phase 2, the alternative is one added `create_publisher` line in `d405_sim_camera.py` (additive, but it touches a proven sim file: a decision for the reviewer, not taken here).

Also note: the physics collision in the sim exists only on the petiole capsules (`collision.py` docstring: "the only leaf part with collision") **[V]**. The octomap will also contain leaflet blades and be **stricter than the physics**. Real leaves are compliant, so a conservative map is acceptable (question Q-O7).

### 7.2 Phase 2 (implementation and unit tests; no campaign)

1. Patch `move_group.launch.py` with `octomap:=false` default, add `sensors_3d_d405.yaml`. Show that every existing launch is unchanged (diff of the parameter dict with `octomap:=false`).
2. Bring-up test with the arm static and the mirror camera: topic QoS match (`ros2 topic info -v`), remap works, octomap frame is `base_footprint`, voxel count > 0, `clear_octomap` gives 0.
3. Self-filter test: **camera inside the wrist box** (map not empty beyond 80 mm), positive control `padding_offset: 0.0` must leak, then 0.01 gives 0, for 20 random arm poses plus the look and pre-cut poses.
4. GL context under `LIBGL_ALWAYS_SOFTWARE=1`, no use of the AMD iGPU (check `glxinfo`/process GPU list), thermal rules of the `greenhouse-deployable-sim` skill (one heavy job at a time).
5. ACM round trip (`scoped_allow_octomap_sketch.py`): set, LIN allowed, restore, diff = 0; kill-in-the-middle cases.
6. Unit tests for the B-side decorator against a fake `move_group` (B).

### 7.3 Phase 3 (campaigns, generated report)

The rules of section 10, each with a positive control, on the tomato aisle (the same targets as the perception campaigns), with the sensitivity cases of section 9. Baseline run with the octomap off for rules O4 and O5.

## 8. Risks

| Risk | Where | Mitigation |
|---|---|---|
| GL/X dependency of `move_group` | 1.6 | `LIBGL_ALWAYS_SOFTWARE=1`; Xvfb on the Pi |
| Camera inside the wrist box: wrong reading of the culling (empty map) | 2.1 | first Phase 2 test; fallback: padding/near tuning, or accept per-link filter list change (proposal only) |
| CHOMP cost with an octree | 6 | measure; fall back to OMPL only for the look moves (planner choice is already per request) |
| Ghost voxels of cut leaves | 3 | per-band clear / clear on failure (S3) |
| Blind cone behind the blades hides what is in front of the tips | 2.5 | scan farther first; O10 |
| Lost frames over a lossy link | 1.4 | wired Gigabit, 5 Hz cap |
| Clock offset laptop-Pi breaks TF lookup at image stamp | 1.2 | chrony; rule O8 counts dropped frames |
| ACM not restored | 4 | decorator on every exit; rule O6 = 100 % |
| Octomap is stricter than physics (leaflet blades) | 7.1 | accepted conservative; report reach loss (O5) |

## 9. Sensitivity cases (every ASSUMED value)

| ID | Parameter | Values | Verdict that may flip |
|---|---|---|---|
| S1 | `octomap_resolution` | 20 / 10 / 5 mm | O5 (plan time), O2 |
| S2 | `padding_offset` | 0 (positive control) / 5 / 10 / 20 mm | O1, O3, O11 |
| S3 | clear policy | station only / + per band / + on failure | O9 |
| S4 | `shadow_threshold` | 0.01 / 0.04 | O1, O3 |
| S5 | ACM links | blades only / + `wrist_link` | O4, O7 |
| S6 | `far_clipping_plane_distance` | 0.35 / 0.50 | O5 |
| S7 | depth rate | 2 / 5 Hz | O2, O8 |

A verdict that flips between values is labelled **not robust**.

## 10. Proposed pass rules (DRAFT), IDs O1 to O11

Not yet in `RULES.md`. They go into `ros2_ws/sim_results/a5/RULES.md` only after the student approves them. Labels: **independent** = computed from physics or truth, **by construction** = follows from how the model is built, **reported** = no gate. Source tag `[P]` = proposed here.

**Validity checks (before any run):** (V1) real time kept; (V2) `move_group` params byte-identical to the baseline except the octomap block (diff of `ros2 param dump`); (V3) octomap `frame_id = base_footprint`; (V4) **positive control for each gate** (listed per rule); (V5) CPU temperature rules of the `greenhouse-deployable-sim` skill, GL = software only.

| ID | Check | Rule | Source / justification | Label |
|---|---|---|---|---|
| **O1** | Self-filter leakage | arm static, no plant in view, 20 random poses + 6 look/pre-cut poses, 5 frames each: **0 occupied voxels** inside the robot's own collision boxes inflated by 1 voxel diagonal (17 mm), blades and wrist included | [P] `self_filter_check.py` predicts 0 stamped pixels at padding 10 mm and near 0.08; positive control: with `padding_offset 0` the same test must show more than 0 (the script predicts about 1 100 blade pixels) | independent (truth = sim robot pose) |
| **O2** | Map coverage of the true petiole | scoring only, truth = sim petiole capsule surface points of the target leaves visible in the image (0.08-0.5 m, outside the blade cone): **at least 90 %** have an occupied voxel within 10 mm (1 voxel) after the scan window | [P] depth is ideal in sim, pixel pitch 0.44-1.48 mm vs radius 3-7 mm, so loss is only voxelisation and masking. 90 % leaves room for edge-on views. Real depth noise is NOT covered. Not used by the robot | independent |
| **O3** | False occupancy | scoring only: **at most 2 %** of occupied voxels lie farther than 15 mm from any true surface (plant, bed, stems, leaf geometry) | [P] sim depth has no noise; 15 mm = 1.5 voxels covers quantisation. Real noise is a later bench check | independent |
| **O4** | Collision-free approaches (physics truth) | in the physics runs, the minimum gap between arm collision geoms and all **non-target** petiole capsules over each leaf cycle is **at least 0 mm in 100 % of cycles** (the ground-truth guard `PetioleGuard` is used for scoring only, never by the robot) | [P] the one-leaf demo found the wrist in the petiole above (one-leaf demo finding 2, quoted in `collision.py`). Positive control: octomap OFF on the same targets must show at least one violation; otherwise the test cannot discriminate and is reported "non-discriminating" | independent |
| **O5** | Planning success and time | with the map built from scans, over the same targets as the baseline: success **not worse than the baseline by more than 1 target**, every failure classified (real obstacle / phantom voxel / start in collision). Wall time of OMPL+CHOMP **median at most 1.0 s, max at most 1.5 s** on the laptop; Pi 4 value reported, not gated | [P] baseline median 0.64 s, max 0.82 s [S]. Two planned moves per leaf at the gate cost at most 3 s of the 10 s camera-included budget (Q4 amendment). A 2x allowance on the baseline | independent (time measured) |
| **O6** | ACM restored | after **100 %** of strokes (success, fail, injected halt/cancel in the stroke, kill of the BT node), `get_planning_scene` ACM equals the saved one for all real link pairs and every `<octomap>` entry is false. No tolerance | [P] one leaked allow turns off protection for all later moves. Positive control: a decorator that skips the restore must be caught | independent |
| **O7** | Stroke accepted, not over-accepted | the Pilz LIN of the 30 mm stroke succeeds in **at least 95 %** of the strokes where the physics shows no blade/stem collision; the pre-check `check_state_validity` lists contacts only between `<octomap>` and the blades; in a scene with a deliberate wrist-vs-leaf voxel overlap the cut is refused (positive control) | [P] 95 % mirrors the cut-cycle reliability; the positive control proves the wrist stays protected | independent |
| **O8** | Depth link | laptop to Pi: **at most 20 Mbit/s** on the cable, **at least 98 %** of requested frames used (TF lookup failures + dropped frames at most 2 %), clock offset at most 5 ms | [P] 5 Hz = 18.4 Mbit/s [S]; 5 ms = 4 mm TCP error at 0.75 m/s [S]. Needs the real link; in the sim only frames used and TF failures are counted | independent |
| **O9** | Map cleared per Station; phantom voxels | at every Station start, voxel count after `/clear_octomap` is **0** in **100 %** of Stations, and no voxel older than the Station start survives. Planning failures due to ghost voxels of cut leaves are **counted and reported** per clear policy (S3) | [P] contract (INTERFACES section 3). The ghost count decides the per-band policy | independent (count) / reported |
| **O10** | Blind zone | reported: for each scenario where an obstacle first appears at less than 70 mm, whether the arm collides (physics). Scan-farther-first scenarios: **0 collisions** | [P] cannot be gated for unseen obstacles; the scan order is gated | reported / independent |
| **O11** | Self-filter blindness | image area masked by the padded robot **at most 5 %** of the pixels, with the cut point allowed to be inside it | [P] 3.6-4.2 % at 10 mm [S]; at 20 mm it is 9 %, which would hide too much | by construction |

**Expected weak points, stated before any run:** the Pi may not sustain 10 mm at 5 Hz; CHOMP may be slow with an octree; the camera-inside-box reading may be wrong; phantom voxels of cut leaves; the octomap is stricter than the physics so a few reachable leaves may be refused.

## 11. Questions for the student

- **Q-O1** Self-filter values: `padding_offset` 10 mm, `near_clipping_plane_distance` **0.08** m (the architecture diagram said 0.07), `shadow_threshold` 10 mm. OK, or other?
- **Q-O2** Map resolution 10 mm (5 mm as a test case)? OK?
- **Q-O3** Stroke: allow `<octomap>` against the **two blades only** (my recommendation), or also `wrist_link` as the older M3d-cal helper did?
- **Q-O4** `move_group` needs an OpenGL display. OK to use the CPU renderer on the laptop and to add a virtual display package (`xvfb`, OS package, no hardware) on the Pi?
- **Q-O5** Is the laptop-to-Pi link a **wired Gigabit cable**? And OK to add the small depth relay (about 30 lines, forwards images only, same `/camera/depth_request` as the sim) on the laptop?
- **Q-O6** Clear policy: Station start is mandatory. Per band and on-failure clearing: decide now, or let Phase 3 data decide (my recommendation)?
- **Q-O7** The octomap also contains leaflet blades, which have no collision in the physics. Accept a map that is stricter than the sim?
- **Q-O8** If the `camera_info` remap fails in Phase 2: allowed to add one publisher line to `d405_sim_camera.py`, or must the sim stay untouched?

## 12. Sources checked

Installed 2.5.10 (this machine): `/opt/ros/humble/share/moveit_ros_perception/depth_image_octomap_updater_plugin_description.xml`; `/opt/ros/humble/share/moveit_ros_move_group/default_capabilities_plugin_description.xml`; headers `include/moveit/{depth_image_octomap_updater,occupancy_map_monitor,mesh_filter,point_containment_filter,lazy_free_space_updater,move_group}`; `include/moveit/planning_scene/planning_scene.h` (`OCTOMAP_NS`); `include/image_transport/image_transport.hpp`; `lib/python3.10/site-packages/moveit_configs_utils/moveit_configs_builder.py`; strings of `libmoveit_depth_image_octomap_updater_core.so.2.5.10`, `libmoveit_mesh_filter.so.2.5.10` (shader source), `libmoveit_ros_occupancy_map_monitor.so.2.5.10`, `libmoveit_planning_scene_monitor.so.2.5.10`, `libmoveit_move_group_default_capabilities.so.2.5.10`, `lib/moveit_ros_move_group/move_group`; `ros2 interface show` for `moveit_msgs/srv/{ApplyPlanningScene,GetPlanningScene,GetStateValidity}`, `AllowedCollisionMatrix`, `std_srvs/srv/Empty`; `ldd` of the mesh filter.
Upstream `moveit2` branch `humble` (read online, summarised by a tool, quoted lines only used for decisions): `depth_image_octomap_updater.cpp`, `occupancy_map_monitor*.cpp`, `lazy_free_space_updater.cpp`, `mesh_filter_base.cpp`, `gl_renderer.cpp`, `stereo_camera_model.cpp`, `planning_scene_monitor.cpp`, `planning_scene.cpp`. These are the source of every **[U]** tag. Where a statement matters for a decision, a Phase 2 test is listed.
Project files: the URDF xacro, SRDF, `ompl_chomp_planning.yaml`, `moveit_controllers.yaml`, `move_group.launch.py`, `d405_sim_camera.py`, `camera_model.py`, `leaf_detector.py`, `perception_sim.launch.py`, `docs/architecture/proposed_a5/d405_geometry.py` (run), `run_compare.py` (`acm_allow`), read-only `perception-d405/.../collision.py`, `sim_results/stage_b/b2_plan.json`, `sim_results/comparison/compare.json`.
Scripts (all pure Python, seconds to a minute, no ROS, no GPU): `drafts/octomap/self_filter_check.py`, `budget_estimates.py`, `planning_times.py` and their JSON outputs.

## 13. Phase 2 as built (2026-12-05, branch `a5p2/octomap`)

Pass rules written before the tests: `PHASE2_TESTS_O.md`. Config + launch + light tests only. No simulation, no `move_group` process, no rendering.

**Files.** `ros2_ws/src/greenhouse_robot_moveit_config/config/sensors_3d_d405.yaml` (new, decided values: padding 10 mm, near 0.08 m, far 0.5 m, resolution 10 mm, shadow 10 mm, max rate 4 Hz); `launch/move_group.launch.py` (four new arguments); `test/test_octomap_launch.py` + `test/fixtures/move_group_baseline.launch.py.txt` (verbatim old launch, sha256 checked); `CMakeLists.txt` and `package.xml` (test registration only); `ros2_ws/tools/a5_octomap/self_filter_leak_test.py` (Phase 3 leak test, prepared, not run live).

**Launch arguments (all inert unless `octomap:=true`).**
| Argument | Default | Meaning |
|---|---|---|
| `octomap` | `false` | `true` = build the config with `sensors_3d(config/sensors_3d_d405.yaml)`, remap, GL environment. `false` = the exact old Node, built by the old code path |
| `octomap_resolution` | empty | override of the 0.01 m in the file (sensitivity case S1: 0.02 / 0.005) |
| `depth_info_topic` | `/camera/color/camera_info` | remap target of `/camera/aligned_depth_to_color/camera_info` (sim). Empty string = no remap (real camera with `align_depth`) |
| `octomap_gl` | `nvidia` | `nvidia` = `__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia`; `software` = `LIBGL_ALWAYS_SOFTWARE=1` (fallback, thermal guard); `none` = set nothing (Pi, whole launch under `xvfb-run -a`) |

**Decision 13 outcome.** The remap is sufficient on paper: the sim camera publishes `/camera/color/camera_info` (CameraInfo) and the aligned depth Image with BEST_EFFORT, and does not publish the name the updater subscribes to, so the remap is needed and a publisher line in `d405_sim_camera.py` is not. This is checked statically (test T7). **Not yet proven live**: that the remap rule reaches the `image_transport` subscription inside `move_group`; first thing to check in Phase 3 (`ros2 topic info /camera/aligned_depth_to_color/camera_info` must show a subscriber only after remap, or the log must not say it waits for camera info). If it does not work, the one-line publisher is the allowed fallback.

**ACM fixture for B.** The oracle is `drafts/octomap/scoped_allow_octomap_sketch.py` (`with_allowed`, `apply_acm`, `acm_equal_except_octomap_row`): `<octomap>` row/column appended when absent, whole-matrix replace on `/apply_planning_scene` diff, after restore every `<octomap>` entry must be false. The Phase 3 check uses `/get_planning_scene` with `components = 128`.

**Findings.**
1. `MoveItConfigsBuilder.sensors_3d()` silently ignores a missing file (`if sensors_path.exists()`), so a wrong path would load no sensors and no error. Test T1/T4/T9 would fail in that case (they require the keys).
2. In the installed library the parameter names are whole NUL-terminated strings but not preceded by a NUL (the first test version with that assumption failed); the checker uses a word-boundary match.
3. launch_ros turns a `sensors` list into a tuple when it normalises parameters; no effect on MoveIt.
4. `source` and heredocs are refused for worktree-isolated agents; the tests were run through a wrapper script and `tools/a5_build_guard.sh`.
