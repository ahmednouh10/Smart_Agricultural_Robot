# Phase 2 pass rules, agent O (OctoMap): written BEFORE the tests were run

Date 2026-12-05 · Branch `a5p2/octomap` · Scope: configuration + launch + light unit tests. No MuJoCo, no simulation, no rendering, no GPU work, no `move_group` start.
Numbers in the report come from the generated test output only (pytest summary), never from this file.

Test file: `ros2_ws/src/greenhouse_robot_moveit_config/test/test_octomap_launch.py` (run with `colcon test --packages-select greenhouse_robot_moveit_config` through `tools/a5_build_guard.sh`).
Baseline fixture: `test/fixtures/move_group_baseline.launch.py.txt` = the verbatim `launch/move_group.launch.py` of commit 612d519 (before any change by O). Its sha256 is asserted by the test (T0), so nobody can "fix" the baseline to make a test pass without being noticed.

## Pass rules (every one must hold; a skipped test counts as FAIL for the Phase 2 verdict)

| ID | Rule | What it protects | Positive control (the test must be able to fail) |
|---|---|---|---|
| T0 | The fixture is unchanged: sha256 `27391528303793cd3729616569bfcc5f0162c2b0d412c3b139eb3c8ed177a8dc` | the baseline is the real old launch | the hash check itself |
| T1 | `sensors_3d_d405.yaml` parses and holds exactly the decided values: `octomap_resolution` 0.01, `padding_offset` 0.01, `near_clipping_plane_distance` 0.08, `far_clipping_plane_distance` 0.5, `sensors == [d405_depth]`, `sensor_plugin == occupancy_map_monitor/DepthImageOctomapUpdater`, `image_topic == /camera/aligned_depth_to_color/image_raw`. No `octomap_frame` key (it has no effect in 2.5.10). | student decision 12 | values compared to literals written from the decision table |
| T2 | Every parameter name in the `d405_depth` block exists as a string in the installed `libmoveit_depth_image_octomap_updater_core.so`; the plugin name exists in the installed plugin description XML; `octomap_resolution` and `sensors` exist in the installed `libmoveit_ros_occupancy_map_monitor.so`. Types are what MoveIt declares: floats are Python floats, pixel counts and `queue_size` are ints, `sensors` is a list of str | a typo would be silently ignored by MoveIt (parameters are read with defaults) | a deliberately misspelt name must be reported by the same checker function |
| T3 | **octomap:=false parity.** Running the old launch's `launch_setup` and the new one with the same context (all defaults, and `octomap:=false` given explicitly, and 4 argument combinations: `sim_mode`, `kinematics`, `pipelines`, `use_sim_time`) gives a move_group Node with identical package, executable, output, parameter dicts (compared as canonical JSON), remappings (none) and additional_env (none). Also: no `sensors`, `d405_depth`, `octomap_resolution` key anywhere in the parameters | "launched configuration byte-for-byte the same as today" (project rule 2) | the comparator must report a difference when one parameter is changed on a copy, and when a remap or env is added to a copy |
| T4 | **octomap:=true adds only the sensor block.** Parameter dict(true) minus {`sensors`, `d405_depth`, `octomap_resolution`} == parameter dict(false). The added keys equal the YAML content. | nothing else (planning pipelines, kinematics, controllers) moves | same comparator with a changed unrelated key must fail |
| T5 | With `octomap:=true`: remapping list == exactly `[(/camera/aligned_depth_to_color/camera_info, /camera/color/camera_info)]`; `depth_info_topic:=""` gives no remap; `octomap_resolution:=0.02` appends `{"octomap_resolution": 0.02}` after the file value and it is a float; `octomap_resolution` empty adds nothing | remap and resolution override | n/a (exact equality) |
| T6 | Rendering environment with `octomap:=true`: default `octomap_gl` = `nvidia` gives exactly `__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia` and no `LIBGL_ALWAYS_SOFTWARE`; `software` gives exactly `LIBGL_ALWAYS_SOFTWARE=1` and no NVIDIA variable; `none` gives an empty env; any other value raises. With `octomap:=false` the env is always empty. No variable that selects the AMD iGPU (`DRI_PRIME`, `MESA_LOADER_DRIVER_OVERRIDE`) appears in any mode | reviewer correction PHASE1_REVIEW 2.1 and the student's NVIDIA-only rule | n/a (exact equality) |
| T7 | **Remap targets exist (static, from source).** The image_transport rule (`<namespace of image_topic>/camera_info`) applied to the YAML `image_topic` gives exactly the remap SOURCE name; the remap TARGET `/camera/color/camera_info` and the YAML `image_topic` are both published by `d405_sim_camera.py` (parsed with `ast`: `create_publisher(<type>, "<topic>", ...)` with types `CameraInfo` and `Image`); the SOURCE name is NOT published by the sim camera (so the remap is needed and the decision-13 publisher line is NOT needed); the sim publisher QoS for depth is `qos_profile_sensor_data` (BEST_EFFORT, matches the updater) | decision 13: one publisher line only if a remap cannot work | positive control: the same parser must find `/camera/color/image_raw` as `Image` and must NOT find a made-up topic |
| T8 | Launch description: `generate_launch_description()` declares the old arguments with the same default values, plus `octomap` (default `false`), `octomap_resolution` (default empty), `depth_info_topic` (default `/camera/color/camera_info`), `octomap_gl` (default `nvidia`) | default OFF | n/a |
| T9 | The parameters of the `octomap:=true` node survive the real launch_ros normalisation (`normalize_parameters` + `evaluate_parameters`) without error and the flattened result contains `d405_depth.near_clipping_plane_distance == 0.08` and `octomap_resolution == 0.01` | launch_ros turns nested dicts into dotted names; MoveIt reads `<sensor>.<param>` | n/a |

## Prepared for Phase 3 (not run in Phase 2)

`ros2_ws/tools/a5_octomap/self_filter_leak_test.py` (Phase 3 rule O1 of OCTOMAP_DESIGN.md). Its own offline `--selftest` (octomap decoder against a synthetic stream, distance functions, positive control) is part of Phase 2 as test T10 and must pass, because it uses no ROS, no sim and no GPU. The live run is NOT done in Phase 2.

| ID | Rule |
|---|---|
| T10 | `python3 self_filter_leak_test.py --selftest` exits 0: (a) the decoder reproduces a hand-built tree (occupied leaf count, centres, sizes) exactly; (b) a voxel placed inside a padded box is counted as a leak and a voxel outside is not; (c) the pass rule function returns FAIL for one leaked voxel and PASS for zero |

### Phase 3 rule text (O1, self-filter leak), to be copied into `ros2_ws/sim_results/a5/RULES.md` after the student approves

- Setup: `move_group` started with `octomap:=true`, mirror camera running, **arm static**, no plant in view (empty scene), depth requested for 5 frames per pose; poses = 20 random in-limits arm poses + 6 look/pre-cut poses; every pose is held until the joint speeds are 0 and a fresh octomap message (new stamp) has arrived after the last depth frame.
- Truth: the collision boxes and spheres of the URDF as published by `robot_state_publisher`, link poses from TF at the time of the octomap message, **inflated by the padding (10 mm) plus one voxel diagonal (17.3 mm at 10 mm resolution)**. A voxel counts as a leak when its centre lies inside any inflated shape.
- PASS: **0 occupied voxels inside the inflated robot shapes in every pose and every frame** (blades and wrist included).
- Validity gates (all must hold, otherwise the run is INVALID, not PASS): the octomap frame id is `base_footprint`; at least one depth frame was used per pose (counter) and the map is non-empty when a calibration object (a box fixture placed by the experimenter, outside the robot) is in view; positive control: the same poses with `padding_offset:=0.0` must show more than 0 leaked voxels in at least one pose, otherwise the test cannot discriminate and is reported "non-discriminating".
- Report: leaked voxel count per pose, per link, with the generated JSON. No hand-typed numbers.
- Safety/laptop: one heavy job at a time through the guard; GL = NVIDIA GLX (default) or software fallback; never the AMD iGPU; stop at 78 C.

## Not done in Phase 2 (stated, not hidden)

- `move_group` was not started, so these remain untested until Phase 3: that the remap really reaches the updater's `image_transport` subscription, that the self filter opens a GL context under each `octomap_gl` mode, the octomap frame, voxel counts, `clear_octomap`, the leak rule on real frames.
- The Pi (`octomap_gl:=none` under `xvfb-run`) path is untested.
