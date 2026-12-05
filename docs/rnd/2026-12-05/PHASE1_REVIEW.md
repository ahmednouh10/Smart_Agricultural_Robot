# A5 + BT migration, Phase 1: reviewer's consolidated review (2026-12-05)

Reviewer: main session (Opus). Phase 1 = design notes + draft pass rules only. No simulation, no build, no edit under `ros2_ws/src/` (checked with
`git diff --stat a5-integration origin/a5/<x>` for all four branches). The branches are **not merged**: they wait for the student's review.
Coordination log between the agents: `PHASE1_BOARD.md` (copy of the board, 12 entries).

| Agent | Branch, head | Deliverable | Verdict |
|---|---|---|---|
| D docs | `a5/docs` 48f9996 | `docs/SYSTEM_OVERVIEW.md`, `docs/architecture/ros_system_diagram.*`, `ros2_ws/sim_results/a5/RULES.md` (header + amendment A5-T), `DOCS_RECONCILIATION.md` (D1-D9) | PASS |
| O OctoMap | `a5/octomap` 85547ab | `OCTOMAP_DESIGN.md` (O1-O11), `drafts/octomap/*` (sensors YAML, self-filter ray check, budgets, planning times) | PASS, 1 correction |
| S refinement | `a5/servo` ee763f8 | `A5_REFINEMENT_DESIGN.md` (generated, S1-S12), `drafts/servo/servo_arm.yaml`, `ros2_ws/tools/a5_analysis/*` | PASS, 1 caveat |
| B behavior tree | `a5/bt` e71d5aa | `BT_DESIGN.md` (B1-B14), `drafts/bt/main_tree.xml`, `nodes_model.xml`, `migration_map.md` | PASS, 1 nit |

## 1. What the reviewer checked (independently of the agents)

- **D:** the per-leaf 4 s rule is RULES A5 of `pinocchio_dynamics/RULES.md` on branch `cut-cycle-dls`: `t_cycle = transit + 0.5 s look + approach + 0.4 s cut <= 4.0 s` (confirmed). Steering soft limits -0.013 / +0.0368 m = `hw_config.hpp:45` (confirmed). Rendered diagram inspected.
- **B:** `main_tree.xml` parses (`BTCPP_format="4"`, 12 subtrees, main tree `Brain`); all 41 custom nodes are declared in `nodes_model.xml`, every SubTree is defined
  (reviewer script). Incremental motor-shaft encoders (`motors.yaml:164-168`, ASSUMED 4096 cpr) and the unused GPIO command `mode_request`
  (`greenhouse_robot_system.cpp:273`, no controller writes it) confirmed.
- **O:** "`octomap_frame` has no effect" confirmed in the installed 2.5.10 library: the monitor reads the parameter only when the map frame passed by
  `PlanningSceneMonitor` (the planning frame) is empty; map frame = `base_footprint`.
- **S:** the timing inputs were traced to `ros2_ws/sim_results/mujoco_integrated/results.json` (12 leaves): `CartesianApproach` 1.25-1.26 s,
  `ActuateShear` 1.65-1.75 s; close command to leaf detach 1.50-1.62 s.

## 2. Reviewer corrections and caveats (to be applied in Phase 2, not rule changes)

1. **O, rendering for the self filter on the laptop:** O proposes the CPU renderer (`LIBGL_ALWAYS_SOFTWARE=1`). The student's rule is NVIDIA only (never the
   AMD iGPU). Default = NVIDIA GLX (`__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia`); the CPU renderer only as a fallback, under the thermal guard.
2. **S, shear time:** the 1.5-1.6 s from close command to detach is a property of the **simulated** shear (servo pushing against the petiole until the
   leaf-cut model's ~20 N threshold breaks; the blade's free travel is ~0.05 s). The 0.4 s of the old budget was ASSUMED; the real value is unmeasured
   (bench item). Report it as "sim model, unvalidated".
3. **S, stroke time:** 1.26 s is lift-limited: at the 60 deg nose-down approach the 30 mm line needs 26 mm of lift at 0.04 m/s (confirmed by hand).
4. **B / S, JTC topic vs action goal in Humble:** not verified from source (only headers installed). The design rule (pause Servo and confirm no
   `/arm_controller/joint_trajectory` message for 68 ms before any action goal) is safe in both cases; a positive-control test goes into Phase 2.
5. **B, nit:** `RaiseFault` is declared in `nodes_model.xml` but not used in the tree.
6. **D, amendment A5-T:** S (owner of the measurement boundaries) corrected D's assumed wording (board S1: the move to the look pose is motor time).
   A replacement **A5-T1** is written only after the student's decision on the 4 s question below, and before any A5 result.

## 3. Findings the student must know

- **The 4 s motor-only gate is missed by design estimate:** same-band leaf ~6.3 s (5.8-7.6 s); shear 1.66 s + stroke 1.26 s alone = 2.9 s.
  Camera-included leaf 8.4 s typical, 10.6 s max case (10 s gate met typically, not in the max case); a 12 cm band change ~11.8 s.
- **Exit threshold 1.5 mm** leaves 0.11 mm margin at depth noise sigma 0.3 mm and fails at 0.5 mm (S).
- **Pilz LIN default limits fail at the 60 deg approach pitch** (lift acceleration ratio 1.73); M3d-cal joint-space stroke is the fallback (S).
- **Depth images must cross from the laptop to the Pi** for the OctoMap: 18.4 Mbit/s at 5 Hz; on request only, wired link (O). This reverses the
  2026-11-26 R&D advice "no raw images across hosts".
- **The target petiole is in the blind cone behind the padded blades at the pre-cut pose**, so the map cannot block (or protect) the final stroke (O).
- **The sim camera does not publish the aligned-depth `camera_info`** that the updater needs: a remap on `move_group` fixes it (O).
- **Arm encoders are incremental:** default = re-home after every E-stop (B).
- **M3d-cal exists only as offline Python;** a ROS-callable version is the largest Phase 2 item (B).
- **twist_mux does not stop a moving base:** a masked command is dropped, not replaced by zero; `row_drive` must publish an explicit zero (D, B).

## 4. Decisions for the student (merged and de-duplicated; agent question IDs in brackets)

| # | Decision | Reviewer recommendation |
|---|---|---|
| 1 | 4 s motor-only gate [D-Q3, S-Q2, S-Q5]: (i) keep 4.0 s with S's boundaries and report every miss; (ii) gate only transit + stroke + shear; (iii) lower the approach pitch (changes the cut geometry); (iv) 3.5 s instead of 4.0 s | (i): keep 4.0 s, report misses by name, measure the real shear time on the bench |
| 2 | Where the D405 is plugged in, and depth to the Pi [D-Q1, O-Q5] | laptop (D4); wired Gigabit laptop-Pi; depth on request |
| 3 | OctoMap load on the Pi 4 [D-Q2, O-Q4] | measure first in Phase 2; virtual display (xvfb) on the Pi |
| 4 | Alignment method [S-Q1] | hybrid approved; build the one-shot IK fallback first (draft exists), then Servo |
| 5 | Servo collision checking during alignment [S-Q3] | keep it ON (alignment moves are a few mm; the target is in the blind cone anyway) |
| 6 | Exit threshold [S-Q4] | 1.2 mm for 4 consecutive frames |
| 7 | Height band size [B, S-Q7] | 5 cm (cut-cycle design 2026-11-30); fix `mission.yaml` 0.15 m in Phase 2 |
| 8 | Re-home after every E-stop; operator ack enough for the blind homing sweep [B] | yes; yes, with the ack text naming the sweep |
| 9 | Operator ack before every drive or once per row [B] | before every drive (Q2 wording) |
| 10 | Cut timeout 30 s or 15 s [B] | 15 s (= camera-included hard maximum) |
| 11 | Chart v2 (3 new failure-path edges) as a dated RULES amendment [B] | approve, before any A5 run |
| 12 | OctoMap values: padding 10 mm, near plane 0.08 m, resolution 10 mm, ACM = the two blade links only, map stricter than the sim physics [O-Q1,2,3,7] | accept |
| 13 | One publisher line in `d405_sim_camera.py` if the remap fails [O-Q8] | allow (sim camera only, no physics change) |
| 14 | twist_mux lock engaged at start-up when the BT is absent (blocks teleop) [D-Q5] | accept (safe default); bench override command documented |
| 15 | Deck/thesis edit list; xacro comment "NEMA11" -> MG995 [D-Q6, D-Q7] | approve both |
| 16 | Who measures the camera-to-blade extrinsic on the real robot [S-Q6] | roadmap step 10 (bench HIL and calibration) |

## 5. Phase 2 scope (proposal; starts only on the student's go)
- B: `greenhouse_interfaces` (DriveSegment, SafetyStatus, RefineCutPoint, AlignAtStandoff) + `greenhouse_bt` (executor, thin ROS wrappers, ArmOwnership,
  ScopedAllowOctomap) with mocked-server unit tests; the GPIO `mode_request` forward controller (bringup change).
- S: one-shot IK fallback + aligner node + `servo_arm.yaml`; latency-compensated P-law; tests on recorded data.
- O: `sensors_3d` + move_group launch flag (off by default), remap, self-filter leak test with the arm static.
- D: A5-T1 (after decision 1), diagram/overview update, approved deck/thesis edits.
- All: pass rules consolidated into `ros2_ws/sim_results/a5/RULES.md` after approval; first simulation runs only in Phase 3.
