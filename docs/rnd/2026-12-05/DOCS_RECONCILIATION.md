# Documentation reconciliation with the student's decisions (2026-12-05), implementer D, Phase 1

Branch `a5/docs`. Scope: documents only. Nothing under `ros2_ws/src/` and no existing config was changed. Nothing was run except read-only scripts
(`d405_geometry.py`, `dot`, `python-pptx` text extraction). Labels: **verified** = read from a file or a script output (cited); **inferred** = follows from verified facts, not run; **ASSUMED** = a guess.

## 1. What changed

| File | Change |
|---|---|
| `docs/SYSTEM_OVERVIEW.md` | D4 everywhere (laptop with NVIDIA RTX 3050, CUDA YOLO); sprayer = disabled stubs, pump + 4 valves future; base control (DriveSegment after WaitForOperatorAck, HandBackToOperator, twist_mux lock > teleop > row_drive); new section 2.4 (how `GreenhouseRobotSystem` maps the Ackermann controller onto the hardware) and 2.5 (arm and base ownership); Q3 pipeline with tilted look pose, band grouping, Servo alignment at the pre-cut pose, blind 30 mm stroke; "80-120 mm" explained with `d405_geometry.py`; Q4 budgets; stock OctoMap; issues 8.1-8.4 marked "resolved by decision 2026-12-05" with what remains to validate. All earlier text kept as history (methods tried, earlier pipeline draft, earlier time estimate). |
| `docs/architecture/ros_system_diagram.dot` (+ .png .svg .pdf) | Jetson cluster replaced by the perception laptop cluster; `leaf_detector` + `petiole_estimator` (Option B); added `servo_node`, the OctoMap updater inside a `move_group` cluster, `teleop`, `twist_mux` with the `/hold_chassis` lock, chrony Pi <-> laptop, sprayer = disabled stubs. Solid = exists, dashed = planned, legend unchanged. Rendered with the header command (dpi 170) and checked by eye. |
| `ros2_ws/sim_results/a5/RULES.md` (new) | Header + Amendment A5-T (time), see section 4. |
| this file | reconciliation list, twist_mux draft, draft pass rules, questions. |

## 2. Findings that are not edits (report only)

1. **Wrist pitch motor naming.** `ros2_ws/src/greenhouse_robot_description/urdf/greenhouse_robot_body.xacro` line 380 says "wrist PITCH (NEMA11 direct drive ...)". `ros2_ws/src/greenhouse_robot_description/config/motors.yaml` lines 116-117 (`wrist_pitch_joint`: "MG995 servo ... direct") and line 173 (`mode: SERVO_PWM`) say MG995, as do the deck (slides 3, 5), thesis section 1.5 and `SYSTEM_OVERVIEW.md`. The xacro comment is the outlier (a leftover of the dropped NEMA 11). Suggested fix for the student to approve: change the xacro comment only (comment, no geometry).
2. **SYSTEM_OVERVIEW 3.2 "80-120 mm".** It cannot be a camera distance (verified, `python3 docs/architecture/proposed_a5/d405_geometry.py`): the TCP is 119.8 mm ahead of the camera and 60.8 mm below its axis, so the camera depth to the cut point is the TCP standoff + 119.8 mm. Depth 80-120 mm would put the cut point at or behind the jaws (blade tips at 132.5 mm, pivot at 90.9 mm and outside the 58 deg FOV). 80-120 mm only works as a TCP standoff (camera depth 199.8-239.8 mm). The pre-cut pose (standoff 30 mm) has camera depth 149.8 mm.
3. **OctoMap vs the 2026-11-26 synthesis.** `docs/rnd/2026-11-26/SYNTHESIS.md` line 145 says "Keep MoveIt without octomap on the Pi". The student's decision (stock OctoMap) overrides it, but the reason (Pi 4 CPU) is not measured either way. Risk, not a conflict I can settle.
4. **Which computer owns the D405?** Docs put `realsense2_camera` in the laptop cluster ("D405 on the wrist"), but the OctoMap updater inside `move_group` runs on the Pi and needs the depth image. A USB camera on the wrist is cabled to one computer. Open (question 1).
5. **`/cmd_vel` today has one publisher** (e.g. `ros2_ws/src/greenhouse_robot_bringup/scripts/base_scenario.py` line 32, `teleop_twist_keyboard`). With twist_mux in Phase 2 all of them must publish `/cmd_vel_teleop` (or `/cmd_vel_row`) and only twist_mux may publish `/cmd_vel`. The launch files already remap the controller input to `/cmd_vel` (`real.launch.py` line 27).
6. **Student memory notes outside the repo** still say "YOLO on the Pi 4, no Jetson" (cut-cycle design 2026-11-30). D4 (laptop, RTX 3050) supersedes it. Not edited by D.
7. **Thesis text says the ESP32 runs a micro-ROS client** (`sec_1_5.tex` line 52, `sec_3_3.tex` line 37). The code uses a custom serial protocol (COBS + CRC-16, `greenhouse_robot_hardware`, no micro-ROS). Not a decision conflict, but a factual mismatch; listed in section 5.

## 3. How `GreenhouseRobotSystem` maps the Ackermann controller (summary; full table in SYSTEM_OVERVIEW 2.4)

Verified in `greenhouse_robot_system.cpp` lines 290-306 (write) and 207-240 (read): 2 rear-wheel velocity commands -> mean of the finite ones (`carrier += v*dt`) -> one `DRIVE` axis (SG775 through the open 2:1 differential); 2 kingpin position commands -> `single_track(dl, dr)` -> `nut_from_single_track()` CAD table -> clamp to the nut limits -0.013 m .. +0.0368 m (`hw_config.hpp` line 45) -> one `STEER_NUT` axis. Kingpin states are the table of the one nut position.

## 4. Q4 amendment (done)

Where the 4 s is defined: the per-leaf gate is RULES A5 of `ros2_ws/sim_results/pinocchio_dynamics/RULES.md` on branch `cut-cycle-dls` (commit fcf9f56); the original "average 4 s" is section 2 / A1 of the same file (present in this branch); perception B6 (look 0.5 s) is reported, not gated. The cut-cycle file is not in this branch, so editing it here would create a merge conflict. D therefore created `ros2_ws/sim_results/a5/RULES.md` with "Amendment A5-T (time)". It records the history, keeps the original verdicts, and sets the two gates: motor-only <= 4 s; camera-included leaf <= 10 s, hard maximum 15 s. Measurement events are S's to define; D wrote an assumed wording (board entry D1, no reply yet) and a replacement rule (A5-T1).

## 5. Conflicts in the presentation and the thesis (listed, NOT edited; the student approves later)

### 5.1 Final presentation (`docs/presentation/Greenhouse_Robot_Control_Final_Presentation.pptx`, 40 slides, text read with python-pptx; main checkout, untracked)

| Slide | Text now | Conflicts with | Suggested change |
|---|---|---|---|
| 2 | "<= 4 s per leaf (hard maximum)"; note "The 4 s per leaf is a hard maximum, not an average" | Q4 | "motor-only 4 s; camera-included leaf 10 s (max 15 s)" |
| 5 | Pi 4 box lists "Perception: D405 + YOLO -> cut targets"; note: "The Raspberry Pi 4 runs all of ROS 2: ... perception (YOLO on the Pi 4, the Jetson was dropped for cost) ..." | D4 | move Perception to a laptop box (RTX 3050, CUDA); Pi runs control, MoveIt, Servo, OctoMap |
| 14 | `/cmd_vel` feeds the Ackermann controller directly | Q2 | show twist_mux (lock > teleop > row_drive) before `/cmd_vel` |
| 16 | "The Pi 4 also runs MoveIt and perception." | D4 | "... MoveIt; perception runs on the laptop" |
| 19 | "... the 4 s cut cycle" | Q4 | add "(motor-only)" |
| 31 | "The 4 s per-leaf budget needs deterministic timing ..." | Q4 | "motor-only 4 s budget" |
| 32 | Title "... a 4 s budget"; "Look 0.5 s, D405 + YOLO on the Pi 4"; "Look-then-move (planned): ... Correct the cut pose with analytic IK (us)" | D4, Q3, Q4 | YOLO on the laptop; the 0.5 s look is no longer inside the 4 s; replace the IK correction with MoveIt Servo alignment at the pre-cut pose, then a 30 mm stroke without camera feedback |
| 33, 34, 37, 38, 39 | "21 of 24 leaf cycles within 4 s", "4 s goal", "lift speed vs the 4 s rule" | Q4 (wording only) | keep the numbers (original verdicts); add "original rule, look 0.5 s inside the 4 s" and the new two-budget rule |
| 36 | Pi stack diagram, no perception | none | no change |

No slide mentions the sprayer (searched: spray, pump, valve, nozzle: no hit). Slide numbers are the order in the file.

### 5.2 Thesis sections (`docs/thesis_sections/`, same files in this branch)

| File:line | Text | Conflicts with | Suggested change |
|---|---|---|---|
| `sec_1_5.tex`:36 | table row "Treatment: Four separate tanks, diaphragm pump, solenoid valves, nozzle" | Q1 | "future hardware; disabled in the mission". The four tanks stay as mass in the CAD (35.6-47.9 kg) |
| `sec_1_5.tex`:45-47 | "Perception (NVIDIA Jetson Orin Nano) ... YOLO-Pose detector (TensorRT) ... The camera stream stays on the Jetson" | D4 | perception laptop with NVIDIA RTX 3050, CUDA; Ethernet link to the Pi |
| `sec_1_5.tex`:52 | "A micro-ROS client connected over USB serial" | code (not a decision) | custom COBS + CRC-16 serial protocol |
| `sec_1_5.tex`:53 | PWM outputs "(drive motor, servos, valves)" | Q1 | remove "valves" or mark future |
| `sec_1_5.tex`:50 | "the row-drive node" on the Pi | Q2 | add twist_mux and the DriveSegment-after-operator-acknowledgement rule |
| `sec_1_5.tex`:65-70 | figure `system_architecture.png` and caption "perception on the Jetson" (also the existing TODO at lines 61-63) | D4 | redraw from the new `.dot` (`ros_system_diagram.pdf`) |
| `sec_1_5.tex`:83, 87-90, 98-99, 118 | safe stop "valves closed"; priority level (iii) "Spraying"; figure caption; "in the integrated test ... without perception and spraying" | Q1 | spraying = disabled stub in the tree; `mission_flow.png` also shows it |
| `sec_1_5.tex`:79 | "vantage levels; ... several frames, accepted when detected in N of M frames" | Q3 | band grouping with the tilted look pose |
| `sec_1_5.tex`:113 | `CutLeaf` = MoveToPreCut, RefineTargetAtStandoff, CartesianApproach, ActuateShear, RetractToSafe | Q3 (wording) | node names may stay; describe `RefineTargetAtStandoff` as Servo alignment |
| `sec_3_3.tex`:37 | "ESP32 micro-ROS interface (robot)" | code | custom serial protocol |
| `sec_3_3.tex`:200-203, 225 | cut = look-then-move; phase 2 "re-detect the stalk, correct the cut pose with the analytic IK" | Q3 | Servo alignment at the pre-cut pose, then the blind 30 mm stroke |
| `sec_4_2.tex`:154 | "the spraying step is logged as skipped" | Q1 | still true; now by design (`spray_enabled = false`) |
| `docs/thesis_sections/scripts/mission_macros.py`:48, `tables/res_mission.tex`:4 | column "Cycle per leaf [s]" | Q4 | label it as the original (no camera) cycle |

No thesis line states a 4 s limit as text (searched). The thesis has no section yet for OctoMap, Servo or twist_mux.

### 5.3 Other documents (history, not edited)
`docs/system_architecture_review.md` (18 Jetson/TensorRT hits), `docs/REVIEW.md`, and the dated notes under `docs/rnd/2026-11-26/` and `docs/rnd/2026-12-04/` describe the Jetson or CPU perception. They are dated reviews and stay as history. Rule D1 below excludes them on purpose.

## 6. twist_mux draft (for B and Phase 2; not installed, not run)

Format verified against the installed example configs `/opt/ros/humble/share/twist_mux/config/twist_mux_topics.yaml` and `twist_mux_locks.yaml` (twist_mux 4.3.0): parameters live under `twist_mux: ros__parameters:`; each topic or lock has exactly `topic`, `timeout`, `priority` (0-255). Behaviour verified in `/opt/ros/humble/include/twist_mux/topic_handle.hpp`:

- A velocity input is masked when its timeout has expired **or its priority is strictly lower than a locked lock's priority** (`isMasked`, line 181).
- A lock is locked when its message is `true` **or it has expired** (`isLocked`, `hasExpired() || data`). The stamp starts at 0, so a lock with timeout > 0 that was never published is **locked at start-up**: no BT, no motion, not even teleop.
- With timeout 0.0 a topic or lock never expires.
- A masked message is only dropped: `callback` publishes only if `hasPriority()`. Nothing in the header publishes a zero Twist when locked (**inferred**: `twist_mux.cpp` is not installed; positive control needed in Phase 2). Then the only stop is `reference_timeout: 0.5` in `controllers.yaml` line 44, i.e. up to 0.5 s of last command, 0.1 m at 0.2 m/s (deck slide 2). So `row_drive` must send an explicit zero Twist when it stops, and the lock is for the parked state.
- The 4.3.0 node takes `geometry_msgs/Twist` (unstamped), the same as `ackermann_steering_controller ~/reference_unstamped`.

```yaml
# config/twist_mux.yaml (DRAFT, Phase 2): one file, node name "twist_mux"
twist_mux:
  ros__parameters:
    topics:
      teleop:
        topic   : /cmd_vel_teleop     # joystick or keyboard, operator in charge
        timeout : 0.5                 # s; stale teleop -> ignored (ASSUMED, matches reference_timeout)
        priority: 100
      row_drive:
        topic   : /cmd_vel_row        # DriveSegment (row_drive), only after WaitForOperatorAck
        timeout : 0.5                 # s; row_drive must publish at least 10 Hz (ASSUMED)
        priority: 50
    locks:
      hold_chassis:
        topic   : /hold_chassis       # std_msgs/Bool, published by the BT at 10 Hz (B1 board entry)
        timeout : 0.5                 # s; BT dead -> lock engages (fail safe, see start-up note above)
        priority: 255                 # above teleop (100) and row_drive (50): blocks both
```

Launch (Phase 2 sketch): start the `twist_mux` node alone, not the package launch file (that one also starts `twist_marker` and `joystick_relay.py`): `Node(package='twist_mux', executable='twist_mux', parameters=[twist_mux.yaml], remappings=[('/cmd_vel_out', '/cmd_vel')])`. The package launch file uses `cmd_vel_out` -> `twist_mux/cmd_vel` by default (verified in `launch/twist_mux_launch.py`).

Bench note: to drive by teleop without the BT, publish `ros2 topic pub -r 10 /hold_chassis std_msgs/Bool "{data: false}"`.

## 7. Proposed pass rules (DRAFT), D1..D9

Not active until the student approves them (INTERFACES.md section 5). The script below implements D1-D6; I ran it on this branch before writing the results line.

| ID | Rule | Source | Label |
|---|---|---|---|
| D1 | No "Jetson", "TensorRT" or "perception on the Pi" in `SYSTEM_OVERVIEW.md`, the `.dot` and the proposed architecture, except on lines that say dropped / not / history / superseded; dated history files are excluded | [P] decision D4 | by construction (text check) |
| D2 | `/hold_chassis`, `/cmd_vel_teleop`, `/cmd_vel_row`, `/arm_controller/joint_trajectory` appear in the overview, the `.dot` and `01_system_architecture.mmd` | [P] INTERFACES.md section 3 | by construction |
| D3 | Every "4 s" line in the overview says motor-only, original, A5-T, verdict, lift or history | [P] decision Q4 | by construction |
| D4 | Every sprayer / pump / valve line in the overview says future, stub, disabled or Q1 | [P] decision Q1 | by construction |
| D5 | Camera depths and TCP offsets in the overview equal the output of `d405_geometry.py --json` | [P] no hand-typed geometry numbers | independent (computed from the xacro) |
| D6 | The twist_mux YAML in section 6 parses, uses only the keys `topic`, `timeout`, `priority`, and the lock priority is above every topic priority | [P] twist_mux 4.3.0 examples | by construction |
| D7 | `dot -Tpng` of the `.dot` succeeds without a warning, and the committed PNG, SVG and PDF are newer than or equal to the `.dot` (check with `git log -1 --format=%ct` per file) | [P] diagram skill | by construction |
| D8 | `git diff --name-only a5-integration..a5/docs` lists only D-owned files (INTERFACES.md section 5) and nothing under `ros2_ws/src/` | [P] Phase 1 rule | independent |
| D9 | Phase 2 positive control: with `/hold_chassis` true and teleop publishing, `/cmd_vel` carries no message and the base stops within `reference_timeout`; with the lock publisher killed, the lock engages within 0.5 s | [P] twist_mux behaviour in section 6 is inferred | independent (to run in Phase 2) |

Expected weak points (stated before any run): the D1 text check passes on negated mentions by wording only (it cannot judge meaning); D9 may show that a lock engaged during motion does not stop the base faster than `reference_timeout`.

Script (`/tmp/check_docs.py` in the session; the final copy is reproduced here so the rule does not depend on a temp file):

```python
#!/usr/bin/env python3
"""DRAFT pass-rule checks D1-D6 for the A5 documentation set (read-only; run from the repo root)."""
import json, re, subprocess, sys, yaml

NEGATION = re.compile(r"dropped|not a jetson|no jetson|not tensorrt|history|superseded|❌|replaced|was:|earlier|removed", re.I)
fails = []
def lines(path): return open(path, encoding="utf-8").read().splitlines()

for path in ["docs/SYSTEM_OVERVIEW.md", "docs/architecture/ros_system_diagram.dot",
             "docs/architecture/proposed_a5/01_system_architecture.mmd"]:                                   # D1
    for n, l in enumerate(lines(path), 1):
        if re.search(r"jetson|tensorrt|yolo on the pi|perception on the pi", l, re.I) and not NEGATION.search(l):
            fails.append(f"D1 {path}:{n}: {l.strip()[:100]}")
names = ["/hold_chassis", "/cmd_vel_teleop", "/cmd_vel_row", "/arm_controller/joint_trajectory"]             # D2
for path in ["docs/SYSTEM_OVERVIEW.md", "docs/architecture/ros_system_diagram.dot",
             "docs/architecture/proposed_a5/01_system_architecture.mmd"]:
    text = open(path, encoding="utf-8").read()
    fails += [f"D2 {path}: missing {nm}" for nm in names if nm not in text]
for n, l in enumerate(lines("docs/SYSTEM_OVERVIEW.md"), 1):                                                  # D3, D4
    if re.search(r"\b4 s\b|≤ 4 s", l) and not re.search(r"motor-only|original|A5-T|verdict|lift|Resolved|was:|history|stays", l, re.I):
        fails.append(f"D3 docs/SYSTEM_OVERVIEW.md:{n}: {l.strip()[:100]}")
    if re.search(r"spray|pump|valve", l, re.I) and not re.search(r"future|stub|disabled|Q1", l, re.I):
        fails.append(f"D4 docs/SYSTEM_OVERVIEW.md:{n}: {l.strip()[:100]}")
geo = json.loads(subprocess.run([sys.executable, "docs/architecture/proposed_a5/d405_geometry.py", "--json"],
                                capture_output=True, text=True, check=True).stdout)                          # D5
text = open("docs/SYSTEM_OVERVIEW.md", encoding="utf-8").read()
for r in geo["rows"]:
    if r["label"].startswith("cut point, TCP standoff") and str(r["depth_mm"]) not in text:
        fails.append(f"D5 depth {r['depth_mm']} mm ({r['label']}) not in SYSTEM_OVERVIEW.md")
for key in ("tcp_ahead_mm", "tcp_below_mm"):
    if str(geo[key]) not in text: fails.append(f"D5 {key} {geo[key]} not in SYSTEM_OVERVIEW.md")
doc = open("docs/rnd/2026-12-05/DOCS_RECONCILIATION.md", encoding="utf-8").read()                           # D6
topics = locks = None
for b in re.findall(r"```yaml\n(.*?)```", doc, re.S):
    tm = yaml.safe_load(b).get("twist_mux", {}).get("ros__parameters", {})
    topics, locks = tm.get("topics", topics), tm.get("locks", locks)
if not topics or not locks: fails.append("D6 twist_mux topics or locks block missing")
else:
    for grp in (topics, locks):
        fails += [f"D6 {nm}: keys {sorted(v)}" for nm, v in grp.items() if set(v) != {"topic", "timeout", "priority"}]
    if max(v["priority"] for v in topics.values()) >= min(v["priority"] for v in locks.values()):
        fails.append("D6 lock priority is not above every topic priority")
print("\n".join(fails) if fails else "all checks passed"); sys.exit(1 if fails else 0)
```

Result: the first run FAILED on D5 (the 20 mm row was missing from the overview table), which also shows that the check can fail. The row was added and the second run printed "all checks passed". D7 and D8 are not in the script: D7 was done by hand (the `dot` render printed no warning for the final file) and D8 is the git command in the table.

## 8. Questions for the student

1. **Which computer is the D405 plugged into** (Pi or laptop)? The OctoMap updater needs the depth image inside `move_group` on the Pi, while YOLO and the petiole fit run on the laptop. This decides the cabling and the Ethernet bandwidth. D drew the camera in the laptop cluster, as the proposed architecture does.
2. **OctoMap on the Pi 4:** the 2026-11-26 synthesis advised against it for CPU reasons. Do you accept measuring the load in Phase 2 first and keeping the option to limit the update rate or resolution?
3. **Motor-only gate and the look term.** The original 4 s contained a 0.5 s look. Q4 keeps 4 s for the motor part only. That is 0.5 s looser than the original motor part (3.5 s). Keep 4.0 s (as written in A5-T), or keep 3.5 s?
4. **Where does Servo alignment time count?** D assumed in the camera-included budget (10 s / 15 s), not in the 4 s. Confirm.
5. **twist_mux lock behaviour:** the lock with a timeout engages when the BT process dies, which also blocks teleop at start-up until the BT (or a bench publisher) runs. Accept this fail-safe, or do you want teleop allowed when the BT is absent?
6. **Deck and thesis edits** in section 5: approve the list (or parts of it) so a later step can apply them. Should the thesis figure `system_architecture.png` be redrawn from the new `.dot`?
7. **xacro comment "NEMA11 direct drive"** (finding 1): change to "MG995 servo"? (comment only.)
