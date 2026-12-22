# Second review of the greenhouse robot software (2026-12-22)

Scope: branch `step6-camera-mission`, code reading plus the logs of the camera missions real_c1 to real_c17 (all SIMULATION). No hardware and no new mission was run.
Everything below is software evidence. It does not show that the real robot is safe to power.

## 1. Bugs fixed, each with a test

"Red" = the new test failed on the old code. "Guard" = the fault was found by reading, the test only protects the fix.

| # | Fault | What could happen | Fix | Test |
|---|---|---|---|---|
| 1 | Step-loss fault moved the step target | burst of steps in one tick | the fault is bookkeeping only | red |
| 2 | Homing request survived E-stop and HOLD | arm homes by itself after the release | the stop ends the homing for good | red |
| 3 | Rolling backwards counted as progress | wrong station | signed distance | red |
| 4 | Real robot had no controller for enable / hold / homing / clear fault | mission cannot command the ESP32 | new `ModeRequestController`, started by `real.launch.py` | red |
| 5 | Lost homing command looked successful | arm moves without a homing | homing must be seen within 2 s | red |
| 6 | Jammed shear counted as a cut | arm pulls on the plant | only "closed" is a cut; every arm motion first opens jaws that may hold a stalk; not open in 3 s = safe stop | red (timeout, halt, abort), plain jam: first fix |
| 7 | Wait timer of the alignment never reset | needless safe stop | reset at every end | red |
| 8 | No low-battery stop | battery runs flat in the row | `BatteryOk` before each leaf and each drive: 11.0 V for 5 s (ASSUMED) | red |
| 9 | Station number not reset after a row | next row starts at the wrong station | reset; the prompt names the station | red |
| 10 | **Arm drove to its old target after an E-stop or homing** | shoulder moved 0.176 rad by itself in the test | plugin holds all four joints until a new plan starts where they are | red |
| 11 | **A long broken serial frame wrote past the buffer** | memory error in the driver | length checks in `cobs_decode` | red |
| 12 | Approach did not check that the jaws are open | closed blade pushed into the stalk | approach waits for "open" | red |
| 13 | A timed-out arm goal freed the arm while it could still move | two motions at once | arm stays "cancelling" until the goal has ended | red |
| 14 | Silent camera program looked like "no sick leaf left" | sick plants reported as done | silence = fault, safe stop | red |
| 15 | Failed window look after a good cut blacklisted the leaf | wrong record | the look cannot fail the cut | red |
| 16 | One lost `list_controllers` answer locked the safety supervisor | robot "unhealthy" until a restart | asked again after 3 s | red |
| 17 | Camera pose history had no age limit | picture placed with an old pose | older than 0.5 s = new picture | red |
| 18 | Live target waited 1.0 s, a picture takes 0.95 s (median) | real_c17 lost 169 of 315 pictures | 2.0 s | red |
| 19 | Log: wall time rounded to 10 000 s, text not escaped; time stamp could have a full second of nanoseconds | logs not usable for timing | fixed | red |

Fix 18 changes the camera behaviour. Missions after it are not directly comparable with real_c1 to real_c17.

## 2. What the mission logs say (simulation, 17 missions)

- Shear closing time has two groups: 0.10-0.16 s (12 closes) and 1.01-1.91 s (24 closes). Compared with the simulator's truth: long = a sick leaf fell, short = none fell, 36 of 36. **Corrected the same day:** the short ones are not "nothing between the jaws". Nine of the wrong closings lie within 0.5-1.7 mm of a HEALTHY stalk, which the simulator draws without resistance. On a real plant they are slow cuts of a healthy leaf.
- First look after a cut: 35 looks, none saw the place. The second look decides. *(Corrected: 36 was a wrong count. Exact numbers: `sim_results/a5_camera_real/waits/SUMMARY.md`.)*
- Fine alignment: 24 of 60 never saw the stalk. *(Corrected from "24 of 57".)* They do not fail: with `align_unseen` the robot cuts on the point of the close-up.
- real_c17: 4 of 12 sick leaves cut, 2 wrong stalks, 53-259 s per leaf. The target for a camera leaf is 10 s, at most 15 s.
- 4 of 12 has a 95 % interval of 10-65 %: one mission cannot show that a change helped.

## 3. Open points (not fixed)

- **Done, section 5.** No launch file runs a whole mission on the real robot (`real.launch.py` starts no row drive, no safety supervisor, no camera program).
- **Done, section 5.** A lost serial link needs a restart of the hardware component. Nothing reconnects.
- The real shear has no sensor: "closed" is only the commanded angle, a jam cannot be seen.
- **Done, section 5.** `battery_v` starts at 12.6 V in the firmware core: a sensor that is not connected looks like a full battery.
- `FitWorker.call` has no time limit while the camera program holds its lock.
- `clamp_replay_131_trajectories` still fails (known, accepted: reviewer decision A6). Same output before and after these fixes.
- Two MuJoCo versions are installed (3.12.0 in /opt/ros, 4.0.1 in ~/mujoco_ws). Source `~/mujoco_ws/install/setup.bash` BEFORE the first build, or CMake keeps the wrong one.

## 4. New recommendations

1. Use the closing time as a "did I cut anything?" check. On the real robot: a current sensor on the shear servo, which also shows a jam. *(Built, but switched off, see the correction in section 2: the simulator would give away wrong stalks.)*
2. Skip the first look after the cut.
3. Give up earlier in the fine alignment and go to the next angle.
4. Build a fixed test set from the saved close-ups and score every perception change on it, before a mission.
5. Report wrong cuts per right cut next to the number of leaves cut.
6. Write the mission launch for the real robot now and run it against the fake ESP32.
7. Make the firmware send "battery not measured" until the first real reading.
8. Let the hardware plugin reconnect after a lost link, always into HOLD.

## 5. What was done with the recommendations (same day, after the commit of the fixes)

No simulated mission and no hardware run with any of this. Software evidence only.

| # | State | What exists now | Evidence |
|---|---|---|---|
| 1 | **built, switched off** | the time of every closing is logged (`shear_load`); `ShearNotEmpty` in the tree; `shear_empty_close_s:=0.5` switches it on for diagnosis | my reading of the logs was wrong (section 2): the simulator would tell the robot "wrong stalk" |
| 2 | done | camera missions: one look after a cut, from the view that showed the stalk | unit tests; rule W2 for the next mission |
| 3 | done | alignment stops waiting after 5 s without a first sight of the stalk | log estimate in `sim_results/a5_camera_real/waits/SUMMARY.md`; rule W3 |
| 4 | done | `tools/cut_point_set/cut_point_set.py`: 81 simulated records (27 stops, 9 greenhouses) with checksums, and the 24 marked stalks of the real recording. The pictures existed only in a temporary folder; now in `~/datasets/cut_point_set_v1` | same outcome as the saved results in 60 of 60 records that had one; real photos 24 of 24 identical |
| 5 | done | mission report starts with wrong and right cuts and their 95 % intervals; all missions in `sim_results/a5_camera/CUTS.md` | unit tests |
| 6 | done | `real_mission.launch.py`: same tree and numbers as the simulated camera mission, no stand-in, no switch that turns a guard off | `sim_results/real_mission_desk/` |
| 7 | done | battery is "not a number" until it was measured | unit tests |
| 8 | done | `link_keeper` + `on_error()`: a lost link comes back by itself, always in HOLD | cable test on the real launch file |

**Faults found while doing it, all fixed with a test:**
- After the USB cable was pulled the status topic went on saying "link ok, enabled": Humble does not stop the controllers after a hardware error. The safety supervisor would have called the robot healthy.
- A robot that came back after a lost link would have been ENABLED at once, also by a request that was sent during the outage.
- `ready_gate` waited for an arm position. The real arm has none at power-up, so the mission would never have started.
- `servo_init` gave up after 5 s. When everything starts at once, Servo needs longer, and it was then never paused at the start.

**Two of the project's own tests were unreliable, both corrected:**
- The simulated action servers of the BT tests answered "goal unknown" now and then. Under the same load 14 of 14 runs had it before, 0 of 14 after. The real servers do not work that way (one request at a time, or Python servers that store the goal before they answer).
- The test of the mode requests sent its first request 20-120 ms before the controller listened.

**Desk test: 7 of 7 rules** (`sim_results/real_mission_desk/SUMMARY.md`): a row of 2 stops with an empty aisle, and a cable pulled during a stop. No plant, no camera, no robot.

**Trial G (route check) on the full simulated set:** see `sim_results/cut_point_set/SUMMARY.md`. All cuts of healthy leaves are gone and bad cuts are halved, for two right cuts less. These greenhouses were used before, so this is not a new proof.
The student decides whether G is switched on.
