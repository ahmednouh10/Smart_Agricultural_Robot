# Desk test of the real robot's mission launch: pass rules

**Written 2026-12-22, after one short trial (stopped at 85 s by its own time limit, it found the servo_init fault) and before the result of the two runs below was known.**

Tool: `tools/real_robot/desk_test.py`. Tested: `real_mission.launch.py` UNCHANGED over the real serial path (pseudo-terminal), the plugin, controllers, MoveIt, Servo, camera program with best.pt, base executive, BT.
**Stand-ins:** the ESP32 (its firmware core with ideal motors, not homed at the start) and the camera (an empty aisle: grey pictures, no plants). The operator's answers come from the tool.

| Rule | What | Pass |
|---|---|---|
| D1 | the mission starts by itself with an arm that has no position | BT prompt START ROW appears, no gate timeout |
| D2 | the arm is homed only after the operator's ack | `homing` is seen after the ack, never before |
| D3 | a whole row of 2 stops ends | "row complete", 32 bands logged (8 heights x 2 sides x 2 stops), no safe stop |
| D4 | it drives between the stops | wheel odometry within 10 mm of the asked distance (ideal motors: by construction, checks the software only) |
| D5 | nothing is cut in an empty aisle | no `shear_close_cmd` |
| D6 | cable pulled during the first stop | safe stop, the link comes back in HOLD (`enabled` 0) without a restart of the program, the arm has no position (the board restarted) |
| D7 | after "reset" the row is finished | new homing, "row complete" |

**What this cannot show:** plants, cutting, the D405, the homing routine of the real ESP32 (the fake one takes 0.3 s), motor behaviour, timing on the Raspberry Pi, hardware safety.
