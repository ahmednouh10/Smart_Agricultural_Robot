# greenhouse_esp32_sim

The two simulated ESP32s (arm, base) for roadmap step 3: the shared firmware core, honest stepper / servo / DC-drive models and MuJoCo behind a
pseudo-terminal that speaks the real serial protocol. Design and rules: `docs/rnd/2026-11-26/STEP3_DESIGN.md`,
`ros2_ws/sim_results/mujoco_deployable/RULES.md`.

    export ROS_DOMAIN_ID=80                       # fixed for all campaign runs
    ros2 launch greenhouse_esp32_sim deployable_sim.launch.py [world:=flat|greenhouse|tomato_aisle] [monitor:=true]

## flow_monitor: live data-flow window

A window (tkinter canvas, CPU only, about 5 Hz) that shows the data flow of the running stack: rig, the four controllers,
controller_manager + GreenhouseRobotSystem, the serial link, the ESP32 firmware core and one box per motor (lift, shoulder, elbow,
steering nut, wrist, shear, drive).

    ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor             # in a second terminal, any time (needs DISPLAY)
    ros2 launch greenhouse_esp32_sim deployable_sim.launch.py monitor:=true  # opens it with the simulation (default false)
    python3 ros2_ws/tools/mujoco_deployable/monitor_demo.py --monitor                # short arm + drive demo with the window open
    ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor --png out.png --png-after 4   # one headless frame (PIL), no window
    ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor --dump 5     # measured topic rates as text

![flow_monitor](../../../docs/architecture/flow_monitor.png)

- **Arrows** carry the measured rate (Hz) of `/joint_states`, `/cmd_vel`, `/odom` and `/arm_controller/controller_state`, the action goal
  events (active / ok / aborted, from the `_action/status` topics) and the serial COMMAND / STATE frames per second in each direction
  with the bad-frame count. Colour and thickness show health: green = OK, amber = degraded (rate 50-90 % of nominal, bad frames,
  stepper above 80 % of T_po), red = stale (no message for 1 s), failed (link_ok = 0, slip, E-stop, fault) or an aborted goal, grey dashed = idle.
- **Status panel:** link_ok, enabled, E-stop, watchdog, fault code, position_valid arm / steer, homing, battery, queue depth, clamp_count
  with its rate, the clamp mask (axes that clamped in the last 1.5 s), resync count, clock offset, link delay, RTF, physics lag, CPU
  temperature (hwmon k10temp; on this laptop `thermal_zone0` is the WiFi chip).
- **Per-axis columns:** commanded, reported and truth position (bars between the URDF joint limits), the two errors truth - cmd and
  rep - truth against the approved gates (2 mm / 1 deg), stepper torque as a percentage of T_po(w) and slips, drive duty and motor torque.
  The steering axis is shown through the right kingpin angle (the Pi sees kingpins, the motor moves the nut).

Where the numbers come from. **Pi side**, available on the real robot: the topics above, `/dynamic_joint_states` (Humble's joint_state_broadcaster
DOES carry the 15 `esp32/*` GPIO state interfaces: link_ok, enabled, estop, watchdog, fault, fault_code, position_valid_arm/steer, homing,
queue_depth, clamp_count, clamp_axes, clock_offset_us, link_delay_us, battery_v), `/robot_description` (limits). **Simulator side**, labelled
`(sim)`: `/sim_truth/diag` (RTF, lag, resync, serial frame counters, bad frames, T_po, slips, drive duty and torque, true kingpins) and
`/sim_truth/joint_states` (truth). On the robot these need a Pi-side status publisher (roadmap step 5/7): the STATE frame carries no frame
counters, resync count or torque estimate today. `GreenhouseRobotSystem` and the deployed configuration are not touched.

Cost (measured, RULES V4): the window uses about 10 % of one core and does not change RTF (1.00) or the physics lag (max 1 ms);
the subscriptions are best-effort and mostly raw, drained in 25 ms batches. Closing the window does not stop the run.

## Layout of /sim_truth/diag (Float64MultiArray)

0 rtf, 1 lag_ms, 2 ticks, 3-6 slips (lift, shoulder, elbow, nut), 7-10 max load ratio, 11 clamp count, 12 resync count, 13 fault code,
14 sim time, 15 bad frames, 16 COMMAND frames received, 17 STATE frames sent (cumulative), 18-21 T_po(w) of the four steppers [N m],
22 drive duty, 23 drive motor torque [N m], 24-25 true kingpin angle right / left [rad], 26 duty reversals, 27 wheel-count reversals, 28 sum duty^2 per tick, 29 max base displacement [m].
