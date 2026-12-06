# Software and control: 3-minute talk

**1. The stack (20 s)**
Our software runs on ROS 2 Humble, split across three computers. A GPU computer runs perception. A Raspberry Pi 4 runs the decision-making, the planning and the control loop. An ESP32 microcontroller runs the motors.

**2. Perception nodes (25 s)**
The wrist depth camera publishes colour and depth images. The leaf-detector node runs a YOLO pose model that finds diseased leaflets and their base points. The cut-point estimator fits the stem and the leaf stalk as cylinders with RANSAC on the depth data. It publishes 3D cut targets, with the approach direction, on a topic.

**3. Decision layer (30 s)**
The mission runs in a BehaviorTree.CPP executor. The top of the tree is a reactive sequence. A safety condition is re-checked on every tick against the safety supervisor's status topic at 50 Hz. If it fails, the mission branch is halted and the safe-stop subtree runs. The tree never moves the arm itself. It sends action goals to the arm server, to the shear controller and to the base driver.

**4. Motion planning and solvers (55 s)**
The arm server is our own action server in front of MoveIt.
- **Goal poses:** our analytic IK plugin, loaded inside MoveIt. It is a closed-form solver for this 4-DOF arm (x, y, z and wrist pitch) that returns both elbow solutions in about 36 microseconds.
- **Transit moves:** MoveIt plans the collision-free path with OMPL RRT-Connect, and CHOMP smooths it. We take only the path from MoveIt. The timing comes from our Jacobian solver with damped least squares, which keeps every joint within 1.5 rad/s and 2 rad/s², even near the stretched-arm singularity.
- **The 30 mm cutting stroke:** a straight line from MoveIt's Pilz LIN planner. If that line would push a joint past its acceleration limit, the server switches to the damped-least-squares line instead.
- **Collision world:** an OctoMap built from the wrist camera's depth images, with a self-filter that removes the robot's own body. During the stroke only, the allowed-collision matrix lets the shear touch the plant.

**5. Fine alignment and the hand-over (30 s)**
At the pre-cut point, MoveIt Servo takes over. The tree turns the re-measured stalk position into small Cartesian corrections until the error stays under 1.2 mm for four frames. Servo and planned motion must never command the arm at the same time. So before every planned move, the server pauses Servo, waits until Servo has stopped publishing, and checks that the arm is at rest.

**6. ros2_control and the firmware (40 s)**
All of this ends in ros2_control. The controller manager runs at 100 Hz with:
- a joint trajectory controller for the arm, with tuned PID gains in simulation and position-plus-velocity commands on the real steppers;
- a gripper action controller for the shear;
- an Ackermann steering controller for the base, fed through twist_mux, whose priority is wheel lock, then joystick, then automatic driving;
- a joint-state broadcaster.

Our hardware-interface plugin sends each set-point over USB serial in COBS frames with a CRC-16 check, time-stamped to execute 30 ms later on a synchronised clock. On the ESP32, a 1 kHz loop interpolates the set-points, limits speed and acceleration, corrects lost stepper steps with the encoders, and stops everything if no command arrives for 200 ms. The drive motor runs a speed PID, and the steering stepper follows a trapezoidal profile with PD control.

**Close (10 s)**
The same nodes, planners and controllers run unchanged against the MuJoCo simulation. In the latest full run, the robot cut 12 of 12 leaves with no safe stops.
