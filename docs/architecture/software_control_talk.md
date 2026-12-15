# Software and control: 3-minute talk

**1. The stack (15 s)**
Our software runs on ROS 2 Humble, split across three computers. A GPU computer runs perception, a Raspberry Pi 4 runs decisions, planning and control, and two ESP32 microcontrollers run the motors, one for the arm and one for the base.

**2. Perception (20 s)**
The wrist depth camera feeds a YOLO pose node that finds diseased leaflets. A cut-point estimator fits the stem and the leaf stalk as cylinders with RANSAC on the depth data, and publishes 3D cut targets with their approach direction.

**3. Decisions (25 s)**
The mission runs in a BehaviorTree.CPP executor. At the top, a reactive sequence re-checks the safety supervisor's 50 Hz status on every tick. If it fails, the mission is halted and the safe-stop subtree runs. The tree itself never moves anything: it sends action goals to the arm server, the shear controller and the base driver.

**4. Planning and solvers (45 s)**
The arm server is our own action server in front of MoveIt.
- Goal poses come from our analytic IK plugin inside MoveIt: a closed-form solver for the 4-DOF arm that returns both elbow solutions in about 36 microseconds.
- For transit moves, OMPL RRT-Connect plans a collision-free path and CHOMP smooths it. The timing comes from our Jacobian solver with damped least squares, which keeps every joint within 1.5 rad/s and 2 rad/s², even near the singularity.
- The 30 mm cutting stroke is a Pilz LIN straight line, or our damped-least-squares line if Pilz would exceed an acceleration limit.
- Collisions are checked against an OctoMap built from the camera's depth images. Only during the stroke may the shear touch the plant.

**5. Fine alignment and hand-over (25 s)**
At the pre-cut point, MoveIt Servo corrects the last millimetres until the error stays under 1.2 mm for four frames. Servo and the planner must never drive the arm at the same time. So before every planned move, the server pauses Servo, waits for silence, and checks that the arm is at rest.

**6. ros2_control and firmware (40 s)**
Everything ends in the controller manager at 100 Hz:
- a joint trajectory controller for the arm;
- a gripper controller for the shear;
- an Ackermann controller for the base, fed through twist_mux, which ranks wheel lock, then joystick, then automatic driving.

Our hardware plugin sends each set-point over serial with a CRC check, time-stamped to execute 30 ms later on a synchronised clock. Each ESP32's 1 kHz loop interpolates the set-points, limits speed and acceleration, corrects lost stepper steps from the encoders, and stops everything if commands stop for 200 ms.

**Close (10 s)**
The same nodes and controllers run unchanged against our MuJoCo simulation, where the latest full run cut 12 of 12 leaves with no safe stops.
