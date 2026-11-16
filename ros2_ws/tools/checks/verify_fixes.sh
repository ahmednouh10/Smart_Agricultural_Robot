#!/bin/bash
cd /home/ahmednouh/Assem6_urdf/ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
T=${TMPDIR:-/tmp}; HERE=$(cd "$(dirname "$0")" && pwd)
LAUNCH="^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch greenhouse_robot_bringup sim.launch.py"
pgrep -x gzserver && { echo "ABORT: gazebo already running"; exit 1; }
ros2 launch greenhouse_robot_bringup sim.launch.py mode:=effort gui:=false world:=$PWD/sim_results/stage_a/arm_bench.world > $T/vf_sim1.log 2>&1 &
for i in $(seq 1 60); do n=$(ros2 control list_controllers 2>/dev/null | grep -c active); [ "$n" -ge 5 ] && break; sleep 3; done
echo "STEP sim up: $n controllers active"
echo "STEP live params (runtime provenance):"
for j in shoulder_joint elbow_joint; do for c in trajectory goal; do echo "  $j.$c = $(ros2 param get /arm_controller constraints.$j.$c 2>&1 | tail -1)"; done; done
echo "STEP (a) second launch while one runs (expect refusal):"
timeout 60 ros2 launch greenhouse_robot_bringup sim.launch.py mode:=effort gui:=false world:=$PWD/sim_results/stage_a/arm_bench.world > $T/vf_sim2.log 2>&1; echo "  exit code $?"
grep -o "gzserver already running[^.]*" $T/vf_sim2.log | head -1 | sed 's/^/  /'
echo "  gzserver count after refused launch: $(pgrep -xc gzserver)"
echo "STEP (b) tolerance check, M3d-cal trajectories:"
timeout 900 python3 -u $HERE/tol_check.py 3,1,2,4,5,6,7,8,9,10,0,12,18,20 2>&1 | grep -E "^TOL|Traceback|Error" | sed 's/^/  /'
echo "STEP (d) kill gzserver, expect the whole launch to shut down:"
pkill -9 -x gzserver; sleep 15
echo "  launch processes left: $(pgrep -fc "$LAUNCH")  robot_state_publisher left: $(pgrep -xc robot_state_pub)"
grep -o "gzserver.*exited with code[^']*" $T/vf_sim1.log | head -1 | sed 's/^/  /'
pkill -9 -f "$LAUNCH"; pkill -9 -x robot_state_pub; echo VFDONE
