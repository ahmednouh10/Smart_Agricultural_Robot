#!/usr/bin/env bash
# One case: teleop_sim.launch.py (headless, own process group, ROS_DOMAIN_ID 65, private ROS_HOME so the generated
# MJCF does not collide with other simulations) + run_scenario.py; then stops ONLY its own process group.
# Usage: run_case.sh <drive|steer> <empty|full> [steering=linkage]
set +u
SCEN=$1; TANK=$2; STEER=${3:-linkage}
WS=/home/ahmednouh/Assem6_urdf/ros2_ws
OUT=$WS/sim_results/mujoco_base/raw; mkdir -p "$OUT"
export ROS_DOMAIN_ID=65
export ROS_HOME=/tmp/mjbase_agent2_ros_home; mkdir -p "$ROS_HOME"
source /opt/ros/humble/setup.bash; source ~/mujoco_ws/install/setup.bash; source $WS/install/setup.bash
LOG=$OUT/${SCEN}_${TANK}_launch.log
setsid ros2 launch greenhouse_robot_mujoco teleop_sim.launch.py tank:=$TANK headless:=true plot:=false visual:=false \
  steering:=$STEER > "$LOG" 2>&1 &
LPID=$!
PGID=$(ps -o pgid= -p $LPID | tr -d ' ')
echo "launch pid $LPID pgid $PGID" | tee "$OUT/${SCEN}_${TANK}.pgid"
export MJB_TANK=$TANK MJB_MJCF=$ROS_HOME/greenhouse_mujoco/robot_${TANK}.xml
# wait for the controllers to be active
for i in $(seq 1 120); do grep -q "Configured and activated.*ackermann_steering_controller" "$LOG" && break; sleep 1; done
grep -q "Configured and activated.*ackermann_steering_controller" "$LOG" || echo "WARNING: controller activation not seen in $LOG"
sha256sum "$MJB_MJCF" > "$OUT/${SCEN}_${TANK}.mjcf.sha256" 2>/dev/null
cp "$MJB_MJCF" "$OUT/${SCEN}_${TANK}.xml" 2>/dev/null; cp "${MJB_MJCF%.xml}.linkage.json" "$OUT/${SCEN}_${TANK}.linkage.json" 2>/dev/null
timeout 1800 python3 $WS/tools/mujoco_base/run_scenario.py "$SCEN" "$OUT/${SCEN}_${TANK}.npz" 2>&1 | tee "$OUT/${SCEN}_${TANK}_scenario.log"
kill -INT -- -$PGID 2>/dev/null; sleep 5; kill -KILL -- -$PGID 2>/dev/null
echo "done $SCEN $TANK"
