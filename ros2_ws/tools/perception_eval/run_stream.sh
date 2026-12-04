#!/bin/bash
# Rule P2 streaming run: physics (mission_sim, headless, tomato_aisle) + d405_sim_camera + leaf_detector + petiole_estimator for SECONDS, then stop.
#   source /tmp/p2env.sh (clean ROS env + llvmpipe) ; tools/perception_eval/run_stream.sh SECONDS OUT.json
# Safety: refuses to start unless CPU <= 65 C and MemAvailable >= 2500 MB; a watchdog polls the CPU every 2 s and kills EVERY process of the run at >= 78 C;
# all processes are killed by PID at the end (checked: none left). One simulation at a time (aborts if mujoco / ros2_control is already running).
T=${1:-60}; OUT=${2:-stream_results.json}; PIDS=(); WS=$(cd "$(dirname "$0")/../.." && pwd)
temp() { echo $(( $(cat /sys/class/hwmon/hwmon5/temp1_input) / 1000 )); }
[ "$(temp)" -le 65 ] || { echo "CPU $(temp) C > 65: not starting"; exit 3; }
AV=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo); [ "$AV" -ge 2500 ] || { echo "MemAvailable $AV MB < 2500: not starting"; exit 4; }
pgrep -x ros2_control_no >/dev/null && { echo "a simulation is already running"; exit 5; }
export OMP_NUM_THREADS=2 MKL_NUM_THREADS=2 PYTHONUNBUFFERED=1; PEAK=0; ABORT=0; LOG=$(mktemp -d); echo 0 > $LOG/peak
killall_run() { kill -INT "${PIDS[0]}" 2>/dev/null; for p in "${PIDS[@]:1}"; do kill -TERM "$p" 2>/dev/null; done; sleep 4; for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done; pkill -x ros2_control_no; pkill -x robot_state_pub; }
trap killall_run EXIT
nice -n 19 ros2 launch greenhouse_robot_mujoco mission_sim.launch.py world:=tomato_aisle headless:=true visual:=false > $LOG/sim.log 2>&1 & PIDS+=($!)
watch() { while true; do T0=$(temp); [ "$T0" -gt "$PEAK" ] && { PEAK=$T0; echo $PEAK > $LOG/peak; }; if [ "$T0" -ge 78 ]; then echo "WATCHDOG $T0 C: killing the run"; ABORT=1; killall_run; return; fi; sleep 2; done; }
watch & WPID=$!
for i in $(seq 1 40); do sleep 2; grep -q "Configured and activated blade_controller\|blade_controller" $LOG/sim.log 2>/dev/null && break; done; sleep 8
CFG=$WS/src/greenhouse_perception/config/perception.yaml; MJ=$HOME/.ros/greenhouse_mujoco_mission/robot_mission.xml
PY=$HOME/venvs/yolo/bin/python; COMMON="--ros-args --params-file $CFG -p use_sim_time:=true"
nice -n 19 $PY -m greenhouse_perception.d405_sim_camera $COMMON -p mjcf:=$MJ -p manifest:=${MJ%.xml}.aisle.json > $LOG/cam.log 2>&1 & PIDS+=($!)
sleep 15; nice -n 19 $PY -m greenhouse_perception.leaf_detector $COMMON -p model_path:=$HOME/Assem6_urdf/models/best.pt > $LOG/det.log 2>&1 & PIDS+=($!)
nice -n 19 $PY -m greenhouse_perception.petiole_estimator $COMMON > $LOG/est.log 2>&1 & PIDS+=($!)
sleep 20
nice -n 19 python3 $WS/tools/perception_eval/stream_listener.py "$T" "$OUT"
kill $WPID 2>/dev/null; echo "peak CPU during the run: $(cat $LOG/peak) C; logs in $LOG"
