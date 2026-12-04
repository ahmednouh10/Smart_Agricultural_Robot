#!/bin/bash
# One-leaf demo, live part: physics (mission_sim, headless, tomato_aisle, leaf_cut recorder on) + the live client demo_live.py.
#   source /tmp/p2env.sh ; tools/perception_demo/run_demo.sh MIRROR_MJCF OUT_DIR [LEAF]
# Safety (laptop rules): starts only at CPU <= 65 C and MemAvailable >= 2500 MB; a watchdog polls every 2 s, SIGSTOPs every process of the run at >= 78 C until <= 65 C
# (killed if paused > 5 min or GPU >= 85 C); everything is killed by PID at the end. One simulation at a time.
MJ=${1:?mirror mjcf}; OUT=${2:?out dir}; LEAF=${3:-a2_L1}; PIDS=(); WS=$(cd "$(dirname "$0")/../.." && pwd); mkdir -p "$OUT"
temp() { echo $(( $(cat /sys/class/hwmon/hwmon5/temp1_input) / 1000 )); }
for i in $(seq 1 90); do [ "$(temp)" -le 58 ] && break; sleep 5; done
[ "$(temp)" -le 65 ] || { echo "CPU $(temp) C > 65: not starting"; exit 3; }
AV=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo); [ "$AV" -ge 2500 ] || { echo "MemAvailable $AV MB < 2500: not starting"; exit 4; }
pgrep -x ros2_control_no >/dev/null && { echo "a simulation is already running"; exit 5; }
export OMP_NUM_THREADS=2 MKL_NUM_THREADS=2 PYTHONUNBUFFERED=1 LEAF_CUT_RECORD=$OUT/rec; PEAK=0; GPEAK=0
killall_run() { kill -INT "${PIDS[0]}" 2>/dev/null; for p in "${PIDS[@]:1}"; do kill -TERM "$p" 2>/dev/null; done; sleep 5; for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done; pkill -x ros2_control_no; pkill -x robot_state_pub; }
trap killall_run EXIT
taskset -c 0-2 nice -n 19 ros2 launch greenhouse_robot_mujoco mission_sim.launch.py world:=tomato_aisle headless:=true visual:=false initial_keyframe:=stow > $OUT/sim.log 2>&1 & PIDS+=($!)
gtemp() { nvidia-smi --query-gpu=temperature.gpu --format=csv,noheader,nounits | head -1; }
desc() { for c in $(pgrep -P "$1"); do echo $c; desc $c; done; }
allp() { for p in "${PIDS[@]}"; do echo $p; desc $p; done; }
watch() { while true; do T0=$(temp); G0=$(gtemp); [ "$T0" -gt "$PEAK" ] && { PEAK=$T0; echo $PEAK > $OUT/peak_cpu; }; [ "$G0" -gt "$GPEAK" ] && { GPEAK=$G0; echo $GPEAK > $OUT/peak_gpu; }
  if [ "$G0" -ge 85 ]; then echo "WATCHDOG GPU $G0 C: killing the run" >> $OUT/watchdog.log; killall_run; return; fi
  if [ "$T0" -ge 78 ]; then echo "pause at $T0 C" >> $OUT/watchdog.log; for p in $(allp); do kill -STOP $p 2>/dev/null; done; N=0
    while [ "$(temp)" -gt 65 ]; do sleep 2; N=$((N+1)); [ $N -gt 150 ] && { echo "WATCHDOG: > 5 min hot, killing" >> $OUT/watchdog.log; killall_run; return; }; done; for p in $(allp); do kill -CONT $p 2>/dev/null; done; echo "resumed at $(temp) C" >> $OUT/watchdog.log; fi
  sleep 2; done; }
echo 0 > $OUT/peak_cpu; echo 0 > $OUT/peak_gpu; watch & WPID=$!
for i in $(seq 1 60); do sleep 2; grep -q "blade_controller" $OUT/sim.log 2>/dev/null && break; done; sleep 8
PY=$HOME/venvs/yolo/bin/python
taskset -c 3-6 nice -n 19 $PY $WS/tools/perception_demo/demo_live.py $MJ $OUT/events.json --leaf $LEAF > $OUT/client.log 2>&1; RC=$?
sleep 2; kill $WPID 2>/dev/null; echo "client exit $RC; peak CPU $(cat $OUT/peak_cpu) C; peak GPU $(cat $OUT/peak_gpu) C; pauses $(grep -c '^pause' $OUT/watchdog.log 2>/dev/null || echo 0)"
