#!/bin/bash
# Fault table campaign (sim_results/fault_injection/RULES.md). usage: campaign.sh "F1:10 F2:10 ..." [seed]
PLAN=$1; SEED=${2:-1}; T=/home/ahmednouh/Assem6_urdf/.claude/worktrees/a5-integration/ros2_ws/tools/fault_injection; RUNS=$HOME/.ros/a5_runs; i=0
for item in $PLAN; do f=${item%%:*}; nrep=${item##*:}
  for k in $(seq 1 $nrep); do i=$((i + 1)); name=fi_${f}_$k; [ -f $RUNS/$name/inject.json ] && continue; rm -rf "/home/ahmednouh/.ros/a5_runs/${name:?}"   # literal prefix: never more than this one run
    delay=$(python3 -c "import random; random.seed($SEED * 1000 + $i); print(round(random.uniform(20, 150), 1))")
    bash ~/handoffs/run_a5_live.sh $name 8 headless:=true perception:=gt operator:=auto > $RUNS/$name.out 2>&1 &
    for w in $(seq 1 120); do grep -qs "ready gate passed" $RUNS/$name/launch.log && break; sleep 2; done
    ( set +u; unset AMENT_PREFIX_PATH PYTHONPATH; source /opt/ros/humble/setup.bash; source $HOME/mujoco_ws/install/local_setup.bash; source $T/../../install/setup.bash; export ROS_DOMAIN_ID=81
      timeout 300 python3 $T/inject.py $f $RUNS/$name $delay ) >> $RUNS/$name.out 2>&1
    { [ $f = F6 ] || [ $f = F10 ]; } && sleep 70; sleep 20; touch $RUNS/$name/STOP_REQUEST; wait
    D="/home/ahmednouh/.ros/a5_runs/${name:?}"; rm -rf "$D/leaf_cut.bin" "$D/leaf_cut.mjcf.xml" "$D/model"; sleep 15   # logs kept (report inputs); model copies 133 MB each
  done
done
touch $RUNS/FI_DONE
