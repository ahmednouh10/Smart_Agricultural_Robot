#!/bin/bash
# A5 Phase 2 build guard (laptop safety, memory "laptop thermal crash 2026-12-04"). Several agents in separate worktrees share it:
#  - ONE heavy job at a time on this laptop (flock on a shared lock file);
#  - start only at CPU <= 65 C (k10temp);
#  - 1 make job, 1 colcon worker;
#  - watchdog every 2 s: CPU >= 78 C -> freeze the job (SIGSTOP to its process group), resume at <= 65 C (SIGCONT); peak logged.
# Measured 2026-12-05: greenhouse_interfaces alone with -j2 heated the CPU from 52 C to 76 C in 36 s, hence -j1 + watchdog.
# Usage (from the ros2_ws of your worktree, after sourcing /opt/ros/humble/setup.bash):
#   tools/a5_build_guard.sh colcon build --packages-select <pkg>
#   tools/a5_build_guard.sh colcon test --packages-select <pkg>
set -u
LOCK=/home/ahmednouh/.claude/jobs/1f25b3b8/tmp/a5_build.lock
START_MAX_C=${START_MAX_C:-65}; FREEZE_C=${FREEZE_C:-78}; RESUME_C=${RESUME_C:-65}
temp() { for d in /sys/class/hwmon/hwmon*; do [ "$(cat "$d/name" 2>/dev/null)" = k10temp ] && { echo $(( $(cat "$d/temp1_input") / 1000 )); return; }; done; echo 999; }
exec 9>"$LOCK"
echo "[a5_build_guard] waiting for the build lock..." >&2
flock 9
while t=$(temp); [ "$t" -gt "$START_MAX_C" ]; do echo "[a5_build_guard] CPU ${t} C > ${START_MAX_C} C, waiting 10 s" >&2; sleep 10; done
echo "[a5_build_guard] CPU $(temp) C, lock held, running: $*" >&2
export MAKEFLAGS=-j1
args=("$@")
if [ "${1:-}" = colcon ] && { [ "${2:-}" = build ] || [ "${2:-}" = test ]; }; then args+=(--parallel-workers 1); fi
setsid "${args[@]}" 9>&- &
pid=$!; peak=0; frozen=0
while kill -0 "$pid" 2>/dev/null; do
  t=$(temp); [ "$t" -gt "$peak" ] && peak=$t
  if [ "$frozen" = 0 ] && [ "$t" -ge "$FREEZE_C" ]; then kill -STOP -- "-$pid" 2>/dev/null; frozen=1; echo "[a5_build_guard] CPU ${t} C >= ${FREEZE_C} C: job FROZEN" >&2; fi
  if [ "$frozen" = 1 ] && [ "$t" -le "$RESUME_C" ]; then kill -CONT -- "-$pid" 2>/dev/null; frozen=0; echo "[a5_build_guard] CPU ${t} C: job resumed" >&2; fi
  sleep 2
done
wait "$pid"; rc=$?
echo "[a5_build_guard] done (rc=$rc), CPU $(temp) C, peak ${peak} C" >&2
exit $rc
