#!/bin/bash
# Kernels on and off in the same binary (THEIA_DISABLE_NEON_BA), alternating.
# Usage: phone_series.sh replay|scenes <log> [runs] [name ...]
#   replay: full ride with sfm_replay (input.bin in PHONE_DIR); names are
#           <threads>_<factor>_<outliers>.
#   scenes: ba_phone_bench scenes, 6 threads; names are scene names.
# Set REPLAY_BIN / BENCH_BIN to the names of the binaries on the phone and
# PHONE_LOCK to the lock file (see phone_run.sh). CPUS is the taskset mask.
H=$(cd "$(dirname "$0")" && pwd)
MODE=$1
LOG=$2
RUNS=${3:-3}
shift 3
MASK=${CPUS:-3f0}
for run in $(seq "$RUNS"); do
  for name in "$@"; do
    order="0 1"
    [ $((run % 2)) = 0 ] && order="1 0"
    for off in $order; do
      if [ "$MODE" = replay ]; then
        IFS=_ read -r thr factor outliers <<< "$name"
        cmd="THEIA_DISABLE_NEON_BA=$off REPLAY_LEAN=1 taskset $MASK ./${REPLAY_BIN:-sfm_replay} run input.bin $thr $factor $outliers 2>&1 | grep -E 'two_view|global_estimate|INFO estimate|final_ba|TOTAL|EVAL|KILL|rror'"
      else
        cmd="THEIA_DISABLE_NEON_BA=$off taskset $MASK ./${BENCH_BIN:-ba_phone_bench} $name 6 . 2>&1 | grep -E 'RESULT|rror|Check'"
      fi
      "$H/phone_run.sh" "$LOG" "name=$name off=$off run=$run" "$cmd"
    done
  done
done
echo "done $MODE"
