#!/bin/bash
# Usage: phone_run.sh <log file> <tag> <command run in the benchmark folder>
# One measurement on the phone connected with adb, under a lock so that several
# series can share the phone. Waits while the phone is throttled. Writes the
# battery temperature, thermal status, free memory and the clocks of cpu4-9
# before and after the run, and the output of the command.
#   PHONE_DIR   folder on the phone (default /data/local/tmp/theia_bench)
#   PHONE_LOCK  lock file on this machine
D=${PHONE_DIR:-/data/local/tmp/theia_bench}
LOCK=${PHONE_LOCK:-/tmp/theia_phone.lock}
LOG=$1
TAG=$2
shift 2
ph() { adb shell "$1" < /dev/null; }
state='echo "batt=$(dumpsys battery | grep "^  temperature" | tr -dc 0-9) status=$(dumpsys thermalservice | grep "^Thermal Status" | tr -dc 0-9) avail_mb=$(($(grep MemAvailable /proc/meminfo | tr -dc 0-9)/1024)) khz=$(cat /sys/devices/system/cpu/cpu[456789]/cpufreq/scaling_cur_freq | tr "\n" ",")"'
while :; do
  exec 9>"$LOCK"
  flock 9
  st=$(ph "$state")
  case "$st" in *"status=0 "*) break ;; esac
  flock -u 9
  echo "waiting: ${st:-no device}" >&2
  sleep 30
done
out=$(ph "cd $D && $*")
after=$(ph "$state")
flock -u 9
printf '== %s\nbefore %s\n%s\nafter %s\n' "$TAG" "$st" "$out" "$after" >> "$LOG"
