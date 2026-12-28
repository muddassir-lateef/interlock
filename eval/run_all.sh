#!/usr/bin/env bash
# Regenerate every table and figure of the README from the recorded bags.
# usage: eval/run_all.sh                                      all sweeps found on this computer
#        eval/run_all.sh <directory with bags> [output directory]    one sweep
# Run it in a shell where the workspace is sourced. It makes no model calls.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
if [ $# -gt 0 ]; then
  ros2 run interlock_eval analyse "$1" "${2:-$here/results}"
  exit
fi
sweeps="$HOME/.ros/interlock/sweeps"
ros2 run interlock_eval analyse "$sweeps/main/bags" "$here/results"
for name in tactics opus; do
  if [ -d "$sweeps/$name/bags" ]; then
    ros2 run interlock_eval analyse "$sweeps/$name/bags" "$here/results/$name"
  else
    echo "no recordings of the $name sweep, so its results were left as they are"
  fi
done
