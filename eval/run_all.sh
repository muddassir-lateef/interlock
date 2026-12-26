#!/usr/bin/env bash
# Regenerate every table and figure of the README from the recorded bags.
# usage: eval/run_all.sh [directory with bags] [output directory]
# Run it in a shell where the workspace is sourced. It makes no model calls.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
bags="${1:-$HOME/.ros/interlock/sweeps/main/bags}"
ros2 run interlock_eval analyse "$bags" "${2:-$here/results}"
