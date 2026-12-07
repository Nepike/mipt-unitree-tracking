#!/usr/bin/env bash
# Runs a script from this repo on the robot's PC2 over ssh, without copying anything to the robot.
#
# The script is streamed to `python3 -` on the robot through ssh stdin, so the robot always runs the version
# from your working copy. The robot-side environment (ROS 2 Humble + Unitree cyclonedds workspace, needed by
# unitree_sdk2py) is set up for the run.
#
# Usage:
#   scripts/run_on_robot.sh [--script PATH] [tracker/tool arguments...]
#   scripts/run_on_robot.sh --duration 60                 # tracker, live, 60 s
#   scripts/run_on_robot.sh --shadow --duration 20        # tracker, sends nothing
#   scripts/run_on_robot.sh --script tools/legs_diag2.py  # a diagnostic tool
#
# Robot address: G1_ROBOT environment variable, default unitree@192.168.1.122.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
script="$here/../tracker/red_tracker.py"
if [[ "${1:-}" == "--script" ]]; then
    script="$2"
    shift 2
fi
robot="${G1_ROBOT:-unitree@192.168.1.122}"

if [[ ! -f "$script" ]]; then
    echo "script not found: $script" >&2
    exit 1
fi

env_setup='source ~/ros2_humble/ros2-linux/setup.bash >/dev/null 2>&1; source ~/unitree_ros2/cyclonedds_ws/install/setup.bash >/dev/null 2>&1; export PYTHONPATH=$HOME/unitree_sdk2_python:$PYTHONPATH; cd /tmp;'

echo "robot: $robot | script: $(basename "$script") $*"
echo "stop: any button on the Unitree remote (instant) or Ctrl+C here (robot stops within ~1 s)"
ssh "$robot" "$env_setup python3 -u - $*" < "$script"
