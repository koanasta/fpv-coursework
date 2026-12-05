#!/bin/bash
SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
"$SCRIPTS/stop_all.sh"
source "$SCRIPTS/setup_env.sh"
mkdir -p "$SCRIPTS/../log/sim"
cd "$SCRIPTS/../log/sim"
exec ros2 launch ardupilot_gz_bringup iris_maze.launch.py rviz:=false "$@"
