#!/bin/bash
SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
source "$SCRIPTS/setup_env.sh"
cd "$SCRIPTS/.."
ros2 launch maze_flight mission.launch.py results_dir:="$(pwd)/results" "$@"
