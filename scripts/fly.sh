#!/bin/bash
SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
TIMEOUT=${FLIGHT_TIMEOUT:-1500}
mkdir -p "$SCRIPTS/../log"
"$SCRIPTS/start_sim.sh" use_gz_sim_gui:=${GUI:-false} > "$SCRIPTS/../log/sim.log" 2>&1 &
SIM_PID=$!
if [ "$GUI" = "true" ]; then
    "$SCRIPTS/follow_camera.sh" > /dev/null 2>&1 &
fi
sleep 15
if [ -n "$STATIC_OBSTACLE" ]; then
    source "$SCRIPTS/setup_env.sh"
    until gz service -l 2>/dev/null | grep -q "/world/maze/create"; do sleep 2; done
    ros2 run maze_flight spawn_obstacle $STATIC_OBSTACLE
fi
timeout "$TIMEOUT" "$SCRIPTS/run_mission.sh" "$@"
"$SCRIPTS/stop_all.sh"
wait $SIM_PID 2>/dev/null
