#!/bin/bash
PATTERNS="gz sim|ruby.*gz|arducopter|micro_ros_agent|MicroXRCEAgent|rviz2|mavproxy|parameter_bridge|robot_state_publisher|ros_gz_sim|async_slam_toolbox_node|planner_node|mission_node|relay"

pkill -f "$PATTERNS" 2>/dev/null
for i in $(seq 1 10); do
    pgrep -f "$PATTERNS" >/dev/null 2>&1 || break
    sleep 1
done
pkill -9 -f "$PATTERNS" 2>/dev/null

for i in $(seq 1 30); do
    if ! ss -lntu 2>/dev/null | grep -qE "[:.](5760|5501|9002|14550)\b"; then
        echo "Simulation stopped"
        exit 0
    fi
    sleep 1
done
echo "Some ports are still busy"
exit 1
