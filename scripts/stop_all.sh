#!/usr/bin/env bash
PATTERNS=(
  "ros2 launch uav_mission"
  "ros2 launch ardupilot_gz_bringup"
  "gz sim"
  "arducopter"
  "micro_ros_agent"
  "mavproxy"
  "parameter_bridge"
  "robot_state_publisher"
  "topic_tools"
  "cartographer"
  "rviz2"
  "uav_mission/lib"
)
for pattern in "${PATTERNS[@]}"; do pkill -INT -f "$pattern" 2>/dev/null; done
for _ in $(seq 1 10); do
  alive=0
  for pattern in "${PATTERNS[@]}"; do pgrep -f "$pattern" >/dev/null 2>&1 && alive=1; done
  [ "$alive" = 0 ] && break
  sleep 1
done
for pattern in "${PATTERNS[@]}"; do pkill -KILL -f "$pattern" 2>/dev/null; done
[ "$1" = "--quiet" ] || echo "Усі процеси симуляції та місії зупинено"
exit 0
