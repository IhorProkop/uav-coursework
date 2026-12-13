#!/usr/bin/env bash
if [ $# -lt 2 ]; then
  echo "Використання: $0 X Y [SX SY SZ] [ІМ'Я]   (координати світу Gazebo, м)"
  exit 1
fi
source "$(dirname "$0")/env.sh"
SX="${3:-0.4}"; SY="${4:-0.4}"; SZ="${5:-2.0}"
NAME="${6:-manual_obstacle_$(date +%H%M%S)}"
ros2 run uav_mission spawn_obstacle "$1" "$2" --size "$SX" "$SY" "$SZ" --name "$NAME" --world maze
