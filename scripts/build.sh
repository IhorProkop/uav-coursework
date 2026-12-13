#!/usr/bin/env bash
set -e
source "$(dirname "$0")/env.sh"
cd "$MISSION_WS"
colcon build --packages-select uav_mission "$@"
echo "Пакет зібрано. Виконувані вузли:"
source "$MISSION_WS/install/setup.bash"
ros2 pkg executables uav_mission
