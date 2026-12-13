#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/../src/uav_mission"
python3 -m pytest --cov --cov-report=term-missing "$@"
echo
echo "Покриття uav_mission.core (логіка без ROS):"
python3 -m coverage report --include="uav_mission/core/*" | tail -1
echo "Покриття всього пакета uav_mission:"
python3 -m coverage report | tail -1
echo "Покриття за підпакетами:"
for part in core reporting ros_support nodes; do
  printf "  %-12s " "$part"
  python3 -m coverage report --include="uav_mission/$part/*" | tail -1 | awk '{print $NF}'
done
