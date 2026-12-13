#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
ros2 run uav_mission experiment_report --experiments "$UAV_EXPERIMENTS_DIR" "$@"
