#!/usr/bin/env bash
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PROJECT_ROOT
export ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
export MISSION_WS="${MISSION_WS:-$PROJECT_ROOT}"
export SITL_WORK_DIR="$MISSION_WS/log/sitl"
export RUN_LOG_DIR="${RUN_LOG_DIR:-$MISSION_WS/log/runs}"
export UAV_EXPERIMENTS_DIR="${UAV_EXPERIMENTS_DIR:-$PROJECT_ROOT/experiments}"
export GZ_VERSION=harmonic
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
export RCUTILS_COLORIZED_OUTPUT=0
export PYTHONUNBUFFERED=1
export PATH="$PATH:$HOME/.local/bin"
mkdir -p "$RUN_LOG_DIR"
set +u
source /opt/ros/humble/setup.bash
source "$ARDU_WS/install/setup.bash"
if [ -f "$MISSION_WS/install/setup.bash" ]; then
  source "$MISSION_WS/install/setup.bash"
fi
export SDF_PATH="$ARDU_WS/install/ardupilot_gazebo/share:$ARDU_WS/install/ardupilot_gz_description/share:$ARDU_WS/install/ardupilot_gz_gazebo/share${SDF_PATH:+:$SDF_PATH}"
export GZ_SIM_RESOURCE_PATH="$SDF_PATH${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
true
