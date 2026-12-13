#!/usr/bin/env bash
set -o pipefail
usage() {
  echo "Використання: $0 <сценарій> [--gui] [--rviz] [--obstacle X Y] [--keep-sim] [--timeout С]"
  echo "Сценарії: $(ls "$(dirname "$0")/../src/uav_mission/config/scenarios" | sed 's/\.yaml$//' | tr '\n' ' ')"
}
[ $# -ge 1 ] || { usage; exit 1; }
SCENARIO="$1"; shift
GUI=false; RVIZ=false; OBSTACLE_X=""; OBSTACLE_Y=""; SHUTDOWN=true; LIMIT=1500
while [ $# -gt 0 ]; do
  case "$1" in
    --gui) GUI=true ;;
    --rviz) RVIZ=true ;;
    --obstacle) OBSTACLE_X="$2"; OBSTACLE_Y="$3"; shift 2 ;;
    --keep-sim) SHUTDOWN=false ;;
    --timeout) LIMIT="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Невідомий аргумент: $1"; usage; exit 1 ;;
  esac
  shift
done
source "$(dirname "$0")/env.sh"
[ -f "$MISSION_WS/install/setup.bash" ] || { echo "Спершу зберіть пакет: scripts/build.sh"; exit 1; }
"$(dirname "$0")/stop_all.sh" --quiet
LOG="$RUN_LOG_DIR/${SCENARIO}_$(date +%Y%m%d_%H%M%S).log"
echo "Сценарій $SCENARIO, журнал запуску: $LOG"
LAUNCH_ARGS=(scenario:="$SCENARIO" gui:="$GUI" rviz:="$RVIZ" shutdown_on_finish:="$SHUTDOWN"
  experiments_dir:="$UAV_EXPERIMENTS_DIR")
if [ -n "$OBSTACLE_X" ]; then
  LAUNCH_ARGS+=(obstacle_x:="$OBSTACLE_X" obstacle_y:="$OBSTACLE_Y")
fi
mkdir -p "$SITL_WORK_DIR"
(cd "$SITL_WORK_DIR" && timeout --signal=INT --kill-after=30 "$LIMIT" \
  ros2 launch uav_mission mission.launch.py "${LAUNCH_ARGS[@]}") 2>&1 | tee "$LOG"
STATUS=${PIPESTATUS[0]}
"$(dirname "$0")/stop_all.sh" --quiet
LATEST=$(ls -td "$UAV_EXPERIMENTS_DIR/$SCENARIO"/*/ 2>/dev/null | head -1)
if [ -n "$LATEST" ] && [ -f "$LATEST/summary.json" ]; then
  echo "Результати: $LATEST"
  python3 -c "import json,sys; s=json.load(open(sys.argv[1])); m=s['metrics']; print('final_state:', s['final_state'], '| success:', m['success'], '| waypoints:', m['waypoints_reached'], '| errors:', [round(e,3) for e in m['waypoint_errors_m']], '| replans:', m['replans'], '| duration_s:', m['mission_duration_s'])" "$LATEST/summary.json"
fi
exit $STATUS
