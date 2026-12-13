#!/usr/bin/env bash
cd "$(dirname "$0")"
for scenario in t5_tolerance_010 t5_tolerance_020 t5_tolerance_040; do
  ./run_scenario.sh "$scenario" "$@" || echo "Сценарій $scenario завершився з помилкою"
done
