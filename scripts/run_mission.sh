#!/usr/bin/env bash
# Симуляція + наші вузли (launch/mission.launch.py). Зупинка: scripts/stop_sim.sh
#   scripts/run_mission.sh --background mode:=hover
#   scripts/run_mission.sh --background scenario:=T4_dynamic waypoint_tolerance:=0.10
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Спершу збираємо: install/ містить копії файлів, без цього запустився б старий код.
# log/ у git немає, тож на свіжому клоні його треба створити до перенаправлення виводу.
mkdir -p "$ROOT/log"
"$ROOT/scripts/build.sh" > "$ROOT/log/build_last.log" 2>&1 || { echo "Помилка складання: log/build_last.log" >&2; exit 1; }
LAUNCH_FILE=mission.launch.py exec "$ROOT/scripts/run_sim_mapping.sh" "$@"
