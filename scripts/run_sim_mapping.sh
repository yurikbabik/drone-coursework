#!/usr/bin/env bash
# Запуск Gazebo maze + ArduPilot SITL (~/ardu_ws) + 2D LiDAR + Cartographer + RViz.
#
#   scripts/run_sim_mapping.sh              # у поточному терміналі (Ctrl+C — зупинка)
#   scripts/run_sim_mapping.sh --background # у фоні; зупинка: scripts/stop_sim.sh
# Додаткові аргументи передаються в ros2 launch, напр. gui:=false slam_rviz:=false
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=env.sh
source "$ROOT/scripts/env.sh"

background=0
if [ "${1:-}" = "--background" ]; then background=1; shift; fi

# SITL пише eeprom.bin і журнали в поточний каталог — тримаємо їх у run/.
RUN_DIR="$ROOT/run"
mkdir -p "$RUN_DIR" "$ROOT/log"
cd "$RUN_DIR"

PID_FILE="$RUN_DIR/sim.pid"
if [ -f "$PID_FILE" ] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
    echo "Симуляція вже працює (PID $(cat "$PID_FILE")). Спершу scripts/stop_sim.sh" >&2
    exit 1
fi

cmd=(ros2 launch "$ROOT/launch/sim_mapping.launch.py" "$@")
if [ "$background" -eq 1 ]; then
    LOG="$ROOT/log/sim_mapping_$(date +%Y%m%d_%H%M%S).log"
    setsid nohup "${cmd[@]}" >"$LOG" 2>&1 < /dev/null &
    echo $! > "$PID_FILE"
    echo "Запущено у фоні, PID $(cat "$PID_FILE"), журнал: $LOG"
else
    echo $$ > "$PID_FILE"
    trap 'rm -f "$PID_FILE"' EXIT
    "${cmd[@]}"
fi
