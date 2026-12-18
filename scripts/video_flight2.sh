#!/usr/bin/env bash
# Відео, політ 2: маршрут R04_v32 зі статичною (до зльоту) і динамічною (під час польоту)
# перешкодами (сценарій Т4, seed 32).
# Вікна: Gazebo (ліва половина екрана 1280x800) і RViz (права): дрон, перешкоди, карта /map, шлях.
# Камера Gazebo стежить за дроном згори, ~6,5 м над ним (scripts/follow_camera.sh).
# Зупинка після посадки: scripts/stop_sim.sh
#   scripts/video_flight2.sh            # run_id = video_flight2_<час>
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
"$ROOT/scripts/run_mission.sh" --background video:=true scenario:=T4_dynamic \
    run_id:="video_flight2_$(date +%Y%m%d_%H%M%S)" "$@"
# Окремий фоновий процес: сам завершується, щойно камера стала над дроном (або за 300 с).
nohup "$ROOT/scripts/follow_camera.sh" > "$ROOT/log/follow_camera.log" 2>&1 &
echo "Камера Gazebo: log/follow_camera.log"
