#!/usr/bin/env bash
# Симуляція + наші вузли (launch/mission.launch.py). Зупинка: scripts/stop_sim.sh
#   scripts/run_mission.sh --background mode:=hover
#   scripts/run_mission.sh --background scenario:=T4_dynamic waypoint_tolerance:=0.10
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAUNCH_FILE=mission.launch.py exec "$ROOT/scripts/run_sim_mapping.sh" "$@"
