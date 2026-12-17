#!/usr/bin/env bash
# Один прогін бенчмарку: запуск симуляції з аргументами -> прогрів -> RTF у спокої ->
# польотна перевірка (зліт/висіння/посадка) -> зупинка. Результат у log/bench/<мітка>.*
#   scripts/bench_sim.sh <мітка> [аргументи ros2 launch ...]
#   напр.: scripts/bench_sim.sh headless_fast gui:=false slam_rviz:=false fast:=true
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
label="${1:?мітка}"; shift
OUT="$ROOT/log/bench"; mkdir -p "$OUT"
WARMUP="${WARMUP:-40}"
RTF_WINDOW="${RTF_WINDOW:-30}"

"$ROOT/scripts/stop_sim.sh" >/dev/null 2>&1
"$ROOT/scripts/run_sim_mapping.sh" --background "$@" || exit 1
sim_log="$(ls -t "$ROOT"/log/sim_mapping_*.log | head -1)"
sleep "$WARMUP"

{
    echo "label=$label args=$*"
    echo "nproc=$(nproc) $(free -m | awk '/Mem:/ {print "mem_used_mb=" $3 " mem_avail_mb=" $7}')"
    grep -h "pin_sim_cpus\]\|\[sim_mapping\]" "$sim_log" | sed 's/\x1b\[[0-9;]*m//g'
    echo "--- RTF у спокої (${RTF_WINDOW} с)"
    "$ROOT/scripts/measure_rtf.sh" "$RTF_WINDOW"
    echo "--- польотна перевірка"
    python3 "$ROOT/scripts/sitl_flight_check.py" --json "$OUT/$label.json"
    echo "flight_rc=$?"
    echo "--- попередження ArduPilot/плагіна в журналі"
    sed 's/\x1b\[[0-9;]*m//g' "$sim_log" | grep -cE "No JSON sensor message|controller has reset|EKF.*(fail|lane switch)|Crash" \
        | sed 's/^/warnings=/'
    echo "sim_log=$sim_log"
} 2>&1 | tee "$OUT/$label.txt"

"$ROOT/scripts/stop_sim.sh" >/dev/null 2>&1
