#!/usr/bin/env bash
# Коректно зупиняє симуляцію, запущену scripts/run_sim_mapping.sh --background.
# Зупиняє лише групу процесів із run/sim.pid (SIGINT -> SIGTERM -> SIGKILL).
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PID_FILE="$ROOT/run/sim.pid"

if [ ! -f "$PID_FILE" ]; then echo "Немає $PID_FILE — нічого зупиняти."; exit 0; fi
pid="$(cat "$PID_FILE")"
if ! kill -0 "$pid" 2>/dev/null; then echo "Процес $pid уже завершено."; rm -f "$PID_FILE"; exit 0; fi

for sig in INT TERM KILL; do
    kill -"$sig" -- "-$pid" 2>/dev/null || kill -"$sig" "$pid" 2>/dev/null
    for _ in $(seq 1 15); do
        pgrep -g "$pid" >/dev/null 2>&1 || break 2
        sleep 1
    done
    echo "Після SIG$sig група $pid ще жива, наступний сигнал…"
done
rm -f "$PID_FILE"
echo "Симуляцію зупинено."
