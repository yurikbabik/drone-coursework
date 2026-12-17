#!/usr/bin/env bash
# Вимірює real-time factor (RTF) запущеної симуляції за статистикою Gazebo.
#   scripts/measure_rtf.sh [тривалість_с=30] [світ=maze]
# RTF = Δsim_time / Δреального часу за вікно вимірювання (без ROS, напряму з gz).
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=env.sh
source "$ROOT/scripts/env.sh" >/dev/null

DURATION="${1:-30}"
WORLD="${2:-maze}"
TOPIC="/world/$WORLD/stats"

sample() {  # друкує "sim_time real_time" у секундах
    timeout 10 gz topic -e -t "$TOPIC" -n 1 2>/dev/null | awk '
        /^sim_time/  {blk="s"} /^real_time {/ {blk="r"} /^}/ {blk=""}
        blk=="s" && /sec:/ && !/nsec/ {ss=$2} blk=="s" && /nsec:/ {sn=$2}
        blk=="r" && /sec:/ && !/nsec/ {rs=$2} blk=="r" && /nsec:/ {rn=$2}
        END {printf "%.3f %.3f\n", ss + sn/1e9, rs + rn/1e9}'
}

read -r s1 r1 <<<"$(sample)"
[ -z "${s1:-}" ] && { echo "Немає $TOPIC — симуляція не запущена?" >&2; exit 1; }
w1="$(date +%s.%N)"
sleep "$DURATION"
read -r s2 r2 <<<"$(sample)"
w2="$(date +%s.%N)"

awk -v s1="$s1" -v s2="$s2" -v w1="$w1" -v w2="$w2" -v r1="$r1" -v r2="$r2" 'BEGIN {
    printf "sim: %.2f -> %.2f c, реальний час: %.1f c\n", s1, s2, w2 - w1
    printf "RTF = %.3f\n", (s2 - s1) / (w2 - w1)
}'
