#!/usr/bin/env bash
# Перевірка тем і TF працюючої симуляції (сценарій Т1, частково FR-1/FR-3).
#
# Частоти сенсорів залежать від швидкості симуляції: при RTF < 1 (повільна ВМ)
# реальна частота менша. Тому скрипт вимірює RTF за /clock і порівнює
# частоту, перераховану на час симуляції (sim Гц = реальні Гц / RTF).
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=env.sh
source "$ROOT/scripts/env.sh" >/dev/null

WINDOW="${WINDOW:-8}"   # секунд на вимірювання однієї теми
AP_NS="${AP_NS:-/ap/v1}"
fail=0
row() { printf "%-30s %-44s %s\n" "$1" "$2" "$3"; }
mark() { if [ "$1" -eq 0 ]; then echo OK; else fail=1; echo FAIL; fi; }

clock_sec() {
    timeout 5 ros2 topic echo --once /clock 2>/dev/null \
        | awk '/ sec:/ {s=$2} /nanosec:/ {n=$2} END {if (s!="") printf "%.3f", s + n/1e9}'
}

measure_rtf() {
    local c1 w1 c2 w2
    c1="$(clock_sec)"; w1="$(date +%s.%N)"
    sleep 5
    c2="$(clock_sec)"; w2="$(date +%s.%N)"
    [ -z "$c1" ] || [ -z "$c2" ] && return
    awk -v a="$c1" -v b="$c2" -v x="$w1" -v y="$w2" 'BEGIN{printf "%.2f", (b-a)/(y-x)}'
}

hz() {  # реальна середня частота теми, або порожньо
    timeout "$WINDOW" ros2 topic hz "$1" --window 50 2>/dev/null \
        | awk '/average rate/ {r=$3} END {if (r!="") printf "%.2f", r}'
}

check_topic() {  # тема, мін. частота, sim|wall
    local topic="$1" min="$2" base="$3" rate eff label ok=1
    rate="$(hz "$topic")"
    if [ -n "$rate" ]; then
        if [ "$base" = sim ]; then
            eff="$(awk -v r="$rate" -v k="$RTF" 'BEGIN{printf "%.1f", r/k}')"
            label="$eff sim-Гц ($rate реальн.), мін. $min"
        else
            eff="$rate"; label="$rate Гц, мін. $min"
        fi
        awk -v r="$eff" -v m="$min" 'BEGIN{exit !(r>=m)}' && ok=0
    else
        label="немає даних"
    fi
    row "$topic" "$label" "$(mark $ok)"
}

check_tf() {  # батьківський, дочірній кадр
    local out
    out="$(timeout 10 ros2 run tf2_ros tf2_echo "$1" "$2" 2>/dev/null \
        | grep -m1 "Translation" | sed 's/.*Translation: //')"
    row "TF $1 -> $2" "${out:-трансформація недоступна}" "$(mark "$([ -n "$out" ] && echo 0 || echo 1)")"
}

echo "=== Симуляція ==="
RTF="$(measure_rtf)"
if [ -z "$RTF" ]; then
    row "/clock" "немає даних — симуляція не працює?" "FAIL"; exit 1
fi
row "Real-time factor (RTF)" "$RTF" "$(mark "$(awk -v k="$RTF" 'BEGIN{print (k>0)?0:1}')")"

echo; echo "=== Теми (частота) ==="
check_topic /scan 8 sim
check_topic /odometry 20 sim
check_topic /imu 50 sim
check_topic /tf 20 sim
check_topic /map 0.5 wall
check_topic "$AP_NS/pose/filtered" 5 sim

echo; echo "=== Вміст ==="
scan_frame="$(timeout 8 ros2 topic echo --once --field header.frame_id /scan 2>/dev/null | head -1)"
row "/scan frame_id" "${scan_frame:-?}" "$(mark "$([ -n "$scan_frame" ] && echo 0 || echo 1)")"
odom_frames="$(timeout 8 ros2 topic echo --once /odometry 2>/dev/null | awk '/frame_id:/ {printf "%s ", $2}')"
row "/odometry frame -> child" "${odom_frames:-?}" "$(mark "$([ -n "$odom_frames" ] && echo 0 || echo 1)")"
map_info="$(timeout 10 ros2 topic echo --once /map 2>/dev/null | awk '
    /^  resolution:/ {r=$2} /^  width:/ {w=$2} /^  height:/ {h=$2}
    /^data:/ {exit}
    END {if (w!="") printf "%dx%d клітин, %.3f м/клітину", w, h, r}')"
row "/map info" "${map_info:-немає}" "$(mark "$([ -n "$map_info" ] && echo 0 || echo 1)")"
ap_topics="$(ros2 topic list 2>/dev/null | grep -c "^$AP_NS/")"
row "Теми $AP_NS/*" "$ap_topics шт." "$(mark "$([ "$ap_topics" -gt 0 ] && echo 0 || echo 1)")"

echo; echo "=== TF ==="
check_tf map odom
check_tf odom base_link
check_tf base_link "${scan_frame:-base_scan}"
check_tf map base_link

echo
if [ "$fail" -eq 0 ]; then echo "РЕЗУЛЬТАТ: усе OK"; else echo "РЕЗУЛЬТАТ: є помилки (FAIL)"; fi
exit "$fail"
