#!/usr/bin/env bash
# Прив'язує Gazebo-сервер і ArduPilot SITL (нащадків процесу ros2 launch) до ядер CPU.
#   scripts/pin_sim_cpus.sh <PID ros2 launch> <ядра gz-сервера> <ядра arducopter>
# Напр.: scripts/pin_sim_cpus.sh 1234 2,3 3   (порожній список ядер — не чіпати процес)
#
# Навіщо: у VirtualBox кожен крок фізики в lockstep — це обмін UDP між gz і SITL;
# коли вони на різних/випадкових vCPU, пробудження між ядрами дороге.
# Чекає появи процесів до PIN_TIMEOUT секунд (типово 120), змінює лише свої процеси.
set -u
launch_pid="${1:?PID ros2 launch}"
gz_cpus="${2:-}"
ap_cpus="${3:-}"
timeout_s="${PIN_TIMEOUT:-120}"

descendants() {  # усі нащадки PID (рекурсивно)
    local p
    for p in $(pgrep -P "$1"); do echo "$p"; descendants "$p"; done
}

find_pid() {  # шаблон cmdline серед нащадків launch
    local p
    for p in $(descendants "$launch_pid"); do
        tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -qE "$1" && { echo "$p"; return; }
    done
}

pin() {  # назва, шаблон, ядра
    local name="$1" pattern="$2" cpus="$3" pid="" waited=0
    [ -z "$cpus" ] && return 0
    while [ -z "$pid" ] && [ "$waited" -lt "$timeout_s" ]; do
        pid="$(find_pid "$pattern")"
        [ -z "$pid" ] && { sleep 1; waited=$((waited + 1)); }
    done
    if [ -z "$pid" ]; then
        echo "[pin_sim_cpus] $name не знайдено за ${timeout_s} с" >&2; return 1
    fi
    if taskset -a -p -c "$cpus" "$pid" >/dev/null; then
        echo "[pin_sim_cpus] $name (PID $pid) -> CPU $cpus"
    else
        echo "[pin_sim_cpus] не вдалося прив'язати $name (PID $pid)" >&2; return 1
    fi
}

rc=0
# gz-сервер: процес "gz sim ... -s ..." (не GUI "-g"); arducopter: SITL.
pin "gz-сервер" '(^|/)gz sim .*(^| )-s( |$)' "$gz_cpus" || rc=1
pin "arducopter" '^arducopter ' "$ap_cpus" || rc=1
exit "$rc"
