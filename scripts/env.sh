# shellcheck shell=bash
# Підключає середовище курсового проєкту (варіант 32).
#
# Використання (саме через source, не як окрему програму):
#     source scripts/env.sh
#
# Що робить:
#   * підключає ROS 2 Humble (/opt/ros/humble);
#   * підключає workspace ArduPilot + ardupilot_gz (типово ~/ardu_ws,
#     можна перевизначити змінною ARDU_WS перед source);
#   * прибирає з PATH / шляхів Gazebo все, що вказує на ~/ardupilot та
#     ~/ardupilot_gazebo*, щоб випадково не використати інший ArduPilot;
#   * спрямовує журнали ROS у каталог проєкту (log/ros);
#   * на Wayland змушує Qt (Gazebo GUI, RViz) працювати через XWayland.
# Нічого поза каталогом проєкту не змінює.

if [ -n "${BASH_SOURCE[0]:-}" ] && [ "${BASH_SOURCE[0]}" = "$0" ]; then
    echo "env.sh треба підключати так: source scripts/env.sh" >&2
    exit 1
fi

CW_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export CW_ROOT

ROS_DISTRO_EXPECTED="humble"
ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
export ARDU_WS

# Видаляє зі змінної-списку ($1) елементи, що містять будь-який із шаблонів.
_cw_strip_path() {
    local var_name="$1"; shift
    local old_value="${!var_name:-}" new_value="" item pattern skip
    local IFS=':'
    for item in $old_value; do
        [ -z "$item" ] && continue
        skip=0
        for pattern in "$@"; do
            case "$item" in *"$pattern"*) skip=1 ;; esac
        done
        [ "$skip" -eq 0 ] && new_value="${new_value:+$new_value:}$item"
    done
    export "$var_name=$new_value"
}

for _cw_var in PATH PYTHONPATH GZ_SIM_RESOURCE_PATH GZ_SIM_SYSTEM_PLUGIN_PATH; do
    _cw_strip_path "$_cw_var" "$HOME/ardupilot/" "$HOME/ardupilot_gazebo"
done
unset _cw_var

if [ ! -f "/opt/ros/$ROS_DISTRO_EXPECTED/setup.bash" ]; then
    echo "[env.sh] Не знайдено /opt/ros/$ROS_DISTRO_EXPECTED" >&2
    return 1
fi
if [ ! -f "$ARDU_WS/install/setup.bash" ]; then
    echo "[env.sh] Не знайдено $ARDU_WS/install/setup.bash" >&2
    return 1
fi

# setup.bash із ROS посилаються на неоголошені змінні — тимчасово
# вимикаємо nounset, якщо його ввімкнено в поточній оболонці.
case "$-" in *u*) _cw_had_nounset=1; set +u ;; *) _cw_had_nounset=0 ;; esac
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO_EXPECTED/setup.bash"
# shellcheck disable=SC1090
source "$ARDU_WS/install/setup.bash"
# Наші пакети (cw32_*), якщо вже зібрані: scripts/build.sh
if [ -f "$CW_ROOT/install/setup.bash" ]; then
    source "$CW_ROOT/install/setup.bash"
fi
[ "$_cw_had_nounset" -eq 1 ] && set -u
unset _cw_had_nounset

# iris_lidar.launch.py підміняє model://iris_with_standoffs на
# package://ardupilot_gazebo/models/... — і Gazebo, і sdformat_urdf
# (robot_state_publisher) знаходять такі URI лише за наявності каталогу
# .../install/ardupilot_gazebo/share у шляхах пошуку.
# sdformat_urdf шукає через SDF_PATH, а не GZ_SIM_RESOURCE_PATH (README ardupilot_gz).
_cw_gz_share="$ARDU_WS/install/ardupilot_gazebo/share"
case ":${GZ_SIM_RESOURCE_PATH:-}:" in
    *":$_cw_gz_share:"*) ;;
    *) GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH%:}${GZ_SIM_RESOURCE_PATH:+:}$_cw_gz_share" ;;
esac
export GZ_SIM_RESOURCE_PATH
export SDF_PATH="$GZ_SIM_RESOURCE_PATH"
unset _cw_gz_share

# Журнали ROS тримаємо в проєкті (каталог log/ ігнорується git).
export ROS_LOG_DIR="$CW_ROOT/log/ros"
mkdir -p "$ROS_LOG_DIR"

# Gazebo GUI та RViz на Wayland стабільніше працюють через XWayland.
if [ "${XDG_SESSION_TYPE:-}" = "wayland" ]; then
    export QT_QPA_PLATFORM=xcb
fi

# Контроль: arducopter має братися саме з ARDU_WS.
_cw_copter="$(command -v arducopter 2>/dev/null || true)"
case "$_cw_copter" in
    "$ARDU_WS"/*) ;;
    *) echo "[env.sh] УВАГА: arducopter знайдено не в $ARDU_WS: '${_cw_copter:-немає}'" >&2 ;;
esac
unset _cw_copter

echo "[env.sh] ROS_DISTRO=$ROS_DISTRO, ARDU_WS=$ARDU_WS, CW_ROOT=$CW_ROOT"
