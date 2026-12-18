#!/usr/bin/env bash
# Камера Gazebo GUI стежить за дроном згори (для відео). Логіку вузлів не змінює:
# лише надсилає повідомлення gz.msgs.CameraTrack у тему /gui/track плагіна CameraTracking.
#   scripts/follow_camera.sh            # висота HEIGHT=6.5 м над дроном
# Чекає, доки з'явиться модель iris і GUI, потім вмикає FOLLOW_LOOK_AT і перевіряє,
# що камера справді над дроном. Завершується сам (TIMEOUT, типово 300 с).
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=env.sh
source "$ROOT/scripts/env.sh" >/dev/null
HEIGHT="${HEIGHT:-6.5}"     # м над дроном
BACK="${BACK:-0.5}"         # м назад по x: невеликий нахил, щоб камера не дивилася строго вниз
TARGET="${TARGET:-iris}"
TIMEOUT="${TIMEOUT:-300}"

msg="track_mode: FOLLOW_LOOK_AT, follow_target {name: \"$TARGET\"}, track_target {name: \"$TARGET\"},"
msg+=" follow_offset {x: -$BACK, y: 0, z: $HEIGHT}, follow_pgain: 1.0, track_pgain: 1.0"

end=$((SECONDS + TIMEOUT))
while [ "$SECONDS" -lt "$end" ]; do
    if gz topic -l 2>/dev/null | grep -qx /gui/track \
        && timeout 10 gz model --list 2>/dev/null | grep -q -- "- $TARGET\$"; then
        gz topic -t /gui/track -m gz.msgs.CameraTrack -p "$msg"
        sleep 3
        z="$(timeout 5 gz topic -e -n1 -t /gui/camera/pose 2>/dev/null | awk '/^  z:/ {print $2; exit}')"
        if [ -n "$z" ] && awk -v z="$z" -v h="$HEIGHT" 'BEGIN{exit !(z > h - 1 && z < h + 4)}'; then
            echo "[follow_camera] камера стежить за $TARGET, висота камери ${z} м"
            exit 0
        fi
    fi
    sleep 5
done
echo "[follow_camera] не вдалося ввімкнути стеження за $TARGET за $TIMEOUT с" >&2
exit 1
