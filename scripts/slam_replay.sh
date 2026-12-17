#!/usr/bin/env bash
# Офлайн-перевірка Cartographer на записі сенсорів (без польоту).
#   scripts/slam_replay.sh <каталог_конфігу> <файл.lua> <rosbag> <вихід.csv> [швидкість=3]
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/env.sh" >/dev/null
CFG_DIR="$1"; CFG="$2"; BAG="$3"; OUT="$4"; RATE="${5:-3}"
setsid ros2 launch "$ROOT/launch/cartographer.launch.py" use_sim_time:=true rviz:=false \
    configuration_directory:="$CFG_DIR" configuration_basename:="$CFG" > "${OUT%.csv}.carto.log" 2>&1 &
CARTO=$!
trap 'kill -INT -- -$CARTO 2>/dev/null; sleep 3; kill -KILL -- -$CARTO 2>/dev/null || true' EXIT
sleep 4
python3 "$ROOT/scripts/slam_drift.py" "$OUT" &
DRIFT=$!
sleep 2
ros2 bag play "$BAG" --rate "$RATE" --topics /scan /odometry /imu /tf /tf_static /clock > /dev/null 2>&1
wait $DRIFT
