#!/usr/bin/env bash
# Складання наших пакетів (cw32_core, cw32_interfaces, cw32_mission) у build/ та install/.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/scripts/env.sh"
cd "$ROOT"
colcon --log-base log/colcon build --symlink-install --base-paths src "$@"
echo "Готово. Підключити: source scripts/env.sh"
