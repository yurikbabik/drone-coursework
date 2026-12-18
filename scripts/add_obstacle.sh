#!/usr/bin/env bash
# Додати перешкоду 0,5 × 0,5 × 2,5 м у точці світу (X, Y) під час польоту — для демонстрації.
# Спершу перевіряє місце (стіни, дрон, контрольні точки, обхід з урахуванням уже створених перешкод).
#   scripts/add_obstacle.sh -1.6 7.3                 # створити
#   scripts/add_obstacle.sh -1.6 7.3 --check-only    # лише перевірити
# Код виходу: 0 — створено (або місце підходить), 1 — місце не підходить, 2/3 — немає даних / помилка Gazebo.
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ $# -lt 2 ]; then echo "Використання: $0 X Y [--check-only]" >&2; exit 2; fi
# shellcheck source=env.sh
source "$ROOT/scripts/env.sh" >/dev/null
exec python3 "$ROOT/scripts/add_obstacle.py" "$@"
