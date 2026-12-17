#!/usr/bin/env bash
# Модульні тести логіки без ROS (NFR-11, NFR-12) з покриттям коду cw32_core.
#   scripts/run_tests.sh            # усі тести
#   scripts/run_tests.sh -k astar   # додаткові аргументи передаються pytest
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
python3 -m pytest tests -q -p no:cacheprovider \
    --cov=cw32_core --cov-branch --cov-report=term-missing "$@"
