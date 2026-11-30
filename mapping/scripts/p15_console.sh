#!/usr/bin/env bash
# P1.5 reconstruction console launcher:  scripts/p15_console.sh [server args...]
#   e.g. scripts/p15_console.sh --port 8765 --extra-results scale_test=work/p14/final/scale_test
# Sources the ROS 2 environment (bag reader) and starts the Flask server on 127.0.0.1 (port 3080 is reserved by another tool).
set -eo pipefail
cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source scripts/env.sh >/dev/null 2>&1 || true
PY="${PYTHON:-.venv/bin/python}"
exec "$PY" -m insight_mapping.p15.server "$@"
