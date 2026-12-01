#!/usr/bin/env bash
# start.sh — see ./start.sh --help and docs/P17_OPERATIONS.md
set -o pipefail
# shellcheck disable=SC1091
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/scripts/_common.sh"
need_venv
ros_env
exec "$PY" "$OPS" start "$@"
