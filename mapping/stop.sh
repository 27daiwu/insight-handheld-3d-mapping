#!/usr/bin/env bash
# stop.sh — see ./stop.sh --help and docs/P17_OPERATIONS.md
set -o pipefail
# shellcheck disable=SC1091
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/scripts/_common.sh"
need_venv

exec "$PY" "$OPS" stop "$@"
