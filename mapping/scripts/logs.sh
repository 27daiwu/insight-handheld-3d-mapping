#!/usr/bin/env bash
# Query the console logs:  scripts/logs.sh [--run RUN_OR_SUBSTRING] [--level warn] [--grep TEXT] [-n 200] [-f] [--raw] [--disk]
# Uses /api/logs when the server is up, otherwise the JSONL files (data_dir/server.log, runs/<run>/job.log). --raw = console stdout/stderr.
set -o pipefail
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
need_venv
exec "$PY" "$OPS" logs "$@"
