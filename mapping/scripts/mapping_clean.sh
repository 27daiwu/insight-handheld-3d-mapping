#!/usr/bin/env bash
# List / delete old runs and caches. DRY RUN unless --apply. Raw sessions are never touched.
#   scripts/mapping_clean.sh --list
#   scripts/mapping_clean.sh --failed --keep-last 5 --old-caches          # preview
#   scripts/mapping_clean.sh --run <run id or unique substring> --apply
# Selectors: --failed  --older-than DAYS  --keep-last [N]  --run ID  --caches  --cache DATASET  --orphan-caches  --old-caches [DAYS]  --old-logs
set -o pipefail
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_common.sh"
need_venv
exec "$PY" "$OPS" clean "$@"
