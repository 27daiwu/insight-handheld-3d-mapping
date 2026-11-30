# shellcheck shell=bash
# Shared helpers for start.sh / stop.sh / status.sh / install.sh / scripts/*.sh (sourced, not executed).
MAPPING_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export MAPPING_DIR
case ":$PATH:" in *:/usr/bin:*) ;; *) PATH="$PATH:/usr/local/bin:/usr/bin:/bin" ;; esac
export PATH
: "${HOME:=$(getent passwd "$(id -u)" | cut -d: -f6)}"; export HOME
VENV="${MAPPING_VENV:-$MAPPING_DIR/.venv}"
PY="$VENV/bin/python"
OPS="$MAPPING_DIR/scripts/mapping_ops.py"

die() { echo "error: $*" >&2; exit "${2:-1}"; }

need_venv() {
  [ -x "$PY" ] || die "python environment not found at $VENV — run ./install.sh first (MAPPING_VENV=... selects another venv)" 2
}

# ROS 2 Humble (+ optional user-space overlay): needed to read bags; the server's jobs source it again themselves.
ros_env() {
  set +u
  # shellcheck disable=SC1091
  source "$MAPPING_DIR/scripts/env.sh" >/dev/null 2>&1 || true
}

ops() { "$PY" "$OPS" "$@"; }
