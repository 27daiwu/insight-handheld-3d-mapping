#!/usr/bin/env bash
# First-time install (idempotent):  ./install.sh [--check-only] [--no-deps] [-h]
#   creates .venv (--system-site-packages) if missing, installs requirements.txt, checks ROS 2 / GPU / CUDA, prints a checklist.
#   MAPPING_VENV=/path   use another venv location (e.g. for a fresh-install test)
#   MAPPING_PYTHON=/usr/bin/python3.10   base interpreter (default /usr/bin/python3; must be 3.10 for ROS 2 Humble)
set -o pipefail
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/scripts/_common.sh"
CHECK_ONLY=0; NO_DEPS=0
for a in "$@"; do
  case "$a" in
    --check-only) CHECK_ONLY=1 ;;
    --no-deps) NO_DEPS=1 ;;
    -h|--help) sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) die "unknown option $a (see --help)" 2 ;;
  esac
done

echo "== insight-mapping install ($MAPPING_DIR)"
echo "   venv: $VENV"

# 1. base interpreter -------------------------------------------------------------------------------------------
BASEPY="${MAPPING_PYTHON:-}"
if [ -z "$BASEPY" ]; then
  for c in /usr/bin/python3.10 /usr/bin/python3; do [ -x "$c" ] && { BASEPY="$c"; break; }; done
fi
[ -n "$BASEPY" ] && [ -x "$BASEPY" ] || die "no system python3 found (install python3.10)" 2
PYV="$("$BASEPY" -c 'import sys;print("%d.%d"%sys.version_info[:2])')"
case "$PYV" in 3.1[0-9]) ;; *) die "base python is $PYV, need >= 3.10 ($BASEPY)" 2 ;; esac
echo "   base python: $BASEPY ($PYV)"

# 2. virtualenv -------------------------------------------------------------------------------------------------
if [ -x "$PY" ]; then
  echo "[ OK ] venv exists"
elif [ "$CHECK_ONLY" = 1 ]; then
  die "venv missing at $VENV (run ./install.sh without --check-only)" 2
else
  echo "-- creating venv (with --system-site-packages: apt numpy/scipy/opencv/ROS stay visible)"
  VE="$(command -v virtualenv || true)"; [ -z "$VE" ] && [ -x "$HOME/.local/bin/virtualenv" ] && VE="$HOME/.local/bin/virtualenv"
  if [ -n "$VE" ]; then
    "$VE" --system-site-packages -p "$BASEPY" "$VENV" || die "virtualenv failed" 2
  elif "$BASEPY" -c 'import ensurepip, venv' 2>/dev/null; then
    "$BASEPY" -m venv --system-site-packages "$VENV" || die "python -m venv failed" 2
  else
    die "neither 'virtualenv' nor python3-venv is available: pip3 install --user virtualenv   (or: sudo apt install python3-venv)" 2
  fi
  echo "[ OK ] venv created"
fi

# 3. dependencies -----------------------------------------------------------------------------------------------
if [ "$CHECK_ONLY" = 1 ] || [ "$NO_DEPS" = 1 ]; then
  echo "-- dependency installation skipped (--check-only/--no-deps)"
else
  TMPREQ="$(mktemp /tmp/mapping_req.XXXXXX)"; trap 'rm -f "$TMPREQ"' EXIT
  "$PY" "$OPS" reqs "$MAPPING_DIR/requirements.txt" "$TMPREQ" || die "cannot read requirements.txt" 2
  echo "-- pip install -r requirements.txt (idempotent; numpy is never upgraded)"
  if ! "$PY" -m pip install --disable-pip-version-check -r "$TMPREQ"; then
    echo "[FAIL] pip install failed (network/proxy/index problem?). Fix the connection and re-run ./install.sh;" >&2
    echo "       offline: pip download the wheels on another machine, then 'pip install --no-index --find-links DIR -r requirements.txt'." >&2
    exit 3
  fi
  NP="$("$PY" -c 'import numpy;print(numpy.__version__)')"
  case "$NP" in 1.*) ;; *) die "numpy $NP in the venv: numpy>=2 breaks the stack — pip install 'numpy<2'" 3 ;; esac
fi

# 4. checklist ---------------------------------------------------------------------------------------------------
echo "-- checklist"
"$PY" "$OPS" check --deep --no-config
RC=$?
if [ $RC -eq 0 ]; then
  echo "== install complete.  Next: ./start.sh   (then open http://127.0.0.1:8765/)"
else
  echo "== install finished with failures above (exit $RC)."
fi
exit $RC
