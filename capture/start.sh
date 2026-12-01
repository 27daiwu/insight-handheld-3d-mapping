#!/usr/bin/env bash
# 宸镜 Insight Capture Console — 一键启动
#   ./start.sh            前台运行（Ctrl-C 退出；退出 Web 服务不会影响正在进行的录制）
#   ./start.sh --daemon   后台运行（日志: <数据根>/.console/console.log）
#   ./start.sh --stop     停止 Web 服务（只停控制台，不停 Recorder）
#   ./start.sh --status   查看运行状态
#   ./start.sh --check    只做环境/端口/依赖检查
# 环境变量: INSIGHT_DATA_ROOT  INSIGHT_PORT(8080)  INSIGHT_HOST(127.0.0.1)  INSIGHT_ROS_DOMAIN_ID(9)  INSIGHT_ROS_LOCALHOST_ONLY(0)
#           INSIGHT_HISTORY_ROOTS(冒号分隔的只读历史目录)  INSIGHT_NO_BROWSER=1  INSIGHT_MOCK=1(无 ROS 的界面演示)
set -u
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE=run
for a in "$@"; do case "$a" in
  --daemon|-d) MODE=daemon;; --stop) MODE=stop;; --status) MODE=status;; --check) MODE=check;;
  -h|--help) sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//'; exit 0;;
  *) echo "未知参数: $a" >&2; exit 2;; esac; done

HOST="${INSIGHT_HOST:-127.0.0.1}"; PORT="${INSIGHT_PORT:-8080}"
URL="http://127.0.0.1:${PORT}"
red(){ printf '\033[31m%s\033[0m\n' "$*" >&2; }; grn(){ printf '\033[32m%s\033[0m\n' "$*"; }; say(){ printf '%s\n' "$*"; }

# ---- 环境（默认值固定为验收配置；仅测试时用 INSIGHT_* 覆盖）
if [ -z "${ROS_DISTRO:-}" ]; then
  if [ -f /opt/ros/humble/setup.bash ]; then set +u; source /opt/ros/humble/setup.bash; set -u; else red "找不到 /opt/ros/humble/setup.bash：请先安装 ROS 2 Humble"; exit 3; fi
fi
# 解释器：ROS 2 Humble 绑定的是系统 Python（3.10）；conda/venv 的 python3 排在 PATH 前面时会找不到 rclpy。可用 INSIGHT_PYTHON 覆盖。
PY="${INSIGHT_PYTHON:-}"; [ -z "$PY" ] && { [ -x /usr/bin/python3 ] && PY=/usr/bin/python3 || PY=python3; }
export ROS_DOMAIN_ID="${INSIGHT_ROS_DOMAIN_ID:-9}"
export ROS_LOCALHOST_ONLY="${INSIGHT_ROS_LOCALHOST_ONLY:-0}"
export INSIGHT_DATA_ROOT="${INSIGHT_DATA_ROOT:-$HOME/insight_data/sessions}"
export PYTHONPATH="$DIR:${PYTHONPATH:-}"
if [ -z "${INSIGHT_HISTORY_ROOTS:-}" ]; then
  H=""; for d in "$HOME/insight_data/real_acceptance" "$HOME/insight_data/real"; do [ -d "$d" ] && H="${H:+$H:}$d"; done
  export INSIGHT_HISTORY_ROOTS="$H"
fi
mkdir -p "$INSIGHT_DATA_ROOT/.console" 2>/dev/null || { red "无法创建数据目录 $INSIGHT_DATA_ROOT"; exit 3; }
PIDF="$INSIGHT_DATA_ROOT/.console/console.pid"; LOGF="$INSIGHT_DATA_ROOT/.console/console.log"

health(){ "$PY" - "$URL" <<'E'
import json,sys,urllib.request
try:
    op=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    d=json.load(op.open(sys.argv[1]+"/api/health",timeout=2)); print(d.get("product","other") if d.get("ok") else "other")
except Exception: print("none")
E
}
port_busy(){ "$PY" - "$PORT" <<'E'
import socket,sys
s=socket.socket(); s.settimeout(1)
try: s.connect(("127.0.0.1",int(sys.argv[1]))); print(1)
except Exception: print(0)
E
}
console_pid(){ [ -f "$PIDF" ] && p=$(cat "$PIDF" 2>/dev/null) && [ -n "$p" ] && kill -0 "$p" 2>/dev/null && tr '\0' ' ' < "/proc/$p/cmdline" | grep -q "insight_capture" && echo "$p"; }
open_browser(){
  [ "${INSIGHT_NO_BROWSER:-0}" = 1 ] && return 0
  if command -v wslview >/dev/null 2>&1; then wslview "$URL" >/dev/null 2>&1 && return 0; fi
  if command -v explorer.exe >/dev/null 2>&1; then explorer.exe "$URL" >/dev/null 2>&1; return 0; fi   # WSL2（explorer 返回码恒为 1，忽略）
  if command -v xdg-open >/dev/null 2>&1; then xdg-open "$URL" >/dev/null 2>&1 & return 0; fi
  return 1
}

case "$MODE" in
status)
  p=$(console_pid) && { grn "控制台运行中 pid $p  $URL  (数据根 $INSIGHT_DATA_ROOT)"; exit 0; }
  say "控制台未运行"; exit 1;;
stop)
  p=$(console_pid) || { say "控制台未运行"; exit 0; }
  say "停止控制台 pid $p（SIGTERM；正在进行的录制由独立的 supervisor 进程负责，不受影响）"
  lp=$(cat "$PIDF.loop" 2>/dev/null); [ -n "$lp" ] && kill -TERM "$lp" 2>/dev/null     # 先停看护循环，避免它把控制台再拉起
  kill -TERM "$p" 2>/dev/null; for _ in $(seq 1 100); do kill -0 "$p" 2>/dev/null || break; sleep 0.1; done
  kill -0 "$p" 2>/dev/null && { red "未在 10 s 内退出，请手动处理 pid $p（不建议 kill -9：会扰动 ROS 发布者约 25 s）"; exit 1; }
  rm -f "$PIDF" "$PIDF.loop"; grn "已停止"; exit 0;;
esac

# ---- 依赖检查
bad=0
command -v ros2 >/dev/null 2>&1 || { red "缺少 ros2 命令"; bad=1; }
"$PY" - <<'E' || bad=1
import importlib.util,sys
miss=[m for m in ("rclpy","yaml","cv2","numpy","sqlite3") if importlib.util.find_spec(m) is None]
if miss: print("缺少 Python 依赖: "+", ".join(miss),file=sys.stderr); sys.exit(1)
E
[ -f "$DIR/insight_capture/console/static/index.html" ] || { red "缺少前端文件 insight_capture/console/static/index.html"; bad=1; }
[ "$bad" = 0 ] || exit 3

# ---- 重复启动检测
if [ "$(port_busy)" = 1 ]; then
  case "$(health)" in
    insight-console) grn "控制台已在运行: $URL"; p=$(console_pid) && say "pid $p"; open_browser; exit 0;;
    *) red "端口 $PORT 被其他程序占用（不是宸镜控制台）。请换端口: INSIGHT_PORT=8081 ./start.sh"; exit 4;;
  esac
fi
if p=$(console_pid); then red "pid $p 仍在运行但端口 $PORT 不可达，请先 ./start.sh --stop"; exit 4; fi

# 当前是否有录制（仅提示；Web 服务重启不影响它）
act="$INSIGHT_DATA_ROOT/ACTIVE"; [ -f "$act" ] && say "提示: 检测到进行中的录制 $(cat "$act")，控制台启动后会自动接管显示（录制不受影响）"
ros2 daemon start >/dev/null 2>&1 || true      # WSL2: 独立进程发现需要 ros2 daemon

[ "$MODE" = check ] && { grn "环境检查通过（域 $ROS_DOMAIN_ID, LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY, 数据根 $INSIGHT_DATA_ROOT, 端口 $PORT 空闲）"; exit 0; }

ARGS=(console --host "$HOST" --port "$PORT")
[ "${INSIGHT_MOCK:-0}" = 1 ] && ARGS+=(--mock)
[ "$HOST" != 127.0.0.1 ] && [ "$HOST" != localhost ] && ARGS+=(--allow-remote)

# 看护循环：控制台异常退出（崩溃）时自动重启，60 s 内连续崩溃 >5 次则放弃；正常退出 / 收到停止信号则不重启。
# 只看护 Web 控制台本身；Recorder 是独立会话的进程，从不在此循环内。
run_loop(){
  echo $BASHPID > "$PIDF.loop"; STOP=0; CH=""; crashes=0; t0=$(date +%s)
  trap 'STOP=1; [ -n "$CH" ] && kill -TERM "$CH" 2>/dev/null' INT TERM HUP
  while [ "$STOP" = 0 ]; do
    "$PY" -m insight_capture "${ARGS[@]}" & CH=$!; echo "$CH" > "$PIDF"
    wait "$CH"; rc=$?
    while kill -0 "$CH" 2>/dev/null; do wait "$CH" 2>/dev/null; sleep 0.1; done      # 被信号打断的 wait：等控制台真正退出
    [ "$STOP" = 1 ] && break
    [ "$rc" = 0 ] && break
    now=$(date +%s); [ $((now - t0)) -gt 60 ] && { crashes=0; t0=$now; }; crashes=$((crashes + 1))
    echo "$(date '+%F %T') [start.sh] 控制台异常退出 rc=$rc，第 $crashes 次；录制进程不受影响" >&2
    [ "$crashes" -gt 5 ] && { echo "$(date '+%F %T') [start.sh] 60 s 内连续崩溃，放弃重启" >&2; break; }
    sleep 1
  done
  rm -f "$PIDF" "$PIDF.loop"
}
wait_health(){ for _ in $(seq 1 100); do [ "$(health)" = insight-console ] && return 0; p=$(cat "$PIDF" 2>/dev/null); lp=$(cat "$PIDF.loop" 2>/dev/null); [ -n "$lp" ] && ! kill -0 "$lp" 2>/dev/null && return 1; sleep 0.2; done; return 1; }

if [ "$MODE" = daemon ]; then
  ( exec >>"$LOGF" 2>&1 < /dev/null; run_loop ) &
  disown 2>/dev/null || true
  if wait_health; then grn "控制台已启动: $URL （pid $(cat "$PIDF")，日志 $LOGF）"; open_browser; exit 0; fi
  red "启动失败，日志末尾:"; tail -20 "$LOGF" >&2; exit 5
fi

# 前台：Ctrl-C 只停控制台
( run_loop > >(tee -a "$LOGF") 2>&1 ) &
LP=$!
cleanup(){ lp=$(cat "$PIDF.loop" 2>/dev/null); [ -n "$lp" ] && kill -TERM "$lp" 2>/dev/null; for _ in $(seq 1 100); do kill -0 "$LP" 2>/dev/null || break; sleep 0.1; done; rm -f "$PIDF" "$PIDF.loop"; say "控制台已退出（录制进程不受影响）"; exit 0; }
trap cleanup INT TERM HUP
if wait_health; then grn "控制台已启动: $URL   (Ctrl-C 退出)"; open_browser; else red "启动失败"; cleanup; fi
wait "$LP"; rm -f "$PIDF" "$PIDF.loop"
