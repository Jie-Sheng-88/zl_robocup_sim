#!/bin/bash
# Start/stop script for the standalone referee-machine UI (no ROS dependency; the protocol is implemented in ../app/referee_core.py in this directory tree,
# it does not depend on sim_console, and the whole directory can be copied elsewhere and run).
#
# Usage:
#   ./start_referee_ui.sh [run|fg|stop|status] [gc_ui.py args...]
#     run     start in background (default): setsid + PID file
#     fg      start in foreground (Ctrl+C to exit, handy for watching the live status line)
#     stop    stop (SIGINT -> fallback SIGKILL)
#     status  show running status
#
# Pass-through argument examples:
#   ./start_referee_ui.sh run --http-port 8090 --target 127.0.0.1 --port 3838 \
#       --team-id 29 --opponent-team-id 30 --players-per-team 3
#
# Environment variables:
#   REFEREE_UI_LOG_DIR  override the log/PID directory (default runtime/referee_ui)
#
# Companion (in another terminal, domain 100, same domain as Brain):
#   ros2 launch game_controller launch.py
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
UI_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$UI_ROOT/.." && pwd)"
ENTRY="$UI_ROOT/app/gc_ui.py"

# Log directory: in this repo it always goes to runtime/referee_ui (runtime/ is gitignored),
# can be explicitly overridden with REFEREE_UI_LOG_DIR.
LOG_DIR="${REFEREE_UI_LOG_DIR:-$REPO_ROOT/runtime/referee_ui}"
LOG="$LOG_DIR/referee_ui.log"
PID_FILE="$LOG_DIR/referee_ui.pid"

# Log rotator (optional; falls back to plain redirection when missing): prefer the bundled copy, then the repo's scripts/.
ROTATOR=""
for cand in "$UI_ROOT/scripts/log_rotate.py" "$REPO_ROOT/scripts/log_rotate.py"; do
  if [ -f "$cand" ]; then ROTATOR="$cand"; break; fi
done

MODE="${1:-run}"
case "$MODE" in
  run|fg|stop|status) shift ;;
  *) MODE=run ;;
esac

is_running() {  # prints "pid cmd"; non-zero exit code when not running
  local out
  out="$(pgrep -a -f '[g]c_ui.py' | head -1)"
  [ -n "$out" ] || return 1
  printf '%s\n' "$out"
}

case "$MODE" in
  stop)
    if [ -f "$PID_FILE" ]; then kill -INT "$(cat "$PID_FILE")" 2>/dev/null || true; fi
    pkill -INT -f '[g]c_ui.py' 2>/dev/null || true
    sleep 2
    pkill -9 -f '[g]c_ui.py' 2>/dev/null || true
    rm -f "$PID_FILE"
    echo "裁判机 UI 已停止"
    ;;
  status)
    RUNNING="$(is_running || true)"
    if [ -n "$RUNNING" ]; then
      echo "运行中: $RUNNING"
      grep -E "面板:" "$LOG" 2>/dev/null | tail -1 || true
    else
      echo "未运行"
    fi
    ;;
  fg)
    exec python3 "$ENTRY" "$@"
    ;;
  run)
    if is_running >/dev/null 2>&1; then
      echo "已在运行（先 stop，或用 status 查看）: $(is_running)"
      exit 0
    fi
    mkdir -p "$LOG_DIR"
    if [ -f "$ROTATOR" ]; then
      # Long-running logs always go through log_rotate.py for size-based rotation (the rotator forwards SIGINT/SIGTERM).
      setsid nohup python3 "$ROTATOR" --log "$LOG" --max 8M --keep 2 -- \
        python3 "$ENTRY" "$@" >/dev/null 2>&1 &
    else
      setsid nohup python3 "$ENTRY" "$@" >"$LOG" 2>&1 &
    fi
    echo $! > "$PID_FILE"
    sleep 1.5
    echo "裁判机 UI 已启动（PID $(cat "$PID_FILE")），日志: $LOG"
    grep -E "面板:|UDP:|配合:" "$LOG" 2>/dev/null | tail -3 || true
    ;;
esac
