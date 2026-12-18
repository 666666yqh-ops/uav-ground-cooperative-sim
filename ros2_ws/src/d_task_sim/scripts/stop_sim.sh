#!/usr/bin/env bash
# 停止由 run_sim.sh 启动的仿真进程（仅处理 PID 文件记录的进程）
set -u
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"
LOG_DIR="${D_TASK_LOG_DIR:-$WS_DIR/logs}"
PIDFILE="$LOG_DIR/d_task_sim.pids"

if [ ! -f "$PIDFILE" ]; then
  echo "没有找到 PID 文件: $PIDFILE（可能已经停止）"
  exit 0
fi

while IFS=: read -r name pid; do
  [ -n "${pid:-}" ] || continue
  if kill -0 "$pid" 2>/dev/null; then
    echo "停止 $name (pid=$pid)"
    kill "$pid" 2>/dev/null
  fi
done < "$PIDFILE"
sleep 1.5
while IFS=: read -r name pid; do
  [ -n "${pid:-}" ] || continue
  if kill -0 "$pid" 2>/dev/null; then
    echo "强制结束 $name (pid=$pid)"
    kill -9 "$pid" 2>/dev/null
  fi
done < "$PIDFILE"
rm -f "$PIDFILE"
echo "已停止。"
