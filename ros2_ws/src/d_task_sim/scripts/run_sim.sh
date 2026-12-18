#!/usr/bin/env bash
# 一键启动：Gazebo Classic 赛题场地 + PX4 SITL (d_iris) + d_task_node（含网页地面站）
#
# 用法：
#   bash run_sim.sh [throw|land]
# 可选环境变量：
#   AUTO_START=1     启动后自动“一键启动”
#   WEB_PORT=8765    地面站端口（默认 8765，占用时自动顺延）
#   GUI=1            额外启动 gzclient 3D 视图（需要 WSLg/X 显示）
#   PERCEPTION=camera|camera 之外可设 ideal
#   CONTROLLER=px4_offboard|baseline|myteam|path.py  飞控/小车控制（默认 px4_offboard：内置 PX4 飞手；
#              其他值加载 controllers/*，用其 Command 速度指令驱动 PX4 与小车）
#   PX4_DIR=$HOME/sim_ws/PX4-Autopilot

TASK="${1:-throw}"
case "$TASK" in
  throw|land) ;;
  *) echo "用法: bash run_sim.sh [throw|land]"; exit 2 ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"                 # .../ros2_ws/src/d_task_sim
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"                  # .../ros2_ws
PROJECT_ROOT="${D_TASK_PROJECT_ROOT:-$(cd "$WS_DIR/.." && pwd)}"
PX4_DIR="${PX4_DIR:-$HOME/sim_ws/PX4-Autopilot}"
BLD="$PX4_DIR/build/px4_sitl_default"
LOG_DIR="${D_TASK_LOG_DIR:-$WS_DIR/logs}"
PIDFILE="$LOG_DIR/d_task_sim.pids"
STAMP="$(date +%Y%m%d_%H%M%S)"
WEB_PORT="${WEB_PORT:-8765}"
AUTO_START="${AUTO_START:-0}"
GUI="${GUI:-0}"
PERCEPTION="${PERCEPTION:-camera}"
CONTROLLER="${CONTROLLER:-${D_TASK_CONTROLLER:-px4_offboard}}"

mkdir -p "$LOG_DIR"
GZ_LOG="$LOG_DIR/gzserver_${STAMP}.log"
PX4_LOG="$LOG_DIR/px4_${STAMP}.log"
NODE_LOG="$LOG_DIR/node_${STAMP}.log"
GUI_LOG="$LOG_DIR/gzclient_${STAMP}.log"

# ---- 依赖检查 ----
if [ ! -f /opt/ros/humble/setup.bash ]; then echo "缺少 ROS 2 Humble (/opt/ros/humble)"; exit 1; fi
if [ ! -x "$BLD/bin/px4" ]; then echo "缺少 PX4 SITL 可执行文件: $BLD/bin/px4（可设 PX4_DIR）"; exit 1; fi
if [ ! -f "$PKG_DIR/worlds/d_task_arena.world" ] || [ ! -f "$PKG_DIR/models/d_iris/d_iris.sdf" ]; then
  echo "缺少 Gazebo 资产，请先运行: python3 $PKG_DIR/scripts/gen_assets.py"; exit 1
fi

source /opt/ros/humble/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$WS_DIR/install/setup.bash"
else
  echo "尚未构建 ROS 2 工作区，请先执行:"
  echo "  cd $WS_DIR && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select d_task_sim"
  exit 1
fi
set -u

export DISPLAY="${DISPLAY:-:0}"
export GAZEBO_MODEL_DATABASE_URI=""   # 禁用在线模型库访问（离线快速启动）
export GAZEBO_MODEL_PATH="$PKG_DIR/models:$PX4_DIR/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models:$HOME/.gazebo/models:/usr/share/gazebo-11/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="/opt/ros/humble/lib:$BLD/build_gazebo-classic:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_RESOURCE_PATH="/usr/share/gazebo-11:${GAZEBO_RESOURCE_PATH:-}"
export LD_LIBRARY_PATH="$BLD/build_gazebo-classic:/opt/ros/humble/lib:${LD_LIBRARY_PATH:-}"
export D_TASK_PROJECT_ROOT="$PROJECT_ROOT"
export PX4_SYS_AUTOSTART=10015
export PX4_SIM_MODEL=gazebo-classic_d_iris
export PYTHONUNBUFFERED=1

# ---- 清理上一次由本脚本启动的进程（只动 PID 文件记录的进程） ----
if [ -f "$PIDFILE" ]; then
  while IFS=: read -r name pid; do
    [ -n "${pid:-}" ] || continue
    if kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null
    fi
  done < "$PIDFILE"
  sleep 1
  while IFS=: read -r name pid; do
    [ -n "${pid:-}" ] || continue
    if kill -0 "$pid" 2>/dev/null; then kill -9 "$pid" 2>/dev/null; fi
  done < "$PIDFILE"
  rm -f "$PIDFILE"
fi

if pgrep -x gzserver >/dev/null 2>&1; then
  echo "警告：检测到已有 gzserver 进程在运行，若不是本脚本启动的实例，请先手动结束它。"
fi

: > "$PIDFILE"
record_pid() { echo "$1:$2" >> "$PIDFILE"; }

cleanup() {
  trap - EXIT INT TERM
  echo ""
  echo "[run_sim] 正在停止本次仿真进程…"
  if [ -f "$PIDFILE" ]; then
    while IFS=: read -r name pid; do
      [ -n "${pid:-}" ] || continue
      kill "$pid" 2>/dev/null
    done < "$PIDFILE"
    sleep 1.5
    while IFS=: read -r name pid; do
      [ -n "${pid:-}" ] || continue
      if kill -0 "$pid" 2>/dev/null; then kill -9 "$pid" 2>/dev/null; fi
    done < "$PIDFILE"
    rm -f "$PIDFILE"
  fi
  echo "[run_sim] 已停止。日志目录: $LOG_DIR"
}
on_signal() { cleanup; exit 130; }
trap cleanup EXIT
trap on_signal INT TERM

# ---- 1. Gazebo Classic（含 gazebo_ros init/factory，world 内加载 gazebo_ros_state） ----
echo "[run_sim] 启动 Gazebo Classic 赛题场地…"
gzserver --verbose "$PKG_DIR/worlds/d_task_arena.world" \
  -s libgazebo_ros_init.so -s libgazebo_ros_factory.so > "$GZ_LOG" 2>&1 &
GZ_PID=$!
record_pid gzserver "$GZ_PID"

READY=0
for _ in $(seq 1 240); do
  if ! kill -0 "$GZ_PID" 2>/dev/null; then break; fi
  # gazebo_ros_state 是世界插件，在全部模型/插件加载完成后才打印该行
  if grep -q "Publishing states of gazebo models" "$GZ_LOG" 2>/dev/null; then READY=1; break; fi
  sleep 0.5
done
if [ "$READY" != "1" ]; then
  echo "[run_sim] gzserver 未能完成世界加载，日志末尾："
  tail -n 30 "$GZ_LOG"
  exit 1
fi
# 世界加载完成后稍等，确保工厂/服务已开始处理请求（过早发送工厂请求会卡死）
sleep 1.0

# ---- 2. 生成 PX4 无人机（d_iris：iris + 56° 下视相机） ----
echo "[run_sim] 生成无人机模型 d_iris…"
SPAWN_OK=0
for attempt in 1 2 3; do
  timeout 40 gz model --spawn-file="$PKG_DIR/models/d_iris/d_iris.sdf" --model-name=d_iris \
    -x 1.125 -y 1.125 -z 0.2 >> "$LOG_DIR/spawn_${STAMP}.log" 2>&1
  if timeout 5 gz model --info -m d_iris 2>/dev/null | grep -q 'name: "d_iris"'; then
    SPAWN_OK=1
    break
  fi
  echo "[run_sim] d_iris 生成未确认（第 ${attempt} 次），重试…"
  sleep 1
done
if [ "$SPAWN_OK" != "1" ]; then
  echo "[run_sim] 无法在 Gazebo 中生成 d_iris，spawn 日志："
  tail -n 20 "$LOG_DIR/spawn_${STAMP}.log"
  exit 1
fi
# 等待相机插件就绪（Gazebo 侧加载模型/相机需要一点时间）
sleep 2.0

if [ "$GUI" = "1" ]; then
  echo "[run_sim] 启动 gzclient 3D 视图（WSLg）…"
  gzclient --verbose > "$GUI_LOG" 2>&1 &
  record_pid gzclient "$!"
fi

# ---- 3. PX4 SITL（Gazebo Classic 插件通过 TCP 4560 与 PX4 飞控连接） ----
echo "[run_sim] 启动 PX4 SITL（airframe 10015, Gazebo Classic）…"
( cd "$BLD/rootfs" && exec "$BLD/bin/px4" -d "$BLD/etc" ) > "$PX4_LOG" 2>&1 &
PX4_PID=$!
record_pid px4 "$PX4_PID"
sleep 2

# ---- 4. ROS 2 主节点（感知/飞手/裁判/地面站） ----
echo "[run_sim] 启动 ROS 2 节点 d_task_node（任务=${TASK}, 感知=${PERCEPTION}, 控制器=${CONTROLLER}, 自动启动=${AUTO_START}）"
echo "[run_sim] 地面站: http://127.0.0.1:${WEB_PORT}/ （Ctrl+C 退出）"
echo "[run_sim] 日志: node=${NODE_LOG}  gzserver=${GZ_LOG}  px4=${PX4_LOG}"

NODE_ARGS=(--ros-args -p "task:=${TASK}" -p "web_port:=${WEB_PORT}" -p "perception:=${PERCEPTION}" -p "controller:=${CONTROLLER}")
if [ "$AUTO_START" = "1" ]; then
  NODE_ARGS+=(-p "auto_start:=true")
else
  NODE_ARGS+=(-p "auto_start:=false")
fi
# 后台运行节点并实时转显日志：这样 bash 能立即响应 SIGINT/SIGTERM 执行清理
ros2 run d_task_sim d_task_node "${NODE_ARGS[@]}" > "$NODE_LOG" 2>&1 &
NODE_PID=$!
record_pid node "$NODE_PID"
tail -n +1 -f --pid="$NODE_PID" "$NODE_LOG" 2>/dev/null &
TAIL_PID=$!
wait "$NODE_PID"
RC=$?
kill "$TAIL_PID" 2>/dev/null || true
exit "$RC"
