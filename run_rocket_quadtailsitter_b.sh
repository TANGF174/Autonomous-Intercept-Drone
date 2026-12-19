#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-/home/ubuntu22/PX4-Autopilot}"
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
PX4_ETC="$PX4_DIR/build/px4_sitl_default/etc"
PX4_WORK_DIR="${PX4_WORK_DIR:-$SCRIPT_DIR/.px4-sitl/rocket_quadtailsitter_b}"
CUSTOM_MODELS="$SCRIPT_DIR/simulation/gz/models"
CUSTOM_WORLD="$SCRIPT_DIR/simulation/gz/worlds/rocket_quadtailsitter_b_world.sdf"
BRIDGE_CONFIG="${BRIDGE_CONFIG:-$SCRIPT_DIR/simulation/gz/rocket_quadtailsitter_b_bridge.yaml}"
PROJECT_SERVER_CONFIG="$SCRIPT_DIR/simulation/gz/quadtailsitter_camera_server.config"
BRIDGE_PID=""
GZ_PID=""
MONITOR_PID=""
BLACKBOX_DIR="${BLACKBOX_DIR:-$SCRIPT_DIR/logs/resource-blackbox}"
SIM_MIN_AVAILABLE_MIB="${SIM_MIN_AVAILABLE_MIB:-3072}"
SIM_MAX_RSS_MIB="${SIM_MAX_RSS_MIB:-18432}"
BLACKBOX_LABEL="${BLACKBOX_LABEL:-rocket-b}"
ENABLE_BRIDGE="${ENABLE_BRIDGE:-1}"
ENABLE_GUI="${ENABLE_GUI:-1}"
ENABLE_GSTREAMER="${ENABLE_GSTREAMER:-0}"

if [[ "$ENABLE_BRIDGE" != "0" && "$ENABLE_BRIDGE" != "1" ]]; then
  echo "错误：ENABLE_BRIDGE 只能是 0 或 1。" >&2
  exit 1
fi

if [[ "$ENABLE_GUI" != "0" && "$ENABLE_GUI" != "1" ]]; then
  echo "错误：ENABLE_GUI 只能是 0 或 1。" >&2
  exit 1
fi

if [[ "$ENABLE_GSTREAMER" != "0" && "$ENABLE_GSTREAMER" != "1" ]]; then
  echo "错误：ENABLE_GSTREAMER 只能是 0 或 1。" >&2
  exit 1
fi

if [[ ! -x "$PX4_BIN" ]]; then
  echo "错误：找不到已编译的 PX4 SITL：$PX4_BIN" >&2
  echo "请先运行：cd $PX4_DIR && make px4_sitl gz_quadtailsitter" >&2
  exit 1
fi

mkdir -p "$PX4_WORK_DIR"

if [[ "$ENABLE_BRIDGE" == "1" ]] && ! command -v ros2 >/dev/null 2>&1; then
  echo "错误：找不到 ros2，请先加载 ROS 2 环境。" >&2
  exit 1
fi

if pgrep -x px4 >/dev/null 2>&1; then
  echo "错误：已有 PX4 实例正在运行。请先在原 PX4 终端按 Ctrl+C。" >&2
  exit 1
fi

if pgrep -f 'gz sim .*rocket_quadtailsitter_b_world[.]sdf' >/dev/null 2>&1; then
  echo "错误：已有尾座式 Gazebo 仿真实例正在运行。请先在原终端按 Ctrl+C。" >&2
  exit 1
fi

cleanup() {
  if [[ -n "$MONITOR_PID" ]] && kill -0 "$MONITOR_PID" 2>/dev/null; then
    kill "$MONITOR_PID" 2>/dev/null || true
    wait "$MONITOR_PID" 2>/dev/null || true
  fi
  if [[ -n "$BRIDGE_PID" ]] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
    kill "$BRIDGE_PID" 2>/dev/null || true
    wait "$BRIDGE_PID" 2>/dev/null || true
  fi
  if [[ -n "$GZ_PID" ]] && kill -0 "$GZ_PID" 2>/dev/null; then
    # Gazebo starts server / GUI children. It runs in its own process group so
    # Ctrl+C can clean up the complete simulation instead of leaving a server.
    kill -- -"$GZ_PID" 2>/dev/null || kill "$GZ_PID" 2>/dev/null || true
    wait "$GZ_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

: "${GZ_SIM_RESOURCE_PATH:=}"
: "${GZ_SIM_SYSTEM_PLUGIN_PATH:=}"
export GZ_SIM_RESOURCE_PATH GZ_SIM_SYSTEM_PLUGIN_PATH
source "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
export GZ_SIM_RESOURCE_PATH="$CUSTOM_MODELS:${GZ_SIM_RESOURCE_PATH:-}"
if [[ "$ENABLE_GSTREAMER" == "0" ]]; then
  export GZ_SIM_SERVER_CONFIG_PATH="$PROJECT_SERVER_CONFIG"
  echo "已禁用 PX4 GstCameraSystem（ROS 原始图像桥不需要 UDP H.264 推流）"
else
  echo "已启用 PX4 GstCameraSystem：$GZ_SIM_SERVER_CONFIG_PATH"
fi

echo "启动 Gazebo 和小火箭外形四旋翼尾座式模型（版本 B）"
GZ_ARGS=(-r "$CUSTOM_WORLD")
if [[ "$ENABLE_GUI" == "0" ]]; then
  GZ_ARGS=(-s --headless-rendering -r "$CUSTOM_WORLD")
  echo "诊断模式：不启动 Gazebo GUI，保留服务端离屏相机渲染"
fi
setsid gz sim "${GZ_ARGS[@]}" > "$SCRIPT_DIR/rocket_quadtailsitter_b_gazebo.log" 2>&1 &
GZ_PID=$!

mkdir -p "$BLACKBOX_DIR"
python3 "$SCRIPT_DIR/tools/sim_resource_blackbox.py" \
  --pid "$GZ_PID" \
  --log-dir "$BLACKBOX_DIR" \
  --label "$BLACKBOX_LABEL" \
  --min-available-mib "$SIM_MIN_AVAILABLE_MIB" \
  --max-tree-rss-mib "$SIM_MAX_RSS_MIB" &
MONITOR_PID=$!
echo "资源黑匣子已启动：$BLACKBOX_DIR"
echo "内存保护阈值：可用内存低于 ${SIM_MIN_AVAILABLE_MIB} MiB，或 Gazebo 进程树超过 ${SIM_MAX_RSS_MIB} MiB"

echo "等待 Gazebo 世界就绪..."
for _ in {1..30}; do
  if gz service -l 2>/dev/null | grep -q '^/world/default/control$'; then
    break
  fi
  sleep 0.5
done

if ! gz service -l 2>/dev/null | grep -q '^/world/default/control$'; then
  echo "错误：Gazebo 世界未能及时启动。" >&2
  exit 1
fi

if [[ "$ENABLE_BRIDGE" == "1" ]]; then
  echo "启动 ROS 2 图像桥：/camera/image"
  ros2 run ros_gz_bridge parameter_bridge \
    --ros-args -p config_file:="$BRIDGE_CONFIG" &
  BRIDGE_PID=$!
else
  echo "诊断模式：不启动 ROS 2 图像桥"
fi

echo "启动 PX4 + Gazebo：rocket_quadtailsitter_b"
echo "出现 pxh> 后可输入：param set MIS_TAKEOFF_ALT 30"
echo "然后输入：param set NAV_LOITER_RAD 60"
echo "然后输入：commander takeoff"
echo "到达高度后输入：commander mode auto:loiter"
echo "最后输入：commander transition"

cd "$PX4_DIR"
PX4_SYS_AUTOSTART=4018 \
PX4_SIM_MODEL=gz_rocket_quadtailsitter_b \
PX4_GZ_WORLD=default \
PX4_GZ_STANDALONE=1 \
PX4_GZ_MODEL_NAME=rocket_quadtailsitter_b_0 \
PX4_PARAM_CA_ROTOR0_PX=0.105 \
PX4_PARAM_CA_ROTOR0_PY=0.166 \
PX4_PARAM_CA_ROTOR1_PX=-0.105 \
PX4_PARAM_CA_ROTOR1_PY=-0.166 \
PX4_PARAM_CA_ROTOR2_PX=0.105 \
PX4_PARAM_CA_ROTOR2_PY=-0.166 \
PX4_PARAM_CA_ROTOR3_PX=-0.105 \
PX4_PARAM_CA_ROTOR3_PY=0.166 \
PX4_PARAM_FW_AIRSPD_STALL=12 \
PX4_PARAM_FW_AIRSPD_MIN=15 \
PX4_PARAM_FW_AIRSPD_TRIM=20 \
PX4_PARAM_FW_AIRSPD_MAX=30 \
PX4_PARAM_FW_THR_TRIM=0.45 \
PX4_PARAM_FW_THR_MAX=0.9 \
PX4_PARAM_VT_ARSP_TRANS=17 \
PX4_PARAM_VT_F_TRANS_DUR=2.0 \
PX4_PARAM_FD_ESCS_EN=0 \
  "$PX4_BIN" -w "$PX4_WORK_DIR" "$PX4_ETC"
