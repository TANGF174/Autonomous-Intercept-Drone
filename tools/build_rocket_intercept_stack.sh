#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
ROS2_WS="${ROS2_WS:-/home/ubuntu22/ros2_ws}"
BUILD_DIR="$PROJECT_DIR/build/rocket_intercept"
INSTALL_DIR="$PROJECT_DIR/install/rocket_intercept"
LOG_DIR="$PROJECT_DIR/log/rocket_intercept"

if [[ ! -f "$ROS2_WS/install/setup.bash" ]]; then
  echo "错误：找不到 px4_msgs 工作空间：$ROS2_WS/install/setup.bash" >&2
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
source "$ROS2_WS/install/setup.bash"
set -u

echo "构建目标机、YOLO和火箭视觉PNG节点..."
cd "$PROJECT_DIR"
colcon --log-base "$LOG_DIR" build \
  --packages-up-to uav_target_sim uav_vision_dectect uav_rocket_vision_png \
  --base-paths \
    "$PROJECT_DIR/uav_common_msg" \
    "$PROJECT_DIR/uav_target_sim" \
    "$PROJECT_DIR/uav_vision_dectect" \
    "$PROJECT_DIR/uav_rocket_vision_png" \
  --build-base "$BUILD_DIR" \
  --install-base "$INSTALL_DIR" \
  --symlink-install

touch "$INSTALL_DIR/.build-stamp"
echo "完成：$INSTALL_DIR/setup.bash"
