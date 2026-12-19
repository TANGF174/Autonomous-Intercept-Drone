#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
ROS2_WS="${ROS2_WS:-/home/ubuntu22/ros2_ws}"

if [[ ! -f "$ROS2_WS/install/setup.bash" ]]; then
  echo "错误：找不到 px4_msgs 工作空间：$ROS2_WS/install/setup.bash" >&2
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
source "$ROS2_WS/install/setup.bash"
set -u

echo "构建 uav_launch_manager..."
cd "$PROJECT_DIR"
colcon --log-base "$PROJECT_DIR/log/rocket_launch_manager" build \
  --packages-select uav_launch_manager \
  --base-paths "$PROJECT_DIR/uav_launch_manager" \
  --build-base "$PROJECT_DIR/build/rocket_launch_manager" \
  --install-base "$PROJECT_DIR/install/rocket_launch_manager" \
  --symlink-install

echo "完成：$PROJECT_DIR/install/rocket_launch_manager/setup.bash"
