#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
ROS2_WS="${ROS2_WS:-/home/ubuntu22/ros2_ws}"

set +u
source /opt/ros/humble/setup.bash
source "$ROS2_WS/install/setup.bash"
set -u

if [[ ! -f "$PROJECT_DIR/install/rocket_launch_manager/setup.bash" ]]; then
  echo "错误：发射管理器尚未构建。请先运行：" >&2
  echo "  $PROJECT_DIR/tools/build_rocket_launch_manager.sh" >&2
  exit 1
fi
set +u
source "$PROJECT_DIR/install/rocket_launch_manager/setup.bash"
set -u

if ! timeout 3 ros2 service list 2>/dev/null | grep -qx '/rocket_launch/trigger'; then
  echo "错误：没有找到 /rocket_launch/trigger。" >&2
  echo "请先启动：$PROJECT_DIR/run_rocket_intercept_test.sh" >&2
  exit 1
fi

echo "触发小火箭发射..."
ros2 service call /rocket_launch/trigger std_srvs/srv/Trigger '{}'
