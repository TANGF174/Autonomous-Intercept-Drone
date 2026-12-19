#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
SOURCE_DIR="$PROJECT_DIR/simulation/gz/plugins/rocket_launch_impulse"
BUILD_DIR="$PROJECT_DIR/build/gz_plugins/rocket_launch_impulse"

echo "构建 Gazebo 精确发射插件..."
cmake -S "$SOURCE_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build "$BUILD_DIR" --parallel
echo "完成：$BUILD_DIR/libRocketLaunchImpulse.so"
