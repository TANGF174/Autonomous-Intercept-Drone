#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-/home/ubuntu22/PX4-Autopilot}"
ROS2_WS="${ROS2_WS:-/home/ubuntu22/ros2_ws}"
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
PX4_ETC="$PX4_DIR/build/px4_sitl_default/etc"
PX4_WORK_DIR="${PX4_WORK_DIR:-$SCRIPT_DIR/.px4-sitl/rocket_intercept}"
XRCE_AGENT="${XRCE_AGENT:-/home/ubuntu22/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent}"
CUSTOM_MODELS="$SCRIPT_DIR/simulation/gz/models"
CUSTOM_WORLD="${CUSTOM_WORLD:-$SCRIPT_DIR/simulation/gz/worlds/rocket_intercept_world.sdf}"
BRIDGE_CONFIG="${BRIDGE_CONFIG:-$SCRIPT_DIR/simulation/gz/rocket_quadtailsitter_b_bridge.yaml}"
LAUNCH_CONFIG="${LAUNCH_CONFIG:-$SCRIPT_DIR/simulation/gz/config/rocket_intercept.yaml}"
PROJECT_SERVER_CONFIG="$SCRIPT_DIR/simulation/gz/quadtailsitter_camera_server.config"
LAUNCH_PLUGIN_SOURCE="$SCRIPT_DIR/simulation/gz/plugins/rocket_launch_impulse"
LAUNCH_PLUGIN_BUILD="$SCRIPT_DIR/build/gz_plugins/rocket_launch_impulse"
LAUNCH_PLUGIN_LIB="$LAUNCH_PLUGIN_BUILD/libRocketLaunchImpulse.so"
MANAGER_SETUP="$SCRIPT_DIR/install/rocket_launch_manager/setup.bash"
INTERCEPT_SETUP="$SCRIPT_DIR/install/rocket_intercept/setup.bash"
INTERCEPT_STAMP="$SCRIPT_DIR/install/rocket_intercept/.build-stamp"
BLACKBOX_DIR="${BLACKBOX_DIR:-$SCRIPT_DIR/logs/resource-blackbox}"
SIM_MIN_AVAILABLE_MIB="${SIM_MIN_AVAILABLE_MIB:-3072}"
SIM_MAX_RSS_MIB="${SIM_MAX_RSS_MIB:-18432}"
ENABLE_BRIDGE="${ENABLE_BRIDGE:-1}"
ENABLE_GUI="${ENABLE_GUI:-1}"
ENABLE_GSTREAMER="${ENABLE_GSTREAMER:-0}"
ENABLE_INTERCEPT_STACK="${ENABLE_INTERCEPT_STACK:-1}"
TARGET_GZ_POSE="${TARGET_GZ_POSE:-206,300}"
TARGET_ALTITUDE_M="${TARGET_ALTITUDE_M:-8.0}"
TARGET_MOTION_MODE="${TARGET_MOTION_MODE:-linear_one_way}"
TARGET_LINEAR_SPEED_MPS="${TARGET_LINEAR_SPEED_MPS:-15.0}"
TARGET_LINEAR_ACCEL_MPS2="${TARGET_LINEAR_ACCEL_MPS2:-4.0}"
TARGET_LINEAR_AXIS="${TARGET_LINEAR_AXIS:-heading}"
TARGET_LINEAR_DIRECTION="${TARGET_LINEAR_DIRECTION:-1.0}"
TARGET_LINEAR_YAW_DEG="${TARGET_LINEAR_YAW_DEG:-150.0}"
TARGET_PX4_MAX_SPEED_MPS="${TARGET_PX4_MAX_SPEED_MPS:-18.0}"
TARGET_PX4_ACCEL_MPS2="${TARGET_PX4_ACCEL_MPS2:-4.0}"
AUTO_TARGET_INTERCEPT_TRIGGER="${AUTO_TARGET_INTERCEPT_TRIGGER:-1}"
TARGET_MIN_CRUISE_SPEED_MPS="${TARGET_MIN_CRUISE_SPEED_MPS:-14.0}"
TARGET_SPEED_STABLE_S="${TARGET_SPEED_STABLE_S:-0.7}"
CAPTURE_STABLE_S="${CAPTURE_STABLE_S:-3.0}"
TARGET_ORIGIN_NORTH_M="${TARGET_ORIGIN_NORTH_M:-300.0}"
TARGET_ORIGIN_EAST_M="${TARGET_ORIGIN_EAST_M:-206.0}"
TARGET_ORIGIN_DOWN_M="${TARGET_ORIGIN_DOWN_M:-0.0}"
PREDICTED_GUIDANCE_READY_S="${PREDICTED_GUIDANCE_READY_S:-18.6}"
PREDICTED_ROCKET_READY_FORWARD_M="${PREDICTED_ROCKET_READY_FORWARD_M:-295.0}"
PREDICTED_ROCKET_READY_ALTITUDE_M="${PREDICTED_ROCKET_READY_ALTITUDE_M:-7.3}"
ACQUISITION_MIN_RANGE_M="${ACQUISITION_MIN_RANGE_M:-70.0}"
ACQUISITION_MAX_RANGE_M="${ACQUISITION_MAX_RANGE_M:-90.0}"
ACQUISITION_MAX_AZ_ERROR_DEG="${ACQUISITION_MAX_AZ_ERROR_DEG:-30.0}"
ACQUISITION_MAX_EL_ERROR_DEG="${ACQUISITION_MAX_EL_ERROR_DEG:-12.0}"
TARGET_PX4_INSTANCE="${TARGET_PX4_INSTANCE:-2}"
TARGET_PX4_PREFIX="${TARGET_PX4_PREFIX:-/px4_2/fmu}"
TARGET_SYSTEM_ID="${TARGET_SYSTEM_ID:-3}"
TARGET_PX4_WORK_DIR="${TARGET_PX4_WORK_DIR:-$SCRIPT_DIR/.px4-sitl/rocket_intercept_target}"
YOLO_BUSINESS_THRESHOLD="${YOLO_BUSINESS_THRESHOLD:-0.25}"

GZ_PID=""
BRIDGE_PID=""
MONITOR_PID=""
AGENT_PID=""
MANAGER_PID=""
TARGET_PX4_PID=""
TARGET_CONTROL_PID=""
DETECTOR_PID=""
GUIDANCE_PID=""
OWNS_AGENT=0

for flag in ENABLE_BRIDGE ENABLE_GUI ENABLE_GSTREAMER ENABLE_INTERCEPT_STACK \
            AUTO_TARGET_INTERCEPT_TRIGGER; do
  value="${!flag}"
  if [[ "$value" != "0" && "$value" != "1" ]]; then
    echo "错误：$flag 只能是 0 或 1。" >&2
    exit 1
  fi
done

if [[ ! -x "$PX4_BIN" ]]; then
  echo "错误：找不到 PX4 SITL：$PX4_BIN" >&2
  echo "请先运行：cd $PX4_DIR && make px4_sitl gz_quadtailsitter" >&2
  exit 1
fi
if [[ ! -f "$ROS2_WS/install/setup.bash" ]]; then
  echo "错误：找不到 ROS 2 px4_msgs 工作空间：$ROS2_WS" >&2
  exit 1
fi
if [[ ! -x "$XRCE_AGENT" ]] && ! command -v MicroXRCEAgent >/dev/null 2>&1; then
  echo "错误：找不到 MicroXRCEAgent。可通过 XRCE_AGENT 指定路径。" >&2
  exit 1
fi

if pgrep -x px4 >/dev/null 2>&1; then
  echo "错误：已有 PX4 实例正在运行。请先在原 PX4 终端按 Ctrl+C。" >&2
  exit 1
fi
custom_world_name="$(basename -- "$CUSTOM_WORLD")"
if pgrep -f "gz sim .*${custom_world_name//./[.]}" >/dev/null 2>&1; then
  echo "错误：小火箭拦截 Gazebo 世界已经在运行。" >&2
  exit 1
fi

cleanup() {
  for pid in "$GUIDANCE_PID" "$DETECTOR_PID" "$TARGET_CONTROL_PID" \
             "$MANAGER_PID" "$MONITOR_PID" "$BRIDGE_PID"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
  if [[ -n "$TARGET_PX4_PID" ]] && kill -0 "$TARGET_PX4_PID" 2>/dev/null; then
    kill -- -"$TARGET_PX4_PID" 2>/dev/null || kill "$TARGET_PX4_PID" 2>/dev/null || true
    wait "$TARGET_PX4_PID" 2>/dev/null || true
  fi
  if [[ "$OWNS_AGENT" == "1" && -n "$AGENT_PID" ]] && kill -0 "$AGENT_PID" 2>/dev/null; then
    kill -- -"$AGENT_PID" 2>/dev/null || kill "$AGENT_PID" 2>/dev/null || true
    wait "$AGENT_PID" 2>/dev/null || true
  fi
  if [[ -n "$GZ_PID" ]] && kill -0 "$GZ_PID" 2>/dev/null; then
    kill -- -"$GZ_PID" 2>/dev/null || kill "$GZ_PID" 2>/dev/null || true
    wait "$GZ_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if [[ ! -f "$MANAGER_SETUP" ]] || \
   find "$SCRIPT_DIR/uav_launch_manager" -type f -newer "$MANAGER_SETUP" | grep -q .; then
  "$SCRIPT_DIR/tools/build_rocket_launch_manager.sh"
fi
if [[ "$ENABLE_INTERCEPT_STACK" == "1" ]]; then
  if [[ ! -f "$INTERCEPT_SETUP" || ! -f "$INTERCEPT_STAMP" ]] || \
     find "$SCRIPT_DIR/uav_common_msg" "$SCRIPT_DIR/uav_target_sim" \
          "$SCRIPT_DIR/uav_vision_dectect" "$SCRIPT_DIR/uav_rocket_vision_png" \
          -type f -newer "$INTERCEPT_STAMP" | grep -q .; then
    "$SCRIPT_DIR/tools/build_rocket_intercept_stack.sh"
  fi
fi
if [[ ! -f "$LAUNCH_PLUGIN_LIB" ]] || \
   find "$LAUNCH_PLUGIN_SOURCE" -type f -newer "$LAUNCH_PLUGIN_LIB" | grep -q .; then
  "$SCRIPT_DIR/tools/build_rocket_launch_plugin.sh"
fi

set +u
source /opt/ros/humble/setup.bash
source "$ROS2_WS/install/setup.bash"
source "$MANAGER_SETUP"
if [[ "$ENABLE_INTERCEPT_STACK" == "1" ]]; then
  source "$INTERCEPT_SETUP"
fi
set -u

mkdir -p "$PX4_WORK_DIR" "$TARGET_PX4_WORK_DIR" "$BLACKBOX_DIR"

: "${GZ_SIM_RESOURCE_PATH:=}"
: "${GZ_SIM_SYSTEM_PLUGIN_PATH:=}"
export GZ_SIM_RESOURCE_PATH GZ_SIM_SYSTEM_PLUGIN_PATH
set +u
source "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
set -u
export GZ_SIM_RESOURCE_PATH="$CUSTOM_MODELS:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$LAUNCH_PLUGIN_BUILD:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
if [[ "$ENABLE_GSTREAMER" == "0" ]]; then
  export GZ_SIM_SERVER_CONFIG_PATH="$PROJECT_SERVER_CONFIG"
fi

if pgrep -f '(^|/)MicroXRCEAgent([[:space:]]|$).*udp4.*8888' >/dev/null 2>&1; then
  echo "复用已经运行的 MicroXRCEAgent（UDP 8888）"
else
  agent_command="$XRCE_AGENT"
  if [[ ! -x "$agent_command" ]]; then
    agent_command="$(command -v MicroXRCEAgent)"
  fi
  echo "启动 MicroXRCEAgent（UDP 8888）"
  setsid "$agent_command" udp4 -p 8888 > "$SCRIPT_DIR/rocket_launch_agent.log" 2>&1 &
  AGENT_PID=$!
  OWNS_AGENT=1
fi

echo "启动最终拦截世界：25度发射架 + 版本B飞行器"
GZ_ARGS=(-r "$CUSTOM_WORLD")
if [[ "$ENABLE_GUI" == "0" ]]; then
  GZ_ARGS=(-s --headless-rendering -r "$CUSTOM_WORLD")
fi
setsid gz sim "${GZ_ARGS[@]}" > "$SCRIPT_DIR/rocket_launch_gazebo.log" 2>&1 &
GZ_PID=$!

python3 "$SCRIPT_DIR/tools/sim_resource_blackbox.py" \
  --pid "$GZ_PID" \
  --log-dir "$BLACKBOX_DIR" \
  --label "rocket-launch-a" \
  --min-available-mib "$SIM_MIN_AVAILABLE_MIB" \
  --max-tree-rss-mib "$SIM_MAX_RSS_MIB" &
MONITOR_PID=$!

gazebo_ready() {
  local topics
  topics="$(gz topic -l 2>/dev/null || true)"
  gz service -i --service /world/default/scene/info 2>/dev/null | \
    grep -q 'Service providers' && \
    grep -q '^/rocket_launcher/release$' <<< "$topics" && \
    grep -q '^/rocket_launcher/launch$' <<< "$topics" && \
    grep -q '^/world/default/clock$' <<< "$topics"
}

echo "等待 Gazebo 世界、场景和发射接口全部就绪..."
for _ in {1..120}; do
  if gazebo_ready; then
    break
  fi
  sleep 0.5
done
if ! gazebo_ready; then
  echo "错误：Gazebo 世界未完整就绪（场景服务、仿真时钟或发射接口缺失）。" >&2
  echo "请检查：$SCRIPT_DIR/rocket_launch_gazebo.log" >&2
  exit 1
fi
echo "Gazebo 已就绪：场景可见，仿真时钟和发射接口正常。"

if [[ "$ENABLE_BRIDGE" == "1" ]]; then
  ros2 run ros_gz_bridge parameter_bridge \
    --ros-args -p config_file:="$BRIDGE_CONFIG" &
  BRIDGE_PID=$!
  echo "相机图像仍为：/camera/image"
fi

if [[ "$ENABLE_INTERCEPT_STACK" == "1" ]]; then
  echo "启动目标无人机：Gazebo ENU=($TARGET_GZ_POSE)，模式=$TARGET_MOTION_MODE，目标高度 ${TARGET_ALTITUDE_M} m"
  setsid env \
    PX4_GZ_STANDALONE=1 \
    PX4_GZ_WORLD=default \
    PX4_SYS_AUTOSTART=4001 \
    PX4_GZ_MODEL_POSE="$TARGET_GZ_POSE" \
    PX4_SIM_MODEL=gz_x500 \
    PX4_PARAM_COM_RC_IN_MODE=4 \
    PX4_PARAM_NAV_DLL_ACT=0 \
    "$PX4_BIN" -d -i "$TARGET_PX4_INSTANCE" -w "$TARGET_PX4_WORK_DIR" "$PX4_ETC" \
    > "$SCRIPT_DIR/rocket_intercept_target_px4.log" 2>&1 &
  TARGET_PX4_PID=$!

  echo "等待目标机 PX4 DDS 话题..."
  for _ in {1..80}; do
    if ros2 topic list 2>/dev/null | grep -q "^${TARGET_PX4_PREFIX}/out/vehicle_local_position$"; then
      break
    fi
    sleep 0.5
  done
  if ! ros2 topic list 2>/dev/null | grep -q "^${TARGET_PX4_PREFIX}/out/vehicle_local_position$"; then
    echo "错误：目标机 PX4 DDS 未就绪，请检查 rocket_intercept_target_px4.log" >&2
    exit 1
  fi

  # The x500 airframe applies NAV_DLL_ACT=2 after environment overrides.
  # Set the unattended-target failsafes after rcS has completed, before arming.
  "$PX4_DIR/build/px4_sitl_default/bin/px4-param" \
    --instance "$TARGET_PX4_INSTANCE" set NAV_DLL_ACT 0
  "$PX4_DIR/build/px4_sitl_default/bin/px4-param" \
    --instance "$TARGET_PX4_INSTANCE" set COM_RC_IN_MODE 4
  if [[ "$TARGET_MOTION_MODE" == "linear_one_way" ]]; then
    "$PX4_DIR/build/px4_sitl_default/bin/px4-param" \
      --instance "$TARGET_PX4_INSTANCE" set MPC_XY_VEL_MAX "$TARGET_PX4_MAX_SPEED_MPS"
    "$PX4_DIR/build/px4_sitl_default/bin/px4-param" \
      --instance "$TARGET_PX4_INSTANCE" set MPC_ACC_HOR "$TARGET_PX4_ACCEL_MPS2"
    "$PX4_DIR/build/px4_sitl_default/bin/px4-param" \
      --instance "$TARGET_PX4_INSTANCE" set MPC_ACC_HOR_MAX "$TARGET_PX4_ACCEL_MPS2"
  fi
  echo "目标机参数已就绪：禁用无GCS返航/摇杆；水平速度上限 ${TARGET_PX4_MAX_SPEED_MPS} m/s"

  ros2 launch uav_target_sim target_sim.launch.py \
    motion_mode:="$TARGET_MOTION_MODE" \
    target_altitude_m:="$TARGET_ALTITUDE_M" \
    linear_max_speed:="$TARGET_LINEAR_SPEED_MPS" \
    linear_acceleration:="$TARGET_LINEAR_ACCEL_MPS2" \
    linear_axis:="$TARGET_LINEAR_AXIS" \
    linear_direction:="$TARGET_LINEAR_DIRECTION" \
    linear_yaw_deg:="$TARGET_LINEAR_YAW_DEG" \
    px4_topic_prefix:="$TARGET_PX4_PREFIX" \
    target_system:="$TARGET_SYSTEM_ID" \
    > >(tee "$SCRIPT_DIR/rocket_intercept_target_control.log") 2>&1 &
  TARGET_CONTROL_PID=$!

  detector_display=true
  if [[ "$ENABLE_GUI" == "0" ]]; then
    detector_display=false
  fi
  ros2 run uav_vision_dectect uav_vision_dectect --ros-args \
    -p detector_conf_threshold:=0.25 \
    -p business_conf_threshold:="$YOLO_BUSINESS_THRESHOLD" \
    -p enable_tracking:=true \
    -p enable_display:="$detector_display" \
    > >(tee "$SCRIPT_DIR/rocket_intercept_yolo.log") 2>&1 &
  DETECTOR_PID=$!

  ros2 run uav_rocket_vision_png rocket_vision_png --ros-args \
    --params-file "$SCRIPT_DIR/uav_rocket_vision_png/config/rocket_vision_png.yaml" \
    -p target_origin_north_m:="$TARGET_ORIGIN_NORTH_M" \
    -p target_origin_east_m:="$TARGET_ORIGIN_EAST_M" \
    -p target_origin_down_m:="$TARGET_ORIGIN_DOWN_M" \
    > >(tee "$SCRIPT_DIR/rocket_intercept_guidance.log") 2>&1 &
  GUIDANCE_PID=$!

  echo "目标控制、YOLO和火箭视觉PNG节点已启动。发射服务会等待目标稳定READY。"
fi

echo "启动发射状态机（READY -> ALIGNING -> ARMING -> LAUNCH -> CAPTURE -> GUIDANCE_READY -> GUIDANCE_ACTIVE）"
auto_target_intercept_bool=false
if [[ "$AUTO_TARGET_INTERCEPT_TRIGGER" == "1" ]]; then
  auto_target_intercept_bool=true
fi
ros2 run uav_launch_manager rocket_launch_manager \
  --ros-args --params-file "$LAUNCH_CONFIG" \
  -p auto_target_intercept_trigger:="$auto_target_intercept_bool" \
  -p target_position_topic:="${TARGET_PX4_PREFIX}/out/vehicle_local_position" \
  -p target_min_cruise_speed_mps:="$TARGET_MIN_CRUISE_SPEED_MPS" \
  -p target_speed_stable_s:="$TARGET_SPEED_STABLE_S" \
  -p capture_stable_s:="$CAPTURE_STABLE_S" \
  -p target_origin_north_m:="$TARGET_ORIGIN_NORTH_M" \
  -p target_origin_east_m:="$TARGET_ORIGIN_EAST_M" \
  -p target_origin_down_m:="$TARGET_ORIGIN_DOWN_M" \
  -p predicted_guidance_ready_s:="$PREDICTED_GUIDANCE_READY_S" \
  -p predicted_rocket_ready_forward_m:="$PREDICTED_ROCKET_READY_FORWARD_M" \
  -p predicted_rocket_ready_altitude_m:="$PREDICTED_ROCKET_READY_ALTITUDE_M" \
  -p acquisition_min_range_m:="$ACQUISITION_MIN_RANGE_M" \
  -p acquisition_max_range_m:="$ACQUISITION_MAX_RANGE_M" \
  -p acquisition_max_az_error_deg:="$ACQUISITION_MAX_AZ_ERROR_DEG" \
  -p acquisition_max_el_error_deg:="$ACQUISITION_MAX_EL_ERROR_DEG" \
  > >(tee "$SCRIPT_DIR/rocket_launch_manager.log") 2>&1 &
MANAGER_PID=$!

echo
if [[ "$AUTO_TARGET_INTERCEPT_TRIGGER" == "1" ]]; then
  echo "自动发射已启用：目标稳定巡航后，在预计GUIDANCE_READY相机捕获窗口内自动触发。"
else
  echo "PX4 启动后，等待终端出现 READY 日志，再在第二个终端运行："
  echo "  cd $SCRIPT_DIR"
  echo "  ./tools/trigger_rocket_launch.sh"
fi
echo
echo "启动 PX4，连接已固定在发射架上的 rocket_quadtailsitter_b_0"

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
PX4_PARAM_FW_AIRSPD_TRIM=18 \
PX4_PARAM_FW_AIRSPD_MAX=22 \
PX4_PARAM_FW_THR_MIN=0.0 \
PX4_PARAM_FW_THR_TRIM=0.25 \
PX4_PARAM_FW_THR_MAX=0.45 \
PX4_PARAM_VT_ARSP_TRANS=17 \
PX4_PARAM_VT_F_TRANS_DUR=2.0 \
PX4_PARAM_FW_YR_P=0.05 \
PX4_PARAM_FW_YR_FF=0 \
PX4_PARAM_FW_R_LIM=52 \
PX4_PARAM_FW_PN_R_SLEW_MAX=20 \
PX4_PARAM_FD_ESCS_EN=0 \
PX4_PARAM_FD_FAIL_P=85 \
  "$PX4_BIN" -w "$PX4_WORK_DIR" "$PX4_ETC"
