#!/usr/bin/env bash
# Run one guarded real PiPER takeaway-bag search, pick, and platform-place
# experiment, including telemetry recording and a live D435 view.

set -eo pipefail

WORKSPACE=/home/zyw/piper_pick_ws
CAN_INTERFACE=can0
CAN_BITRATE=1000000
READY_TIMEOUT=300
EXECUTION_CONFIRMATION=MOVE_REAL_PIPER_VISION_PICK_PLATFORM_PLACE
START_CONFIRMATION=START_REAL_TAKEAWAY_EXPERIMENT

usage() {
  cat <<'EOF'
用法：
  ./run_real_takeaway_experiment.sh
  ./run_real_takeaway_experiment.sh --dry-run
  ./run_real_takeaway_experiment.sh --help

默认执行一次完整真机实验：
  CAN 激活 -> 数据记录 -> 自动安全位归位 -> 外卖袋搜寻 -> 抓取/保持
  -> 平台搜寻/放置 -> 返回安全位。

--dry-run 仅检查环境并打印 ROS 2 launch 命令，不激活 CAN、不启动真机。
EOF
}

DRY_RUN=false
case "${1:-}" in
  '')
    ;;
  --dry-run)
    DRY_RUN=true
    ;;
  -h|--help)
    usage
    exit 0
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

if [[ ! -f "$WORKSPACE/install/setup.bash" ]]; then
  echo "错误：找不到 $WORKSPACE/install/setup.bash，请先完成 colcon build。" >&2
  exit 1
fi

# ROS 2 Humble setup scripts may inspect optional variables before defining
# them, so nounset is deliberately enabled only after sourcing both setups.
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
set -u

export DISPLAY="${DISPLAY:-:1}"

LAUNCH_COMMAND=(
  ros2 launch piper_takeaway_real_demo
  takeaway_vision_pick_hold.launch.py
  start_real_system:=true
  start_realsense:=true
  show_camera_view:=true
  startup_safe_park:=true
  start_motion_task:=true
  platform_place:=true
  active_observation:=true
  confirmation:="$EXECUTION_CONFIRMATION"
  lift_height:=0.05
  hold_seconds:=10.0
  gripper_force:=1.0
  gripper_pregrasp_open:=0.020
  gripper_release_open:=0.020
  grasp_pitch:=1.50
  lift_pitch_offset:=0.0
  reference_bag_yaw:=-1.57079632679
  return_to_zero_before_pick:=false
  use_sim_joint_limits:=true
  use_rviz:=false
)

echo "检查 ROS 2 可执行文件和相机显示环境……"
for package in piper_pick_demo piper_takeaway_real_demo rqt_image_view; do
  if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
    echo "错误：ROS 2 包不可用：$package" >&2
    exit 1
  fi
done

if ! command -v xset >/dev/null 2>&1; then
  echo "错误：缺少 xset，无法验证实时相机窗口的 DISPLAY。" >&2
  exit 1
fi
if ! xset q >/dev/null 2>&1; then
  echo "错误：无法连接 DISPLAY=$DISPLAY，相机观察窗口不能打开。" >&2
  exit 1
fi

if [[ "$DRY_RUN" == true ]]; then
  echo "DRY RUN：不会激活 CAN 或启动真机。"
  printf '启动命令：'
  printf ' %q' "${LAUNCH_COMMAND[@]}"
  printf '\n'
  exit 0
fi

PROCESS_PATTERN=(
  '[p]iper_single_ctrl'
  '[p]iper_real_trajectory_bridge'
  '[m]ove_group'
  '[r]ealsense2_camera_node'
  '[r]qt_image_view'
  '[p]ick_takeaway_bag'
  '[p]iper_active_observation'
  '[p]iper_startup_safe_park'
  '[t]akeaway_record_real_experiment'
  '[r]os2 bag record'
  '[t]akeaway_execute_on_ready'
)
PROCESS_REGEX="$(IFS='|'; echo "${PROCESS_PATTERN[*]}")"
if pgrep -af "$PROCESS_REGEX"; then
  echo "错误：检测到上轮或重复实验进程，已拒绝启动。" >&2
  echo "请先正常结束上轮实验并确认机械臂空载、安全。" >&2
  exit 1
fi

if ! lsusb | grep -q '8086:0b07'; then
  echo "错误：未检测到 Intel RealSense D435 (8086:0b07)。" >&2
  exit 1
fi

if [[ ! -t 0 ]]; then
  echo "错误：真机实验必须在交互式终端中启动。" >&2
  exit 1
fi

cat <<EOF

即将启动完整真机实验：
  - 启动后机械臂会自动低速规划到 safe_park；
  - READY 后会自动搜寻并执行一次抓取和平台放置；
  - D435 实时画面会自动打开；
  - 抓取搜寻阶段必须遮住平台上的 582，只让袋体 582 可见；
  - 机械臂运动范围必须无人、无线缆、无额外障碍物；
  - 操作者必须能够立即按下物理急停。

请输入以下口令确认：$START_CONFIRMATION
EOF
read -r -p '> ' operator_confirmation
if [[ "$operator_confirmation" != "$START_CONFIRMATION" ]]; then
  echo "确认口令不匹配，未启动实验。"
  exit 2
fi

echo "激活 $CAN_INTERFACE，波特率 $CAN_BITRATE……"
pkexec bash "$WORKSPACE/can_activate.sh" \
  "$CAN_INTERFACE" "$CAN_BITRATE"

if ! ip link show "$CAN_INTERFACE" | grep -q 'UP'; then
  echo "错误：$CAN_INTERFACE 未处于 UP 状态。" >&2
  exit 1
fi
if ! ip -details link show "$CAN_INTERFACE" | \
    grep -q "bitrate $CAN_BITRATE"; then
  echo "错误：$CAN_INTERFACE 波特率不是 $CAN_BITRATE。" >&2
  exit 1
fi
if ! timeout 3 candump -n 1 "$CAN_INTERFACE" >/dev/null 2>&1; then
  echo "错误：3 秒内没有收到 PiPER CAN 帧，请检查机械臂电源和急停。" >&2
  exit 1
fi

TRIAL="$WORKSPACE/experiment_results/real_integrated_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$TRIAL/ros_logs"
export ROS_LOG_DIR="$TRIAL/ros_logs"

printf '%s\n' \
  "start_time=$(date --iso-8601=seconds)" \
  "workspace=$WORKSPACE" \
  "display=$DISPLAY" \
  "can_interface=$CAN_INTERFACE" \
  "can_bitrate=$CAN_BITRATE" \
  "startup_safe_park=true" \
  "show_camera_view=true" \
  "platform_place=true" >"$TRIAL/RUN_INFO.txt"

RECORDER_PID=''
READY_PID=''
cleanup() {
  exit_code=$?
  trap - EXIT
  set +e

  if [[ -n "$READY_PID" ]] && kill -0 "$READY_PID" 2>/dev/null; then
    kill -INT "$READY_PID" 2>/dev/null
  fi
  if [[ -n "$READY_PID" ]]; then
    wait "$READY_PID" 2>/dev/null
  fi

  if [[ -n "$RECORDER_PID" ]] && kill -0 "$RECORDER_PID" 2>/dev/null; then
    echo "正在停止记录器并等待 zstd 压缩完成……"
    kill -INT "$RECORDER_PID" 2>/dev/null
  fi
  if [[ -n "$RECORDER_PID" ]]; then
    wait "$RECORDER_PID" 2>/dev/null
  fi

  printf 'end_time=%s\nexit_code=%s\n' \
    "$(date --iso-8601=seconds)" "$exit_code" >>"$TRIAL/RUN_INFO.txt"
  echo "实验数据目录：$TRIAL"
  exit "$exit_code"
}
trap cleanup EXIT

echo "启动无图像压缩记录器……"
ros2 run piper_takeaway_real_demo takeaway_record_real_experiment \
  --output "$TRIAL/rosbag" \
  --extra-topic /piper_startup_safe_park/status &
RECORDER_PID=$!
sleep 1
if ! kill -0 "$RECORDER_PID" 2>/dev/null; then
  echo "错误：实验记录器启动失败。" >&2
  exit 1
fi

echo "启动一次性 READY 执行器……"
ros2 run piper_takeaway_real_demo takeaway_execute_on_ready \
  --timeout "$READY_TIMEOUT" &
READY_PID=$!
sleep 1
if ! kill -0 "$READY_PID" 2>/dev/null; then
  echo "错误：READY 执行器启动失败。" >&2
  exit 1
fi

echo "实验目录：$TRIAL"
echo "开始完整真机 launch。正常完成并回到 safe_park 后按 Ctrl+C 收尾。"
echo "如果任务在夹紧后失败，必须先托住袋体并完成安全释放，不能直接 Ctrl+C。"

launch_exit=0
"${LAUNCH_COMMAND[@]}" || launch_exit=$?
exit "$launch_exit"
