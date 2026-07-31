#!/usr/bin/env bash

if [[ $# -ne 2 ]]; then
  echo "usage: $0 TRIAL_NUMBER RANDOM_SEED" >&2
  exit 2
fi

trial_number="$1"
random_seed="$2"
batch_dir="$(cd "$(dirname "$0")" && pwd)"
trial_tag="trial_$(printf '%02d' "$trial_number")_seed_${random_seed}"
video_path="${batch_dir}/videos/${trial_tag}.mp4"
log_path="${batch_dir}/logs/${trial_tag}.log"
recorder_log_path="${batch_dir}/logs/${trial_tag}_recorder.log"
ros_log_dir="${batch_dir}/ros_logs/${trial_tag}"

mkdir -p "$ros_log_dir"

source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
set -u

gazebo_window_hex="$(
  xwininfo -display :1 -root -tree |
    awk '/Gazebo/ {print $1; exit}'
)"
if [[ -z "$gazebo_window_hex" ]]; then
  echo "Could not find the Gazebo window on display :1" >&2
  exit 3
fi
gazebo_window_xid=$((gazebo_window_hex))

gst-launch-1.0 -q -e \
  ximagesrc display-name=:1 xid="$gazebo_window_xid" \
  use-damage=false show-pointer=false \
  ! video/x-raw,framerate=10/1 \
  ! videoconvert \
  ! videoscale \
  ! video/x-raw,format=I420,width=960,height=526,framerate=10/1 \
  ! queue \
  ! x264enc tune=zerolatency speed-preset=ultrafast \
  bitrate=1400 key-int-max=20 \
  ! video/x-h264,stream-format=avc,alignment=au \
  ! mp4mux faststart=true \
  ! filesink location="$video_path" \
  >"$recorder_log_path" 2>&1 &
recorder_pid=$!
recorder_stopped=0

stop_recorder() {
  if [[ "$recorder_stopped" -eq 0 ]]; then
    recorder_stopped=1
    if kill -0 "$recorder_pid" 2>/dev/null; then
      kill -INT "$recorder_pid" 2>/dev/null || true
      wait "$recorder_pid" || true
    fi
  fi
}
trap stop_recorder EXIT INT TERM

sleep 1
echo "TRIAL_START number=${trial_number} seed=${random_seed}" \
  "lift_target_world_z=0.56 joint6_limit=0.80"

set +e
ROS_LOG_DIR="$ros_log_dir" ROS2CLI_NO_DAEMON=1 \
  ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
    randomize_bag_pose:=true \
    randomize_platform_height:=true \
    random_seed:="$random_seed" \
  2>&1 | tee "$log_path"
launch_rc=${PIPESTATUS[0]}
set -e

stop_recorder
trap - EXIT INT TERM

if rg -q "Pick-place-home cycle completed" "$log_path"; then
  success=1
else
  success=0
fi

echo "TRIAL_RESULT number=${trial_number} seed=${random_seed}" \
  "success=${success} launch_rc=${launch_rc}"

if [[ "$success" -eq 1 ]]; then
  exit 0
fi
exit 1
