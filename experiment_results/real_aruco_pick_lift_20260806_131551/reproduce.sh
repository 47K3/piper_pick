#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash

# ROS 2 Humble setup files reference a few optional variables before defining
# them, so nounset must only be enabled after both environments are loaded.
set -u

mode="${1:-help}"

case "${mode}" in
  launch)
    exec ros2 launch piper_takeaway_real_demo \
      takeaway_vision_pick_hold.launch.py \
      start_motion_task:=true \
      confirmation:=MOVE_REAL_PIPER_VISION_PICK_HOLD \
      lift_height:=0.05 hold_seconds:=10.0 \
      gripper_force:=1.0 gripper_open:=0.020 \
      grasp_pitch:=2.10 lift_pitch_offset:=-0.10 \
      reference_bag_yaw:=-1.57079632679 \
      return_to_zero_before_pick:=false \
      use_sim_joint_limits:=true \
      enable_depth:=false color_profile:=640,480,6 \
      use_rviz:=false
    ;;
  arm)
    ros2 service call /enable_srv piper_msgs/srv/Enable \
      '{enable_request: true}'
    ros2 service call \
      /piper_real_trajectory_bridge/set_execution_enabled \
      std_srvs/srv/SetBool '{data: true}'
    ;;
  status)
    ros2 topic echo --once --full-length \
      /piper_takeaway_real_demo/status
    ;;
  execute)
    ros2 service call /piper_takeaway_real_demo/execute \
      std_srvs/srv/Trigger '{}'
    ;;
  lock)
    ros2 service call \
      /piper_real_trajectory_bridge/set_execution_enabled \
      std_srvs/srv/SetBool '{data: false}'
    ;;
  *)
    echo "usage: $0 {launch|arm|status|execute|lock}"
    echo "terminal 1: $0 launch"
    echo "terminal 2: $0 arm; wait for READY; $0 execute"
    exit 2
    ;;
esac
