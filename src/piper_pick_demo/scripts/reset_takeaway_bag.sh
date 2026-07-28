#!/usr/bin/env bash

set -euo pipefail

source /opt/ros/humble/setup.bash
source "${PIPER_WS:-$HOME/piper_ros}/install/setup.bash"

X="${1:-0.47}"
Y="${2:-0.00}"
GROUND_Z="${3:-0.00}"
YAW="${4:-1.57079632679}"
MODEL_PATH="$(ros2 pkg prefix --share piper_pick_demo)/models/takeaway_bag_20x10x10.sdf"

echo "Deleting an existing takeaway_bag (it is OK if none exists)..."
ros2 service call \
  /delete_entity \
  gazebo_msgs/srv/DeleteEntity \
  "{name: 'takeaway_bag'}" || true

sleep 0.5

echo "Spawning takeaway_bag at x=$X y=$Y ground_z=$GROUND_Z yaw=$YAW ..."
ros2 run gazebo_ros spawn_entity.py \
  -entity takeaway_bag \
  -file "$MODEL_PATH" \
  -x "$X" \
  -y "$Y" \
  -z "$GROUND_Z" \
  -Y "$YAW"

echo "Takeaway bag reset complete."
