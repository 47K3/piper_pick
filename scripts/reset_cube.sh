#!/usr/bin/env bash

source /opt/ros/humble/setup.bash
source ~/piper_ros/install/setup.bash

X="${1:-0.30}"
Y="${2:-0.00}"
Z="${3:-0.021}"

echo "Deleting old pick_cube..."

ros2 service call \
  /delete_entity \
  gazebo_msgs/srv/DeleteEntity \
  "{name: 'pick_cube'}"

sleep 0.5

echo "Spawning pick_cube at x=$X y=$Y z=$Z ..."

ros2 run gazebo_ros spawn_entity.py \
  -entity pick_cube \
  -file ~/piper_ros/src/piper_pick_demo/models/pick_cube.sdf \
  -x "$X" \
  -y "$Y" \
  -z "$Z"

echo "Cube reset complete."
