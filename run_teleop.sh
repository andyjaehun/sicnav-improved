#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  --remap cmd_vel:=/cmd_vel_unstamped \
  -p speed:=0.1 -p turn:=0.5
