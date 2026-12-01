#!/usr/bin/env bash
set -e

# Run in your own terminal: sudo reads the password there.
sudo apt-get update
sudo apt-get install -y \
  git build-essential cmake python3-colcon-common-extensions \
  ros-jazzy-ros-gz ros-jazzy-turtlebot4-simulator \
  ros-jazzy-rmf-dev ros-jazzy-rmf-visualization \
  ros-jazzy-rmf-building-map-tools \
  ros-jazzy-rmf-building-sim-gz-plugins \
  ros-jazzy-rmf-robot-sim-gz-plugins \
  ros-jazzy-rmf-demos-assets ros-jazzy-rmf-demos-tasks \
  ros-jazzy-rmf-demos-fleet-adapter ros-jazzy-teleop-twist-keyboard

echo 'Dependencies installed. Next: bash build_workspaces.sh'
