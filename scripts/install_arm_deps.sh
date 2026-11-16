#!/usr/bin/env bash
set -euo pipefail
# Run on the Jetson development/deployment computer; requires sudo.
sudo apt-get update
sudo apt-get install -y \
  ros-humble-rclcpp-action ros-humble-control-msgs ros-humble-trajectory-msgs \
  ros-humble-orocos-kdl ros-humble-kdl-parser ros-humble-urdf \
  ros-humble-tf2-eigen-kdl ros-humble-cv-bridge \
  libpcl-dev libeigen3-dev libnlopt-cxx-dev libssh-dev \
  python3-numpy python3-opencv
