#!/usr/bin/env bash
set -euo pipefail

# 仅安装系统/ROS 软件源提供的二进制依赖；SDK 位置见根 README。
sudo apt-get install --no-install-recommends \
  ros-humble-xacro \
  libapr1-dev libaprutil1-dev \
  ros-humble-ament-cmake-clang-format ros-humble-ament-cmake-black \
  ros-humble-asio-cmake-module ros-humble-serial-driver \
  ros-humble-camera-info-manager \
  ros-humble-ros-gz-bridge ros-humble-ros-gz-sim \
  ros-humble-tf-transformations python3-transforms3d \
  libignition-gazebo6-dev libignition-msgs8-dev libignition-transport11-dev
