#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
test -f /opt/ros/jazzy/setup.bash || { echo 'Install the ROS 2 Jazzy Ubuntu apt repository and ros-jazzy-desktop first.' >&2; exit 2; }
sudo apt-get install -y python3-colcon-common-extensions python3-rosdep python3-venv \
  python3-psutil python3-numpy python3-scipy python3-opencv python3-yaml python3-protobuf \
  cmake build-essential nlohmann-json3-dev ros-jazzy-gz-sim-vendor \
  ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor ros-jazzy-gz-plugin-vendor \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-moveit ros-jazzy-pilz-industrial-motion-planner ros-jazzy-ros2-controllers
rosdep install --from-paths workspace/src --ignore-src --rosdistro jazzy --skip-keys "ament_python nlohmann_json" -y
