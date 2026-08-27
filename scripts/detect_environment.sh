#!/usr/bin/env bash
set -euo pipefail

echo "Operating system: $(. /etc/os-release && echo "$PRETTY_NAME")"
echo "ROS_DISTRO: ${ROS_DISTRO:-not sourced}"
for command_name in ros2 colcon gz; do
  if command -v "${command_name}" >/dev/null 2>&1; then
    echo "${command_name}: $(command -v "${command_name}")"
  else
    echo "${command_name}: not installed"
  fi
done

if command -v ros2 >/dev/null 2>&1; then
  for package_name in moveit_ros_move_group controller_manager gz_ros2_control ros_gz_sim; do
    if ros2 pkg prefix "${package_name}" >/dev/null 2>&1; then
      echo "${package_name}: available"
    else
      echo "${package_name}: missing"
    fi
  done
fi
