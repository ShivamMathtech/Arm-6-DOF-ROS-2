#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
if [[ -f /workspace/industrial_arm_ros2/install/setup.bash ]]; then
  source /workspace/industrial_arm_ros2/install/setup.bash
fi
exec "$@"
