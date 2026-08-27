# Installation

Use Ubuntu 24.04 with ROS 2 Jazzy. Install ROS according to the official ROS instructions, then install `ros-jazzy-desktop`, `ros-jazzy-moveit`, `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-gz-ros2-control`, and `ros-jazzy-ros-gz`.

Run `./scripts/detect_environment.sh`; source `/opt/ros/jazzy/setup.bash`; then run `rosdep install --from-paths src --ignore-src -r -y`, `colcon build --symlink-install`, and `source install/setup.bash`.

The source-only validator works without ROS: `python3 scripts/validate_repository.py`.
