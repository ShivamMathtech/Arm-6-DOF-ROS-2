# Troubleshooting

- If `xacro` cannot find a package, source both `/opt/ros/jazzy/setup.bash` and the workspace `install/setup.bash`.
- If controllers stay unconfigured, inspect `ros2 control list_hardware_interfaces` and Gazebo logs; confirm the robot was spawned and the `gz_ros2_control` plugin loaded the installed controller YAML.
- If MoveIt reports no current state, verify `/joint_states` timestamps and `use_sim_time` consistency.
- If execution is rejected with `COLLISION_CHECK_REQUIRED`, obtain a MoveIt plan or explicitly validate the path in an equivalent collision checker; do not bypass the guard.
- If IK fails, choose a reachable pose, provide a closer seed, increase timeout modestly, and inspect singularity metrics.
- Real mode failing during configuration is expected until a documented vendor transport is installed and explicitly enabled.
- Use `ros2 bag record /joint_states /tf /tf_static /arm/state /arm/safety_status /diagnostics /display_planned_path` and replay with `ros2 bag play <bag>` to reproduce non-hardware failures.
