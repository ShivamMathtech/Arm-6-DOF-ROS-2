# Simulation and workcell

Run `ros2 launch enterprise_arm_gazebo simulation.launch.py`. The Gazebo Harmonic world includes the floor, worktable, generic box and cylinder parts, fixture, wall, lighting and overhead RGB-D sensor. `gz_ros2_control` instantiates the controller manager, and delayed spawners activate only the joint-state broadcaster and trajectory controller.

Use `gui:=false` in CI. Inspect with `ros2 control list_controllers`, `ros2 topic hz /joint_states`, and `ros2 run tf2_tools view_frames`.

The workcell geometry is mirrored into MoveIt by `demo-collision`; Gazebo physics and MoveIt planning scenes are independent representations and must be kept synchronized in production.
