# Control and validation

The active simulation controller is `joint_trajectory_controller/JointTrajectoryController` with position commands and position/velocity state. Position, velocity and effort group controllers are configured as inactive switching targets. Switch controllers atomically with `ros2 control switch_controllers`; never command two controllers that claim the same interface.

The validator rejects wrong or reordered joints, missing points, non-finite values, non-monotonic timestamps, excessive duration, position/velocity/acceleration violations, excessive derived segment velocity, stale commands, unavailable controllers, disallowed robot state, active stop state, and missing collision acceptance.

The hardware read/write methods are the only intended bounded physical-I/O path. Network planning, log formatting, allocations and blocking calls do not belong there.
