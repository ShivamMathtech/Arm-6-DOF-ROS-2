# Motion planning

The `arm` group spans `base_link` to `tool0`; `tool` is the end-effector group. OMPL provides RRTConnect, RRTstar and PRM configurations. MoveIt consumes the canonical description limits, plans around the planning scene, time-parameterizes the result, and returns a `RobotTrajectory`.

Joint and pose actions are not forwarded directly. Pose goals first use the verified DLS IK service; both goal types then request a MoveIt joint-space plan. The returned trajectory carries collision acceptance into the validator and is dispatched to `/arm_controller/follow_joint_trajectory` only after validation.

For Cartesian waypoint paths, use the demonstrated pose sequence or extend the motion server with MoveIt's Cartesian path service while preserving the same validation boundary.
