# API

High-level actions are `/arm/move_to_joint_state`, `/arm/move_to_pose`, and `/arm/execute_trajectory`. Kinematics services are `/arm/compute_fk` and `/arm/compute_ik`. Safety exposes `/arm/validate_trajectory`, `/arm/request_stop`, `/arm/clear_fault`, and `/arm/set_control_mode`.

State is published on `/arm/state`, `/arm/safety_status`, `/joint_states`, `/tf`, and `/diagnostics`. Perception publishes `/perception/detected_objects` and MoveIt collision objects.

The Python `ArmClient` supports `connect`, `home`, `move_joints`, `move_pose`, `stop`, and `disconnect`. Call it from a non-real-time application thread.
