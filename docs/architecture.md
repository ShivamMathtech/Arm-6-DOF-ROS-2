# Architecture

The platform separates non-real-time task planning from bounded control I/O. `enterprise_arm_motion` requests collision-checked MoveIt plans. `enterprise_arm_control` validates the resulting trajectory and safety state. `ros2_control` owns the active hardware adapter. Gazebo, mock hardware, and the fail-closed real adapter expose the same joint interfaces.

## Ownership

| Concern | Package | Runtime boundary |
|---|---|---|
| Geometry, TF, limits | `enterprise_arm_description` | Robot model |
| FK, Jacobian, DLS IK | `enterprise_arm_kinematics` | Non-real-time service |
| Collision planning | `enterprise_arm_moveit_config` | MoveIt `move_group` |
| Validation, stop state | `enterprise_arm_control` | Independent guard |
| Joint command execution | external `ros2_control` controllers | Control path |
| Physical I/O | `enterprise_arm_hardware` | Hardware path |
| Camera/object adaptation | `enterprise_arm_perception` | Non-real-time pipeline |
| Health | `enterprise_arm_diagnostics` | 1 Hz observability |

The controller update is configured for 250 Hz. No hard-real-time guarantee is claimed. Planning, DDS communication, Python actions, Gazebo, logging, and diagnostics are explicitly non-real-time.

## State and stop flow

Normal state progression is `UNINITIALIZED → INITIALIZING → READY → PLANNING → EXECUTING → READY`. Faults transition to `FAULT`; software stop requests latch `STOPPED/RESET_REQUIRED`. A non-empty operator reason and reinitialization are required to return to `READY`.

The ROS stop service is a coordination mechanism, not a safety-rated emergency stop.
