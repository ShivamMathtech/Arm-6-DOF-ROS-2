cmake_minimum_required(VERSION 3.16)
project(enterprise_arm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

set(msg_files
  "msg/ArmState.msg"
  "msg/JointLimitStatus.msg"
  "msg/KinematicsStatus.msg"
  "msg/SafetyStatus.msg"
  "msg/TrajectoryStatus.msg"
  "msg/DetectedObject.msg")
set(srv_files
  "srv/ComputeFK.srv"
  "srv/ComputeIK.srv"
  "srv/ValidateTrajectory.srv"
  "srv/ClearFault.srv"
  "srv/SetControlMode.srv")
set(action_files
  "action/MoveToJointState.action"
  "action/MoveToPose.action"
  "action/ExecuteTrajectory.action")

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files} ${srv_files} ${action_files}
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs sensor_msgs std_msgs trajectory_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
