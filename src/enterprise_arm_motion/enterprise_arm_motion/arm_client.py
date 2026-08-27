"""Synchronous application API built on ROS 2 actions and services."""

from typing import Iterable

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger

from enterprise_arm_interfaces.action import MoveToJointState, MoveToPose


class ArmClient:
    """Convenience API for scripts; callers may supply an existing rclpy context."""

    def __init__(self, node: Node | None = None) -> None:
        self._owns_node = node is None
        if not rclpy.ok():
            rclpy.init()
        self.node = node or Node('enterprise_arm_client')
        self._joint_action = ActionClient(
            self.node, MoveToJointState, '/arm/move_to_joint_state')
        self._pose_action = ActionClient(self.node, MoveToPose, '/arm/move_to_pose')
        self._stop_service = self.node.create_client(Trigger, '/arm/request_stop')

    def connect(self, timeout: float = 5.0) -> bool:
        return self._joint_action.wait_for_server(timeout_sec=timeout)

    def home(self, duration: float = 4.0):
        return self.move_joints([0.0, -0.6, 1.1, 0.0, 0.7, 0.0], duration)

    def move_joints(
            self, joints: Iterable[float], duration: float = 4.0,
            velocity_scale: float = 0.4, acceleration_scale: float = 0.3):
        values = [float(value) for value in joints]
        if len(values) != 6:
            raise ValueError('Exactly six joint positions are required')
        if not self._joint_action.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Joint motion action server is unavailable')
        goal = MoveToJointState.Goal()
        goal.target = values
        goal.duration.sec = int(duration)
        goal.duration.nanosec = int((duration - int(duration)) * 1e9)
        goal.velocity_scale = velocity_scale
        goal.acceleration_scale = acceleration_scale
        send_future = self._joint_action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('Joint goal was rejected')
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result_future)
        return result_future.result().result

    def move_pose(
            self, pose: PoseStamped, duration: float = 5.0,
            velocity_scale: float = 0.3, acceleration_scale: float = 0.2):
        if not self._pose_action.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Pose motion action server is unavailable')
        goal = MoveToPose.Goal()
        goal.target = pose
        goal.duration.sec = int(duration)
        goal.duration.nanosec = int((duration - int(duration)) * 1e9)
        goal.velocity_scale = velocity_scale
        goal.acceleration_scale = acceleration_scale
        send_future = self._pose_action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('Pose goal was rejected')
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result_future)
        return result_future.result().result

    def stop(self):
        if not self._stop_service.wait_for_service(timeout_sec=2.0):
            raise RuntimeError('Stop service is unavailable')
        future = self._stop_service.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future)
        return future.result()

    def disconnect(self) -> None:
        if self._owns_node:
            self.node.destroy_node()

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_args):
        self.disconnect()
