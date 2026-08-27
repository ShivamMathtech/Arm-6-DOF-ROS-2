"""MoveIt-planned, software-validated high-level motion action server."""

import math
from typing import Iterable

import rclpy
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from enterprise_arm_interfaces.action import (
    ExecuteTrajectory, MoveToJointState, MoveToPose)
from enterprise_arm_interfaces.srv import ComputeIK, ValidateTrajectory

JOINT_NAMES = [f'joint_{index}' for index in range(1, 7)]


def finite_six(values: Iterable[float]) -> bool:
    values = list(values)
    return len(values) == 6 and all(math.isfinite(value) for value in values)


class MotionServer(Node):
    def __init__(self) -> None:
        super().__init__('arm_motion_server')
        self.declare_parameter('planning_group', 'arm')
        self.declare_parameter('planning_attempts', 4)
        self.declare_parameter('planning_timeout', 5.0)
        self.declare_parameter('controller_action',
                               '/arm_controller/follow_joint_trajectory')
        self._group = ReentrantCallbackGroup()
        self._last_joint_state: JointState | None = None
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_state, 10,
            callback_group=self._group)
        self._move_group = ActionClient(
            self, MoveGroup, '/move_action', callback_group=self._group)
        self._controller = ActionClient(
            self, FollowJointTrajectory,
            self.get_parameter('controller_action').value,
            callback_group=self._group)
        self._validator = self.create_client(
            ValidateTrajectory, '/arm/validate_trajectory',
            callback_group=self._group)
        self._ik = self.create_client(
            ComputeIK, '/arm/compute_ik', callback_group=self._group)
        self._joint_server = ActionServer(
            self, MoveToJointState, '/arm/move_to_joint_state',
            execute_callback=self._execute_joint,
            goal_callback=self._accept_joint,
            cancel_callback=self._accept_cancel,
            callback_group=self._group)
        self._pose_server = ActionServer(
            self, MoveToPose, '/arm/move_to_pose',
            execute_callback=self._execute_pose,
            goal_callback=self._accept_pose,
            cancel_callback=self._accept_cancel,
            callback_group=self._group)
        self._trajectory_server = ActionServer(
            self, ExecuteTrajectory, '/arm/execute_trajectory',
            execute_callback=self._execute_trajectory,
            goal_callback=self._accept_trajectory,
            cancel_callback=self._accept_cancel,
            callback_group=self._group)
        self.get_logger().info('High-level motion actions ready')

    def _on_joint_state(self, message: JointState) -> None:
        self._last_joint_state = message

    def _accept_joint(self, request: MoveToJointState.Goal) -> GoalResponse:
        if not finite_six(request.target):
            self.get_logger().warning('Rejected non-finite or wrong-size joint goal')
            return GoalResponse.REJECT
        if not 0.0 < request.velocity_scale <= 1.0:
            return GoalResponse.REJECT
        if not 0.0 < request.acceleration_scale <= 1.0:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _accept_pose(self, request: MoveToPose.Goal) -> GoalResponse:
        pose = request.target.pose
        values = [pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y,
                  pose.orientation.z, pose.orientation.w]
        return GoalResponse.ACCEPT if all(math.isfinite(v) for v in values) \
            else GoalResponse.REJECT

    def _accept_trajectory(self, request: ExecuteTrajectory.Goal) -> GoalResponse:
        if request.trajectory.joint_names != JOINT_NAMES:
            return GoalResponse.REJECT
        if not request.trajectory.points:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _seed(self) -> list[float]:
        if self._last_joint_state is not None:
            positions = dict(zip(self._last_joint_state.name,
                                 self._last_joint_state.position))
            if all(name in positions for name in JOINT_NAMES):
                return [positions[name] for name in JOINT_NAMES]
        return [0.0, -0.6, 1.1, 0.0, 0.7, 0.0]

    async def _plan_joints(self, target, velocity_scale, acceleration_scale):
        if not self._move_group.wait_for_server(timeout_sec=2.0):
            return None, 'PLANNER_UNAVAILABLE', 'MoveIt /move_action is unavailable'
        constraints = Constraints(name='joint_goal')
        constraints.joint_constraints = [
            JointConstraint(joint_name=name, position=float(value),
                            tolerance_above=0.001, tolerance_below=0.001,
                            weight=1.0)
            for name, value in zip(JOINT_NAMES, target)]
        goal = MoveGroup.Goal()
        goal.request.group_name = self.get_parameter('planning_group').value
        goal.request.num_planning_attempts = self.get_parameter(
            'planning_attempts').value
        goal.request.allowed_planning_time = self.get_parameter(
            'planning_timeout').value
        goal.request.max_velocity_scaling_factor = velocity_scale
        goal.request.max_acceleration_scaling_factor = acceleration_scale
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        goal.planning_options.look_around = False
        goal.planning_options.replan = False
        handle = await self._move_group.send_goal_async(goal)
        if handle is None or not handle.accepted:
            return None, 'PLANNING_REJECTED', 'MoveIt rejected the planning request'
        wrapped_result = await handle.get_result_async()
        result = wrapped_result.result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            return None, 'PLANNING_FAILED', f'MoveIt error code {result.error_code.val}'
        trajectory = result.planned_trajectory.joint_trajectory
        if not trajectory.points:
            return None, 'EMPTY_PLAN', 'MoveIt returned an empty trajectory'
        return trajectory, 'OK', 'Plan accepted'

    async def _validate_and_dispatch(self, trajectory, collision_checked):
        if not self._validator.wait_for_service(timeout_sec=2.0):
            return False, 'VALIDATOR_UNAVAILABLE', 'Safety validator is unavailable'
        validation_request = ValidateTrajectory.Request()
        validation_request.trajectory = trajectory
        validation_request.collision_checked = collision_checked
        validation = await self._validator.call_async(validation_request)
        if validation is None or not validation.valid:
            code = validation.error_code if validation else 'VALIDATION_FAILED'
            message = validation.message if validation else 'No validator response'
            return False, code, message
        if not self._controller.wait_for_server(timeout_sec=2.0):
            return False, 'CONTROLLER_UNAVAILABLE', 'Trajectory controller action is unavailable'
        controller_goal = FollowJointTrajectory.Goal()
        controller_goal.trajectory = trajectory
        handle = await self._controller.send_goal_async(controller_goal)
        if handle is None or not handle.accepted:
            return False, 'EXECUTION_REJECTED', 'Controller rejected the trajectory'
        wrapped_result = await handle.get_result_async()
        result = wrapped_result.result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            return False, 'EXECUTION_FAILED', result.error_string
        return True, 'OK', 'Trajectory completed'

    async def _execute_joint(self, goal_handle):
        feedback = MoveToJointState.Feedback()
        feedback.stage = MoveToJointState.Feedback.PLANNING
        feedback.progress = 0.1
        feedback.current_joint_state = self._last_joint_state or JointState()
        goal_handle.publish_feedback(feedback)
        trajectory, code, message = await self._plan_joints(
            goal_handle.request.target, goal_handle.request.velocity_scale,
            goal_handle.request.acceleration_scale)
        result = MoveToJointState.Result()
        if trajectory is None:
            result.error_code, result.message = code, message
            goal_handle.abort()
            return result
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.error_code, result.message = 'CANCELLED', 'Cancelled before execution'
            return result
        feedback.stage = MoveToJointState.Feedback.EXECUTING
        feedback.progress = 0.55
        goal_handle.publish_feedback(feedback)
        success, code, message = await self._validate_and_dispatch(trajectory, True)
        result.success, result.error_code, result.message = success, code, message
        if success:
            feedback.stage = MoveToJointState.Feedback.COMPLETED
            feedback.progress = 1.0
            goal_handle.publish_feedback(feedback)
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    async def _execute_pose(self, goal_handle):
        feedback = MoveToPose.Feedback()
        feedback.stage = MoveToPose.Feedback.PLANNING
        feedback.progress = 0.05
        goal_handle.publish_feedback(feedback)
        result = MoveToPose.Result()
        if not self._ik.wait_for_service(timeout_sec=2.0):
            result.error_code = 'IK_UNAVAILABLE'
            result.message = 'IK service is unavailable'
            goal_handle.abort()
            return result
        ik_request = ComputeIK.Request()
        ik_request.target = goal_handle.request.target
        ik_request.seed = self._seed()
        ik_request.timeout = self.get_parameter('planning_timeout').value
        ik = await self._ik.call_async(ik_request)
        if ik is None or not ik.success:
            result.error_code = 'IK_FAILED'
            result.message = ik.message if ik else 'No IK response'
            goal_handle.abort()
            return result
        trajectory, code, message = await self._plan_joints(
            ik.solution, goal_handle.request.velocity_scale,
            goal_handle.request.acceleration_scale)
        if trajectory is None:
            result.error_code, result.message = code, message
            goal_handle.abort()
            return result
        feedback.stage = MoveToPose.Feedback.EXECUTING
        feedback.progress = 0.55
        goal_handle.publish_feedback(feedback)
        success, code, message = await self._validate_and_dispatch(trajectory, True)
        result.success, result.error_code, result.message = success, code, message
        if success:
            feedback.stage = MoveToPose.Feedback.COMPLETED
            feedback.progress = 1.0
            goal_handle.publish_feedback(feedback)
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    async def _execute_trajectory(self, goal_handle):
        feedback = ExecuteTrajectory.Feedback()
        feedback.stage = ExecuteTrajectory.Feedback.VALIDATING
        feedback.progress = 0.1
        feedback.current_joint_state = self._last_joint_state or JointState()
        goal_handle.publish_feedback(feedback)
        success, code, message = await self._validate_and_dispatch(
            goal_handle.request.trajectory,
            goal_handle.request.collision_checked)
        result = ExecuteTrajectory.Result()
        result.success, result.error_code, result.message = success, code, message
        if success:
            feedback.stage = ExecuteTrajectory.Feedback.COMPLETED
            feedback.progress = 1.0
            goal_handle.publish_feedback(feedback)
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
