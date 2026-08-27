"""ROS-native CLI and safe generic demonstrations."""

import argparse
import math
import sys
from functools import partial

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from enterprise_arm_interfaces.msg import ArmState
from enterprise_arm_interfaces.srv import ComputeFK, ComputeIK
from enterprise_arm_motion import ArmClient


def quaternion_from_rpy(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def pose_message(x, y, z, roll, pitch, yaw, frame='base_link'):
    message = PoseStamped()
    message.header.frame_id = frame
    message.pose.position.x, message.pose.position.y, message.pose.position.z = x, y, z
    (message.pose.orientation.x, message.pose.orientation.y,
     message.pose.orientation.z, message.pose.orientation.w) = quaternion_from_rpy(
        roll, pitch, yaw)
    return message


def _service_call(service_type, name, request, timeout=5.0):
    if not rclpy.ok():
        rclpy.init()
    node = Node('enterprise_arm_cli')
    client = node.create_client(service_type, name)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{name} is unavailable')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if future.result() is None:
            raise RuntimeError(f'{name} timed out')
        return future.result()
    finally:
        node.destroy_node()


def arm_fk():
    parser = argparse.ArgumentParser(description='Compute FK for six joint angles (rad).')
    parser.add_argument('joints', nargs=6, type=float)
    args = parser.parse_args()
    request = ComputeFK.Request()
    request.joint_positions = args.joints
    result = _service_call(ComputeFK, '/arm/compute_fk', request)
    if not result.success:
        raise SystemExit(f'FK failed: {result.message}')
    pose = result.pose.pose
    print(f'position: [{pose.position.x:.6f}, {pose.position.y:.6f}, {pose.position.z:.6f}]')
    print('quaternion: '
          f'[{pose.orientation.x:.6f}, {pose.orientation.y:.6f}, '
          f'{pose.orientation.z:.6f}, {pose.orientation.w:.6f}]')
    print(f'singularity level: {result.status.singularity_level}, '
          f'sigma_min={result.status.smallest_singular_value:.6g}')


def arm_ik():
    parser = argparse.ArgumentParser(description='Compute IK for XYZ + RPY target.')
    parser.add_argument('pose', nargs=6, type=float,
                        metavar=('X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'))
    parser.add_argument('--seed', nargs=6, type=float,
                        default=[0.0, -0.6, 1.1, 0.0, 0.7, 0.0])
    parser.add_argument('--timeout', type=float, default=1.0)
    args = parser.parse_args()
    request = ComputeIK.Request()
    request.target = pose_message(*args.pose)
    request.seed = args.seed
    request.timeout = args.timeout
    result = _service_call(ComputeIK, '/arm/compute_ik', request, args.timeout + 3.0)
    print(f'success: {result.success}; status: {result.message}')
    print('solution:', ' '.join(f'{value:.7f}' for value in result.solution))
    print(f'errors: position={result.status.position_error:.6g}, '
          f'orientation={result.status.orientation_error:.6g}')
    if not result.success:
        raise SystemExit(2)


def arm_home():
    with ArmClient() as arm:
        result = arm.home()
    print(result.message)
    if not result.success:
        raise SystemExit(result.error_code)


def arm_joints():
    parser = argparse.ArgumentParser(description='Plan and execute a six-joint goal.')
    parser.add_argument('joints', nargs=6, type=float)
    parser.add_argument('--duration', type=float, default=4.0)
    parser.add_argument('--velocity-scale', type=float, default=0.4)
    parser.add_argument('--acceleration-scale', type=float, default=0.3)
    args = parser.parse_args()
    with ArmClient() as arm:
        result = arm.move_joints(args.joints, args.duration,
                                 args.velocity_scale, args.acceleration_scale)
    print(result.message)
    if not result.success:
        raise SystemExit(result.error_code)


def arm_pose():
    parser = argparse.ArgumentParser(description='Plan and execute an XYZ + RPY goal.')
    parser.add_argument('pose', nargs=6, type=float)
    parser.add_argument('--duration', type=float, default=5.0)
    args = parser.parse_args()
    with ArmClient() as arm:
        result = arm.move_pose(pose_message(*args.pose), args.duration)
    print(result.message)
    if not result.success:
        raise SystemExit(result.error_code)


def arm_stop():
    with ArmClient() as arm:
        response = arm.stop()
    print(response.message)
    if not response.success:
        raise SystemExit(2)


def _echo_once(message_type, topic, formatter, timeout=5.0):
    if not rclpy.ok():
        rclpy.init()
    node = Node('enterprise_arm_echo')
    received = []
    node.create_subscription(message_type, topic,
                             lambda message: received.append(message), 10)
    deadline = node.get_clock().now() + rclpy.duration.Duration(seconds=timeout)
    while not received and node.get_clock().now() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    if not received:
        raise SystemExit(f'No message received from {topic}')
    formatter(received[0])


def arm_status():
    _echo_once(ArmState, '/arm/state', lambda message: print(
        f'{message.state_label}: motion_enabled={message.motion_enabled}, '
        f'fault={message.fault_code or "none"}'))


def arm_diagnostics():
    def show(message):
        for status in message.status:
            print(f'[{status.level}] {status.name}: {status.message}')
    _echo_once(DiagnosticArray, '/diagnostics', show)


def demo_joint_motion():
    goals = ([0.0, -0.6, 1.1, 0.0, 0.7, 0.0],
             [0.35, -0.45, 0.85, 0.25, 0.55, -0.25],
             [0.0, -0.6, 1.1, 0.0, 0.7, 0.0])
    with ArmClient() as arm:
        for goal in goals:
            result = arm.move_joints(goal, duration=4.0)
            print(result.message)
            if not result.success:
                raise SystemExit(result.error_code)


def demo_cartesian_motion():
    poses = [(0.62, -0.18, 0.72, 0.0, 1.5708, 0.0),
             (0.62, 0.18, 0.72, 0.0, 1.5708, 0.0),
             (0.55, 0.0, 0.85, 0.0, 1.5708, 0.0)]
    with ArmClient() as arm:
        for pose in poses:
            result = arm.move_pose(pose_message(*pose), duration=5.0)
            print(result.message)
            if not result.success:
                raise SystemExit(result.error_code)


def _collision_object(object_id, pose, dimensions):
    object_message = CollisionObject()
    object_message.header.frame_id = 'world'
    object_message.id = object_id
    object_message.primitives = [SolidPrimitive(
        type=SolidPrimitive.BOX, dimensions=list(dimensions))]
    object_message.primitive_poses = [pose]
    object_message.operation = CollisionObject.ADD
    return object_message


def demo_collision():
    if not rclpy.ok():
        rclpy.init()
    node = Node('enterprise_arm_collision_demo')
    publisher = node.create_publisher(CollisionObject, '/collision_object', 10)
    objects = [
        _collision_object('planning_table',
                          pose_message(0.82, 0.0, 0.73, 0, 0, 0, 'world').pose,
                          (1.05, 1.35, 0.08)),
        _collision_object('planning_fixture',
                          pose_message(0.95, 0.0, 0.81, 0, 0, 0, 'world').pose,
                          (0.22, 0.30, 0.10)),
        _collision_object('planning_wall',
                          pose_message(1.55, 0.0, 1.0, 0, 0, 0, 'world').pose,
                          (0.05, 2.4, 2.0)),
    ]
    for item in objects:
        publisher.publish(item)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    print('Published table, fixture, and wall to the MoveIt planning scene')


def demo_pick_place():
    """Generic simulated sequence; attachment models grasp state, not a physical gripper."""
    if not rclpy.ok():
        rclpy.init()
    node = Node('enterprise_arm_pick_place_demo')
    attached_publisher = node.create_publisher(
        AttachedCollisionObject, '/attached_collision_object', 10)
    with ArmClient(node=node) as arm:
        sequence = [
            ('home', None),
            ('above object', (0.66, -0.25, 1.00, 0.0, 1.5708, 0.0)),
            ('approach', (0.66, -0.25, 0.90, 0.0, 1.5708, 0.0)),
        ]
        for label, pose in sequence:
            result = arm.home() if pose is None else arm.move_pose(pose_message(*pose))
            print(f'{label}: {result.message}')
            if not result.success:
                raise SystemExit(result.error_code)
        attachment = AttachedCollisionObject()
        attachment.link_name = 'tool0'
        attachment.object = _collision_object(
            'simulated_part_0', pose_message(0, 0, 0.08, 0, 0, 0).pose,
            (0.06, 0.06, 0.10))
        attached_publisher.publish(attachment)
        for label, pose in [
                ('lift', (0.66, -0.25, 1.02, 0.0, 1.5708, 0.0)),
                ('destination', (0.66, 0.28, 1.02, 0.0, 1.5708, 0.0)),
                ('place', (0.66, 0.28, 0.90, 0.0, 1.5708, 0.0))]:
            result = arm.move_pose(pose_message(*pose))
            print(f'{label}: {result.message}')
            if not result.success:
                raise SystemExit(result.error_code)
        attachment.object.operation = CollisionObject.REMOVE
        attached_publisher.publish(attachment)
        result = arm.home()
        print(f'return home: {result.message}')
    node.destroy_node()
