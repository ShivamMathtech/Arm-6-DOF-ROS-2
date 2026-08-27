"""Converts generic simulated poses into typed detections and collision objects."""

import rclpy
from geometry_msgs.msg import PoseArray
from moveit_msgs.msg import CollisionObject
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from enterprise_arm_interfaces.msg import DetectedObject


class ObjectAdapter(Node):
    def __init__(self) -> None:
        super().__init__('arm_object_adapter')
        self.declare_parameter('default_dimensions', [0.06, 0.06, 0.10])
        self.declare_parameter('minimum_confidence', 0.5)
        self._detection_publisher = self.create_publisher(
            DetectedObject, '/perception/detected_objects', 10)
        self._collision_publisher = self.create_publisher(
            CollisionObject, '/collision_object', 10)
        self.create_subscription(
            PoseArray, '/simulation/detected_object_poses', self._adapt, 10)

    def _adapt(self, message: PoseArray) -> None:
        dimensions = self.get_parameter('default_dimensions').value
        for index, pose in enumerate(message.poses):
            object_id = f'simulated_part_{index}'
            detection = DetectedObject()
            detection.header = message.header
            detection.object_id = object_id
            detection.class_label = 'generic_part'
            detection.pose = pose
            detection.dimensions.x = dimensions[0]
            detection.dimensions.y = dimensions[1]
            detection.dimensions.z = dimensions[2]
            detection.confidence = 1.0
            detection.pose_valid = True
            self._detection_publisher.publish(detection)

            collision = CollisionObject()
            collision.header = message.header
            collision.id = object_id
            primitive = SolidPrimitive(type=SolidPrimitive.BOX,
                                       dimensions=list(dimensions))
            collision.primitives = [primitive]
            collision.primitive_poses = [pose]
            collision.operation = CollisionObject.ADD
            self._collision_publisher.publish(collision)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
