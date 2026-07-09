#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from visualization_msgs.msg import Marker


class HumanMarkerPublisher(Node):

    def __init__(self):
        super().__init__('human_marker_publisher')

        self.marker_pub = self.create_publisher(
            Marker,
            '/human/marker',
            10
        )

        self.actor_pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.actor_pose_callback,
            10
        )

        self.get_logger().info(
            'Human Marker Publisher Started - tracking walking_person_1'
        )

    def actor_pose_callback(self, pose_msg):
        marker = Marker()

        marker.header.frame_id = 'actor_odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'walking_person_1'
        marker.id = 0

        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD

        marker.pose = pose_msg

        # Actor visual z is 1.03. Marker should represent body volume.
        marker.pose.position.z = 0.85

        marker.scale.x = 0.45
        marker.scale.y = 0.45
        marker.scale.z = 1.70

        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.35

        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 300000000

        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)

    node = HumanMarkerPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
