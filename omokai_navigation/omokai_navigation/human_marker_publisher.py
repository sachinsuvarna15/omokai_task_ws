#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from geometry_msgs.msg import Pose
from visualization_msgs.msg import Marker


class HumanMarkerPublisher(Node):

    def __init__(self):
        super().__init__('human_marker_publisher')

        # ==================================================
        # RATE LIMIT
        # ==================================================
        #
        # The original node published a visualization marker
        # on every incoming pose, producing around 280 Hz.
        #
        # Markers are only for RViz visualization, so 10 Hz
        # simulation time is sufficient and much cheaper.
        # ==================================================

        self.publish_rate_hz = 10.0
        self.publish_period = 1.0 / self.publish_rate_hz

        self.latest_pose = None

        # ==================================================
        # QoS
        # ==================================================

        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ==================================================
        # PUBLISHER
        # ==================================================

        self.marker_pub = self.create_publisher(
            Marker,
            '/human/marker',
            10,
        )

        # ==================================================
        # SUBSCRIBER
        # ==================================================

        self.actor_pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.actor_pose_callback,
            pose_qos,
        )

        # ==================================================
        # RATE-LIMITED MARKER TIMER
        # ==================================================

        self.publish_timer = self.create_timer(
            self.publish_period,
            self.publish_marker,
        )

        self.get_logger().info(
            'Human Marker Publisher Started - '
            'tracking walking_person_1'
        )
        self.get_logger().info(
            f'Marker publish rate: {self.publish_rate_hz:.1f} Hz '
            '(simulation time)'
        )
        self.get_logger().info(
            'Pose subscription uses KEEP_LAST depth=1'
        )

    # ==================================================
    # POSE CALLBACK
    # ==================================================

    def actor_pose_callback(self, pose_msg: Pose):
        # Keep only the newest pose.
        # Do not construct and publish Marker messages at the
        # incoming high-rate pose frequency.
        self.latest_pose = pose_msg

    # ==================================================
    # RATE-LIMITED MARKER PUBLISHER
    # ==================================================

    def publish_marker(self):
        if self.latest_pose is None:
            return

        pose_msg = self.latest_pose

        marker = Marker()

        marker.header.frame_id = 'actor_odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'walking_person_1'
        marker.id = 0

        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD

        # Copy pose explicitly instead of mutating the cached input Pose.
        marker.pose.position.x = float(pose_msg.position.x)
        marker.pose.position.y = float(pose_msg.position.y)

        # Marker represents body volume rather than actor root height.
        marker.pose.position.z = 0.85

        marker.pose.orientation.x = float(pose_msg.orientation.x)
        marker.pose.orientation.y = float(pose_msg.orientation.y)
        marker.pose.orientation.z = float(pose_msg.orientation.z)
        marker.pose.orientation.w = float(pose_msg.orientation.w)

        marker.scale.x = 0.45
        marker.scale.y = 0.45
        marker.scale.z = 1.70

        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.35

        # 0.5 s simulation-time lifetime gives margin over 10 Hz publishing.
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 500_000_000

        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)

    node = HumanMarkerPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


