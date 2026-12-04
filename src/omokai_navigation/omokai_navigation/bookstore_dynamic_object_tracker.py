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
from visualization_msgs.msg import Marker, MarkerArray


class BookstoreDynamicObjectTracker(Node):

    def __init__(self):
        super().__init__('bookstore_dynamic_object_tracker')

        # ==================================================
        # PARAMETERS
        # ==================================================

        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('marker_publish_rate_hz', 1.0)

        self.frame_id = self.get_parameter('frame_id').value
        self.marker_publish_rate_hz = float(
            self.get_parameter('marker_publish_rate_hz').value
        )

        if self.marker_publish_rate_hz <= 0.0:
            self.get_logger().warn(
                'marker_publish_rate_hz must be > 0. Using 1.0 Hz.'
            )
            self.marker_publish_rate_hz = 1.0

        self.marker_publish_period = 1.0 / self.marker_publish_rate_hz

        # ==================================================
        # TARGET CONFIGURATION
        # ==================================================

        self.targets = {
            'water_bottle_1': {
                'topic': '/bookstore/water_bottle_1/pose',
                'id': 1,
                'type': Marker.CYLINDER,
                'scale': (0.18, 0.18, 0.45),
                'center_z_offset': 0.22,
                'color': (0.0, 0.5, 1.0, 0.85),
                'label_id': 101,
            },
            'lunch_bag_1': {
                'topic': '/bookstore/lunch_bag_1/pose',
                'id': 2,
                'type': Marker.CUBE,
                'scale': (0.55, 0.35, 0.35),
                'center_z_offset': 0.17,
                'color': (1.0, 0.6, 0.0, 0.85),
                'label_id': 102,
            },
            'dry_bag_1': {
                'topic': '/bookstore/dry_bag_1/pose',
                'id': 3,
                'type': Marker.CUBE,
                'scale': (0.50, 0.35, 0.35),
                'center_z_offset': 0.17,
                'color': (0.8, 0.2, 1.0, 0.85),
                'label_id': 103,
            },
        }

        # ==================================================
        # STATE
        # ==================================================

        self.latest_poses = {}
        self.pose_subscriptions = []

        # ==================================================
        # QoS
        # ==================================================

        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        marker_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ==================================================
        # SUBSCRIBE TO THREE SMALL POSE TOPICS
        # ==================================================

        for name, cfg in self.targets.items():
            subscription = self.create_subscription(
                Pose,
                cfg['topic'],
                self.make_pose_callback(name),
                pose_qos,
            )

            self.pose_subscriptions.append(subscription)

        # ==================================================
        # MARKER PUBLISHER
        # ==================================================

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/bookstore/object_markers',
            marker_qos,
        )

        # ==================================================
        # MARKER TIMER
        # ==================================================

        self.marker_timer = self.create_timer(
            self.marker_publish_period,
            self.publish_markers,
        )

        # ==================================================
        # STARTUP LOGGING
        # ==================================================

        self.get_logger().info(
            'Lightweight Bookstore Dynamic Object Tracker Started'
        )

        self.get_logger().info(f'Marker frame: {self.frame_id}')

        self.get_logger().info(
            f'Marker publish rate: '
            f'{self.marker_publish_rate_hz:.1f} Hz simulation time'
        )

        self.get_logger().info(
            'Publishing markers on: /bookstore/object_markers'
        )

        for name, cfg in self.targets.items():
            self.get_logger().info(
                f'Tracking {name} from {cfg["topic"]}'
            )

    # ==================================================
    # POSE CALLBACK FACTORY
    # ==================================================

    def make_pose_callback(self, name):
        def callback(msg: Pose):
            self.latest_poses[name] = msg

        return callback

    # ==================================================
    # OBJECT MARKER
    # ==================================================

    def create_object_marker(self, name, pose_msg, cfg, stamp):
        marker = Marker()

        marker.header.stamp = stamp
        marker.header.frame_id = self.frame_id

        marker.ns = 'bookstore_dynamic_objects'
        marker.id = cfg['id']
        marker.type = cfg['type']
        marker.action = Marker.ADD

        marker.pose.position.x = float(pose_msg.position.x)
        marker.pose.position.y = float(pose_msg.position.y)
        marker.pose.position.z = (
            float(pose_msg.position.z)
            + cfg['center_z_offset']
        )

        marker.pose.orientation.x = float(pose_msg.orientation.x)
        marker.pose.orientation.y = float(pose_msg.orientation.y)
        marker.pose.orientation.z = float(pose_msg.orientation.z)
        marker.pose.orientation.w = float(pose_msg.orientation.w)

        marker.scale.x = cfg['scale'][0]
        marker.scale.y = cfg['scale'][1]
        marker.scale.z = cfg['scale'][2]

        marker.color.r = cfg['color'][0]
        marker.color.g = cfg['color'][1]
        marker.color.b = cfg['color'][2]
        marker.color.a = cfg['color'][3]

        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        return marker

    # ==================================================
    # TEXT MARKER
    # ==================================================

    def create_text_marker(self, name, pose_msg, cfg, stamp):
        marker = Marker()

        marker.header.stamp = stamp
        marker.header.frame_id = self.frame_id

        marker.ns = 'bookstore_dynamic_object_labels'
        marker.id = cfg['label_id']
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = float(pose_msg.position.x)
        marker.pose.position.y = float(pose_msg.position.y)
        marker.pose.position.z = (
            float(pose_msg.position.z)
            + cfg['center_z_offset']
            + 0.45
        )

        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.35

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.text = name

        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        return marker

    # ==================================================
    # PUBLISH MARKERS
    # ==================================================

    def publish_markers(self):
        if not self.latest_poses:
            return

        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        for name, cfg in self.targets.items():
            pose_msg = self.latest_poses.get(name)

            if pose_msg is None:
                continue

            marker_array.markers.append(
                self.create_object_marker(
                    name,
                    pose_msg,
                    cfg,
                    stamp,
                )
            )

            marker_array.markers.append(
                self.create_text_marker(
                    name,
                    pose_msg,
                    cfg,
                    stamp,
                )
            )

        if marker_array.markers:
            self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)

    node = BookstoreDynamicObjectTracker()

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


