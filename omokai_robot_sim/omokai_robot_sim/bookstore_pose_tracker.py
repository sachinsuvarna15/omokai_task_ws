#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


class BookstorePoseTracker(Node):

    def __init__(self):
        super().__init__('bookstore_pose_tracker')

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/bookstore_object_markers',
            10
        )

        self.create_subscription(
            TFMessage,
            '/world/default/pose/info',
            self.pose_callback,
            10
        )

        # Latest poses from Gazebo pose info
        self.latest_poses = {}

        # Human actor is a Gazebo <actor>, so it may not appear in pose/info.
        # We publish it from the known spawn pose for now.
        self.static_actor_pose = {
            'walking_person_1': {
                'x': -0.5924210548400879,
                'y': 6.582104206085205,
                'z': 1.03,
            }
        }

        self.tracked_objects = {
            'water_bottle_1': {
                'type': 'cylinder',
                'scale': (0.12, 0.12, 0.35),
                'color': (0.0, 0.4, 1.0, 0.85),
            },
            'lunch_bag_1': {
                'type': 'box',
                'scale': (0.45, 0.35, 0.25),
                'color': (1.0, 0.6, 0.0, 0.85),
            },
            'dry_bag_1': {
                'type': 'box',
                'scale': (0.50, 0.35, 0.30),
                'color': (0.5, 0.0, 1.0, 0.85),
            },
            'walking_person_1': {
                'type': 'person',
                'scale': (0.45, 0.45, 1.70),
                'color': (0.0, 1.0, 0.0, 0.55),
            },
        }

        self.create_timer(0.2, self.publish_markers)

        self.get_logger().info('Bookstore Pose Tracker started')
        self.get_logger().info('Publishing markers on /bookstore_object_markers')

    def pose_callback(self, msg: TFMessage):
        for transform in msg.transforms:
            name = transform.child_frame_id

            for target_name in self.tracked_objects.keys():
                if target_name in name:
                    self.latest_poses[target_name] = transform.transform

    def make_marker(self, marker_id, name, x, y, z, q=None):
        spec = self.tracked_objects[name]

        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'bookstore_objects'
        marker.id = marker_id
        marker.action = Marker.ADD

        if spec['type'] == 'cylinder':
            marker.type = Marker.CYLINDER
        elif spec['type'] == 'box':
            marker.type = Marker.CUBE
        elif spec['type'] == 'person':
            marker.type = Marker.CYLINDER
        else:
            marker.type = Marker.SPHERE

        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)

        # Marker center height adjustment
        if spec['type'] == 'person':
            marker.pose.position.z = 0.85
        else:
            marker.pose.position.z = float(z)

        if q is not None:
            marker.pose.orientation.x = q.x
            marker.pose.orientation.y = q.y
            marker.pose.orientation.z = q.z
            marker.pose.orientation.w = q.w
        else:
            marker.pose.orientation.w = 1.0

        sx, sy, sz = spec['scale']
        marker.scale.x = sx
        marker.scale.y = sy
        marker.scale.z = sz

        r, g, b, a = spec['color']
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = a

        marker.lifetime.sec = 1
        return marker

    def make_text_marker(self, marker_id, name, x, y, z):
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'bookstore_object_labels'
        marker.id = marker_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = float(z) + 0.8

        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.25
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.text = name
        marker.lifetime.sec = 1
        return marker

    def publish_markers(self):
        marker_array = MarkerArray()
        marker_id = 0

        # Dynamic objects from Gazebo pose info
        for name in ['water_bottle_1', 'lunch_bag_1', 'dry_bag_1']:
            if name not in self.latest_poses:
                continue

            tf = self.latest_poses[name]
            x = tf.translation.x
            y = tf.translation.y
            z = tf.translation.z

            marker_array.markers.append(
                self.make_marker(
                    marker_id,
                    name,
                    x,
                    y,
                    z,
                    tf.rotation
                )
            )
            marker_id += 1

            marker_array.markers.append(
                self.make_text_marker(
                    marker_id,
                    name,
                    x,
                    y,
                    z
                )
            )
            marker_id += 1

        # Static actor marker
        for name, pose in self.static_actor_pose.items():
            marker_array.markers.append(
                self.make_marker(
                    marker_id,
                    name,
                    pose['x'],
                    pose['y'],
                    pose['z'],
                    None
                )
            )
            marker_id += 1

            marker_array.markers.append(
                self.make_text_marker(
                    marker_id,
                    name,
                    pose['x'],
                    pose['y'],
                    1.7
                )
            )
            marker_id += 1

        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = BookstorePoseTracker()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
