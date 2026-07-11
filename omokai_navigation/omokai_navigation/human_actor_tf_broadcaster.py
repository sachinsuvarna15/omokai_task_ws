#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from geometry_msgs.msg import Pose, TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


class HumanActorTFBroadcaster(Node):

    def __init__(self):
        super().__init__('human_actor_tf_broadcaster')

        # ==================================================
        # FRAME NAMES
        # ==================================================

        self.parent_frame = 'actor_odom'
        self.actor_frame = 'walking_person_1'

        # Exact PointCloud2 frame from /human/scan/points.
        self.lidar_frame = (
            'walking_person_collision_1/'
            'body/'
            'human_3d_lidar'
        )

        # ==================================================
        # RATE LIMIT
        # ==================================================
        #
        # The source pose topic was arriving at roughly
        # 300 Hz. Publishing TF at that rate wastes CPU and
        # floods /tf. 30 Hz simulation-time TF is sufficient
        # for the human Nav2 stack and 3D LiDAR transforms.
        # ==================================================

        self.publish_rate_hz = 30.0
        self.publish_period = 1.0 / self.publish_rate_hz

        # Only store the newest actor pose.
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
        # TF BROADCASTERS
        # ==================================================

        self.dynamic_tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        # ==================================================
        # ACTOR POSE SUBSCRIBER
        # ==================================================

        self.pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.pose_callback,
            pose_qos,
        )

        # ==================================================
        # RATE-LIMITED DYNAMIC TF TIMER
        # ==================================================

        self.publish_timer = self.create_timer(
            self.publish_period,
            self.publish_dynamic_tf,
        )

        # ==================================================
        # STATIC ACTOR -> 3D LIDAR TF
        # ==================================================

        self.publish_lidar_static_tf()

        # ==================================================
        # STARTUP LOGGING
        # ==================================================

        self.get_logger().info(
            'Human Actor TF Broadcaster Started'
        )
        self.get_logger().info(
            f'Dynamic TF: {self.parent_frame} -> {self.actor_frame}'
        )
        self.get_logger().info(
            f'Static TF: {self.actor_frame} -> {self.lidar_frame}'
        )
        self.get_logger().info(
            f'Dynamic TF publish rate: {self.publish_rate_hz:.1f} Hz '
            '(simulation time)'
        )
        self.get_logger().info(
            'Pose subscription uses KEEP_LAST depth=1'
        )

    # ==================================================
    # PUBLISH STATIC LIDAR TF
    # ==================================================

    def publish_lidar_static_tf(self):
        tf_msg = TransformStamped()

        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = self.actor_frame
        tf_msg.child_frame_id = self.lidar_frame

        # ==================================================
        # SENSOR POSITION RELATIVE TO walking_person_1
        # ==================================================
        #
        # Collision proxy spawn world z: 0.85 m
        # Sensor local z in proxy:       -0.40 m
        # Sensor world z:                 0.45 m
        # Actor spawn z:                  1.03 m
        # Sensor relative to actor:      -0.58 m
        #
        # Horizontal sensor offset:
        # x = 0.42 m
        # ==================================================

        tf_msg.transform.translation.x = 0.42
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = -0.58

        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = 0.0
        tf_msg.transform.rotation.z = 0.0
        tf_msg.transform.rotation.w = 1.0

        self.static_tf_broadcaster.sendTransform(tf_msg)

    # ==================================================
    # ACTOR POSE CALLBACK
    # ==================================================

    def pose_callback(self, msg: Pose):
        # Do not publish here.
        # Just retain the newest pose so high-rate source messages
        # cannot flood /tf or create unnecessary processing.
        self.latest_pose = msg

    # ==================================================
    # RATE-LIMITED DYNAMIC TF PUBLISHER
    # ==================================================

    def publish_dynamic_tf(self):
        if self.latest_pose is None:
            return

        pose = self.latest_pose

        tf_msg = TransformStamped()

        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = self.parent_frame
        tf_msg.child_frame_id = self.actor_frame

        tf_msg.transform.translation.x = float(pose.position.x)
        tf_msg.transform.translation.y = float(pose.position.y)
        tf_msg.transform.translation.z = float(pose.position.z)

        tf_msg.transform.rotation.x = float(pose.orientation.x)
        tf_msg.transform.rotation.y = float(pose.orientation.y)
        tf_msg.transform.rotation.z = float(pose.orientation.z)
        tf_msg.transform.rotation.w = float(pose.orientation.w)

        self.dynamic_tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)

    node = HumanActorTFBroadcaster()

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


