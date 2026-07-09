#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import (
    Buffer,
    TransformListener,
    StaticTransformBroadcaster,
)


class HumanGoalFrameAdapter(Node):
    """
    Converts human actor goals from RViz/map frame into actor_odom frame.

    TF architecture:

        map
        ├── odom
        │   └── base_footprint
        │
        └── actor_odom
            └── walking_person_1

    Important:
    - Robot uses its own odom frame.
    - Human actor uses its own actor_odom frame.
    - actor_odom does NOT depend on robot odom.
    - actor_odom is fixed and aligned with map.
    """

    def __init__(self):
        super().__init__('human_goal_frame_adapter')

        # ==================================================
        # FRAMES
        # ==================================================

        self.map_frame = 'map'
        self.actor_odom_frame = 'actor_odom'

        self.anchor_created = False

        # ==================================================
        # TF
        # ==================================================

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        self.static_tf_broadcaster = StaticTransformBroadcaster(
            self
        )

        # ==================================================
        # SUBSCRIBER
        # ==================================================

        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/human/goal_pose',
            self.goal_callback,
            10
        )

        # ==================================================
        # PUBLISHER
        # ==================================================

        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/human/goal_pose_actor_odom',
            10
        )

        # ==================================================
        # CREATE ACTOR_ODOM FRAME
        # ==================================================

        self.anchor_timer = self.create_timer(
            0.5,
            self.try_create_actor_odom_anchor
        )

        self.get_logger().info(
            'Human Goal Frame Adapter Started'
        )

        self.get_logger().info(
            'Input : /human/goal_pose'
        )

        self.get_logger().info(
            'Output: /human/goal_pose_actor_odom'
        )

        self.get_logger().info(
            'Target frame: actor_odom'
        )

    # ==================================================
    # CREATE FIXED MAP -> ACTOR_ODOM TF
    # ==================================================

    def try_create_actor_odom_anchor(self):
        """
        Create a fixed independent actor_odom frame.

        actor_odom is aligned exactly with map:

            map -> actor_odom

        Translation:
            x = 0
            y = 0
            z = 0

        Rotation:
            roll  = 0
            pitch = 0
            yaw   = 0

        This means the same numerical x/y coordinates represent
        the same physical location in both map and actor_odom.

        Example:

            map:
                x = -0.592
                y = 6.582

            actor_odom:
                x = -0.592
                y = 6.582
        """

        if self.anchor_created:
            return

        static_tf = TransformStamped()

        static_tf.header.stamp = self.get_clock().now().to_msg()
        static_tf.header.frame_id = self.map_frame
        static_tf.child_frame_id = self.actor_odom_frame

        # ==================================================
        # IDENTITY TRANSLATION
        # ==================================================

        static_tf.transform.translation.x = 0.0
        static_tf.transform.translation.y = 0.0
        static_tf.transform.translation.z = 0.0

        # ==================================================
        # IDENTITY ROTATION
        # ==================================================

        static_tf.transform.rotation.x = 0.0
        static_tf.transform.rotation.y = 0.0
        static_tf.transform.rotation.z = 0.0
        static_tf.transform.rotation.w = 1.0

        # Publish static TF:
        # map -> actor_odom
        self.static_tf_broadcaster.sendTransform(static_tf)

        self.anchor_created = True

        self.get_logger().info(
            'Created independent fixed transform: '
            'map -> actor_odom'
        )

        self.get_logger().info(
            'actor_odom aligned with map: '
            'x=0.0, y=0.0, yaw=0.0'
        )

    # ==================================================
    # GOAL CALLBACK
    # ==================================================

    def goal_callback(self, msg: PoseStamped):

        # Make sure actor_odom exists.
        if not self.anchor_created:
            self.try_create_actor_odom_anchor()

        if not self.anchor_created:
            self.get_logger().warn(
                'actor_odom is not ready yet.'
            )
            return

        source_frame = msg.header.frame_id

        # If no source frame was provided,
        # assume the clicked goal came from map.
        if source_frame == '':
            source_frame = self.map_frame
            msg.header.frame_id = source_frame

        # ==================================================
        # ALREADY IN ACTOR_ODOM
        # ==================================================

        if source_frame == self.actor_odom_frame:

            out = PoseStamped()

            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.actor_odom_frame

            out.pose = msg.pose

            self.goal_pub.publish(out)

            self.get_logger().info(
                f'Human goal already in {self.actor_odom_frame}: '
                f'x={out.pose.position.x:.2f}, '
                f'y={out.pose.position.y:.2f}'
            )

            return

        # ==================================================
        # CONVERT SOURCE FRAME -> ACTOR_ODOM
        # ==================================================

        try:
            transform = self.tf_buffer.lookup_transform(
                self.actor_odom_frame,
                source_frame,
                rclpy.time.Time()
            )

            out = self.transform_pose_2d(
                msg,
                transform
            )

            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.actor_odom_frame

            self.goal_pub.publish(out)

            self.get_logger().info(
                f'Converted human goal '
                f'{source_frame} -> {self.actor_odom_frame}: '
                f'x={out.pose.position.x:.2f}, '
                f'y={out.pose.position.y:.2f}'
            )

        except Exception as e:
            self.get_logger().warn(
                f'Could not transform human goal '
                f'from {source_frame} '
                f'to {self.actor_odom_frame}: {e}'
            )

    # ==================================================
    # 2D POSE TRANSFORMATION
    # ==================================================

    def transform_pose_2d(
        self,
        pose_msg: PoseStamped,
        transform
    ):

        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        tz = transform.transform.translation.z

        q = transform.transform.rotation

        yaw = self.yaw_from_quaternion(q)

        x = pose_msg.pose.position.x
        y = pose_msg.pose.position.y
        z = pose_msg.pose.position.z

        out = PoseStamped()

        out.pose.position.x = (
            math.cos(yaw) * x
            - math.sin(yaw) * y
            + tx
        )

        out.pose.position.y = (
            math.sin(yaw) * x
            + math.cos(yaw) * y
            + ty
        )

        out.pose.position.z = z + tz

        # Since map and actor_odom are aligned,
        # preserve original orientation.
        out.pose.orientation = pose_msg.pose.orientation

        return out

    # ==================================================
    # QUATERNION -> YAW
    # ==================================================

    def yaw_from_quaternion(self, q):

        siny_cosp = 2.0 * (
            q.w * q.z
            + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y
            + q.z * q.z
        )

        return math.atan2(
            siny_cosp,
            cosy_cosp
        )


def main(args=None):

    rclpy.init(args=args)

    node = HumanGoalFrameAdapter()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
