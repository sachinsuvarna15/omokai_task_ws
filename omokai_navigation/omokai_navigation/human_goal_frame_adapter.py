#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster


class HumanGoalFrameAdapter(Node):
    """
    Converts human actor goals from RViz/map frame into actor_odom frame.

    Why:
    - Robot Nav2 uses: map -> odom -> base_footprint
    - Human actor should not depend on robot odom.
    - So we create a fixed actor frame: map -> actor_odom
    """

    def __init__(self):
        super().__init__('human_goal_frame_adapter')

        self.map_frame = 'map'
        self.robot_odom_frame = 'odom'
        self.actor_odom_frame = 'actor_odom'

        self.anchor_created = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/human/goal_pose',
            self.goal_callback,
            10
        )

        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/human/goal_pose_actor_odom',
            10
        )

        self.anchor_timer = self.create_timer(
            0.5,
            self.try_create_actor_odom_anchor
        )

        self.get_logger().info('Human Goal Frame Adapter Started')
        self.get_logger().info('Input : /human/goal_pose')
        self.get_logger().info('Output: /human/goal_pose_actor_odom')
        self.get_logger().info('Target frame: actor_odom')

    def try_create_actor_odom_anchor(self):
        """
        Create actor_odom once using the current map -> odom transform.

        After this, actor_odom stays fixed and does not follow robot odom updates.
        """

        if self.anchor_created:
            return

        try:
            # Get current odom pose relative to map
            tf_map_to_odom = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_odom_frame,
                rclpy.time.Time()
            )

            static_tf = TransformStamped()
            static_tf.header.stamp = self.get_clock().now().to_msg()
            static_tf.header.frame_id = self.map_frame
            static_tf.child_frame_id = self.actor_odom_frame
            static_tf.transform.translation.x = tf_map_to_odom.transform.translation.x
            static_tf.transform.translation.y = tf_map_to_odom.transform.translation.y
            static_tf.transform.translation.z = tf_map_to_odom.transform.translation.z
            static_tf.transform.rotation = tf_map_to_odom.transform.rotation

            self.static_tf_broadcaster.sendTransform(static_tf)

            self.anchor_created = True

            self.get_logger().info(
                'Created fixed transform: map -> actor_odom'
            )
            self.get_logger().info(
                f'actor_odom anchor: '
                f'x={static_tf.transform.translation.x:.3f}, '
                f'y={static_tf.transform.translation.y:.3f}'
            )

        except Exception as e:
            self.get_logger().warn(
                f'Waiting for map -> odom before creating actor_odom: {e}'
            )

    def goal_callback(self, msg: PoseStamped):

        if not self.anchor_created:
            self.try_create_actor_odom_anchor()

        if not self.anchor_created:
            self.get_logger().warn(
                'actor_odom is not ready yet. Set 2D Pose Estimate for robot first.'
            )
            return

        source_frame = msg.header.frame_id

        if source_frame == '':
            source_frame = self.map_frame
            msg.header.frame_id = source_frame

        if source_frame == self.actor_odom_frame:
            out = PoseStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.actor_odom_frame
            out.pose = msg.pose
            self.goal_pub.publish(out)
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.actor_odom_frame,
                source_frame,
                rclpy.time.Time()
            )

            out = self.transform_pose_2d(msg, transform)
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.actor_odom_frame

            self.goal_pub.publish(out)

            self.get_logger().info(
                f'Converted human goal {source_frame} -> {self.actor_odom_frame}: '
                f'x={out.pose.position.x:.2f}, y={out.pose.position.y:.2f}'
            )

        except Exception as e:
            self.get_logger().warn(
                f'Could not transform human goal from {source_frame} '
                f'to {self.actor_odom_frame}: {e}'
            )

    def transform_pose_2d(self, pose_msg: PoseStamped, transform):

        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        tz = transform.transform.translation.z

        q = transform.transform.rotation
        yaw = self.yaw_from_quaternion(q)

        x = pose_msg.pose.position.x
        y = pose_msg.pose.position.y
        z = pose_msg.pose.position.z

        out = PoseStamped()

        out.pose.position.x = math.cos(yaw) * x - math.sin(yaw) * y + tx
        out.pose.position.y = math.sin(yaw) * x + math.cos(yaw) * y + ty
        out.pose.position.z = z + tz

        out.pose.orientation = pose_msg.pose.orientation

        return out

    def yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)

    node = HumanGoalFrameAdapter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
