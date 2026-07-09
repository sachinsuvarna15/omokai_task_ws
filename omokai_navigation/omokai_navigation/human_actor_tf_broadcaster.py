#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, TransformStamped
from tf2_ros import TransformBroadcaster


class HumanActorTFBroadcaster(Node):

    def __init__(self):
        super().__init__('human_actor_tf_broadcaster')

        self.parent_frame = 'actor_odom'
        self.child_frame = 'walking_person_1'

        self.tf_broadcaster = TransformBroadcaster(self)

        self.pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.pose_callback,
            10
        )

        self.get_logger().info('Human Actor TF Broadcaster Started')
        self.get_logger().info('Publishing TF: actor_odom -> walking_person_1')
        self.get_logger().info('Subscribing: /walking_person_1/pose')

    def pose_callback(self, msg: Pose):

        tf_msg = TransformStamped()

        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = self.parent_frame
        tf_msg.child_frame_id = self.child_frame

        tf_msg.transform.translation.x = msg.position.x
        tf_msg.transform.translation.y = msg.position.y
        tf_msg.transform.translation.z = msg.position.z

        tf_msg.transform.rotation = msg.orientation

        self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)

    node = HumanActorTFBroadcaster()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
