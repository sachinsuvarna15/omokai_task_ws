#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseArray


class HumanPathToCmdPath(Node):

    def __init__(self):
        super().__init__('human_path_to_cmd_path')

        self.cmd_path_pub = self.create_publisher(
            PoseArray,
            '/cmd_path',
            10
        )

        self.human_path_sub = self.create_subscription(
            Path,
            '/human/path',
            self.path_callback,
            10
        )

        self.get_logger().info(
            'Human Path to /cmd_path adapter started - sending final goal only'
        )

    def path_callback(self, msg):
        if not msg.poses:
            self.get_logger().warn('Received empty /human/path')
            return

        cmd_path = PoseArray()
        cmd_path.header.stamp = self.get_clock().now().to_msg()
        cmd_path.header.frame_id = 'odom'

        # IMPORTANT:
        # Do not send the start/current pose.
        # The actor plugin follows the first /cmd_path pose first.
        # If the first pose is slightly behind the actor, the actor moves backward first.
        final_pose = msg.poses[-1].pose
        final_pose.position.z = 0.0

        cmd_path.poses.append(final_pose)

        self.cmd_path_pub.publish(cmd_path)

        self.get_logger().info(
            f'Published /cmd_path with final goal only: '
            f'x={final_pose.position.x:.2f}, '
            f'y={final_pose.position.y:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)

    node = HumanPathToCmdPath()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
