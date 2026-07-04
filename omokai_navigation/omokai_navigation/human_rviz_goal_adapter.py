#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped, PoseStamped


class HumanRvizGoalAdapter(Node):

    def __init__(self):
        super().__init__('human_rviz_goal_adapter')

        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/human/goal_pose',
            10
        )

        self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.clicked_callback,
            10
        )

        self.get_logger().info('Human RViz Goal Adapter Started')
        self.get_logger().info('Use RViz Publish Point tool to send human goal')

    def clicked_callback(self, msg):
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = msg.header.frame_id if msg.header.frame_id else 'map'

        goal.pose.position.x = msg.point.x
        goal.pose.position.y = msg.point.y
        goal.pose.position.z = 0.85
        goal.pose.orientation.w = 1.0

        self.goal_pub.publish(goal)

        self.get_logger().info(
            f'RViz human goal: x={msg.point.x:.2f}, y={msg.point.y:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = HumanRvizGoalAdapter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
