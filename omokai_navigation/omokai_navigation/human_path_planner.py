#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker


class HumanPathPlanner(Node):

    def __init__(self):
        super().__init__('human_path_planner')

        self.path_pub = self.create_publisher(
            Path,
            '/human/path',
            10
        )

        self.goal_marker_pub = self.create_publisher(
            Marker,
            '/human/goal_marker',
            10
        )

        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/human/goal_pose',
            self.goal_callback,
            10
        )

        self.actor_pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.actor_pose_callback,
            10
        )

        # Original spawn location
        self.current_x = -0.5924210548400879
        self.current_y = 6.582104206085205
        self.current_yaw = -1.57

        self.actor_pose_ready = False
        self.step_size = 0.25

        self.get_logger().info(
            'Human Path Planner Started - live actor pose + clicked goal marker'
        )

    def actor_pose_callback(self, msg):
        self.current_x = msg.position.x
        self.current_y = msg.position.y

        q = msg.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

        self.actor_pose_ready = True

    def publish_goal_marker(self, goal_x, goal_y):
        marker = Marker()

        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'human_clicked_goal'
        marker.id = 0

        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = goal_x
        marker.pose.position.y = goal_y
        marker.pose.position.z = 0.15

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.35
        marker.scale.y = 0.35
        marker.scale.z = 0.35

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.9

        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        self.goal_marker_pub.publish(marker)

    def goal_callback(self, msg):
        if msg.header.frame_id != 'odom':
            self.get_logger().warn(
                f'Goal frame is {msg.header.frame_id}, expected odom. '
                'Set RViz Fixed Frame to odom.'
            )

        if not self.actor_pose_ready:
            self.get_logger().warn(
                'Actor pose not received yet. Using original spawn pose as start.'
            )

        start_x = self.current_x
        start_y = self.current_y

        goal_x = msg.pose.position.x
        goal_y = msg.pose.position.y

        self.publish_goal_marker(goal_x, goal_y)

        dx = goal_x - start_x
        dy = goal_y - start_y

        distance = math.sqrt(dx * dx + dy * dy)

        if distance < 0.05:
            self.get_logger().info('Goal is too close to current actor pose')
            return

        yaw = math.atan2(dy, dx)

        num_steps = max(2, int(distance / self.step_size))

        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'odom'

        for i in range(num_steps + 1):
            ratio = i / num_steps

            pose_stamped = PoseStamped()
            pose_stamped.header = path.header

            pose_stamped.pose.position.x = start_x + ratio * dx
            pose_stamped.pose.position.y = start_y + ratio * dy
            pose_stamped.pose.position.z = 0.0

            pose_stamped.pose.orientation.x = 0.0
            pose_stamped.pose.orientation.y = 0.0
            pose_stamped.pose.orientation.z = math.sin(yaw / 2.0)
            pose_stamped.pose.orientation.w = math.cos(yaw / 2.0)

            path.poses.append(pose_stamped)

        self.path_pub.publish(path)

        self.get_logger().info(
            f'CLICKED GOAL: ({goal_x:.2f}, {goal_y:.2f}) | '
            f'ACTOR START: ({start_x:.2f}, {start_y:.2f}) | '
            f'DISTANCE: {distance:.2f} m | '
            f'WAYPOINTS: {len(path.poses)}'
        )


def main(args=None):
    rclpy.init(args=args)

    node = HumanPathPlanner()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
