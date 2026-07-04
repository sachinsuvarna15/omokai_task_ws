#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseStamped, Twist
from visualization_msgs.msg import Marker


class HumanActorVelocityController(Node):

    def __init__(self):
        super().__init__('human_actor_velocity_controller')

        self.cmd_pub = self.create_publisher(
            Twist,
            '/human_actor/cmd_vel',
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

        self.pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.pose_callback,
            10
        )

        self.x = 0.8579
        self.y = 2.4134
        self.yaw = 0.0
        self.pose_ready = False

        self.goal_x = None
        self.goal_y = None

        self.max_linear = 0.45
        self.max_angular = 1.8

        self.k_linear = 0.7
        self.k_angular = 1.8

        self.goal_tolerance = 0.08

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            'Human Actor Velocity Controller Started'
        )

    def pose_callback(self, msg):
        self.x = msg.position.x
        self.y = msg.position.y

        q = msg.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

        self.pose_ready = True

    def goal_callback(self, msg):
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y

        self.publish_goal_marker(self.goal_x, self.goal_y)

        self.get_logger().info(
            f'New human actor goal: x={self.goal_x:.2f}, y={self.goal_y:.2f}'
        )

    def publish_goal_marker(self, x, y):
        marker = Marker()

        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'human_clicked_goal'
        marker.id = 0

        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.15
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.35
        marker.scale.y = 0.35
        marker.scale.z = 0.35

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.9

        self.goal_marker_pub.publish(marker)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def control_loop(self):
        twist = Twist()

        if not self.pose_ready or self.goal_x is None:
            self.cmd_pub.publish(twist)
            return

        dx = self.goal_x - self.x
        dy = self.goal_y - self.y

        distance = math.sqrt(dx * dx + dy * dy)

        if distance < self.goal_tolerance:
            self.cmd_pub.publish(twist)
            return

        target_yaw = math.atan2(dy, dx)
        yaw_error = self.normalize_angle(target_yaw - self.yaw)

        # Rotate first if the actor is facing too far away from the goal.
        if abs(yaw_error) > 0.45:
            twist.linear.x = 0.0
        else:
            twist.linear.x = min(
                self.max_linear,
                self.k_linear * distance
            )

        twist.angular.z = max(
            -self.max_angular,
            min(self.max_angular, self.k_angular * yaw_error)
        )

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)

    node = HumanActorVelocityController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
