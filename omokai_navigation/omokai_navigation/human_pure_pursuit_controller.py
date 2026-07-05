#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Path


class HumanPurePursuitController(Node):

    def __init__(self):
        super().__init__('human_pure_pursuit_controller')

        self.actor_pose = None
        self.path = []
        self.current_index = 0

        self.lookahead_distance = 0.35
        self.goal_tolerance = 0.30
        self.waypoint_tolerance = 0.30

        self.linear_speed = 0.35
        self.max_angular_speed = 1.5
        self.k_angular = 1.8

        self.last_debug_time = self.get_clock().now()

        self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.actor_pose_callback,
            10
        )

        self.create_subscription(
            Path,
            '/human/path',
            self.path_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/human_actor/cmd_vel',
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info('Human Pure Pursuit Controller Started')
        self.get_logger().info('Subscribing actor pose: /walking_person_1/pose')
        self.get_logger().info('Subscribing path: /human/path')
        self.get_logger().info('Publishing cmd_vel: /human_actor/cmd_vel')

    def actor_pose_callback(self, msg):
        self.actor_pose = msg

    def path_callback(self, msg):
        self.path = []

        for pose_stamped in msg.poses:
            self.path.append((
                pose_stamped.pose.position.x,
                pose_stamped.pose.position.y
            ))

        self.current_index = 0

        self.get_logger().info(
            f'Received human path with {len(self.path)} waypoints'
        )

        if len(self.path) > 0:
            sx, sy = self.path[0]
            gx, gy = self.path[-1]

            self.get_logger().info(
                f'Path start=({sx:.2f}, {sy:.2f}) goal=({gx:.2f}, {gy:.2f})'
            )

    def control_loop(self):
        if self.actor_pose is None:
            self.debug_throttle('Waiting for actor pose from /walking_person_1/pose')
            return

        if not self.path:
            self.publish_stop()
            self.debug_throttle('Waiting for /human/path')
            return

        actor_x = self.actor_pose.position.x
        actor_y = self.actor_pose.position.y
        actor_yaw = self.get_yaw(self.actor_pose)

        goal_x, goal_y = self.path[-1]

        goal_dist = math.hypot(
            goal_x - actor_x,
            goal_y - actor_y
        )

        if goal_dist < self.goal_tolerance:
            self.publish_stop()
            self.path = []
            self.get_logger().info('Human actor reached planned goal')
            return

        target = self.find_target_point(actor_x, actor_y)

        if target is None:
            self.publish_stop()
            self.debug_throttle('No valid target point found')
            return

        target_x, target_y = target

        target_angle = math.atan2(
            target_y - actor_y,
            target_x - actor_x
        )

        angle_error = self.normalize_angle(target_angle - actor_yaw)

        cmd = Twist()

        cmd.angular.z = self.clamp(
            self.k_angular * angle_error,
            -self.max_angular_speed,
            self.max_angular_speed
        )

        # Move slowly even when turning, otherwise actor can get stuck rotating.
        if abs(angle_error) > 1.2:
            cmd.linear.x = 0.05
        else:
            cmd.linear.x = self.linear_speed

        self.cmd_pub.publish(cmd)

        self.debug_throttle(
            f'actor=({actor_x:.2f},{actor_y:.2f}) '
            f'target=({target_x:.2f},{target_y:.2f}) '
            f'goal_dist={goal_dist:.2f} '
            f'angle_error={angle_error:.2f} '
            f'cmd=({cmd.linear.x:.2f},{cmd.angular.z:.2f})'
        )

    def find_target_point(self, actor_x, actor_y):
        while self.current_index < len(self.path) - 1:
            wx, wy = self.path[self.current_index]

            dist = math.hypot(
                wx - actor_x,
                wy - actor_y
            )

            if dist < self.waypoint_tolerance:
                self.current_index += 1
            else:
                break

        for i in range(self.current_index, len(self.path)):
            wx, wy = self.path[i]

            dist = math.hypot(
                wx - actor_x,
                wy - actor_y
            )

            if dist >= self.lookahead_distance:
                self.current_index = i
                return (wx, wy)

        return self.path[-1]

    def publish_stop(self):
        cmd = Twist()
        self.cmd_pub.publish(cmd)

    def debug_throttle(self, text):
        now = self.get_clock().now()
        elapsed = (now - self.last_debug_time).nanoseconds / 1e9

        if elapsed > 1.0:
            self.get_logger().info(text)
            self.last_debug_time = now

    def get_yaw(self, pose):
        q = pose.orientation

        siny_cosp = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi

        while angle < -math.pi:
            angle += 2.0 * math.pi

        return angle

    def clamp(self, value, min_value, max_value):
        return max(min_value, min(max_value, value))


def main(args=None):
    rclpy.init(args=args)

    node = HumanPurePursuitController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.publish_stop()
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
