#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry


class HumanActorOdomPublisher(Node):

    def __init__(self):
        super().__init__('human_actor_odom_publisher')

        # ==================================================
        # FRAME SETTINGS
        # ==================================================

        self.odom_frame = 'actor_odom'
        self.actor_frame = 'walking_person_1'

        # ==================================================
        # RATE LIMIT
        # ==================================================
        #
        # The original node calculated and published odometry
        # inside every pose callback, producing about 300 Hz.
        #
        # Keep only the newest pose and publish odometry at
        # 30 Hz simulation time instead.
        # ==================================================

        self.publish_rate_hz = 30.0
        self.publish_period = 1.0 / self.publish_rate_hz

        self.latest_pose = None

        # ==================================================
        # PREVIOUS NUMERIC STATE
        # ==================================================

        self.previous_x = None
        self.previous_y = None
        self.previous_yaw = None
        self.previous_time = None

        # ==================================================
        # FILTERED VELOCITY STATE
        # ==================================================

        self.filtered_linear_velocity = 0.0
        self.filtered_angular_velocity = 0.0

        # 0.0 = maximum smoothing
        # 1.0 = no smoothing
        self.velocity_filter_alpha = 0.50

        # ==================================================
        # VALID MEASUREMENT LIMITS
        # ==================================================

        self.max_valid_linear_speed = 3.0
        self.max_valid_angular_speed = 8.0

        # ==================================================
        # DEAD BAND
        # ==================================================

        self.velocity_deadband = 1.0e-6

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
        # SUBSCRIBER
        # ==================================================

        self.pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.pose_callback,
            pose_qos,
        )

        # ==================================================
        # ODOMETRY PUBLISHER
        # ==================================================

        self.odom_pub = self.create_publisher(
            Odometry,
            '/human/odom',
            10,
        )

        # ==================================================
        # RATE-LIMITED ODOMETRY TIMER
        # ==================================================

        self.publish_timer = self.create_timer(
            self.publish_period,
            self.publish_odometry,
        )

        # ==================================================
        # STARTUP LOGS
        # ==================================================

        self.get_logger().info(
            'Human Actor Odometry Publisher Started'
        )
        self.get_logger().info(
            'Pose input: /walking_person_1/pose'
        )
        self.get_logger().info(
            'Odometry output: /human/odom'
        )
        self.get_logger().info(
            f'Odometry frame: {self.odom_frame}'
        )
        self.get_logger().info(
            f'Actor frame: {self.actor_frame}'
        )
        self.get_logger().info(
            f'Odometry publish rate: {self.publish_rate_hz:.1f} Hz '
            '(simulation time)'
        )
        self.get_logger().info(
            'Pose subscription uses KEEP_LAST depth=1'
        )
        self.get_logger().info(
            'Linear speed is measured from XY displacement magnitude.'
        )
        self.get_logger().info(
            'This node publishes Odometry only. It does NOT publish TF.'
        )

    # ==================================================
    # POSE CALLBACK
    # ==================================================

    def pose_callback(self, msg: Pose):
        # Store only the newest pose.
        # Do not calculate or publish at the incoming ~300 Hz rate.
        self.latest_pose = msg

    # ==================================================
    # RATE-LIMITED ODOMETRY PUBLISHER
    # ==================================================

    def publish_odometry(self):
        if self.latest_pose is None:
            return

        now = self.get_clock().now()
        msg = self.latest_pose

        # ==================================================
        # CURRENT ACTOR STATE
        # ==================================================

        current_x = float(msg.position.x)
        current_y = float(msg.position.y)
        current_yaw = self.yaw_from_quaternion(msg.orientation)

        # ==================================================
        # DEFAULT MEASURED VELOCITIES
        # ==================================================

        measured_linear_velocity = 0.0
        measured_angular_velocity = 0.0

        # ==================================================
        # ESTIMATE VELOCITY FROM CONSECUTIVE PUBLISHED POSES
        # ==================================================

        if (
            self.previous_x is not None
            and self.previous_y is not None
            and self.previous_yaw is not None
            and self.previous_time is not None
        ):
            dt = (
                now - self.previous_time
            ).nanoseconds / 1e9

            # At 30 Hz, normal dt is about 0.033 s.
            # Reject invalid timing intervals and very stale samples.
            if 0.001 <= dt <= 1.0:
                dx = current_x - self.previous_x
                dy = current_y - self.previous_y

                measured_linear_velocity = (
                    math.hypot(dx, dy) / dt
                )

                yaw_difference = self.normalize_angle(
                    current_yaw - self.previous_yaw
                )

                measured_angular_velocity = (
                    yaw_difference / dt
                )

                # Reject unrealistic numerical spikes.
                measured_linear_velocity = min(
                    measured_linear_velocity,
                    self.max_valid_linear_speed,
                )

                measured_angular_velocity = max(
                    -self.max_valid_angular_speed,
                    min(
                        self.max_valid_angular_speed,
                        measured_angular_velocity,
                    ),
                )

        # ==================================================
        # LOW-PASS FILTER
        # ==================================================

        alpha = self.velocity_filter_alpha

        self.filtered_linear_velocity = (
            alpha * measured_linear_velocity
            + (1.0 - alpha) * self.filtered_linear_velocity
        )

        self.filtered_angular_velocity = (
            alpha * measured_angular_velocity
            + (1.0 - alpha) * self.filtered_angular_velocity
        )

        # ==================================================
        # REMOVE TINY DENORMAL VALUES
        # ==================================================

        if abs(self.filtered_linear_velocity) < self.velocity_deadband:
            self.filtered_linear_velocity = 0.0

        if abs(self.filtered_angular_velocity) < self.velocity_deadband:
            self.filtered_angular_velocity = 0.0

        # ==================================================
        # BUILD ODOMETRY MESSAGE
        # ==================================================

        odom = Odometry()

        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.actor_frame

        odom.pose.pose = msg

        odom.twist.twist.linear.x = self.filtered_linear_velocity
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = self.filtered_angular_velocity

        self.odom_pub.publish(odom)

        # ==================================================
        # SAVE CURRENT NUMERIC STATE
        # ==================================================

        self.previous_x = current_x
        self.previous_y = current_y
        self.previous_yaw = current_yaw
        self.previous_time = now

    # ==================================================
    # QUATERNION -> YAW
    # ==================================================

    def yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        return math.atan2(
            siny_cosp,
            cosy_cosp,
        )

    # ==================================================
    # NORMALIZE ANGLE
    # ==================================================

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi

        while angle < -math.pi:
            angle += 2.0 * math.pi

        return angle


def main(args=None):
    rclpy.init(args=args)

    node = HumanActorOdomPublisher()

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


