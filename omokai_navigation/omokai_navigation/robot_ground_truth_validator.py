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

from geometry_msgs.msg import (
    Pose,
    PoseWithCovarianceStamped,
)

from std_msgs.msg import (
    Bool,
    Float32,
)


class RobotGroundTruthValidator(Node):

    def __init__(self):
        super().__init__('robot_ground_truth_validator')

        # ==================================================
        # VALIDATION PARAMETERS
        # ==================================================
        #
        # These thresholds apply AFTER Gazebo ground truth
        # has been transformed from:
        #
        #     Gazebo world frame
        #             ↓
        #         Nav2 map frame
        #
        # They are preliminary thresholds and will be tuned
        # after testing several known-good and known-bad
        # localization cases.
        # ==================================================

        self.declare_parameter(
            'position_threshold',
            0.20,
        )

        self.declare_parameter(
            'yaw_threshold',
            0.15,
        )

        self.declare_parameter(
            'validation_rate_hz',
            5.0,
        )

        # ==================================================
        # WORLD -> MAP CALIBRATION PARAMETERS
        # ==================================================
        #
        # Computed from the three known-good pose pairs:
        #
        # Pose Pair 1
        # Pose Pair 2
        # Pose Pair 3
        #
        # Transformation:
        #
        # x_map =
        #     tx
        #     + cos(theta) * x_world
        #     - sin(theta) * y_world
        #
        # y_map =
        #     ty
        #     + sin(theta) * x_world
        #     + cos(theta) * y_world
        #
        # yaw_map =
        #     normalize(yaw_world + theta)
        #
        # Current calibration:
        #
        # tx    = -0.18853931 m
        # ty    =  0.00404756 m
        # theta = -0.0210093631 rad
        #       = -1.204 degrees
        # ==================================================

        self.declare_parameter(
            'map_world_translation_x',
            -0.18853931,
        )

        self.declare_parameter(
            'map_world_translation_y',
            0.00404756,
        )

        self.declare_parameter(
            'map_world_yaw',
            -0.021009363080825738,
        )

        # ==================================================
        # READ PARAMETERS
        # ==================================================

        self.position_threshold = float(
            self.get_parameter(
                'position_threshold'
            ).value
        )

        self.yaw_threshold = float(
            self.get_parameter(
                'yaw_threshold'
            ).value
        )

        self.validation_rate_hz = float(
            self.get_parameter(
                'validation_rate_hz'
            ).value
        )

        self.map_world_translation_x = float(
            self.get_parameter(
                'map_world_translation_x'
            ).value
        )

        self.map_world_translation_y = float(
            self.get_parameter(
                'map_world_translation_y'
            ).value
        )

        self.map_world_yaw = float(
            self.get_parameter(
                'map_world_yaw'
            ).value
        )

        if self.validation_rate_hz <= 0.0:
            self.validation_rate_hz = 5.0

        self.validation_period = (
            1.0 / self.validation_rate_hz
        )

        # ==================================================
        # PRECOMPUTE WORLD -> MAP ROTATION
        # ==================================================

        self.map_world_cos = math.cos(
            self.map_world_yaw
        )

        self.map_world_sin = math.sin(
            self.map_world_yaw
        )

        # ==================================================
        # LATEST INPUT DATA
        # ==================================================

        self.latest_amcl_pose = None

        self.latest_amcl_covariance = None

        self.latest_ground_truth_pose = None

        # ==================================================
        # INPUT RECEIVED FLAGS
        # ==================================================

        self.amcl_received_once = False

        self.ground_truth_received_once = False

        # ==================================================
        # QoS FOR /amcl_pose
        # ==================================================
        #
        # AMCL uses a retained pose.
        #
        # TRANSIENT_LOCAL lets this validator receive the
        # latest AMCL pose even when:
        #
        # - validator starts after AMCL
        # - robot is stationary
        # - no new AMCL message is immediately generated
        # ==================================================

        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ==================================================
        # QoS FOR GAZEBO GROUND TRUTH
        # ==================================================
        #
        # Ground truth is continuously published through
        # ros_gz_bridge.
        # ==================================================

        ground_truth_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ==================================================
        # SUBSCRIBERS
        # ==================================================

        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.amcl_pose_callback,
            amcl_qos,
        )

        self.ground_truth_pose_sub = self.create_subscription(
            Pose,
            '/omokai/robot_ground_truth_pose',
            self.ground_truth_pose_callback,
            ground_truth_qos,
        )

        # ==================================================
        # CALIBRATED ERROR PUBLISHERS
        # ==================================================
        #
        # These are the main outputs that should be used for
        # localization validation.
        # ==================================================

        self.position_error_pub = self.create_publisher(
            Float32,
            '/omokai/ground_truth_position_error',
            10,
        )

        self.yaw_error_pub = self.create_publisher(
            Float32,
            '/omokai/ground_truth_yaw_error',
            10,
        )

        self.validation_ok_pub = self.create_publisher(
            Bool,
            '/omokai/ground_truth_validation_ok',
            10,
        )

        # ==================================================
        # RAW ERROR PUBLISHERS
        # ==================================================
        #
        # These compare:
        #
        #     AMCL(map)
        #
        # directly against:
        #
        #     Gazebo(world)
        #
        # They are diagnostic only.
        #
        # They should NOT be used as the final localization
        # decision because world and map are not exactly the
        # same coordinate frame.
        # ==================================================

        self.raw_position_error_pub = self.create_publisher(
            Float32,
            '/omokai/raw_ground_truth_position_error',
            10,
        )

        self.raw_yaw_error_pub = self.create_publisher(
            Float32,
            '/omokai/raw_ground_truth_yaw_error',
            10,
        )

        # ==================================================
        # TRANSFORMED GROUND-TRUTH POSE PUBLISHER
        # ==================================================
        #
        # This publishes Gazebo ground truth after applying
        # the calibrated world -> map transformation.
        #
        # It is a diagnostic pose only.
        # It does NOT publish TF.
        # It does NOT modify AMCL.
        # It does NOT publish map -> odom.
        # ==================================================

        self.transformed_ground_truth_pose_pub = (
            self.create_publisher(
                Pose,
                '/omokai/robot_ground_truth_pose_map',
                10,
            )
        )

        # ==================================================
        # AMCL STANDARD-DEVIATION PUBLISHERS
        # ==================================================

        self.amcl_x_std_pub = self.create_publisher(
            Float32,
            '/omokai/amcl_x_std',
            10,
        )

        self.amcl_y_std_pub = self.create_publisher(
            Float32,
            '/omokai/amcl_y_std',
            10,
        )

        self.amcl_yaw_std_pub = self.create_publisher(
            Float32,
            '/omokai/amcl_yaw_std',
            10,
        )

        # ==================================================
        # TIMER
        # ==================================================

        self.validation_timer = self.create_timer(
            self.validation_period,
            self.validate_localization,
        )

        # ==================================================
        # LOGGING STATE
        # ==================================================

        self.last_log_time = None

        self.last_waiting_log_time = None

        # ==================================================
        # STARTUP LOGS
        # ==================================================

        self.get_logger().info(
            'Robot Ground Truth Validator Started'
        )

        self.get_logger().info(
            'Comparing: '
            '/amcl_pose '
            'vs calibrated '
            '/omokai/robot_ground_truth_pose'
        )

        self.get_logger().info(
            f'Position threshold: '
            f'{self.position_threshold:.3f} m'
        )

        self.get_logger().info(
            f'Yaw threshold: '
            f'{self.yaw_threshold:.3f} rad '
            f'({math.degrees(self.yaw_threshold):.2f} deg)'
        )

        self.get_logger().info(
            f'Validation rate: '
            f'{self.validation_rate_hz:.1f} Hz '
            '(simulation time)'
        )

        self.get_logger().info(
            'World -> map calibration: '
            f'tx={self.map_world_translation_x:.6f} m, '
            f'ty={self.map_world_translation_y:.6f} m, '
            f'yaw={self.map_world_yaw:.6f} rad '
            f'({math.degrees(self.map_world_yaw):.3f} deg)'
        )

        self.get_logger().info(
            'Waiting for AMCL pose and Gazebo '
            'ground-truth pose...'
        )

    # ==================================================
    # AMCL CALLBACK
    # ==================================================

    def amcl_pose_callback(
        self,
        msg: PoseWithCovarianceStamped,
    ):
        self.latest_amcl_pose = msg.pose.pose

        self.latest_amcl_covariance = list(
            msg.pose.covariance
        )

        if not self.amcl_received_once:

            self.amcl_received_once = True

            self.get_logger().info(
                'Received AMCL pose successfully.'
            )

    # ==================================================
    # GROUND-TRUTH CALLBACK
    # ==================================================

    def ground_truth_pose_callback(
        self,
        msg: Pose,
    ):
        self.latest_ground_truth_pose = msg

        if not self.ground_truth_received_once:

            self.ground_truth_received_once = True

            self.get_logger().info(
                'Received Gazebo ground-truth pose successfully.'
            )

    # ==================================================
    # QUATERNION -> YAW
    # ==================================================

    @staticmethod
    def quaternion_to_yaw(
        x: float,
        y: float,
        z: float,
        w: float,
    ) -> float:

        sin_yaw = 2.0 * (
            (w * z)
            +
            (x * y)
        )

        cos_yaw = 1.0 - 2.0 * (
            (y * y)
            +
            (z * z)
        )

        return math.atan2(
            sin_yaw,
            cos_yaw,
        )

    # ==================================================
    # YAW -> PLANAR QUATERNION
    # ==================================================

    @staticmethod
    def yaw_to_quaternion(
        yaw: float,
    ):

        half_yaw = yaw * 0.5

        z = math.sin(
            half_yaw
        )

        w = math.cos(
            half_yaw
        )

        return z, w

    # ==================================================
    # ANGLE NORMALIZATION
    # ==================================================

    @staticmethod
    def normalize_angle(
        angle: float,
    ) -> float:

        return math.atan2(
            math.sin(angle),
            math.cos(angle),
        )

    # ==================================================
    # SAFE STANDARD DEVIATION
    # ==================================================

    @staticmethod
    def variance_to_std(
        variance: float,
    ) -> float:

        return math.sqrt(
            max(
                0.0,
                float(variance),
            )
        )

    # ==================================================
    # TRANSFORM GAZEBO WORLD POSE -> NAV2 MAP POSE
    # ==================================================

    def transform_world_pose_to_map(
        self,
        world_pose: Pose,
    ) -> Pose:

        # ----------------------------------------------
        # RAW WORLD POSITION
        # ----------------------------------------------

        world_x = float(
            world_pose.position.x
        )

        world_y = float(
            world_pose.position.y
        )

        # ----------------------------------------------
        # APPLY 2D RIGID TRANSFORMATION
        # ----------------------------------------------

        map_x = (
            self.map_world_translation_x
            +
            (
                self.map_world_cos
                *
                world_x
            )
            -
            (
                self.map_world_sin
                *
                world_y
            )
        )

        map_y = (
            self.map_world_translation_y
            +
            (
                self.map_world_sin
                *
                world_x
            )
            +
            (
                self.map_world_cos
                *
                world_y
            )
        )

        # ----------------------------------------------
        # RAW WORLD YAW
        # ----------------------------------------------

        world_yaw = self.quaternion_to_yaw(
            float(world_pose.orientation.x),
            float(world_pose.orientation.y),
            float(world_pose.orientation.z),
            float(world_pose.orientation.w),
        )

        # ----------------------------------------------
        # TRANSFORM YAW INTO MAP FRAME
        # ----------------------------------------------

        map_yaw = self.normalize_angle(
            world_yaw
            +
            self.map_world_yaw
        )

        map_quaternion_z, map_quaternion_w = (
            self.yaw_to_quaternion(
                map_yaw
            )
        )

        # ----------------------------------------------
        # BUILD TRANSFORMED POSE
        # ----------------------------------------------

        map_pose = Pose()

        map_pose.position.x = float(
            map_x
        )

        map_pose.position.y = float(
            map_y
        )

        map_pose.position.z = float(
            world_pose.position.z
        )

        # Nav2 is planar, so only yaw is required.
        map_pose.orientation.x = 0.0

        map_pose.orientation.y = 0.0

        map_pose.orientation.z = float(
            map_quaternion_z
        )

        map_pose.orientation.w = float(
            map_quaternion_w
        )

        return map_pose

    # ==================================================
    # WAITING STATUS LOG
    # ==================================================

    def log_waiting_status(self):

        now_sec = (
            self.get_clock()
            .now()
            .nanoseconds
            /
            1_000_000_000.0
        )

        should_log = (
            self.last_waiting_log_time is None
            or
            (
                now_sec
                -
                self.last_waiting_log_time
            )
            >=
            2.0
        )

        if not should_log:
            return

        waiting_for = []

        if self.latest_amcl_pose is None:
            waiting_for.append(
                '/amcl_pose'
            )

        if self.latest_amcl_covariance is None:
            waiting_for.append(
                '/amcl_pose covariance'
            )

        if self.latest_ground_truth_pose is None:
            waiting_for.append(
                '/omokai/robot_ground_truth_pose'
            )

        if waiting_for:

            self.get_logger().warn(
                'Waiting for input: '
                +
                ', '.join(waiting_for)
            )

        self.last_waiting_log_time = now_sec

    # ==================================================
    # PUBLISH FLOAT HELPER
    # ==================================================

    @staticmethod
    def create_float_msg(
        value: float,
    ) -> Float32:

        msg = Float32()

        msg.data = float(
            value
        )

        return msg

    # ==================================================
    # MAIN VALIDATION
    # ==================================================

    def validate_localization(self):

        # ==================================================
        # CHECK REQUIRED INPUTS
        # ==================================================

        if (
            self.latest_amcl_pose is None
            or
            self.latest_ground_truth_pose is None
            or
            self.latest_amcl_covariance is None
        ):
            self.log_waiting_status()
            return

        amcl_pose = self.latest_amcl_pose

        gt_world_pose = (
            self.latest_ground_truth_pose
        )

        covariance = (
            self.latest_amcl_covariance
        )

        # ==================================================
        # TRANSFORM GAZEBO WORLD -> NAV2 MAP
        # ==================================================

        gt_map_pose = (
            self.transform_world_pose_to_map(
                gt_world_pose
            )
        )

        # Publish transformed GT pose for diagnostics.
        self.transformed_ground_truth_pose_pub.publish(
            gt_map_pose
        )

        # ==================================================
        # RAW POSITION ERROR
        # ==================================================
        #
        # Diagnostic only:
        #
        # AMCL(map) vs Gazebo(world)
        # ==================================================

        raw_dx = (
            float(amcl_pose.position.x)
            -
            float(gt_world_pose.position.x)
        )

        raw_dy = (
            float(amcl_pose.position.y)
            -
            float(gt_world_pose.position.y)
        )

        raw_position_error = math.hypot(
            raw_dx,
            raw_dy,
        )

        # ==================================================
        # CALIBRATED POSITION ERROR
        # ==================================================
        #
        # Correct comparison:
        #
        # AMCL(map)
        #
        # versus
        #
        # transformed Gazebo ground truth(map)
        # ==================================================

        calibrated_dx = (
            float(amcl_pose.position.x)
            -
            float(gt_map_pose.position.x)
        )

        calibrated_dy = (
            float(amcl_pose.position.y)
            -
            float(gt_map_pose.position.y)
        )

        calibrated_position_error = math.hypot(
            calibrated_dx,
            calibrated_dy,
        )

        # ==================================================
        # AMCL YAW
        # ==================================================

        amcl_yaw = self.quaternion_to_yaw(
            float(amcl_pose.orientation.x),
            float(amcl_pose.orientation.y),
            float(amcl_pose.orientation.z),
            float(amcl_pose.orientation.w),
        )

        # ==================================================
        # RAW GAZEBO WORLD YAW
        # ==================================================

        gt_world_yaw = self.quaternion_to_yaw(
            float(gt_world_pose.orientation.x),
            float(gt_world_pose.orientation.y),
            float(gt_world_pose.orientation.z),
            float(gt_world_pose.orientation.w),
        )

        # ==================================================
        # TRANSFORMED GROUND-TRUTH MAP YAW
        # ==================================================

        gt_map_yaw = self.quaternion_to_yaw(
            float(gt_map_pose.orientation.x),
            float(gt_map_pose.orientation.y),
            float(gt_map_pose.orientation.z),
            float(gt_map_pose.orientation.w),
        )

        # ==================================================
        # RAW YAW ERROR
        # ==================================================

        raw_yaw_error = abs(
            self.normalize_angle(
                amcl_yaw
                -
                gt_world_yaw
            )
        )

        # ==================================================
        # CALIBRATED YAW ERROR
        # ==================================================

        calibrated_yaw_error = abs(
            self.normalize_angle(
                amcl_yaw
                -
                gt_map_yaw
            )
        )

        # ==================================================
        # AMCL COVARIANCE -> STANDARD DEVIATION
        # ==================================================
        #
        # covariance[0]  = x variance
        # covariance[7]  = y variance
        # covariance[35] = yaw variance
        # ==================================================

        amcl_x_std = self.variance_to_std(
            covariance[0]
        )

        amcl_y_std = self.variance_to_std(
            covariance[7]
        )

        amcl_yaw_std = self.variance_to_std(
            covariance[35]
        )

        # ==================================================
        # VALIDATION RESULT
        # ==================================================
        #
        # For now:
        #
        # PASS only when both calibrated position and yaw
        # errors are inside the current thresholds.
        #
        # Later automatic recovery will additionally require:
        #
        # - particle concentration
        # - covariance limits
        # - scan-map agreement
        # - several consecutive stable checks
        # - optional recovery retry logic
        # ==================================================

        validation_ok = (
            calibrated_position_error
            <=
            self.position_threshold
            and
            calibrated_yaw_error
            <=
            self.yaw_threshold
        )

        # ==================================================
        # PUBLISH CALIBRATED POSITION ERROR
        # ==================================================

        self.position_error_pub.publish(
            self.create_float_msg(
                calibrated_position_error
            )
        )

        # ==================================================
        # PUBLISH CALIBRATED YAW ERROR
        # ==================================================

        self.yaw_error_pub.publish(
            self.create_float_msg(
                calibrated_yaw_error
            )
        )

        # ==================================================
        # PUBLISH RAW POSITION ERROR
        # ==================================================

        self.raw_position_error_pub.publish(
            self.create_float_msg(
                raw_position_error
            )
        )

        # ==================================================
        # PUBLISH RAW YAW ERROR
        # ==================================================

        self.raw_yaw_error_pub.publish(
            self.create_float_msg(
                raw_yaw_error
            )
        )

        # ==================================================
        # PUBLISH VALIDATION RESULT
        # ==================================================

        validation_msg = Bool()

        validation_msg.data = bool(
            validation_ok
        )

        self.validation_ok_pub.publish(
            validation_msg
        )

        # ==================================================
        # PUBLISH AMCL STANDARD DEVIATIONS
        # ==================================================

        self.amcl_x_std_pub.publish(
            self.create_float_msg(
                amcl_x_std
            )
        )

        self.amcl_y_std_pub.publish(
            self.create_float_msg(
                amcl_y_std
            )
        )

        self.amcl_yaw_std_pub.publish(
            self.create_float_msg(
                amcl_yaw_std
            )
        )

        # ==================================================
        # RATE-LIMITED LOGGING
        # ==================================================

        now_sec = (
            self.get_clock()
            .now()
            .nanoseconds
            /
            1_000_000_000.0
        )

        should_log = (
            self.last_log_time is None
            or
            (
                now_sec
                -
                self.last_log_time
            )
            >=
            1.0
        )

        if should_log:

            status = (
                'PASS'
                if validation_ok
                else
                'FAIL'
            )

            self.get_logger().info(
                'GT VALIDATION | '
                f'{status} | '
                f'cal_pos_error='
                f'{calibrated_position_error:.4f} m | '
                f'cal_yaw_error='
                f'{calibrated_yaw_error:.4f} rad '
                f'({math.degrees(calibrated_yaw_error):.2f} deg) | '
                f'raw_pos_error='
                f'{raw_position_error:.4f} m | '
                f'raw_yaw_error='
                f'{raw_yaw_error:.4f} rad '
                f'({math.degrees(raw_yaw_error):.2f} deg) | '
                f'amcl_std='
                f'[{amcl_x_std:.4f}, '
                f'{amcl_y_std:.4f}, '
                f'{amcl_yaw_std:.4f}]'
            )

            self.last_log_time = now_sec


def main(args=None):

    rclpy.init(args=args)

    node = RobotGroundTruthValidator()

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
