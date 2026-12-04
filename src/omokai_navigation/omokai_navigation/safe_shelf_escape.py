#!/usr/bin/env python3

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


# DEAD_FRONT_GEOMETRY_EARLY_STOP_V1_8_4_6A_CORRECTED
# OMOKAI_TEST_C3_ANISOTROPIC_GRIP_POST_ESCAPE_ALIGNMENT_V1
# OMOKAI_TEST_C4_DEEP_ONLY_SHORT_ESCAPE_NORMAL_NAV_V1
# OMOKAI_TEST_C6_ODOM_CONTROL_LASER_SUCCESS_GT_WATCHDOG_V1
class SafeShelfEscape(Node):
    """Odometry-controlled, LaserScan-verified dead-front reverse recovery.

    Odometry controls each bounded reverse pulse and the total commanded
    reverse-distance budget. LaserScan is the authority for deciding whether
    usable front clearance has actually been recovered. Gazebo ground truth is
    optional and is used only as a simulation safety watchdog for severe wheel
    slip, forward rollback, or uncommanded physical displacement. The node
    never commands forward motion or rotation.
    """

    LOCALIZATION_ALLOWED = {
        'IDLE',
        'LOCALIZATION_READY',
    }

    NAVIGATION_ALLOWED = {
        'IDLE',
        'ABORTED',
        'CANCELED',
        'REACHED',
        'ERROR',
        'ESCAPE_CHECK',
        'ESCAPING',
    }

    PHASE_IDLE = 'IDLE'
    PHASE_REVERSE = 'REVERSE'
    PHASE_SETTLING = 'SETTLING'

    def __init__(self) -> None:
        super().__init__('safe_shelf_escape')

        # Topics and ownership.
        self.declare_parameter('robot_id', 'robot_1')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter(
            'ground_truth_topic',
            '/omokai/robot_1/ground_truth_pose',
        )
        self.declare_parameter(
            'localization_state_topic',
            '/omokai/robot_1/localization/state',
        )
        self.declare_parameter(
            'navigation_status_topic',
            '/omokai/navigation/robot_1/status',
        )
        self.declare_parameter(
            'physical_stability_ready_topic',
            '/omokai/robot_1/physical_stability/ready',
        )
        self.declare_parameter(
            'dead_front_request_topic',
            '/omokai/navigation/dead_front_obstacle_request',
        )
        self.declare_parameter(
            'command_topic',
            '/omokai/robot_1/shelf_escape/cmd_vel',
        )
        self.declare_parameter(
            'active_topic',
            '/omokai/robot_1/shelf_escape/active',
        )
        self.declare_parameter(
            'status_topic',
            '/omokai/robot_1/shelf_escape/status',
        )
        self.declare_parameter(
            'start_service',
            '/omokai/robot_1/shelf_escape/start',
        )

        # Start validation.
        self.declare_parameter('automatic_mode_enabled', True)
        self.declare_parameter('front_sector_half_angle_deg', 70.0)
        self.declare_parameter('rear_sector_half_angle_deg', 60.0)
        self.declare_parameter(
            'maximum_front_clearance_for_escape_m',
            0.62,
        )
        self.declare_parameter('minimum_valid_front_beams', 8)
        self.declare_parameter('minimum_valid_rear_beams', 8)
        self.declare_parameter('required_start_clearance_m', 0.38)
        self.declare_parameter('stop_clearance_m', 0.25)

        # Narrow dead-front adapter.
        self.declare_parameter(
            'dead_front_confirmation_freshness_wall_sec',
            5.0,
        )
        self.declare_parameter('dead_front_sector_half_angle_deg', 12.0)
        self.declare_parameter('dead_front_maximum_clearance_m', 0.62)
        self.declare_parameter('dead_front_minimum_valid_beams', 3)

        # Physical reverse control. max_reverse_distance_m is per pulse.
        self.declare_parameter('reverse_speed_mps', -0.05)
        self.declare_parameter('reverse_acceleration_mps2', 0.08)
        self.declare_parameter('max_reverse_distance_m', 0.20)
        self.declare_parameter('max_total_reverse_distance_m', 0.45)
        self.declare_parameter('minimum_confirmed_reverse_m', 0.05)

        # Front-clear verification and settling.
        self.declare_parameter('front_release_clearance_m', 0.55)
        self.declare_parameter('release_sector_half_angle_deg', 25.0)
        self.declare_parameter('minimum_valid_release_beams', 5)
        self.declare_parameter('settle_duration_sec', 0.50)
        self.declare_parameter('settle_position_tolerance_m', 0.01)
        self.declare_parameter('rollback_tolerance_m', 0.02)
        self.declare_parameter('saturated_front_guard_margin_m', 0.05)

        # Ground-truth safety watchdog. Odometry remains the controller and
        # LaserScan remains the success authority. GT is optional and may only
        # stop an unsafe attempt; it never completes a pulse or declares success.
        # The movement window avoids false stalls at low Gazebo real-time factor.
        self.declare_parameter('ground_truth_watchdog_enabled', True)
        self.declare_parameter('slip_window_odom_distance_m', 0.05)
        self.declare_parameter('slip_window_min_gt_distance_m', 0.01)
        self.declare_parameter('watchdog_max_odom_gt_disagreement_m', 0.08)
        self.declare_parameter('watchdog_max_forward_rollback_m', 0.03)
        self.declare_parameter('watchdog_physical_limit_margin_m', 0.08)
        self.declare_parameter('max_slip_events', 1)

        # Freshness, timeout and diagnostics.
        self.declare_parameter('input_freshness_wall_sec', 0.75)
        self.declare_parameter('ground_truth_freshness_wall_sec', 0.75)
        self.declare_parameter('timeout_wall_sec', 85.0)
        self.declare_parameter('command_rate_hz', 20.0)
        self.declare_parameter('progress_log_interval_sec', 0.50)

        self.robot_id = str(
            self.get_parameter('robot_id').value
        ).strip() or 'robot_1'
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.ground_truth_topic = str(
            self.get_parameter('ground_truth_topic').value
        )
        localization_topic = str(
            self.get_parameter('localization_state_topic').value
        )
        navigation_topic = str(
            self.get_parameter('navigation_status_topic').value
        )
        physical_ready_topic = str(
            self.get_parameter(
                'physical_stability_ready_topic'
            ).value
        )
        dead_front_request_topic = str(
            self.get_parameter('dead_front_request_topic').value
        )
        command_topic = str(self.get_parameter('command_topic').value)
        active_topic = str(self.get_parameter('active_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)
        start_service = str(self.get_parameter('start_service').value)

        self.automatic_mode_enabled = bool(
            self.get_parameter('automatic_mode_enabled').value
        )
        self.front_half_angle = math.radians(
            self.clamp(
                float(
                    self.get_parameter(
                        'front_sector_half_angle_deg'
                    ).value
                ),
                10.0,
                90.0,
            )
        )
        self.rear_half_angle = math.radians(
            self.clamp(
                float(
                    self.get_parameter(
                        'rear_sector_half_angle_deg'
                    ).value
                ),
                10.0,
                90.0,
            )
        )
        self.maximum_front_clearance = max(
            0.15,
            float(
                self.get_parameter(
                    'maximum_front_clearance_for_escape_m'
                ).value
            ),
        )
        self.minimum_valid_front_beams = max(
            3,
            int(
                self.get_parameter(
                    'minimum_valid_front_beams'
                ).value
            ),
        )
        self.minimum_valid_rear_beams = max(
            3,
            int(
                self.get_parameter(
                    'minimum_valid_rear_beams'
                ).value
            ),
        )
        self.required_start_clearance = max(
            0.20,
            float(
                self.get_parameter(
                    'required_start_clearance_m'
                ).value
            ),
        )
        self.stop_clearance = max(
            0.15,
            float(self.get_parameter('stop_clearance_m').value),
        )

        self.dead_front_confirmation_freshness = max(
            0.5,
            float(
                self.get_parameter(
                    'dead_front_confirmation_freshness_wall_sec'
                ).value
            ),
        )
        self.dead_front_half_angle = math.radians(
            self.clamp(
                float(
                    self.get_parameter(
                        'dead_front_sector_half_angle_deg'
                    ).value
                ),
                3.0,
                30.0,
            )
        )
        self.dead_front_maximum_clearance = max(
            0.15,
            float(
                self.get_parameter(
                    'dead_front_maximum_clearance_m'
                ).value
            ),
        )
        self.dead_front_minimum_valid_beams = max(
            1,
            int(
                self.get_parameter(
                    'dead_front_minimum_valid_beams'
                ).value
            ),
        )

        self.reverse_speed = min(
            -0.01,
            float(self.get_parameter('reverse_speed_mps').value),
        )
        self.reverse_acceleration = max(
            0.01,
            float(
                self.get_parameter(
                    'reverse_acceleration_mps2'
                ).value
            ),
        )
        self.max_reverse_distance = max(
            0.02,
            float(
                self.get_parameter(
                    'max_reverse_distance_m'
                ).value
            ),
        )
        self.max_total_reverse_distance = max(
            self.max_reverse_distance,
            float(
                self.get_parameter(
                    'max_total_reverse_distance_m'
                ).value
            ),
        )
        self.minimum_confirmed_reverse = max(
            0.0,
            float(
                self.get_parameter(
                    'minimum_confirmed_reverse_m'
                ).value
            ),
        )

        # C4: start eligibility and release distance are separate safety
        # decisions. A robot may be accepted for escape only when it is very
        # close to the obstacle, but it does not need to reverse all the way to
        # that start-eligibility threshold. This prevents the old 0.62 m
        # coupling from forcing an unnecessarily long reverse.
        self.front_release_clearance = max(
            0.15,
            float(
                self.get_parameter(
                    'front_release_clearance_m'
                ).value
            ),
        )
        self.release_half_angle = math.radians(
            self.clamp(
                float(
                    self.get_parameter(
                        'release_sector_half_angle_deg'
                    ).value
                ),
                5.0,
                60.0,
            )
        )
        self.minimum_valid_release_beams = max(
            3,
            int(
                self.get_parameter(
                    'minimum_valid_release_beams'
                ).value
            ),
        )
        self.settle_duration = max(
            0.20,
            float(self.get_parameter('settle_duration_sec').value),
        )
        self.settle_position_tolerance = max(
            0.001,
            float(
                self.get_parameter(
                    'settle_position_tolerance_m'
                ).value
            ),
        )
        self.rollback_tolerance = max(
            0.001,
            float(
                self.get_parameter(
                    'rollback_tolerance_m'
                ).value
            ),
        )
        self.saturated_front_guard_margin = max(
            0.0,
            float(
                self.get_parameter(
                    'saturated_front_guard_margin_m'
                ).value
            ),
        )

        self.ground_truth_watchdog_enabled = bool(
            self.get_parameter('ground_truth_watchdog_enabled').value
        )
        self.slip_window_odom_distance = max(
            0.01,
            float(
                self.get_parameter(
                    'slip_window_odom_distance_m'
                ).value
            ),
        )
        self.slip_window_min_gt_distance = max(
            0.001,
            float(
                self.get_parameter(
                    'slip_window_min_gt_distance_m'
                ).value
            ),
        )
        self.watchdog_max_disagreement = max(
            0.01,
            float(
                self.get_parameter(
                    'watchdog_max_odom_gt_disagreement_m'
                ).value
            ),
        )
        self.watchdog_max_forward_rollback = max(
            0.005,
            float(
                self.get_parameter(
                    'watchdog_max_forward_rollback_m'
                ).value
            ),
        )
        self.watchdog_physical_limit_margin = max(
            0.01,
            float(
                self.get_parameter(
                    'watchdog_physical_limit_margin_m'
                ).value
            ),
        )
        self.max_slip_events = max(
            1,
            int(self.get_parameter('max_slip_events').value),
        )

        self.input_freshness = max(
            0.10,
            float(
                self.get_parameter(
                    'input_freshness_wall_sec'
                ).value
            ),
        )
        self.ground_truth_freshness = max(
            0.10,
            float(
                self.get_parameter(
                    'ground_truth_freshness_wall_sec'
                ).value
            ),
        )
        self.timeout_wall = max(
            2.0,
            float(self.get_parameter('timeout_wall_sec').value),
        )
        command_rate_hz = max(
            5.0,
            float(self.get_parameter('command_rate_hz').value),
        )
        self.progress_log_interval = max(
            0.10,
            float(
                self.get_parameter(
                    'progress_log_interval_sec'
                ).value
            ),
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        reliable_volatile_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.command_pub = self.create_publisher(
            Twist,
            command_topic,
            10,
        )
        self.active_pub = self.create_publisher(
            Bool,
            active_topic,
            retained_qos,
        )
        self.status_pub = self.create_publisher(
            String,
            status_topic,
            retained_qos,
        )

        self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            sensor_qos,
        )
        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            sensor_qos,
        )
        self.create_subscription(
            Pose,
            self.ground_truth_topic,
            self.ground_truth_callback,
            reliable_volatile_qos,
        )
        self.create_subscription(
            String,
            localization_topic,
            self.localization_callback,
            retained_qos,
        )
        self.create_subscription(
            String,
            navigation_topic,
            self.navigation_callback,
            retained_qos,
        )
        self.create_subscription(
            Bool,
            physical_ready_topic,
            self.physical_ready_callback,
            retained_qos,
        )
        self.create_subscription(
            String,
            dead_front_request_topic,
            self.dead_front_request_callback,
            10,
        )

        self.start_srv = self.create_service(
            Trigger,
            start_service,
            self.start_callback,
        )

        self.latest_scan: Optional[LaserScan] = None
        self.latest_scan_wall: Optional[float] = None
        self.latest_odom: Optional[Odometry] = None
        self.latest_odom_wall: Optional[float] = None
        self.latest_gt: Optional[Pose] = None
        self.latest_gt_wall: Optional[float] = None

        self.localization_state = 'UNKNOWN'
        self.navigation_status = 'UNKNOWN'
        self.physical_stability_ready = False
        self.latest_dead_front_confirmation_wall: Optional[float] = None
        self.validation_mode = 'legacy_shelf'

        self.active = False
        self.auto_start_pending = False
        self.phase = self.PHASE_IDLE
        self.source = 'none'
        self.start_wall = 0.0
        self.last_control_wall = time.monotonic()
        self.last_progress_log_wall = 0.0

        self.start_gt_x = 0.0
        self.start_gt_y = 0.0
        self.start_gt_yaw = 0.0
        self.pulse_start_reverse = 0.0
        self.start_odom_x = 0.0
        self.start_odom_y = 0.0
        self.start_odom_yaw = 0.0
        self.current_reverse_distance = 0.0
        self.maximum_total_allowed = 0.0

        self.gt_watchdog_active = False
        self.gt_watchdog_lost_logged = False
        self.slip_window_start_odom = 0.0
        self.slip_window_start_gt = 0.0
        self.slip_events = 0
        self.commanded_reverse_speed = 0.0

        self.settle_start_wall = 0.0
        self.settle_reference_odom_x = 0.0
        self.settle_reference_odom_y = 0.0
        self.settle_reference_reverse = 0.0
        self.settle_reference_gt_reverse: Optional[float] = None
        self.settle_max_variation = 0.0
        self.settle_reason = ''

        self.timer = self.create_timer(
            1.0 / command_rate_hz,
            self.control_tick,
        )

        self.publish_active(False)
        self.publish_status('IDLE')

        self.get_logger().info(
            'ODOM-CONTROLLED SAFE SHELF ESCAPE C6 READY | '
            f'robot={self.robot_id} | service={start_service} | '
            'distance_controller=odometry | success_authority=LaserScan | '
            f'ground_truth_watchdog={self.ground_truth_watchdog_enabled} | '
            f'pulse<={self.max_reverse_distance:.3f}m_odom | '
            f'total<={self.max_total_reverse_distance:.3f}m_odom | '
            f'front_release>={self.front_release_clearance:.3f}m | '
            'LiDAR_pose_and_localization_unchanged'
        )

    @staticmethod
    def clamp(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(maximum, value))

    @staticmethod
    def yaw_from_pose(pose: Pose) -> float:
        q = pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def yaw_from_odom(msg: Odometry) -> float:
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg
        self.latest_scan_wall = time.monotonic()

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg
        self.latest_odom_wall = time.monotonic()

    def ground_truth_callback(self, msg: Pose) -> None:
        self.latest_gt = msg
        self.latest_gt_wall = time.monotonic()

    def localization_callback(self, msg: String) -> None:
        self.localization_state = str(msg.data).strip().upper()

    def physical_ready_callback(self, msg: Bool) -> None:
        self.physical_stability_ready = bool(msg.data)
        if not self.physical_stability_ready:
            self.latest_dead_front_confirmation_wall = None

    def dead_front_request_callback(self, msg: String) -> None:
        requested = str(msg.data).split('|', 1)[0].strip()
        if requested == self.robot_id:
            self.latest_dead_front_confirmation_wall = time.monotonic()

    def dead_front_confirmation_is_fresh(self) -> bool:
        wall = self.latest_dead_front_confirmation_wall
        return bool(
            wall is not None
            and time.monotonic() - wall
            <= self.dead_front_confirmation_freshness
        )

    def navigation_callback(self, msg: String) -> None:
        previous = self.navigation_status
        self.navigation_status = (
            str(msg.data)
            .split('|', 1)[0]
            .strip()
            .upper()
        )

        if (
            self.automatic_mode_enabled
            and self.navigation_status == 'ESCAPE_CHECK'
            and previous != 'ESCAPE_CHECK'
            and not self.active
        ):
            self.auto_start_pending = True

    def publish_active(self, value: bool) -> None:
        msg = Bool()
        msg.data = bool(value)
        self.active_pub.publish(msg)

    def publish_status(self, value: str) -> None:
        msg = String()
        msg.data = str(value)
        self.status_pub.publish(msg)

    def publish_zero(self) -> None:
        self.command_pub.publish(Twist())

    def inputs_fresh(self) -> tuple[bool, str]:
        now = time.monotonic()

        if self.latest_scan is None or self.latest_scan_wall is None:
            return False, 'No LaserScan has been received.'
        if self.latest_odom is None or self.latest_odom_wall is None:
            return False, 'No odometry has been received.'
        scan_age = now - self.latest_scan_wall
        odom_age = now - self.latest_odom_wall

        if scan_age > self.input_freshness:
            return False, f'LaserScan is stale ({scan_age:.2f}s wall time).'
        if odom_age > self.input_freshness:
            return False, f'Odometry is stale ({odom_age:.2f}s wall time).'
        return True, 'fresh'

    @staticmethod
    def wrapped_angle_difference(
        angle: float,
        reference: float,
    ) -> float:
        return math.atan2(
            math.sin(angle - reference),
            math.cos(angle - reference),
        )

    def sector_clearance(
        self,
        reference_angle: float,
        half_angle: float,
        minimum_beams: int,
    ) -> tuple[Optional[float], int]:
        scan = self.latest_scan
        if scan is None:
            return None, 0

        values = []
        for index, raw_range in enumerate(scan.ranges):
            value = float(raw_range)
            if math.isnan(value):
                continue
            if math.isinf(value):
                if value > 0.0:
                    value = float(scan.range_max)
                else:
                    continue
            if value < float(scan.range_min):
                continue
            if value > float(scan.range_max):
                continue

            angle = (
                float(scan.angle_min)
                + index * float(scan.angle_increment)
            )
            difference = self.wrapped_angle_difference(
                angle,
                reference_angle,
            )
            if abs(difference) <= half_angle:
                values.append(value)

        if len(values) < minimum_beams:
            return None, len(values)
        return min(values), len(values)

    def front_clearance(self) -> tuple[Optional[float], int]:
        return self.sector_clearance(
            0.0,
            self.front_half_angle,
            self.minimum_valid_front_beams,
        )

    def release_front_clearance(self) -> tuple[Optional[float], int]:
        return self.sector_clearance(
            0.0,
            self.release_half_angle,
            self.minimum_valid_release_beams,
        )

    def rear_clearance(self) -> tuple[Optional[float], int]:
        return self.sector_clearance(
            math.pi,
            self.rear_half_angle,
            self.minimum_valid_rear_beams,
        )

    def validate_start(self) -> tuple[bool, str, float, float]:
        if not self.physical_stability_ready:
            return (
                False,
                'physical stability readiness is false',
                math.nan,
                math.nan,
            )
        if self.localization_state not in self.LOCALIZATION_ALLOWED:
            return (
                False,
                f'localization state is {self.localization_state}',
                math.nan,
                math.nan,
            )
        if self.navigation_status not in self.NAVIGATION_ALLOWED:
            return (
                False,
                f'navigation status is {self.navigation_status}',
                math.nan,
                math.nan,
            )

        fresh, reason = self.inputs_fresh()
        if not fresh:
            return False, reason, math.nan, math.nan

        if self.dead_front_confirmation_is_fresh():
            self.validation_mode = 'dead_front_adapter'
            front, front_beams = self.sector_clearance(
                0.0,
                self.dead_front_half_angle,
                self.dead_front_minimum_valid_beams,
            )
            front_threshold = self.dead_front_maximum_clearance
            minimum_front_beams = self.dead_front_minimum_valid_beams
        else:
            self.validation_mode = 'legacy_shelf'
            front, front_beams = self.front_clearance()
            front_threshold = self.maximum_front_clearance
            minimum_front_beams = self.minimum_valid_front_beams

        if front is None:
            return (
                False,
                'not enough valid front LaserScan beams '
                f'({front_beams}/{minimum_front_beams}, '
                f'mode={self.validation_mode})',
                math.nan,
                math.nan,
            )

        rear, rear_beams = self.rear_clearance()
        if rear is None:
            return (
                False,
                'not enough valid rear LaserScan beams '
                f'({rear_beams})',
                front,
                math.nan,
            )
        # ORIGINAL ESCAPE-CHECK FLOW RESTORED
        #
        # A finite reading at LaserScan.range_min is still a valid close-front
        # obstacle measurement. Do not reinterpret it as confirmed physical
        # contact and do not block the bounded wheel reverse solely because the
        # front beam is close to the sensor minimum. Fresh scan/odom, accepted
        # localization, physical readiness, and rear clearance remain mandatory.

        if front > front_threshold:
            return (
                False,
                'near-obstacle condition is not present: '
                f'front clearance={front:.3f} m, threshold='
                f'{front_threshold:.3f} m, mode={self.validation_mode}',
                front,
                rear,
            )
        if rear < self.required_start_clearance:
            return (
                False,
                f'rear clearance {rear:.3f} m is below required '
                f'{self.required_start_clearance:.3f} m',
                front,
                rear,
            )

        return True, 'accepted', front, rear

    def ground_truth_is_fresh(self) -> bool:
        return bool(
            self.latest_gt is not None
            and self.latest_gt_wall is not None
            and time.monotonic() - self.latest_gt_wall
            <= self.ground_truth_freshness
        )

    def signed_gt_reverse(self) -> Optional[float]:
        if not self.gt_watchdog_active or not self.ground_truth_is_fresh():
            if self.gt_watchdog_active and not self.gt_watchdog_lost_logged:
                self.gt_watchdog_lost_logged = True
                self.get_logger().warning(
                    'GT WATCHDOG UNAVAILABLE | continuing with odometry '
                    'control and LaserScan success verification only'
                )
            self.gt_watchdog_active = False
            return None

        pose = self.latest_gt
        assert pose is not None
        dx = float(pose.position.x) - self.start_gt_x
        dy = float(pose.position.y) - self.start_gt_y
        forward = (
            dx * math.cos(self.start_gt_yaw)
            + dy * math.sin(self.start_gt_yaw)
        )
        return -forward

    def signed_odom_reverse(self) -> float:
        odom = self.latest_odom
        assert odom is not None
        dx = float(odom.pose.pose.position.x) - self.start_odom_x
        dy = float(odom.pose.pose.position.y) - self.start_odom_y
        forward = (
            dx * math.cos(self.start_odom_yaw)
            + dy * math.sin(self.start_odom_yaw)
        )
        return -forward

    def begin_escape(
        self,
        front: float,
        rear: float,
        source: str,
    ) -> None:
        odom = self.latest_odom
        assert odom is not None

        rear_limited_total = max(
            0.0,
            rear - self.stop_clearance - 0.05,
        )
        self.maximum_total_allowed = min(
            self.max_total_reverse_distance,
            rear_limited_total,
        )
        self.current_reverse_distance = min(
            self.max_reverse_distance,
            self.maximum_total_allowed,
        )

        if self.current_reverse_distance < 0.02:
            self.finish(
                'BLOCKED | rear clearance does not permit a safe odometry-controlled '
                'reverse pulse',
                warning=True,
            )
            return

        mode = self.validation_mode
        self.latest_dead_front_confirmation_wall = None
        self.source = source
        self.start_wall = time.monotonic()
        self.last_control_wall = self.start_wall
        self.last_progress_log_wall = 0.0

        self.gt_watchdog_active = bool(
            self.ground_truth_watchdog_enabled
            and self.ground_truth_is_fresh()
        )
        self.gt_watchdog_lost_logged = False
        if self.gt_watchdog_active:
            gt = self.latest_gt
            assert gt is not None
            self.start_gt_x = float(gt.position.x)
            self.start_gt_y = float(gt.position.y)
            self.start_gt_yaw = self.yaw_from_pose(gt)
        else:
            self.start_gt_x = 0.0
            self.start_gt_y = 0.0
            self.start_gt_yaw = 0.0

        self.start_odom_x = float(odom.pose.pose.position.x)
        self.start_odom_y = float(odom.pose.pose.position.y)
        self.start_odom_yaw = self.yaw_from_odom(odom)

        self.pulse_start_reverse = 0.0
        self.slip_window_start_odom = 0.0
        self.slip_window_start_gt = 0.0
        self.slip_events = 0
        self.commanded_reverse_speed = 0.0
        self.phase = self.PHASE_REVERSE
        self.active = True
        self.auto_start_pending = False

        self.publish_zero()
        self.publish_active(True)
        self.publish_status(
            'ACTIVE | '
            f'source={source} | mode={mode} | phase=REVERSE | '
            f'front_clearance={front:.3f}m | '
            f'rear_clearance={rear:.3f}m | '
            f'odom_pulse_target={self.current_reverse_distance:.3f}m | '
            f'odom_total_limit={self.maximum_total_allowed:.3f}m | '
            f'front_release_target={self.front_release_clearance:.3f}m'
        )

        self.get_logger().warning(
            'ODOM-CONTROLLED PROXIMITY REVERSE STARTED | '
            f'robot={self.robot_id} | source={source} | mode={mode} | '
            f'front={front:.3f}m | rear={rear:.3f}m | '
            f'odom_pulse_target={self.current_reverse_distance:.3f}m | '
            f'odom_total_limit={self.maximum_total_allowed:.3f}m | '
            f'front_release>={self.front_release_clearance:.3f}m | '
            f'gt_watchdog_active={self.gt_watchdog_active}'
        )

    def start_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if self.active:
            response.success = False
            response.message = 'Obstacle escape is already active.'
            return response

        accepted, reason, front, rear = self.validate_start()
        if not accepted:
            response.success = False
            response.message = f'Obstacle escape rejected: {reason}.'
            prefix = (
                'BLOCKED'
                if reason.startswith('PHYSICAL_CONTACT_SUSPECTED')
                else 'REJECTED'
            )
            self.publish_status(f'{prefix} | manual | {reason}')
            return response

        self.begin_escape(front, rear, 'manual')
        response.success = self.active
        response.message = (
            'Odometry-controlled proximity reverse started. '
            f'Front={front:.3f} m, rear={rear:.3f} m.'
            if self.active
            else 'Odometry-controlled proximity reverse could not start.'
        )
        return response

    def finish(self, status: str, warning: bool = False) -> None:
        self.publish_zero()
        self.commanded_reverse_speed = 0.0
        self.phase = self.PHASE_IDLE
        self.active = False
        self.publish_active(False)
        self.publish_status(status)

        if warning:
            self.get_logger().warning(status)
        else:
            self.get_logger().info(status)

    def enter_settling(
        self,
        reason: str,
        total_odom_reverse: float,
        gt_reverse: Optional[float],
    ) -> None:
        odom = self.latest_odom
        assert odom is not None

        self.publish_zero()
        self.commanded_reverse_speed = 0.0
        self.phase = self.PHASE_SETTLING
        self.settle_start_wall = time.monotonic()
        self.settle_reference_odom_x = float(
            odom.pose.pose.position.x
        )
        self.settle_reference_odom_y = float(
            odom.pose.pose.position.y
        )
        self.settle_reference_reverse = total_odom_reverse
        self.settle_reference_gt_reverse = gt_reverse
        self.settle_max_variation = 0.0
        self.settle_reason = reason

        gt_text = (
            f'{gt_reverse:.3f}m'
            if gt_reverse is not None
            else 'unavailable'
        )
        self.publish_status(
            'ACTIVE | '
            f'source={self.source} | mode={self.validation_mode} | '
            'phase=SETTLING | '
            f'reason={reason} | odom_reverse={total_odom_reverse:.3f}m | '
            f'gt_watchdog_reverse={gt_text}'
        )
        self.get_logger().warning(
            'ESCAPE_SETTLING | '
            f'robot={self.robot_id} | reason={reason} | '
            f'odom_reverse={total_odom_reverse:.3f}m | '
            f'gt_watchdog_reverse={gt_text} | '
            f'duration={self.settle_duration:.2f}s'
        )

    def resume_reverse(
        self,
        reason: str,
        total_odom_reverse: float,
        gt_reverse: Optional[float],
    ) -> None:
        remaining = self.maximum_total_allowed - total_odom_reverse
        if remaining < 0.02:
            self.finish(
                'BLOCKED | odometry reverse limit reached before LaserScan '
                'confirmed safe front clearance | '
                f'odom_distance={total_odom_reverse:.3f}m',
                warning=True,
            )
            return

        self.current_reverse_distance = min(
            self.max_reverse_distance,
            remaining,
        )
        self.pulse_start_reverse = total_odom_reverse
        self.slip_window_start_odom = total_odom_reverse
        if gt_reverse is not None:
            self.slip_window_start_gt = gt_reverse
        self.commanded_reverse_speed = 0.0
        self.phase = self.PHASE_REVERSE
        self.last_control_wall = time.monotonic()

        gt_text = (
            f'{gt_reverse:.3f}m'
            if gt_reverse is not None
            else 'unavailable'
        )
        self.publish_status(
            'ACTIVE | '
            f'source={self.source} | mode={self.validation_mode} | '
            'phase=REVERSE | '
            f'reason={reason} | odom_reverse={total_odom_reverse:.3f}m | '
            f'next_odom_pulse={self.current_reverse_distance:.3f}m'
        )
        self.get_logger().warning(
            'GUARDED ODOMETRY REVERSE RESUMED | '
            f'robot={self.robot_id} | reason={reason} | '
            f'odom_reverse={total_odom_reverse:.3f}m | '
            f'gt_watchdog_reverse={gt_text} | '
            f'next_pulse={self.current_reverse_distance:.3f}m | '
            f'watchdog_events={self.slip_events}/{self.max_slip_events}'
        )

    def log_progress(
        self,
        front: float,
        rear: float,
        odom_reverse: float,
        gt_reverse: Optional[float],
    ) -> None:
        now = time.monotonic()
        if now - self.last_progress_log_wall < self.progress_log_interval:
            return
        self.last_progress_log_wall = now

        if gt_reverse is None:
            watchdog_text = 'gt_watchdog=unavailable'
        else:
            disagreement = odom_reverse - gt_reverse
            denominator = max(abs(odom_reverse), 0.001)
            disagreement_ratio = disagreement / denominator
            watchdog_text = (
                f'gt_watchdog_reverse={gt_reverse:.3f}m | '
                f'odom_gt_delta={disagreement:.3f}m | '
                f'odom_gt_ratio={disagreement_ratio:.1%}'
            )

        self.get_logger().info(
            'ESCAPE ODOMETRY PROGRESS | '
            f'robot={self.robot_id} | phase={self.phase} | '
            f'odom_reverse={odom_reverse:.3f}m | '
            f'{watchdog_text} | '
            f'front={front:.3f}m | rear={rear:.3f}m | '
            f'watchdog_events={self.slip_events}'
        )

    def gt_watchdog_reverse_check(
        self,
        odom_reverse: float,
        gt_reverse: Optional[float],
    ) -> bool:
        """Return False after stopping an unsafe reverse attempt.

        This watchdog may block an unsafe attempt, but it does not advance or
        complete odometry pulses and it never declares LaserScan success.
        """
        if gt_reverse is None:
            return True

        if gt_reverse < -self.watchdog_max_forward_rollback:
            self.finish(
                'BLOCKED | GT safety watchdog detected forward physical '
                'movement during reverse | '
                f'gt_distance={gt_reverse:.3f}m | '
                f'odom_distance={odom_reverse:.3f}m',
                warning=True,
            )
            return False

        physical_limit = (
            self.maximum_total_allowed
            + self.watchdog_physical_limit_margin
        )
        if gt_reverse > physical_limit:
            self.finish(
                'BLOCKED | GT safety watchdog detected physical reverse '
                'beyond the odometry safety budget | '
                f'gt_distance={gt_reverse:.3f}m | '
                f'odom_distance={odom_reverse:.3f}m | '
                f'physical_watchdog_limit={physical_limit:.3f}m',
                warning=True,
            )
            return False

        disagreement = abs(odom_reverse - gt_reverse)
        if (
            odom_reverse >= self.slip_window_odom_distance
            and disagreement > self.watchdog_max_disagreement
        ):
            self.finish(
                'BLOCKED | GT safety watchdog detected excessive odometry '
                'disagreement | '
                f'gt_distance={gt_reverse:.3f}m | '
                f'odom_distance={odom_reverse:.3f}m | '
                f'disagreement={disagreement:.3f}m',
                warning=True,
            )
            return False

        return True

    def control_tick(self) -> None:
        if not self.active and self.auto_start_pending:
            self.auto_start_pending = False
            accepted, reason, front, rear = self.validate_start()
            if not accepted:
                prefix = (
                    'BLOCKED'
                    if reason.startswith('PHYSICAL_CONTACT_SUSPECTED')
                    else 'REJECTED'
                )
                status = f'{prefix} | automatic | {reason}'
                self.publish_status(status)
                self.get_logger().warning(status)
                return
            self.begin_escape(front, rear, 'automatic')

        if not self.active:
            return

        if not self.physical_stability_ready:
            self.finish(
                'ABORTED | physical stability readiness changed to false',
                warning=True,
            )
            return
        if self.localization_state not in self.LOCALIZATION_ALLOWED:
            self.finish(
                'ABORTED | localization changed to '
                f'{self.localization_state}',
                warning=True,
            )
            return
        if self.navigation_status not in self.NAVIGATION_ALLOWED:
            self.finish(
                'ABORTED | navigation changed to '
                f'{self.navigation_status}',
                warning=True,
            )
            return

        fresh, reason = self.inputs_fresh()
        if not fresh:
            self.finish(f'ABORTED | {reason}', warning=True)
            return

        now = time.monotonic()
        if now - self.start_wall > self.timeout_wall:
            odom_reverse = self.signed_odom_reverse()
            gt_reverse = self.signed_gt_reverse()
            gt_text = (
                f'{gt_reverse:.3f}m'
                if gt_reverse is not None
                else 'unavailable'
            )
            self.finish(
                'BLOCKED | odometry-controlled reverse wall-clock timeout | '
                f'odom_distance={odom_reverse:.3f}m | '
                f'gt_watchdog_distance={gt_text}',
                warning=True,
            )
            return

        rear, rear_beams = self.rear_clearance()
        if rear is None:
            self.finish(
                'ABORTED | insufficient valid rear LaserScan '
                f'beams ({rear_beams})',
                warning=True,
            )
            return
        if rear <= self.stop_clearance:
            self.finish(
                'BLOCKED | rear clearance fell to '
                f'{rear:.3f} m',
                warning=True,
            )
            return

        front, front_beams = self.release_front_clearance()
        if front is None:
            self.finish(
                'ABORTED | insufficient valid front release LaserScan '
                f'beams ({front_beams})',
                warning=True,
            )
            return

        odom_reverse = self.signed_odom_reverse()
        gt_reverse = self.signed_gt_reverse()
        self.log_progress(front, rear, odom_reverse, gt_reverse)

        if not self.gt_watchdog_reverse_check(
            odom_reverse,
            gt_reverse,
        ):
            return

        if self.phase == self.PHASE_REVERSE:
            pulse_progress = odom_reverse - self.pulse_start_reverse

            if front >= self.front_release_clearance:
                self.enter_settling(
                    'LASER_FRONT_CLEAR',
                    odom_reverse,
                    gt_reverse,
                )
                return

            if odom_reverse >= self.maximum_total_allowed:
                self.enter_settling(
                    'TOTAL_ODOM_LIMIT',
                    odom_reverse,
                    gt_reverse,
                )
                return

            if pulse_progress >= self.current_reverse_distance:
                self.enter_settling(
                    'ODOM_PULSE_COMPLETE',
                    odom_reverse,
                    gt_reverse,
                )
                return

            if gt_reverse is not None:
                odom_window = (
                    odom_reverse - self.slip_window_start_odom
                )
                gt_window = (
                    gt_reverse - self.slip_window_start_gt
                )
                if odom_window >= self.slip_window_odom_distance:
                    if gt_window < self.slip_window_min_gt_distance:
                        self.slip_events += 1
                        self.get_logger().error(
                            'GT WATCHDOG: WHEEL SLIP DETECTED | '
                            f'robot={self.robot_id} | '
                            f'odom_window={odom_window:.3f}m | '
                            f'gt_window={gt_window:.3f}m | '
                            f'event={self.slip_events}/'
                            f'{self.max_slip_events}'
                        )
                        self.enter_settling(
                            'GT_WATCHDOG_WHEEL_SLIP',
                            odom_reverse,
                            gt_reverse,
                        )
                        return

                    self.slip_window_start_odom = odom_reverse
                    self.slip_window_start_gt = gt_reverse

            dt = max(0.0, min(0.20, now - self.last_control_wall))
            self.last_control_wall = now
            speed_scale = max(0.50, 1.0 - 0.20 * self.slip_events)
            desired_speed = self.reverse_speed * speed_scale
            self.commanded_reverse_speed = max(
                desired_speed,
                self.commanded_reverse_speed
                - self.reverse_acceleration * dt,
            )

            command = Twist()
            command.linear.x = self.commanded_reverse_speed
            self.command_pub.publish(command)
            return

        if self.phase == self.PHASE_SETTLING:
            self.publish_zero()
            odom = self.latest_odom
            assert odom is not None

            variation = math.hypot(
                float(odom.pose.pose.position.x)
                - self.settle_reference_odom_x,
                float(odom.pose.pose.position.y)
                - self.settle_reference_odom_y,
            )
            self.settle_max_variation = max(
                self.settle_max_variation,
                variation,
            )
            if (
                gt_reverse is not None
                and self.settle_reference_gt_reverse is not None
            ):
                physical_rollback = (
                    self.settle_reference_gt_reverse - gt_reverse
                )
                if (
                    physical_rollback
                    > self.watchdog_max_forward_rollback
                ):
                    self.finish(
                        'BLOCKED | GT safety watchdog detected forward '
                        'rollback while stopped | '
                        f'rollback={physical_rollback:.3f}m | '
                        f'front_clearance={front:.3f}m | '
                        f'odom_distance={odom_reverse:.3f}m',
                        warning=True,
                    )
                    return

            if now - self.settle_start_wall < self.settle_duration:
                return

            if self.settle_max_variation > self.settle_position_tolerance:
                self.get_logger().warning(
                    'ESCAPE SETTLE EXTENDED | '
                    f'robot={self.robot_id} | '
                    f'variation={self.settle_max_variation:.3f}m > '
                    f'{self.settle_position_tolerance:.3f}m'
                )
                self.settle_start_wall = now
                self.settle_reference_odom_x = float(
                    odom.pose.pose.position.x
                )
                self.settle_reference_odom_y = float(
                    odom.pose.pose.position.y
                )
                self.settle_reference_reverse = odom_reverse
                self.settle_reference_gt_reverse = gt_reverse
                self.settle_max_variation = 0.0
                return

            if front >= self.front_release_clearance:
                if gt_reverse is None:
                    gt_text = 'unavailable'
                    disagreement_text = 'unavailable'
                else:
                    gt_text = f'{gt_reverse:.3f}m'
                    disagreement_text = (
                        f'{odom_reverse - gt_reverse:.3f}m'
                    )
                self.finish(
                    'REVERSED | LASER_CLEARANCE_CONFIRMED | '
                    f'odom_distance={odom_reverse:.3f}m | '
                    f'gt_watchdog_distance={gt_text} | '
                    f'odom_gt_delta={disagreement_text} | '
                    f'front_clearance={front:.3f}m | '
                    f'final_rear_clearance={rear:.3f}m | '
                    f'watchdog_events={self.slip_events}'
                )
                return

            if self.slip_events >= self.max_slip_events:
                self.finish(
                    'BLOCKED | GT watchdog wheel slip prevented '
                    'LaserScan front-clearance confirmation | '
                    f'odom_distance={odom_reverse:.3f}m | '
                    f'front_clearance={front:.3f}m | '
                    f'slip_events={self.slip_events}',
                    warning=True,
                )
                return

            if odom_reverse >= self.maximum_total_allowed - 0.005:
                self.finish(
                    'BLOCKED | maximum safe odometry reverse reached before '
                    'LaserScan confirmed safe front clearance | '
                    f'odom_distance={odom_reverse:.3f}m | '
                    f'front_clearance={front:.3f}m | '
                    f'rear_clearance={rear:.3f}m',
                    warning=True,
                )
                return

            self.resume_reverse(
                'LASER_FRONT_NOT_CLEAR_AFTER_SETTLING',
                odom_reverse,
                gt_reverse,
            )
            return

        self.finish(
            f'ABORTED | unknown internal phase {self.phase}',
            warning=True,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafeShelfEscape()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_zero()
            node.publish_active(False)
        except Exception:
            pass

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
