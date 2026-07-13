#!/usr/bin/env python3

import math
from collections import deque
from typing import Deque, List, Optional, Tuple
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from nav2_msgs.action import Spin
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

class RobotLocalizationRecoverySupervisor(Node):
    """
    Manual localization-refinement supervisor.

    Pipeline:

        RViz /initialpose
            -> wait for AMCL to accept the pose
            -> send Nav2 /spin action
            -> if the spin goal is rejected, retry automatically
            -> always let the requested full spin finish
            -> monitor convergence while spinning for diagnostics only
            -> wait until /odom proves the robot is physically stationary
            -> wait a short post-stop settling period
            -> discard all scan scores collected during motion
            -> collect fresh stationary scans only
            -> apply stricter final scan-map thresholds
            -> require N consecutive stationary-good checks
            -> publish /omokai/localization_ready = true

    Important:
    - No direct /cmd_vel is published.
    - The Nav2 /spin behavior owns robot rotation.
    - Exact scan timestamp TF is used for scan-map scoring.
      There is deliberately no "latest TF" fallback during validation.
    """
    STATE_IDLE = 'IDLE'
    STATE_SETTLING = 'SETTLING_AFTER_INITIALPOSE'
    STATE_WAITING_FOR_SPIN_SERVER = 'WAITING_FOR_SPIN_SERVER'
    STATE_WAITING_TO_RETRY_SPIN = 'WAITING_TO_RETRY_SPIN'
    STATE_SENDING_SPIN_GOAL = 'SENDING_SPIN_GOAL'
    STATE_SPINNING = 'SPINNING_FOR_CONVERGENCE'
    STATE_STOPPING = 'STOPPING_AFTER_CONVERGENCE'
    STATE_WAITING_FOR_STOP = 'WAITING_FOR_ROBOT_STOP'
    STATE_POST_STOP_SETTLING = 'SETTLING_AFTER_ROBOT_STOP'
    STATE_VERIFYING = 'VERIFYING_STATIONARY_LOCALIZATION'
    STATE_READY = 'LOCALIZATION_READY'
    STATE_FAILED = 'LOCALIZATION_FAILED'

    def __init__(self):
        super().__init__('robot_localization_recovery_supervisor')
        self.declare_parameter('check_rate_hz', 5.0)
        self.declare_parameter('settle_delay_sec', 1.0)
        self.declare_parameter('stable_checks_required', 5)
        self.declare_parameter('input_timeout_sec', 3.0)
        self.declare_parameter('post_spin_verify_timeout_sec', 5.0)
        self.declare_parameter('spin_target_yaw', 2.0 * math.pi)
        self.declare_parameter('spin_time_allowance_sec', 60.0)
        self.declare_parameter('max_spin_goal_attempts', 5)
        self.declare_parameter('spin_retry_delay_sec', 1.0)
        self.declare_parameter('stop_angular_velocity_max', 0.03)
        self.declare_parameter('stop_linear_velocity_max', 0.03)
        self.declare_parameter('stop_checks_required', 3)
        self.declare_parameter('stop_timeout_sec', 5.0)
        self.declare_parameter('post_stop_settle_delay_sec', 1.5)
        self.declare_parameter('particle_position_spread_max', 0.35)
        self.declare_parameter('particle_yaw_spread_max', 0.35)
        self.declare_parameter('amcl_position_std_max', 0.15)
        self.declare_parameter('amcl_yaw_std_max', 0.12)
        self.declare_parameter('gt_position_error_max', 0.8)
        self.declare_parameter('gt_yaw_error_max', 0.2)
        self.declare_parameter('scan_match_ratio_min', 0.6)
        self.declare_parameter('scan_mean_obstacle_distance_max', 0.3)
        self.declare_parameter('final_scan_match_ratio_min', 0.90)
        self.declare_parameter('final_scan_mean_obstacle_distance_max', 0.07)
        self.declare_parameter('scan_match_distance', 0.2)
        self.declare_parameter('scan_search_max_distance', 0.6)
        self.declare_parameter('max_scan_beams', 72)
        self.declare_parameter('min_scan_beams', 20)
        self.declare_parameter('occupied_threshold', 65)
        self.declare_parameter('scan_tf_timeout_sec', 0.05)
        self.declare_parameter('scan_processing_delay_sec', 0.05)
        self.declare_parameter('require_particle_cloud', True)
        self.declare_parameter('require_ground_truth', True)
        self.declare_parameter('require_scan_alignment', True)
        self.declare_parameter('require_odom_for_stop', True)
        self.check_rate_hz = float(self.get_parameter('check_rate_hz').value)
        self.settle_delay_sec = float(self.get_parameter('settle_delay_sec').value)
        self.stable_checks_required = int(self.get_parameter('stable_checks_required').value)
        self.input_timeout_sec = float(self.get_parameter('input_timeout_sec').value)
        self.post_spin_verify_timeout_sec = float(self.get_parameter('post_spin_verify_timeout_sec').value)
        self.spin_target_yaw = float(self.get_parameter('spin_target_yaw').value)
        self.spin_time_allowance_sec = float(self.get_parameter('spin_time_allowance_sec').value)
        self.max_spin_goal_attempts = int(self.get_parameter('max_spin_goal_attempts').value)
        self.spin_retry_delay_sec = float(self.get_parameter('spin_retry_delay_sec').value)
        self.stop_angular_velocity_max = float(self.get_parameter('stop_angular_velocity_max').value)
        self.stop_linear_velocity_max = float(self.get_parameter('stop_linear_velocity_max').value)
        self.stop_checks_required = int(self.get_parameter('stop_checks_required').value)
        self.stop_timeout_sec = float(self.get_parameter('stop_timeout_sec').value)
        self.post_stop_settle_delay_sec = float(self.get_parameter('post_stop_settle_delay_sec').value)
        self.particle_position_spread_max = float(self.get_parameter('particle_position_spread_max').value)
        self.particle_yaw_spread_max = float(self.get_parameter('particle_yaw_spread_max').value)
        self.amcl_position_std_max = float(self.get_parameter('amcl_position_std_max').value)
        self.amcl_yaw_std_max = float(self.get_parameter('amcl_yaw_std_max').value)
        self.gt_position_error_max = float(self.get_parameter('gt_position_error_max').value)
        self.gt_yaw_error_max = float(self.get_parameter('gt_yaw_error_max').value)
        self.scan_match_ratio_min = float(self.get_parameter('scan_match_ratio_min').value)
        self.scan_mean_obstacle_distance_max = float(self.get_parameter('scan_mean_obstacle_distance_max').value)
        self.final_scan_match_ratio_min = float(self.get_parameter('final_scan_match_ratio_min').value)
        self.final_scan_mean_obstacle_distance_max = float(self.get_parameter('final_scan_mean_obstacle_distance_max').value)
        self.scan_match_distance = float(self.get_parameter('scan_match_distance').value)
        self.scan_search_max_distance = float(self.get_parameter('scan_search_max_distance').value)
        self.max_scan_beams = int(self.get_parameter('max_scan_beams').value)
        self.min_scan_beams = int(self.get_parameter('min_scan_beams').value)
        self.occupied_threshold = int(self.get_parameter('occupied_threshold').value)
        self.scan_tf_timeout_sec = float(self.get_parameter('scan_tf_timeout_sec').value)
        self.scan_processing_delay_sec = float(self.get_parameter('scan_processing_delay_sec').value)
        self.require_particle_cloud = bool(self.get_parameter('require_particle_cloud').value)
        self.require_ground_truth = bool(self.get_parameter('require_ground_truth').value)
        self.require_scan_alignment = bool(self.get_parameter('require_scan_alignment').value)
        self.require_odom_for_stop = bool(self.get_parameter('require_odom_for_stop').value)
        if self.check_rate_hz <= 0.0:
            self.check_rate_hz = 5.0
        if self.stable_checks_required < 1:
            self.stable_checks_required = 1
        if self.stop_checks_required < 1:
            self.stop_checks_required = 1
        if self.max_spin_goal_attempts < 1:
            self.max_spin_goal_attempts = 1
        if self.spin_retry_delay_sec < 0.0:
            self.spin_retry_delay_sec = 0.0
        if self.max_scan_beams < 1:
            self.max_scan_beams = 72
        if self.min_scan_beams < 1:
            self.min_scan_beams = 1
        if self.scan_processing_delay_sec < 0.0:
            self.scan_processing_delay_sec = 0.0
        self.state = self.STATE_IDLE
        self.localization_ready = False
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.recovery_start_time_sec: Optional[float] = None
        self.settle_start_time_sec: Optional[float] = None
        self.stop_wait_start_time_sec: Optional[float] = None
        self.post_stop_settle_start_time_sec: Optional[float] = None
        self.verify_start_time_sec: Optional[float] = None
        self.spin_retry_start_time_sec: Optional[float] = None
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.latest_amcl_pose: Optional[Pose] = None
        self.latest_amcl_covariance = None
        self.latest_amcl_receive_time_sec: Optional[float] = None
        self.latest_amcl_position_std: Optional[float] = None
        self.latest_amcl_yaw_std: Optional[float] = None
        self.latest_particle_position_spread: Optional[float] = None
        self.latest_particle_yaw_spread: Optional[float] = None
        self.latest_particle_effective_ratio: Optional[float] = None
        self.latest_particle_receive_time_sec: Optional[float] = None
        self.latest_ground_truth_pose: Optional[Pose] = None
        self.latest_ground_truth_receive_time_sec: Optional[float] = None
        self.latest_gt_position_error: Optional[float] = None
        self.latest_gt_yaw_error: Optional[float] = None
        self.latest_linear_speed: Optional[float] = None
        self.latest_angular_speed: Optional[float] = None
        self.latest_odom_receive_time_sec: Optional[float] = None
        self.map_received = False
        self.map_width = 0
        self.map_height = 0
        self.map_resolution = 0.0
        self.map_origin_x = 0.0
        self.map_origin_y = 0.0
        self.map_origin_yaw = 0.0
        self.map_origin_cos = 1.0
        self.map_origin_sin = 0.0
        self.map_occupied = None
        self.scan_search_offsets: List[Tuple[int, int, float]] = []
        self.latest_scan_match_ratio: Optional[float] = None
        self.latest_scan_mean_obstacle_distance: Optional[float] = None
        self.latest_scan_valid_beam_count = 0
        self.latest_scan_receive_time_sec: Optional[float] = None
        self.pending_scans: Deque[LaserScan] = deque(maxlen=20)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.spin_client = ActionClient(self, Spin, '/spin')
        self.spin_goal_handle = None
        self.spin_result_future = None
        self.stop_requested_for_success = False
        self.pending_restart_after_cancel = False
        self.last_status_log_time_sec: Optional[float] = None
        self.last_waiting_log_time_sec: Optional[float] = None
        self.last_stop_log_time_sec: Optional[float] = None
        self.last_scan_tf_warning_time_sec: Optional[float] = None
        self.map_logged_once = False
        volatile_input_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)
        amcl_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        map_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        retained_output_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.initialpose_sub = self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initialpose_callback, volatile_input_qos)
        self.amcl_pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_pose_callback, amcl_qos)
        self.particle_cloud_sub = self.create_subscription(ParticleCloud, '/particle_cloud', self.particle_cloud_callback, volatile_input_qos)
        self.ground_truth_sub = self.create_subscription(Pose, '/omokai/robot_ground_truth_pose', self.ground_truth_callback, volatile_input_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, volatile_input_qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, volatile_input_qos)
        self.state_pub = self.create_publisher(String, '/omokai/localization_state', retained_output_qos)
        self.ready_pub = self.create_publisher(Bool, '/omokai/localization_ready', retained_output_qos)
        self.particle_position_spread_pub = self.create_publisher(Float32, '/omokai/particle_position_spread', 10)
        self.particle_yaw_spread_pub = self.create_publisher(Float32, '/omokai/particle_yaw_spread', 10)
        self.particle_effective_ratio_pub = self.create_publisher(Float32, '/omokai/particle_effective_ratio', 10)
        self.amcl_position_std_pub = self.create_publisher(Float32, '/omokai/recovery_amcl_position_std', 10)
        self.amcl_yaw_std_pub = self.create_publisher(Float32, '/omokai/recovery_amcl_yaw_std', 10)
        self.gt_position_error_pub = self.create_publisher(Float32, '/omokai/recovery_gt_position_error', 10)
        self.gt_yaw_error_pub = self.create_publisher(Float32, '/omokai/recovery_gt_yaw_error', 10)
        self.scan_match_ratio_pub = self.create_publisher(Float32, '/omokai/scan_match_ratio', 10)
        self.scan_mean_distance_pub = self.create_publisher(Float32, '/omokai/scan_mean_obstacle_distance', 10)
        self.control_timer = self.create_timer(1.0 / self.check_rate_hz, self.control_loop)
        self.publish_state(self.STATE_IDLE)
        self.publish_ready(False)
        self.get_logger().info('Robot Localization Recovery Supervisor Started')
        self.get_logger().info('Mode: manual 2D Pose Estimate -> automatic spin -> wait for physical stop -> fresh stationary scan validation')
        self.get_logger().info('Listening for /initialpose')
        self.get_logger().info(f'Stable stationary checks required: {self.stable_checks_required}')
        self.get_logger().info(f'Physical stop limits: linear <= {self.stop_linear_velocity_max:.3f} m/s, angular <= {self.stop_angular_velocity_max:.3f} rad/s, checks={self.stop_checks_required}')
        self.get_logger().info(f'Particle limits: position_spread <= {self.particle_position_spread_max:.3f} m, yaw_spread <= {self.particle_yaw_spread_max:.3f} rad')
        self.get_logger().info(f'AMCL limits: position_std <= {self.amcl_position_std_max:.3f} m, yaw_std <= {self.amcl_yaw_std_max:.3f} rad')
        self.get_logger().info(f'Coarse raw GT veto limits: position_error <= {self.gt_position_error_max:.3f} m, yaw_error <= {self.gt_yaw_error_max:.3f} rad ({math.degrees(self.gt_yaw_error_max):.1f} deg)')
        self.get_logger().info(f'Spin retry policy: up to {self.max_spin_goal_attempts} attempts, retry delay={self.spin_retry_delay_sec:.2f} sim s')
        self.get_logger().info(f'Spin-phase scan-map limits: match_ratio >= {self.scan_match_ratio_min:.3f}, mean_distance <= {self.scan_mean_obstacle_distance_max:.3f} m')
        self.get_logger().info(f'Final stationary scan-map limits: match_ratio >= {self.final_scan_match_ratio_min:.3f}, mean_distance <= {self.final_scan_mean_obstacle_distance_max:.3f} m')
        self.get_logger().info('Full-spin policy: the first requested spin always runs to completion; convergence while spinning is diagnostic only')
        self.get_logger().info('Scan TF policy: exact scan timestamp only; no latest-TF fallback')
        self.get_logger().info('Stationary verification policy: reuse latest valid AMCL/particle metrics from this recovery attempt; still require fresh scan-map, GT, and odometry data')

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1000000000.0

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
        sin_yaw = 2.0 * (w * z + x * y)
        cos_yaw = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(sin_yaw, cos_yaw)

    @staticmethod
    def variance_to_std(variance: float) -> float:
        return math.sqrt(max(0.0, float(variance)))

    @staticmethod
    def stamp_to_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) / 1000000000.0

    @staticmethod
    def make_float_msg(value: float) -> Float32:
        msg = Float32()
        msg.data = float(value)
        return msg

    def publish_state(self, state: str):
        self.state = state
        msg = String()
        msg.data = state
        self.state_pub.publish(msg)

    def publish_ready(self, ready: bool):
        self.localization_ready = bool(ready)
        msg = Bool()
        msg.data = bool(ready)
        self.ready_pub.publish(msg)

    def initialpose_callback(self, msg: PoseWithCovarianceStamped):
        del msg
        now = self.now_sec()
        self.get_logger().info('New /initialpose detected from RViz.')
        self.get_logger().info('Starting automatic localization refinement.')
        self.publish_ready(False)
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.recovery_start_time_sec = now
        self.settle_start_time_sec = None
        self.stop_wait_start_time_sec = None
        self.post_stop_settle_start_time_sec = None
        self.verify_start_time_sec = None
        self.spin_retry_start_time_sec = None
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.reset_scan_validation_data()
        if self.spin_goal_handle is not None:
            self.get_logger().warn('A spin is already active. Cancelling it before processing the new initial pose.')
            self.pending_restart_after_cancel = True
            self.request_cancel_spin(success=False)
            return
        self.begin_settling()

    def begin_settling(self):
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.settle_start_time_sec = self.now_sec()
        self.stop_wait_start_time_sec = None
        self.post_stop_settle_start_time_sec = None
        self.verify_start_time_sec = None
        self.spin_retry_start_time_sec = None
        self.publish_state(self.STATE_SETTLING)
        self.get_logger().info(f'Waiting {self.settle_delay_sec:.2f} simulation seconds for AMCL to accept the new initial pose.')

    def begin_waiting_for_robot_stop(self):
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.stop_wait_start_time_sec = self.now_sec()
        self.post_stop_settle_start_time_sec = None
        self.verify_start_time_sec = None
        self.publish_state(self.STATE_WAITING_FOR_STOP)
        self.get_logger().info('Spin has stopped/cancelled. Waiting for /odom to confirm that the robot is physically stationary.')

    def begin_post_stop_settling(self):
        self.stable_check_count = 0
        self.stop_check_count = self.stop_checks_required
        self.post_stop_settle_start_time_sec = self.now_sec()
        self.verify_start_time_sec = None
        self.reset_scan_validation_data()
        self.publish_state(self.STATE_POST_STOP_SETTLING)
        self.get_logger().info('Robot is physically stationary. Discarded all moving-scan history.')
        self.get_logger().info(f'Waiting {self.post_stop_settle_delay_sec:.2f} simulation seconds before collecting fresh stationary scans.')

    def begin_stationary_verification(self):
        self.stable_check_count = 0
        self.verify_start_time_sec = self.now_sec()
        self.reset_scan_validation_data()
        self.publish_state(self.STATE_VERIFYING)
        self.get_logger().info('Starting stationary localization verification. Only fresh post-stop scans can now contribute to acceptance.')

    def reset_scan_validation_data(self):
        self.latest_scan_match_ratio = None
        self.latest_scan_mean_obstacle_distance = None
        self.latest_scan_valid_beam_count = 0
        self.latest_scan_receive_time_sec = None
        self.pending_scans.clear()

    def amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        self.latest_amcl_pose = msg.pose.pose
        self.latest_amcl_covariance = list(msg.pose.covariance)
        self.latest_amcl_receive_time_sec = self.now_sec()
        covariance = self.latest_amcl_covariance
        x_std = self.variance_to_std(covariance[0])
        y_std = self.variance_to_std(covariance[7])
        self.latest_amcl_position_std = max(x_std, y_std)
        self.latest_amcl_yaw_std = self.variance_to_std(covariance[35])

    def particle_cloud_callback(self, msg: ParticleCloud):
        particles = list(msg.particles)
        if not particles:
            return
        raw_weights = [max(0.0, float(p.weight)) for p in particles]
        total_weight = sum(raw_weights)
        if total_weight <= 1e-12:
            normalized_weights = [1.0 / len(particles) for _ in particles]
        else:
            normalized_weights = [w / total_weight for w in raw_weights]
        center_x = sum((weight * float(particle.pose.position.x) for weight, particle in zip(normalized_weights, particles)))
        center_y = sum((weight * float(particle.pose.position.y) for weight, particle in zip(normalized_weights, particles)))
        position_variance = sum((weight * ((float(particle.pose.position.x) - center_x) ** 2 + (float(particle.pose.position.y) - center_y) ** 2) for weight, particle in zip(normalized_weights, particles)))
        position_spread = math.sqrt(max(0.0, position_variance))
        weighted_cos = 0.0
        weighted_sin = 0.0
        for weight, particle in zip(normalized_weights, particles):
            orientation = particle.pose.orientation
            yaw = self.quaternion_to_yaw(float(orientation.x), float(orientation.y), float(orientation.z), float(orientation.w))
            weighted_cos += weight * math.cos(yaw)
            weighted_sin += weight * math.sin(yaw)
        resultant_length = math.hypot(weighted_cos, weighted_sin)
        resultant_length = min(1.0, max(1e-12, resultant_length))
        yaw_spread = math.sqrt(max(0.0, -2.0 * math.log(resultant_length)))
        weight_square_sum = sum((w * w for w in normalized_weights))
        if weight_square_sum <= 1e-12:
            effective_ratio = 0.0
        else:
            effective_count = 1.0 / weight_square_sum
            effective_ratio = effective_count / len(particles)
        self.latest_particle_position_spread = position_spread
        self.latest_particle_yaw_spread = yaw_spread
        self.latest_particle_effective_ratio = effective_ratio
        self.latest_particle_receive_time_sec = self.now_sec()

    def ground_truth_callback(self, msg: Pose):
        self.latest_ground_truth_pose = msg
        self.latest_ground_truth_receive_time_sec = self.now_sec()

    def odom_callback(self, msg: Odometry):
        linear = msg.twist.twist.linear
        angular = msg.twist.twist.angular
        self.latest_linear_speed = math.sqrt(float(linear.x) ** 2 + float(linear.y) ** 2 + float(linear.z) ** 2)
        self.latest_angular_speed = abs(float(angular.z))
        self.latest_odom_receive_time_sec = self.now_sec()

    def map_callback(self, msg: OccupancyGrid):
        self.map_width = int(msg.info.width)
        self.map_height = int(msg.info.height)
        self.map_resolution = float(msg.info.resolution)
        self.map_origin_x = float(msg.info.origin.position.x)
        self.map_origin_y = float(msg.info.origin.position.y)
        orientation = msg.info.origin.orientation
        self.map_origin_yaw = self.quaternion_to_yaw(float(orientation.x), float(orientation.y), float(orientation.z), float(orientation.w))
        self.map_origin_cos = math.cos(self.map_origin_yaw)
        self.map_origin_sin = math.sin(self.map_origin_yaw)
        self.map_occupied = bytearray((1 if int(value) >= self.occupied_threshold else 0 for value in msg.data))
        self.build_scan_search_offsets()
        self.map_received = True
        if not self.map_logged_once:
            self.get_logger().info(f'Received /map successfully: {self.map_width}x{self.map_height}, resolution={self.map_resolution:.3f} m, origin=[{self.map_origin_x:.3f}, {self.map_origin_y:.3f}, {self.map_origin_yaw:.3f}]')
            self.map_logged_once = True

    def build_scan_search_offsets(self):
        self.scan_search_offsets = []
        if self.map_resolution <= 0.0:
            return
        radius_cells = int(math.ceil(self.scan_search_max_distance / self.map_resolution))
        for dy in range(-radius_cells, radius_cells + 1):
            for dx in range(-radius_cells, radius_cells + 1):
                distance = math.hypot(dx, dy) * self.map_resolution
                if distance <= self.scan_search_max_distance:
                    self.scan_search_offsets.append((dx, dy, distance))
        self.scan_search_offsets.sort(key=lambda item: item[2])

    def map_position_to_grid(self, x_map: float, y_map: float) -> Optional[Tuple[int, int]]:
        dx = x_map - self.map_origin_x
        dy = y_map - self.map_origin_y
        local_x = self.map_origin_cos * dx + self.map_origin_sin * dy
        local_y = -self.map_origin_sin * dx + self.map_origin_cos * dy
        if self.map_resolution <= 0.0:
            return None
        grid_x = int(math.floor(local_x / self.map_resolution))
        grid_y = int(math.floor(local_y / self.map_resolution))
        if grid_x < 0 or grid_y < 0 or grid_x >= self.map_width or (grid_y >= self.map_height):
            return None
        return (grid_x, grid_y)

    def nearest_occupied_distance(self, x_map: float, y_map: float) -> Optional[float]:
        if not self.map_received or self.map_occupied is None:
            return None
        grid = self.map_position_to_grid(x_map, y_map)
        if grid is None:
            return None
        center_x, center_y = grid
        for offset_x, offset_y, distance in self.scan_search_offsets:
            test_x = center_x + offset_x
            test_y = center_y + offset_y
            if test_x < 0 or test_y < 0 or test_x >= self.map_width or (test_y >= self.map_height):
                continue
            index = test_y * self.map_width + test_x
            if self.map_occupied[index]:
                return distance
        return None

    def scan_callback(self, msg: LaserScan):
        if self.state not in (self.STATE_SPINNING, self.STATE_VERIFYING):
            return
        if not self.map_received:
            return
        self.pending_scans.append(msg)

    def process_pending_scan(self):
        if self.state not in (self.STATE_SPINNING, self.STATE_VERIFYING):
            return
        if not self.pending_scans or not self.map_received:
            return
        now = self.now_sec()
        selected_scan = None
        while self.pending_scans:
            candidate = self.pending_scans[0]
            candidate_time = self.stamp_to_sec(candidate.header.stamp)
            candidate_age = now - candidate_time
            if candidate_age < self.scan_processing_delay_sec:
                break
            selected_scan = self.pending_scans.popleft()
        if selected_scan is None:
            return
        self.score_scan_against_map(selected_scan)

    def score_scan_against_map(self, msg: LaserScan):
        scan_frame = msg.header.frame_id.strip()
        if not scan_frame:
            return
        try:
            scan_time = Time.from_msg(msg.header.stamp)
            transform = self.tf_buffer.lookup_transform('map', scan_frame, scan_time, timeout=Duration(seconds=self.scan_tf_timeout_sec))
        except Exception as exc:
            self.log_scan_tf_warning(str(exc))
            return
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        transform_x = float(translation.x)
        transform_y = float(translation.y)
        transform_yaw = self.quaternion_to_yaw(float(rotation.x), float(rotation.y), float(rotation.z), float(rotation.w))
        transform_cos = math.cos(transform_yaw)
        transform_sin = math.sin(transform_yaw)
        valid_indices = []
        for index, scan_range in enumerate(msg.ranges):
            scan_range = float(scan_range)
            if not math.isfinite(scan_range):
                continue
            if scan_range < float(msg.range_min):
                continue
            if scan_range > float(msg.range_max):
                continue
            valid_indices.append(index)
        if len(valid_indices) < self.min_scan_beams:
            return
        if len(valid_indices) > self.max_scan_beams:
            selected_indices = []
            step = len(valid_indices) / float(self.max_scan_beams)
            for sample_index in range(self.max_scan_beams):
                source_index = int(sample_index * step)
                source_index = min(source_index, len(valid_indices) - 1)
                selected_indices.append(valid_indices[source_index])
        else:
            selected_indices = valid_indices
        matched_count = 0
        obstacle_distances = []
        for beam_index in selected_indices:
            scan_range = float(msg.ranges[beam_index])
            beam_angle = float(msg.angle_min) + float(beam_index) * float(msg.angle_increment)
            scan_x = scan_range * math.cos(beam_angle)
            scan_y = scan_range * math.sin(beam_angle)
            endpoint_map_x = transform_x + transform_cos * scan_x - transform_sin * scan_y
            endpoint_map_y = transform_y + transform_sin * scan_x + transform_cos * scan_y
            nearest_distance = self.nearest_occupied_distance(endpoint_map_x, endpoint_map_y)
            if nearest_distance is None:
                effective_distance = self.scan_search_max_distance
            else:
                effective_distance = nearest_distance
            obstacle_distances.append(effective_distance)
            if effective_distance <= self.scan_match_distance:
                matched_count += 1
        beam_count = len(obstacle_distances)
        if beam_count < self.min_scan_beams:
            return
        match_ratio = matched_count / float(beam_count)
        mean_distance = sum(obstacle_distances) / float(beam_count)
        self.latest_scan_match_ratio = match_ratio
        self.latest_scan_mean_obstacle_distance = mean_distance
        self.latest_scan_valid_beam_count = beam_count
        self.latest_scan_receive_time_sec = self.now_sec()
        self.scan_match_ratio_pub.publish(self.make_float_msg(match_ratio))
        self.scan_mean_distance_pub.publish(self.make_float_msg(mean_distance))

    def log_scan_tf_warning(self, error_text: str):
        now = self.now_sec()
        if self.last_scan_tf_warning_time_sec is not None and now - self.last_scan_tf_warning_time_sec < 2.0:
            return
        self.get_logger().warn(f'Could not score delayed /scan against /map with exact timestamp TF: {error_text}')
        self.last_scan_tf_warning_time_sec = now

    def update_derived_metrics(self):
        if self.latest_amcl_position_std is not None:
            self.amcl_position_std_pub.publish(self.make_float_msg(self.latest_amcl_position_std))
        if self.latest_amcl_yaw_std is not None:
            self.amcl_yaw_std_pub.publish(self.make_float_msg(self.latest_amcl_yaw_std))
        if self.latest_particle_position_spread is not None:
            self.particle_position_spread_pub.publish(self.make_float_msg(self.latest_particle_position_spread))
        if self.latest_particle_yaw_spread is not None:
            self.particle_yaw_spread_pub.publish(self.make_float_msg(self.latest_particle_yaw_spread))
        if self.latest_particle_effective_ratio is not None:
            self.particle_effective_ratio_pub.publish(self.make_float_msg(self.latest_particle_effective_ratio))
        if self.latest_amcl_pose is None or self.latest_ground_truth_pose is None:
            return
        amcl_pose = self.latest_amcl_pose
        gt_pose = self.latest_ground_truth_pose
        dx = float(amcl_pose.position.x) - float(gt_pose.position.x)
        dy = float(amcl_pose.position.y) - float(gt_pose.position.y)
        gt_position_error = math.hypot(dx, dy)
        amcl_yaw = self.quaternion_to_yaw(float(amcl_pose.orientation.x), float(amcl_pose.orientation.y), float(amcl_pose.orientation.z), float(amcl_pose.orientation.w))
        gt_yaw = self.quaternion_to_yaw(float(gt_pose.orientation.x), float(gt_pose.orientation.y), float(gt_pose.orientation.z), float(gt_pose.orientation.w))
        gt_yaw_error = abs(self.normalize_angle(amcl_yaw - gt_yaw))
        self.latest_gt_position_error = gt_position_error
        self.latest_gt_yaw_error = gt_yaw_error
        self.gt_position_error_pub.publish(self.make_float_msg(gt_position_error))
        self.gt_yaw_error_pub.publish(self.make_float_msg(gt_yaw_error))

    def is_recent(self, receive_time_sec: Optional[float]) -> bool:
        if receive_time_sec is None:
            return False
        return self.now_sec() - receive_time_sec <= self.input_timeout_sec

    def is_after_recovery_start(self, receive_time_sec: Optional[float]) -> bool:
        if receive_time_sec is None or self.recovery_start_time_sec is None:
            return False
        return receive_time_sec >= self.recovery_start_time_sec

    def evaluate_localization(self) -> Tuple[bool, List[str]]:
        failures: List[str] = []

        # ==================================================
        # PHASE-SPECIFIC FRESHNESS POLICY
        # ==================================================
        #
        # While the robot is spinning, AMCL and the particle
        # cloud must be fresh because motion should be causing
        # new filter updates.
        #
        # Once the robot has physically stopped, AMCL may stop
        # publishing new pose / particle messages because its
        # update thresholds are motion-triggered. During
        # stationary verification we therefore keep using the
        # latest valid AMCL pose, covariance, and particle
        # metrics from the current recovery attempt, while still
        # requiring fresh scan-map, GT, and odometry data.
        # ==================================================

        require_fresh_amcl_and_particles = (
            self.state != self.STATE_VERIFYING
        )

        if self.latest_amcl_pose is None:
            failures.append('waiting for /amcl_pose')

        if self.latest_amcl_covariance is None:
            failures.append('waiting for AMCL covariance')

        if not self.is_after_recovery_start(
            self.latest_amcl_receive_time_sec
        ):
            failures.append(
                'waiting for new AMCL data after /initialpose'
            )

        elif (
            require_fresh_amcl_and_particles
            and
            not self.is_recent(
                self.latest_amcl_receive_time_sec
            )
        ):
            failures.append('AMCL data is stale')

        if self.require_particle_cloud:

            if (
                self.latest_particle_position_spread is None
                or
                self.latest_particle_yaw_spread is None
            ):
                failures.append('waiting for /particle_cloud')

            if not self.is_after_recovery_start(
                self.latest_particle_receive_time_sec
            ):
                failures.append(
                    'waiting for new particle cloud after /initialpose'
                )

            elif (
                require_fresh_amcl_and_particles
                and
                not self.is_recent(
                    self.latest_particle_receive_time_sec
                )
            ):
                failures.append('particle cloud is stale')
        if self.require_ground_truth:
            if self.latest_ground_truth_pose is None:
                failures.append('waiting for Gazebo ground truth')
            if not self.is_after_recovery_start(self.latest_ground_truth_receive_time_sec):
                failures.append('waiting for new ground truth after /initialpose')
            elif not self.is_recent(self.latest_ground_truth_receive_time_sec):
                failures.append('ground-truth data is stale')
            if self.latest_gt_position_error is None:
                failures.append('waiting for GT position difference')
            if self.latest_gt_yaw_error is None:
                failures.append('waiting for GT yaw difference')
        if self.require_scan_alignment:
            if not self.map_received:
                failures.append('waiting for /map')
            if self.latest_scan_match_ratio is None:
                failures.append('waiting for scan-map match ratio')
            if self.latest_scan_mean_obstacle_distance is None:
                failures.append('waiting for scan-map mean distance')
            if not self.is_after_recovery_start(self.latest_scan_receive_time_sec):
                failures.append('waiting for new scan-map score after /initialpose')
            elif not self.is_recent(self.latest_scan_receive_time_sec):
                failures.append('scan-map score is stale')
            if self.state == self.STATE_VERIFYING and self.verify_start_time_sec is not None and (self.latest_scan_receive_time_sec is None or self.latest_scan_receive_time_sec < self.verify_start_time_sec):
                failures.append('waiting for fresh stationary scan-map score')
        if self.require_particle_cloud and self.latest_particle_position_spread is not None and (self.latest_particle_position_spread > self.particle_position_spread_max):
            failures.append(f'particle position spread too large: {self.latest_particle_position_spread:.4f} > {self.particle_position_spread_max:.4f} m')
        if self.require_particle_cloud and self.latest_particle_yaw_spread is not None and (self.latest_particle_yaw_spread > self.particle_yaw_spread_max):
            failures.append(f'particle yaw spread too large: {self.latest_particle_yaw_spread:.4f} > {self.particle_yaw_spread_max:.4f} rad')
        if self.latest_amcl_position_std is None:
            failures.append('AMCL position std unavailable')
        elif self.latest_amcl_position_std > self.amcl_position_std_max:
            failures.append(f'AMCL position std too large: {self.latest_amcl_position_std:.4f} > {self.amcl_position_std_max:.4f} m')
        if self.latest_amcl_yaw_std is None:
            failures.append('AMCL yaw std unavailable')
        elif self.latest_amcl_yaw_std > self.amcl_yaw_std_max:
            failures.append(f'AMCL yaw std too large: {self.latest_amcl_yaw_std:.4f} > {self.amcl_yaw_std_max:.4f} rad')
        if self.require_ground_truth and self.latest_gt_position_error is not None and (self.latest_gt_position_error > self.gt_position_error_max):
            failures.append(f'GT position disagreement too large: {self.latest_gt_position_error:.4f} > {self.gt_position_error_max:.4f} m')
        if self.require_ground_truth and self.latest_gt_yaw_error is not None and (self.latest_gt_yaw_error > self.gt_yaw_error_max):
            failures.append(f'GT yaw disagreement too large: {self.latest_gt_yaw_error:.4f} > {self.gt_yaw_error_max:.4f} rad')
        if self.state == self.STATE_VERIFYING:
            scan_match_ratio_limit = self.final_scan_match_ratio_min
            scan_mean_distance_limit = self.final_scan_mean_obstacle_distance_max
        else:
            scan_match_ratio_limit = self.scan_match_ratio_min
            scan_mean_distance_limit = self.scan_mean_obstacle_distance_max

        if (
            self.require_scan_alignment
            and self.latest_scan_match_ratio is not None
            and self.latest_scan_match_ratio < scan_match_ratio_limit
        ):
            phase_name = 'final stationary' if self.state == self.STATE_VERIFYING else 'spin-phase'
            failures.append(
                f'{phase_name} scan-map match ratio too low: '
                f'{self.latest_scan_match_ratio:.4f} < {scan_match_ratio_limit:.4f}'
            )

        if (
            self.require_scan_alignment
            and self.latest_scan_mean_obstacle_distance is not None
            and self.latest_scan_mean_obstacle_distance > scan_mean_distance_limit
        ):
            phase_name = 'final stationary' if self.state == self.STATE_VERIFYING else 'spin-phase'
            failures.append(
                f'{phase_name} scan-map mean obstacle distance too large: '
                f'{self.latest_scan_mean_obstacle_distance:.4f} > {scan_mean_distance_limit:.4f} m'
            )
        return (len(failures) == 0, failures)

    def start_spin(self):
        if not self.spin_client.server_is_ready():
            self.publish_state(self.STATE_WAITING_FOR_SPIN_SERVER)
            self.log_waiting_for_spin_server()
            return

        self.spin_goal_attempt_count += 1
        self.spin_retry_start_time_sec = None

        goal_msg = Spin.Goal()
        goal_msg.target_yaw = float(self.spin_target_yaw)
        goal_msg.time_allowance = Duration(
            seconds=self.spin_time_allowance_sec
        ).to_msg()

        self.publish_state(self.STATE_SENDING_SPIN_GOAL)
        self.get_logger().info(
            'Sending automatic Nav2 /spin goal '
            f'(attempt {self.spin_goal_attempt_count}/{self.max_spin_goal_attempts}): '
            f'{self.spin_target_yaw:.3f} rad '
            f'({math.degrees(self.spin_target_yaw):.1f} deg)'
        )

        send_future = self.spin_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self.spin_goal_response_callback)

    def schedule_spin_retry(self, reason: str):
        if self.spin_goal_attempt_count >= self.max_spin_goal_attempts:
            self.fail_recovery(
                f'{reason}. Exhausted all '
                f'{self.max_spin_goal_attempts} /spin goal attempts.'
            )
            return

        self.spin_retry_start_time_sec = self.now_sec()
        self.publish_state(self.STATE_WAITING_TO_RETRY_SPIN)

        next_attempt = self.spin_goal_attempt_count + 1
        self.get_logger().warn(
            f'{reason}. '
            f'Will retry /spin in {self.spin_retry_delay_sec:.2f} simulation seconds '
            f'(next attempt {next_attempt}/{self.max_spin_goal_attempts}).'
        )

    def spin_goal_response_callback(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.schedule_spin_retry(
                f'Failed to send /spin goal on attempt '
                f'{self.spin_goal_attempt_count}: {exc}'
            )
            return

        if not goal_handle.accepted:
            self.schedule_spin_retry(
                f'/spin goal was rejected on attempt '
                f'{self.spin_goal_attempt_count}'
            )
            return

        self.spin_goal_handle = goal_handle
        self.spin_result_future = goal_handle.get_result_async()
        self.spin_result_future.add_done_callback(self.spin_result_callback)

        self.stop_requested_for_success = False
        self.stable_check_count = 0
        self.spin_convergence_logged = False
        self.publish_state(self.STATE_SPINNING)
        self.reset_scan_validation_data()

        self.get_logger().info(
            'Spin goal accepted. The full requested spin will run to completion. '
            'Localization convergence is monitored for diagnostics only.'
        )

    def request_cancel_spin(self, success: bool):
        if self.spin_goal_handle is None:
            if success:
                self.begin_waiting_for_robot_stop()
            return
        self.stop_requested_for_success = bool(success)
        self.publish_state(self.STATE_STOPPING)
        self.get_logger().info('Cancelling /spin action.')
        cancel_future = self.spin_goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(self.spin_cancel_response_callback)

    def spin_cancel_response_callback(self, future):
        try:
            response = future.result()
            goals_canceling = len(response.goals_canceling)
            self.get_logger().info(f'Spin cancellation response received. Goals cancelling: {goals_canceling}')
        except Exception as exc:
            self.get_logger().error(f'Spin cancellation request failed: {exc}')

    def spin_result_callback(self, future):
        try:
            wrapped_result = future.result()
            status = wrapped_result.status
        except Exception as exc:
            self.spin_goal_handle = None
            self.fail_recovery(f'Failed to receive /spin result: {exc}')
            return
        self.spin_goal_handle = None
        if self.pending_restart_after_cancel:
            self.pending_restart_after_cancel = False
            self.stop_requested_for_success = False
            self.get_logger().info('Previous spin stopped. Processing the newer /initialpose now.')
            self.begin_settling()
            return
        if self.stop_requested_for_success:
            self.stop_requested_for_success = False
            self.begin_waiting_for_robot_stop()
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Full requested spin completed successfully. Physical-stop verification will begin.')
            self.begin_waiting_for_robot_stop()
            return
        if status == GoalStatus.STATUS_ABORTED:
            status_text = 'ABORTED'
        elif status == GoalStatus.STATUS_CANCELED:
            status_text = 'CANCELED'
        else:
            status_text = str(status)
        self.fail_recovery(f'Spin ended unexpectedly. Action status={status_text}')

    def evaluate_robot_stopped(self) -> Tuple[bool, str]:
        if not self.require_odom_for_stop:
            return (True, 'odom stop check disabled')
        if self.latest_linear_speed is None or self.latest_angular_speed is None:
            return (False, 'waiting for /odom velocity')
        if not self.is_recent(self.latest_odom_receive_time_sec):
            return (False, '/odom velocity is stale')
        linear_ok = self.latest_linear_speed <= self.stop_linear_velocity_max
        angular_ok = self.latest_angular_speed <= self.stop_angular_velocity_max
        if not linear_ok or not angular_ok:
            return (False, f'robot still moving: linear={self.latest_linear_speed:.4f} m/s (limit {self.stop_linear_velocity_max:.4f}), angular={self.latest_angular_speed:.4f} rad/s (limit {self.stop_angular_velocity_max:.4f})')
        return (True, f'robot stationary: linear={self.latest_linear_speed:.4f} m/s, angular={self.latest_angular_speed:.4f} rad/s')

    def log_stop_status(self, stopped: bool, reason: str):
        now = self.now_sec()
        if self.last_stop_log_time_sec is not None and now - self.last_stop_log_time_sec < 1.0:
            return
        status = 'STOPPED' if stopped else 'MOVING'
        self.get_logger().info(f'ROBOT STOP CHECK | {status} | stable={self.stop_check_count}/{self.stop_checks_required} | {reason}')
        self.last_stop_log_time_sec = now

    def complete_success(self):
        self.stable_check_count = self.stable_checks_required
        self.spin_retry_start_time_sec = None
        self.publish_state(self.STATE_READY)
        self.publish_ready(True)
        self.get_logger().info('==========================================')
        self.get_logger().info('LOCALIZATION ACCEPTED')
        self.get_logger().info('Acceptance was made only after physical stop and fresh stationary scan validation.')
        self.get_logger().info('/omokai/localization_ready = true')
        if self.latest_linear_speed is not None:
            self.get_logger().info(f'Final linear speed: {self.latest_linear_speed:.4f} m/s')
        if self.latest_angular_speed is not None:
            self.get_logger().info(f'Final angular speed: {self.latest_angular_speed:.4f} rad/s')
        if self.latest_particle_position_spread is not None:
            self.get_logger().info(f'Particle position spread: {self.latest_particle_position_spread:.4f} m')
        if self.latest_particle_yaw_spread is not None:
            self.get_logger().info(f'Particle yaw spread: {self.latest_particle_yaw_spread:.4f} rad ({math.degrees(self.latest_particle_yaw_spread):.2f} deg)')
        if self.latest_amcl_position_std is not None:
            self.get_logger().info(f'AMCL position std: {self.latest_amcl_position_std:.4f} m')
        if self.latest_amcl_yaw_std is not None:
            self.get_logger().info(f'AMCL yaw std: {self.latest_amcl_yaw_std:.4f} rad')
        if self.latest_gt_position_error is not None:
            self.get_logger().info(f'Raw GT position difference: {self.latest_gt_position_error:.4f} m')
        if self.latest_gt_yaw_error is not None:
            self.get_logger().info(f'Raw GT yaw difference: {self.latest_gt_yaw_error:.4f} rad ({math.degrees(self.latest_gt_yaw_error):.2f} deg)')
        if self.latest_scan_match_ratio is not None:
            self.get_logger().info(
                'Fresh stationary scan-map match ratio: '
                f'{self.latest_scan_match_ratio:.4f} '
                f'(required >= {self.final_scan_match_ratio_min:.4f})'
            )
        if self.latest_scan_mean_obstacle_distance is not None:
            self.get_logger().info(
                'Fresh stationary scan-map mean obstacle distance: '
                f'{self.latest_scan_mean_obstacle_distance:.4f} m '
                f'(required <= {self.final_scan_mean_obstacle_distance_max:.4f} m)'
            )
        self.get_logger().info('==========================================')

    def fail_recovery(self, reason: str):
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_retry_start_time_sec = None
        self.publish_state(self.STATE_FAILED)
        self.publish_ready(False)
        self.get_logger().error('==========================================')
        self.get_logger().error('LOCALIZATION NOT ACCEPTED')
        self.get_logger().error(reason)
        self.get_logger().error('/omokai/localization_ready = false')
        self.get_logger().error('==========================================')

    def log_waiting_for_spin_server(self):
        now = self.now_sec()
        if self.last_waiting_log_time_sec is not None and now - self.last_waiting_log_time_sec < 2.0:
            return
        self.get_logger().warn('Waiting for Nav2 /spin action server...')
        self.last_waiting_log_time_sec = now

    def log_localization_status(self, localization_good: bool, failures: List[str]):
        now = self.now_sec()
        if self.last_status_log_time_sec is not None and now - self.last_status_log_time_sec < 1.0:
            return

        def fmt(value: Optional[float], digits: int=4) -> str:
            return 'N/A' if value is None else f'{value:.{digits}f}'
        status = 'GOOD' if localization_good else 'NOT_READY'
        failure_text = ' ; '.join(failures) if failures else 'all localization checks passed'
        self.get_logger().info(f'AUTO LOCALIZATION | {status} | state={self.state} | stable={self.stable_check_count}/{self.stable_checks_required} | particle_pos={fmt(self.latest_particle_position_spread)} m | particle_yaw={fmt(self.latest_particle_yaw_spread)} rad | amcl_pos_std={fmt(self.latest_amcl_position_std)} m | amcl_yaw_std={fmt(self.latest_amcl_yaw_std)} rad | gt_pos={fmt(self.latest_gt_position_error)} m | gt_yaw={fmt(self.latest_gt_yaw_error)} rad | scan_match={fmt(self.latest_scan_match_ratio)} | scan_mean_dist={fmt(self.latest_scan_mean_obstacle_distance)} m | failures=[{failure_text}]')
        self.last_status_log_time_sec = now

    def evaluate_and_update_stability(self) -> Tuple[bool, List[str]]:
        localization_good, failures = self.evaluate_localization()
        if localization_good:
            self.stable_check_count += 1
        else:
            self.stable_check_count = 0
        self.log_localization_status(localization_good, failures)
        return (localization_good, failures)

    def control_loop(self):
        self.process_pending_scan()
        self.update_derived_metrics()
        if self.state in (self.STATE_IDLE, self.STATE_READY, self.STATE_FAILED):
            return
        if self.state == self.STATE_SETTLING:
            if self.settle_start_time_sec is None:
                return
            elapsed = self.now_sec() - self.settle_start_time_sec
            if elapsed >= self.settle_delay_sec:
                self.start_spin()
            return
        if self.state == self.STATE_WAITING_FOR_SPIN_SERVER:
            self.start_spin()
            return
        if self.state == self.STATE_WAITING_TO_RETRY_SPIN:
            if self.spin_retry_start_time_sec is None:
                self.spin_retry_start_time_sec = self.now_sec()
                return
            retry_elapsed = self.now_sec() - self.spin_retry_start_time_sec
            if retry_elapsed >= self.spin_retry_delay_sec:
                self.start_spin()
            return
        if self.state in (self.STATE_SENDING_SPIN_GOAL, self.STATE_STOPPING):
            return
        if self.state == self.STATE_SPINNING:
            self.evaluate_and_update_stability()
            if (
                self.stable_check_count >= self.stable_checks_required
                and not self.spin_convergence_logged
            ):
                self.spin_convergence_logged = True
                self.get_logger().info(
                    'Localization checks passed while spinning for '
                    f'{self.stable_check_count} consecutive cycles, '
                    'but the full requested 360-degree spin will continue to completion.'
                )
            return
        if self.state == self.STATE_WAITING_FOR_STOP:
            stopped, reason = self.evaluate_robot_stopped()
            if stopped:
                self.stop_check_count += 1
            else:
                self.stop_check_count = 0
            self.log_stop_status(stopped, reason)
            if self.stop_check_count >= self.stop_checks_required:
                self.begin_post_stop_settling()
                return
            if self.stop_wait_start_time_sec is None:
                return
            elapsed = self.now_sec() - self.stop_wait_start_time_sec
            if elapsed >= self.stop_timeout_sec:
                self.fail_recovery(f'Robot did not become physically stationary within {self.stop_timeout_sec:.2f} simulation seconds. Last stop status: {reason}')
            return
        if self.state == self.STATE_POST_STOP_SETTLING:
            if self.post_stop_settle_start_time_sec is None:
                return
            elapsed = self.now_sec() - self.post_stop_settle_start_time_sec
            if elapsed >= self.post_stop_settle_delay_sec:
                self.begin_stationary_verification()
            return
        if self.state == self.STATE_VERIFYING:
            _, failures = self.evaluate_and_update_stability()
            if self.stable_check_count >= self.stable_checks_required:
                self.get_logger().info(f'Fresh stationary localization checks passed for {self.stable_check_count} consecutive cycles.')
                self.complete_success()
                return
            if self.verify_start_time_sec is None:
                return
            verify_elapsed = self.now_sec() - self.verify_start_time_sec
            if verify_elapsed >= self.post_spin_verify_timeout_sec:
                failure_text = ' ; '.join(failures) if failures else 'stable acceptance count was not reached'
                self.fail_recovery(f'Stationary post-spin verification failed. Failures=[{failure_text}]')
            return

    def shutdown(self):
        if self.spin_goal_handle is not None:
            self.get_logger().warn('Supervisor shutting down while spin is active. Sending cancel request.')
            try:
                self.spin_goal_handle.cancel_goal_async()
            except Exception:
                pass

def main(args=None):
    rclpy.init(args=args)
    node = RobotLocalizationRecoverySupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == '__main__':
    main()
