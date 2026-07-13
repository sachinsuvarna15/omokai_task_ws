#!/usr/bin/env python3

import copy
import math
from collections import deque
from typing import Deque, List, Optional, Tuple
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Empty, Trigger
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

    Global recovery mode:

        call /omokai/start_global_localization_recovery
            -> call /reinitialize_global_localization
            -> wait briefly for globally distributed particles
            -> run the same full Nav2 360-degree spin
            -> wait for physical stop
            -> validate with strict fresh stationary scan-map checks
            -> if the converged hypothesis is wrong, globally reinitialize and retry
            -> after all probabilistic attempts fail, use simulation-only GT fallback
            -> publish a trusted /initialpose derived from Gazebo ground truth
            -> run one more full slow 360-degree refinement spin
            -> accept only when every final validator passes

    Trusted GT pose command mode:

        call /omokai/set_2d_pose_from_gt
            -> verify fresh Gazebo GT and /map are available
            -> transform Gazebo world pose into Nav2 map pose using T_map_world
            -> if NavigateToPose is active, save and cancel it first
            -> publish one trusted /initialpose
            -> run the same full slow 360-degree refinement spin
            -> wait for physical stop
            -> require strict fresh stationary validation
            -> resume the saved NavigateToPose goal when localization succeeds

        This service is intentionally high-level. A future LLM can map prompts such as
        "set 2D pose estimate" to this service without putting natural-language parsing
        inside the localization supervisor. Explicit user x/y/yaw commands can still be
        published to /initialpose by the future mission-manager layer.

    Automatic escalation / health monitoring:

        manual 2D Pose Estimate fails strict final validation
            -> automatically enter GLOBAL_RECOVERY

        or, after localization has been accepted:
            -> continuously evaluate each fresh scan once
            -> use fresh Gazebo GT as the independent simulation arbiter when available
            -> otherwise fall back to persistent scan-map mismatch
            -> require N consecutive unhealthy fresh scans
            -> automatically enter the same GLOBAL_RECOVERY pipeline

    Active-navigation preservation / resume:

        localization failure while NavigateToPose is active
            -> capture the current navigation goal from the active global plan
            -> cancel NavigateToPose before localization recovery owns robot motion
            -> run global AMCL recovery / GT fallback
            -> after strict localization acceptance, resend the saved NavigateToPose goal
            -> continue navigation automatically

        The supervisor also keeps an optional /goal_pose fallback, but the preferred
        source is the endpoint of /plan_smoothed or /plan while a NavigateToPose action
        is confirmed active. For guaranteed resume, this supervisor should already be
        running before the navigation goal is sent.

    Abort-aware conditional recovery:

        NavigateToPose reaches ABORTED
            -> remember the aborted goal ID
            -> capture the aborted target goal while its plan/goal data is still available
            -> evaluate only fresh post-abort scan/GT localization evidence
            -> require several consecutive unhealthy checks
            -> if localization is unhealthy, enter GLOBAL_RECOVERY automatically
            -> after strict localization acceptance, resend the aborted goal automatically
            -> if localization is healthy, do not relocalize; classify it as a normal
               navigation failure for Nav2 / mission logic to handle

        This deliberately does NOT assume that every ABORTED navigation means localization
        failed. No-path, controller, progress-checker, costmap, and obstacle failures can
        abort navigation while localization is still perfectly healthy.

    Important:
    - No direct /cmd_vel is published.
    - The Nav2 /spin behavior owns robot rotation.
    - Exact scan timestamp TF is used for scan-map scoring.
      There is deliberately no "latest TF" fallback during validation.
    - Gazebo ground truth never publishes map->odom. In normal/manual/global-AMCL
      modes it is only a validator. After all probabilistic global attempts fail,
      the simulation-only fallback may publish one trusted /initialpose seed to AMCL.
    - The GT fallback is deterministic only when T_map_world is configured correctly.
      Final strict scan-map validation still protects against a bad calibration.
    """
    MODE_NONE = 'NONE'
    MODE_MANUAL = 'MANUAL_INITIALPOSE'
    MODE_GLOBAL = 'GLOBAL_RECOVERY'
    MODE_GT_FALLBACK = 'GAZEBO_GT_FALLBACK'
    MODE_GT_POSE_COMMAND = 'GT_POSE_COMMAND'

    PENDING_ACTION_GLOBAL_RECOVERY = 'GLOBAL_RECOVERY'
    PENDING_ACTION_GT_POSE_COMMAND = 'GT_POSE_COMMAND'

    STATE_IDLE = 'IDLE'
    STATE_SETTLING = 'SETTLING_AFTER_INITIALPOSE'
    STATE_WAITING_FOR_GLOBAL_REINIT_SERVICE = 'WAITING_FOR_GLOBAL_REINIT_SERVICE'
    STATE_CALLING_GLOBAL_REINIT = 'CALLING_GLOBAL_REINITIALIZATION'
    STATE_SETTLING_AFTER_GLOBAL_REINIT = 'SETTLING_AFTER_GLOBAL_REINITIALIZATION'
    STATE_WAITING_TO_RETRY_GLOBAL = 'WAITING_TO_RETRY_GLOBAL_RECOVERY'
    STATE_WAITING_FOR_GT_FALLBACK_DATA = 'WAITING_FOR_GAZEBO_GT_FALLBACK_DATA'
    STATE_SETTLING_AFTER_GT_INITIALPOSE = 'SETTLING_AFTER_GAZEBO_GT_INITIALPOSE'
    STATE_WAITING_FOR_NAV_GOAL_CAPTURE = 'WAITING_FOR_NAVIGATION_GOAL_CAPTURE'
    STATE_WAITING_FOR_NAV_CANCEL = 'WAITING_FOR_NAVIGATION_CANCEL'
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
        self.declare_parameter('max_global_recovery_attempts', 3)
        self.declare_parameter('global_reinit_settle_delay_sec', 1.0)
        self.declare_parameter('global_retry_delay_sec', 1.0)
        self.declare_parameter('global_reinit_service_wait_timeout_sec', 10.0)

        # Automatic escalation and continuous localization-health monitoring.
        self.declare_parameter('auto_global_after_manual_failure', True)
        self.declare_parameter('auto_health_monitor_enabled', True)
        self.declare_parameter('auto_health_bad_checks_required', 5)
        self.declare_parameter('auto_health_cooldown_sec', 10.0)
        self.declare_parameter('auto_health_scan_match_ratio_min', 0.80)
        self.declare_parameter('auto_health_scan_mean_obstacle_distance_max', 0.12)
        self.declare_parameter('auto_health_gt_position_error_max', 0.80)
        self.declare_parameter('auto_health_gt_yaw_error_max', 0.20)
        self.declare_parameter('auto_health_use_ground_truth_when_available', True)
        self.declare_parameter('auto_health_log_interval_sec', 2.0)

        # Active NavigateToPose preservation / cancellation / automatic resume.
        self.declare_parameter('cancel_navigation_before_recovery', True)
        self.declare_parameter('resume_navigation_after_recovery', True)
        self.declare_parameter('navigate_to_pose_action_name', '/navigate_to_pose')
        self.declare_parameter('navigation_plan_topic', '/plan')
        self.declare_parameter('navigation_smoothed_plan_topic', '/plan_smoothed')
        self.declare_parameter('navigation_goal_pose_topic', '/goal_pose')
        self.declare_parameter('navigation_goal_capture_timeout_sec', 2.0)
        self.declare_parameter('navigation_cancel_timeout_sec', 5.0)
        self.declare_parameter('navigation_resume_max_attempts', 3)
        self.declare_parameter('navigation_resume_retry_delay_sec', 1.0)
        self.declare_parameter('navigation_log_interval_sec', 2.0)

        # Abort-aware conditional localization recovery.
        # The same proven auto-health thresholds are reused so there is only one
        # definition of what "localization unhealthy" means.
        self.declare_parameter('abort_recovery_enabled', True)
        self.declare_parameter('abort_health_bad_checks_required', 3)
        self.declare_parameter('abort_health_good_checks_required', 3)
        self.declare_parameter('abort_health_check_timeout_sec', 4.0)
        self.declare_parameter('abort_health_log_interval_sec', 1.0)

        # Simulation-only deterministic fallback after all AMCL global attempts fail.
        self.declare_parameter('enable_gt_fallback', True)
        self.declare_parameter('gt_fallback_wait_timeout_sec', 10.0)
        self.declare_parameter('gt_fallback_settle_delay_sec', 1.0)
        self.declare_parameter('gt_fallback_xy_std', 0.05)
        self.declare_parameter('gt_fallback_yaw_std', 0.05)

        # T_map_world calibration used to transform Gazebo world pose into Nav2 map pose.
        # Identity is the current default for this Bookstore setup, but it must be
        # independently verified/calibrated for a truly deterministic fallback.
        self.declare_parameter('map_from_world_x', 0.0)
        self.declare_parameter('map_from_world_y', 0.0)
        self.declare_parameter('map_from_world_yaw', 0.0)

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
        self.max_global_recovery_attempts = int(self.get_parameter('max_global_recovery_attempts').value)
        self.global_reinit_settle_delay_sec = float(self.get_parameter('global_reinit_settle_delay_sec').value)
        self.global_retry_delay_sec = float(self.get_parameter('global_retry_delay_sec').value)
        self.global_reinit_service_wait_timeout_sec = float(self.get_parameter('global_reinit_service_wait_timeout_sec').value)

        self.auto_global_after_manual_failure = bool(
            self.get_parameter('auto_global_after_manual_failure').value
        )
        self.auto_health_monitor_enabled = bool(
            self.get_parameter('auto_health_monitor_enabled').value
        )
        self.auto_health_bad_checks_required = int(
            self.get_parameter('auto_health_bad_checks_required').value
        )
        self.auto_health_cooldown_sec = float(
            self.get_parameter('auto_health_cooldown_sec').value
        )
        self.auto_health_scan_match_ratio_min = float(
            self.get_parameter('auto_health_scan_match_ratio_min').value
        )
        self.auto_health_scan_mean_obstacle_distance_max = float(
            self.get_parameter('auto_health_scan_mean_obstacle_distance_max').value
        )
        self.auto_health_gt_position_error_max = float(
            self.get_parameter('auto_health_gt_position_error_max').value
        )
        self.auto_health_gt_yaw_error_max = float(
            self.get_parameter('auto_health_gt_yaw_error_max').value
        )
        self.auto_health_use_ground_truth_when_available = bool(
            self.get_parameter('auto_health_use_ground_truth_when_available').value
        )
        self.auto_health_log_interval_sec = float(
            self.get_parameter('auto_health_log_interval_sec').value
        )

        self.cancel_navigation_before_recovery = bool(
            self.get_parameter('cancel_navigation_before_recovery').value
        )
        self.resume_navigation_after_recovery = bool(
            self.get_parameter('resume_navigation_after_recovery').value
        )
        self.navigate_to_pose_action_name = str(
            self.get_parameter('navigate_to_pose_action_name').value
        )
        self.navigation_plan_topic = str(
            self.get_parameter('navigation_plan_topic').value
        )
        self.navigation_smoothed_plan_topic = str(
            self.get_parameter('navigation_smoothed_plan_topic').value
        )
        self.navigation_goal_pose_topic = str(
            self.get_parameter('navigation_goal_pose_topic').value
        )
        self.navigation_goal_capture_timeout_sec = float(
            self.get_parameter('navigation_goal_capture_timeout_sec').value
        )
        self.navigation_cancel_timeout_sec = float(
            self.get_parameter('navigation_cancel_timeout_sec').value
        )
        self.navigation_resume_max_attempts = int(
            self.get_parameter('navigation_resume_max_attempts').value
        )
        self.navigation_resume_retry_delay_sec = float(
            self.get_parameter('navigation_resume_retry_delay_sec').value
        )
        self.navigation_log_interval_sec = float(
            self.get_parameter('navigation_log_interval_sec').value
        )

        self.abort_recovery_enabled = bool(
            self.get_parameter('abort_recovery_enabled').value
        )
        self.abort_health_bad_checks_required = int(
            self.get_parameter('abort_health_bad_checks_required').value
        )
        self.abort_health_good_checks_required = int(
            self.get_parameter('abort_health_good_checks_required').value
        )
        self.abort_health_check_timeout_sec = float(
            self.get_parameter('abort_health_check_timeout_sec').value
        )
        self.abort_health_log_interval_sec = float(
            self.get_parameter('abort_health_log_interval_sec').value
        )

        self.enable_gt_fallback = bool(self.get_parameter('enable_gt_fallback').value)
        self.gt_fallback_wait_timeout_sec = float(self.get_parameter('gt_fallback_wait_timeout_sec').value)
        self.gt_fallback_settle_delay_sec = float(self.get_parameter('gt_fallback_settle_delay_sec').value)
        self.gt_fallback_xy_std = float(self.get_parameter('gt_fallback_xy_std').value)
        self.gt_fallback_yaw_std = float(self.get_parameter('gt_fallback_yaw_std').value)
        self.map_from_world_x = float(self.get_parameter('map_from_world_x').value)
        self.map_from_world_y = float(self.get_parameter('map_from_world_y').value)
        self.map_from_world_yaw = float(self.get_parameter('map_from_world_yaw').value)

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
        if self.max_global_recovery_attempts < 1:
            self.max_global_recovery_attempts = 1
        if self.global_reinit_settle_delay_sec < 0.0:
            self.global_reinit_settle_delay_sec = 0.0
        if self.global_retry_delay_sec < 0.0:
            self.global_retry_delay_sec = 0.0
        if self.global_reinit_service_wait_timeout_sec <= 0.0:
            self.global_reinit_service_wait_timeout_sec = 10.0
        if self.auto_health_bad_checks_required < 1:
            self.auto_health_bad_checks_required = 1
        if self.auto_health_cooldown_sec < 0.0:
            self.auto_health_cooldown_sec = 0.0
        if self.auto_health_log_interval_sec < 0.0:
            self.auto_health_log_interval_sec = 0.0
        if self.navigation_goal_capture_timeout_sec < 0.0:
            self.navigation_goal_capture_timeout_sec = 0.0
        if self.navigation_cancel_timeout_sec <= 0.0:
            self.navigation_cancel_timeout_sec = 5.0
        if self.navigation_resume_max_attempts < 1:
            self.navigation_resume_max_attempts = 1
        if self.navigation_resume_retry_delay_sec < 0.0:
            self.navigation_resume_retry_delay_sec = 0.0
        if self.navigation_log_interval_sec < 0.0:
            self.navigation_log_interval_sec = 0.0
        if self.abort_health_bad_checks_required < 1:
            self.abort_health_bad_checks_required = 1
        if self.abort_health_good_checks_required < 1:
            self.abort_health_good_checks_required = 1
        if self.abort_health_check_timeout_sec <= 0.0:
            self.abort_health_check_timeout_sec = 4.0
        if self.abort_health_log_interval_sec < 0.0:
            self.abort_health_log_interval_sec = 0.0
        if not self.navigate_to_pose_action_name.startswith('/'):
            self.navigate_to_pose_action_name = '/' + self.navigate_to_pose_action_name
        if self.gt_fallback_wait_timeout_sec <= 0.0:
            self.gt_fallback_wait_timeout_sec = 10.0
        if self.gt_fallback_settle_delay_sec < 0.0:
            self.gt_fallback_settle_delay_sec = 0.0
        if self.gt_fallback_xy_std <= 0.0:
            self.gt_fallback_xy_std = 0.05
        if self.gt_fallback_yaw_std <= 0.0:
            self.gt_fallback_yaw_std = 0.05
        if self.max_scan_beams < 1:
            self.max_scan_beams = 72
        if self.min_scan_beams < 1:
            self.min_scan_beams = 1
        if self.scan_processing_delay_sec < 0.0:
            self.scan_processing_delay_sec = 0.0
        self.state = self.STATE_IDLE
        self.recovery_mode = self.MODE_NONE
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
        self.global_recovery_attempt_count = 0
        self.global_reinit_wait_start_time_sec: Optional[float] = None
        self.global_reinit_settle_start_time_sec: Optional[float] = None
        self.global_retry_start_time_sec: Optional[float] = None
        self.global_reinit_future = None

        self.gt_fallback_wait_start_time_sec: Optional[float] = None
        self.gt_fallback_settle_start_time_sec: Optional[float] = None
        self.gt_fallback_trigger_reason: Optional[str] = None
        self.internal_initialpose_signature: Optional[Tuple[float, float, float]] = None
        self.internal_initialpose_ignore_until_sec: Optional[float] = None

        # Automatic health-monitor state. The monitor evaluates each new scan once,
        # requires persistent unhealthy evidence, and uses a cooldown after success.
        self.auto_health_bad_check_count = 0
        self.auto_health_monitor_resume_time_sec: Optional[float] = None
        self.last_auto_health_scan_time_sec: Optional[float] = None
        self.last_auto_health_log_time_sec: Optional[float] = None
        self.global_recovery_trigger_source: str = 'NONE'
        self.global_recovery_trigger_reason: str = ''

        # Active NavigateToPose tracking and recovery-resume state.
        self.navigation_active = False
        self.navigation_active_since_sec: Optional[float] = None
        self.latest_navigation_status_receive_time_sec: Optional[float] = None
        self.latest_navigation_goal_id_hex: Optional[str] = None
        self.last_navigation_goal_id_hex: Optional[str] = None
        self.handled_aborted_goal_ids: Deque[str] = deque(maxlen=50)

        # Pending abort classification. We intentionally keep the main localization
        # state in LOCALIZATION_READY while collecting fresh post-abort evidence so
        # scan scoring continues, but the normal auto-health monitor is temporarily
        # paused to avoid racing the abort classifier.
        self.abort_health_check_pending = False
        self.abort_health_goal_id_hex: Optional[str] = None
        self.abort_health_check_start_time_sec: Optional[float] = None
        self.abort_health_last_scan_time_sec: Optional[float] = None
        self.abort_health_bad_check_count = 0
        self.abort_health_good_check_count = 0
        self.abort_health_last_log_time_sec: Optional[float] = None
        self.abort_health_goal_captured = False

        self.latest_plan_goal: Optional[PoseStamped] = None
        self.latest_plan_goal_receive_time_sec: Optional[float] = None
        self.latest_smoothed_plan_goal: Optional[PoseStamped] = None
        self.latest_smoothed_plan_goal_receive_time_sec: Optional[float] = None
        self.latest_goal_pose: Optional[PoseStamped] = None
        self.latest_goal_pose_receive_time_sec: Optional[float] = None

        self.saved_navigation_goal: Optional[PoseStamped] = None
        self.saved_navigation_goal_source: str = 'NONE'
        self.saved_navigation_was_active = False
        self.pending_global_trigger_source: Optional[str] = None
        self.pending_global_trigger_reason: Optional[str] = None
        self.pending_localization_action: str = self.PENDING_ACTION_GLOBAL_RECOVERY
        self.navigation_goal_capture_start_time_sec: Optional[float] = None
        self.navigation_cancel_start_time_sec: Optional[float] = None
        self.navigation_cancel_request_sent = False
        self.navigation_cancel_future = None

        self.navigation_resume_pending = False
        self.navigation_resume_send_in_flight = False
        self.navigation_resume_goal_handle = None
        self.navigation_resume_result_future = None
        self.navigation_resume_attempt_count = 0
        self.navigation_resume_retry_start_time_sec: Optional[float] = None

        self.last_navigation_log_time_sec: Optional[float] = None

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
        self.navigate_to_pose_client = ActionClient(
            self, NavigateToPose, self.navigate_to_pose_action_name
        )
        self.navigate_cancel_client = self.create_client(
            CancelGoal,
            f"{self.navigate_to_pose_action_name.rstrip('/')}/_action/cancel_goal",
        )
        self.global_reinit_client = self.create_client(Empty, '/reinitialize_global_localization')
        self.global_recovery_service = self.create_service(
            Trigger,
            '/omokai/start_global_localization_recovery',
            self.start_global_recovery_callback,
        )
        self.set_2d_pose_from_gt_service = self.create_service(
            Trigger,
            '/omokai/set_2d_pose_from_gt',
            self.set_2d_pose_from_gt_callback,
        )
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
        action_status_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=10)
        retained_output_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)

        # Used only by the simulation-only GT fallback to seed AMCL once all
        # probabilistic global relocalization attempts have failed.
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', volatile_input_qos
        )

        self.initialpose_sub = self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initialpose_callback, volatile_input_qos)
        self.amcl_pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_pose_callback, amcl_qos)
        self.particle_cloud_sub = self.create_subscription(ParticleCloud, '/particle_cloud', self.particle_cloud_callback, volatile_input_qos)
        self.ground_truth_sub = self.create_subscription(Pose, '/omokai/robot_ground_truth_pose', self.ground_truth_callback, volatile_input_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, volatile_input_qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, volatile_input_qos)

        self.navigation_status_sub = self.create_subscription(
            GoalStatusArray,
            f"{self.navigate_to_pose_action_name.rstrip('/')}/_action/status",
            self.navigation_status_callback,
            action_status_qos,
        )
        self.navigation_plan_sub = self.create_subscription(
            Path, self.navigation_plan_topic, self.navigation_plan_callback, 10
        )
        self.navigation_smoothed_plan_sub = self.create_subscription(
            Path,
            self.navigation_smoothed_plan_topic,
            self.navigation_smoothed_plan_callback,
            10,
        )
        self.navigation_goal_pose_sub = self.create_subscription(
            PoseStamped,
            self.navigation_goal_pose_topic,
            self.navigation_goal_pose_callback,
            10,
        )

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
        self.get_logger().info('Manual mode: RViz 2D Pose Estimate -> full spin -> physical stop -> fresh stationary validation')
        self.get_logger().info('Global mode: Trigger service -> AMCL global reinitialize -> full spin -> strict validation -> retry wrong hypothesis')
        self.get_logger().info('Simulation fallback: after all global AMCL attempts fail -> trusted Gazebo GT /initialpose -> full refinement spin -> strict validation')
        self.get_logger().info('Listening for /initialpose')
        self.get_logger().info('Global recovery trigger: /omokai/start_global_localization_recovery')
        self.get_logger().info(
            'Trusted GT 2D-pose trigger: /omokai/set_2d_pose_from_gt -> '
            'fresh Gazebo GT -> map pose -> /initialpose -> full refinement -> strict validation'
        )
        self.get_logger().info(f'Stable stationary checks required: {self.stable_checks_required}')
        self.get_logger().info(f'Physical stop limits: linear <= {self.stop_linear_velocity_max:.3f} m/s, angular <= {self.stop_angular_velocity_max:.3f} rad/s, checks={self.stop_checks_required}')
        self.get_logger().info(f'Particle limits: position_spread <= {self.particle_position_spread_max:.3f} m, yaw_spread <= {self.particle_yaw_spread_max:.3f} rad')
        self.get_logger().info(f'AMCL limits: position_std <= {self.amcl_position_std_max:.3f} m, yaw_std <= {self.amcl_yaw_std_max:.3f} rad')
        self.get_logger().info(f'Coarse raw GT veto limits: position_error <= {self.gt_position_error_max:.3f} m, yaw_error <= {self.gt_yaw_error_max:.3f} rad ({math.degrees(self.gt_yaw_error_max):.1f} deg)')
        self.get_logger().info(f'Spin retry policy: up to {self.max_spin_goal_attempts} attempts, retry delay={self.spin_retry_delay_sec:.2f} sim s')
        self.get_logger().info(
            'Global recovery policy: '
            f'up to {self.max_global_recovery_attempts} full localization attempts, '
            f'reinit settle={self.global_reinit_settle_delay_sec:.2f} sim s, '
            f'retry delay={self.global_retry_delay_sec:.2f} sim s'
        )
        self.get_logger().info(
            'Automatic manual-failure escalation: '
            f'enabled={self.auto_global_after_manual_failure}'
        )
        self.get_logger().info(
            'Automatic localization-health monitor: '
            f'enabled={self.auto_health_monitor_enabled}, '
            f'bad_checks={self.auto_health_bad_checks_required}, '
            f'cooldown={self.auto_health_cooldown_sec:.2f} sim s'
        )
        self.get_logger().info(
            'READY-state scan scoring: enabled. Fresh /scan messages are continuously '
            'scored against /map so the automatic ghosting monitor can trigger without '
            'a manual service call.'
        )
        self.get_logger().info(
            'Automatic health thresholds: '
            f'scan_match < {self.auto_health_scan_match_ratio_min:.3f} AND '
            f'scan_mean_distance > {self.auto_health_scan_mean_obstacle_distance_max:.3f} m; '
            f'GT position > {self.auto_health_gt_position_error_max:.3f} m OR '
            f'GT yaw > {self.auto_health_gt_yaw_error_max:.3f} rad '
            f'({math.degrees(self.auto_health_gt_yaw_error_max):.1f} deg)'
        )
        self.get_logger().info(
            'GT fallback policy: '
            f'enabled={self.enable_gt_fallback}, '
            f'wait_timeout={self.gt_fallback_wait_timeout_sec:.2f} sim s, '
            f'AMCL settle={self.gt_fallback_settle_delay_sec:.2f} sim s'
        )
        self.get_logger().info(
            'GT fallback T_map_world: '
            f'x={self.map_from_world_x:.4f} m, '
            f'y={self.map_from_world_y:.4f} m, '
            f'yaw={self.map_from_world_yaw:.6f} rad '
            f'({math.degrees(self.map_from_world_yaw):.3f} deg)'
        )
        self.get_logger().warn(
            'GT fallback is deterministic only if T_map_world is correct. '
            'Strict final scan-map validation remains mandatory.'
        )
        self.get_logger().info(f'Spin-phase scan-map limits: match_ratio >= {self.scan_match_ratio_min:.3f}, mean_distance <= {self.scan_mean_obstacle_distance_max:.3f} m')
        self.get_logger().info(f'Final stationary scan-map limits: match_ratio >= {self.final_scan_match_ratio_min:.3f}, mean_distance <= {self.final_scan_mean_obstacle_distance_max:.3f} m')
        self.get_logger().info('Full-spin policy: the first requested spin always runs to completion; convergence while spinning is diagnostic only')
        self.get_logger().info('Scan TF policy: exact scan timestamp only; no latest-TF fallback')
        self.get_logger().info('Stationary verification policy: reuse latest valid AMCL/particle metrics from this recovery attempt; still require fresh scan-map, GT, and odometry data')
        self.get_logger().info(
            'Active navigation recovery policy: '
            f'cancel_before_recovery={self.cancel_navigation_before_recovery}, '
            f'resume_after_recovery={self.resume_navigation_after_recovery}, '
            f'action={self.navigate_to_pose_action_name}'
        )
        self.get_logger().info(
            'Navigation goal capture sources, in priority order: '
            f'{self.navigation_smoothed_plan_topic} endpoint -> '
            f'{self.navigation_plan_topic} endpoint -> '
            f'{self.navigation_goal_pose_topic}'
        )
        self.get_logger().info(
            'For guaranteed active-goal resume, start this supervisor before sending the navigation goal.'
        )
        self.get_logger().info(
            'Abort-aware recovery policy: '
            f'enabled={self.abort_recovery_enabled}, '
            f'unhealthy_checks={self.abort_health_bad_checks_required}, '
            f'healthy_checks={self.abort_health_good_checks_required}, '
            f'timeout={self.abort_health_check_timeout_sec:.2f} sim s'
        )
        self.get_logger().info(
            'NavigateToPose ABORTED does not automatically mean localization failure. '
            'Fresh post-abort GT/scan evidence decides whether GLOBAL_RECOVERY runs.'
        )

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
    def yaw_to_quaternion_z_w(yaw: float) -> Tuple[float, float]:
        return (math.sin(0.5 * yaw), math.cos(0.5 * yaw))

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

    @staticmethod
    def copy_pose_stamped(msg: PoseStamped) -> PoseStamped:
        return copy.deepcopy(msg)

    @staticmethod
    def goal_id_to_hex(goal_id) -> str:
        try:
            return ''.join(f'{int(value):02x}' for value in goal_id.uuid)
        except Exception:
            return 'unknown'

    def navigation_status_callback(self, msg: GoalStatusArray):
        now = self.now_sec()
        active_statuses = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }

        active_entries = [
            status for status in msg.status_list
            if int(status.status) in active_statuses
        ]
        aborted_entries = [
            status for status in msg.status_list
            if int(status.status) == GoalStatus.STATUS_ABORTED
        ]

        was_active = self.navigation_active
        previous_active_goal_id_hex = self.latest_navigation_goal_id_hex
        self.navigation_active = len(active_entries) > 0
        self.latest_navigation_status_receive_time_sec = now

        if self.navigation_active:
            current_goal_id_hex = self.goal_id_to_hex(
                active_entries[-1].goal_info.goal_id
            )
            self.latest_navigation_goal_id_hex = current_goal_id_hex
            self.last_navigation_goal_id_hex = current_goal_id_hex

            if not was_active:
                # A newer mission goal has priority over an older abort that was
                # still being classified.
                if self.abort_health_check_pending:
                    self.get_logger().warn(
                        'A new NavigateToPose goal became active while an older aborted '
                        'goal was being checked. Canceling the old abort classification '
                        'and discarding its saved resume goal.'
                    )
                    self.clear_abort_health_check_state(
                        clear_saved_navigation_state=True
                    )

                self.navigation_active_since_sec = now
                self.get_logger().info(
                    'Active NavigateToPose goal detected. '
                    f'goal_id={self.latest_navigation_goal_id_hex}'
                )
        else:
            self.latest_navigation_goal_id_hex = None
            if was_active:
                self.get_logger().info('NavigateToPose is no longer active.')

        # Detect a NEW ABORTED terminal status only for the goal that was most
        # recently active. GoalStatusArray may retain historical terminal entries,
        # so every aborted goal ID is handled at most once.
        expected_aborted_goal_id = (
            previous_active_goal_id_hex
            or self.last_navigation_goal_id_hex
        )

        for status in aborted_entries:
            goal_id_hex = self.goal_id_to_hex(status.goal_info.goal_id)

            if goal_id_hex in self.handled_aborted_goal_ids:
                continue

            # Ignore an old historical abort while another goal is currently active.
            if (
                expected_aborted_goal_id is not None
                and goal_id_hex != expected_aborted_goal_id
            ):
                continue

            self.handled_aborted_goal_ids.append(goal_id_hex)
            self.handle_navigation_aborted(goal_id_hex)
            break

    def clear_abort_health_check_state(
        self,
        clear_saved_navigation_state: bool,
    ):
        self.abort_health_check_pending = False
        self.abort_health_goal_id_hex = None
        self.abort_health_check_start_time_sec = None
        self.abort_health_last_scan_time_sec = None
        self.abort_health_bad_check_count = 0
        self.abort_health_good_check_count = 0
        self.abort_health_last_log_time_sec = None
        self.abort_health_goal_captured = False

        if clear_saved_navigation_state:
            self.clear_saved_navigation_resume_state()

    def handle_navigation_aborted(self, goal_id_hex: str):
        self.get_logger().warn('==========================================')
        self.get_logger().warn('NAVIGATION ABORT DETECTED')
        self.get_logger().warn(f'goal_id={goal_id_hex}')
        self.get_logger().warn('==========================================')

        if not self.abort_recovery_enabled:
            self.get_logger().warn(
                'Abort-aware localization recovery is disabled. No localization '
                'recovery decision will be made from this abort.'
            )
            return

        # Never start a second classifier/recovery on top of an active recovery.
        if self.recovery_is_active():
            self.get_logger().warn(
                'Ignoring navigation abort as a new localization trigger because '
                f'localization recovery is already active: mode={self.recovery_mode}, '
                f'state={self.state}.'
            )
            return

        # Abort classification is meaningful only after localization was already
        # accepted. During startup / failed localization, the normal localization
        # pipeline owns the decision.
        if self.state != self.STATE_READY or not self.localization_ready:
            self.get_logger().warn(
                'Navigation aborted while localization is not in READY state. '
                'No separate abort-triggered global recovery will be started.'
            )
            return

        # A different newer goal may already be active by the time an old terminal
        # ABORTED status is observed. Do not interfere with the newer goal.
        if self.navigation_active:
            self.get_logger().warn(
                'A NavigateToPose goal is currently active, so this ABORTED terminal '
                'status is treated as historical and will not trigger recovery.'
            )
            return

        # Ensure no stale resume goal from an earlier recovery cycle survives.
        self.clear_saved_navigation_resume_state()

        self.abort_health_goal_captured = self.capture_navigation_goal_for_recovery()
        self.saved_navigation_was_active = self.abort_health_goal_captured

        if not self.abort_health_goal_captured:
            self.get_logger().warn(
                'The aborted goal endpoint could not be captured. Localization can '
                'still be diagnosed and recovered automatically, but this aborted '
                'navigation cannot be resumed automatically afterward.'
            )

        self.abort_health_check_pending = True
        self.abort_health_goal_id_hex = str(goal_id_hex)
        self.abort_health_check_start_time_sec = self.now_sec()
        # Require a scan received after this abort before making any decision.
        self.abort_health_last_scan_time_sec = self.latest_scan_receive_time_sec
        self.abort_health_bad_check_count = 0
        self.abort_health_good_check_count = 0
        self.abort_health_last_log_time_sec = None

        self.get_logger().warn(
            'Starting conditional post-abort localization diagnosis. '
            'The supervisor will use fresh scan-map evidence and, in Gazebo, fresh '
            'ground truth as the independent arbiter.'
        )
        self.get_logger().warn(
            'Policy: localization unhealthy -> GLOBAL_RECOVERY automatically; '
            'localization healthy -> do NOT relocalize.'
        )
        self.get_logger().warn(
            'Abort diagnosis thresholds reuse the automatic health monitor: '
            f'scan_match < {self.auto_health_scan_match_ratio_min:.3f} AND '
            f'scan_mean_distance > '
            f'{self.auto_health_scan_mean_obstacle_distance_max:.3f} m; '
            f'GT position > {self.auto_health_gt_position_error_max:.3f} m OR '
            f'GT yaw > {self.auto_health_gt_yaw_error_max:.3f} rad.'
        )

    def evaluate_abort_health_check_and_maybe_recover(self):
        if not self.abort_health_check_pending:
            return

        if self.state != self.STATE_READY or not self.localization_ready:
            self.get_logger().warn(
                'Abort diagnosis canceled because localization left READY state.'
            )
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=False
            )
            return

        now = self.now_sec()

        # A newer mission goal has priority. The status callback normally handles
        # this immediately, but keep this guard for deterministic behavior.
        if self.navigation_active:
            self.get_logger().warn(
                'Abort diagnosis canceled because a newer NavigateToPose goal became active.'
            )
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=True
            )
            return

        if self.abort_health_check_start_time_sec is None:
            self.abort_health_check_start_time_sec = now

        elapsed = now - self.abort_health_check_start_time_sec

        # Evaluate every fresh scored scan only once.
        have_new_scan = (
            self.latest_scan_receive_time_sec is not None
            and (
                self.abort_health_last_scan_time_sec is None
                or self.latest_scan_receive_time_sec
                > self.abort_health_last_scan_time_sec
            )
        )

        if not have_new_scan:
            if elapsed >= self.abort_health_check_timeout_sec:
                self.get_logger().warn('==========================================')
                self.get_logger().warn('NAVIGATION ABORT DIAGNOSIS INCONCLUSIVE')
                self.get_logger().warn(
                    'No sufficient fresh post-abort localization evidence arrived '
                    f'within {self.abort_health_check_timeout_sec:.2f} simulation seconds. '
                    'The abort alone is not enough evidence to force global relocalization.'
                )
                self.get_logger().warn('==========================================')
                self.clear_abort_health_check_state(
                    clear_saved_navigation_state=True
                )
            return

        self.abort_health_last_scan_time_sec = self.latest_scan_receive_time_sec

        if not self.is_recent(self.latest_scan_receive_time_sec):
            return
        if (
            self.latest_scan_match_ratio is None
            or self.latest_scan_mean_obstacle_distance is None
        ):
            return

        scan_bad = (
            self.latest_scan_match_ratio < self.auto_health_scan_match_ratio_min
            and self.latest_scan_mean_obstacle_distance
            > self.auto_health_scan_mean_obstacle_distance_max
        )

        gt_fresh = (
            self.auto_health_use_ground_truth_when_available
            and self.latest_gt_position_error is not None
            and self.latest_gt_yaw_error is not None
            and self.latest_ground_truth_receive_time_sec is not None
            and self.is_recent(self.latest_ground_truth_receive_time_sec)
        )

        gt_bad = False
        if gt_fresh:
            gt_bad = (
                self.latest_gt_position_error
                > self.auto_health_gt_position_error_max
                or self.latest_gt_yaw_error
                > self.auto_health_gt_yaw_error_max
            )

        # Same arbitration rule as the normal automatic ghosting monitor:
        # fresh Gazebo GT is strongest in simulation; otherwise use scan geometry.
        unhealthy = gt_bad if gt_fresh else scan_bad

        evidence = (
            f'scan_match={self.latest_scan_match_ratio:.4f}, '
            f'scan_mean_dist={self.latest_scan_mean_obstacle_distance:.4f} m'
        )
        if gt_fresh:
            evidence += (
                f', gt_pos={self.latest_gt_position_error:.4f} m, '
                f'gt_yaw={self.latest_gt_yaw_error:.4f} rad'
            )

        if unhealthy:
            self.abort_health_bad_check_count += 1
            self.abort_health_good_check_count = 0
            if (
                self.abort_health_last_log_time_sec is None
                or now - self.abort_health_last_log_time_sec
                >= self.abort_health_log_interval_sec
            ):
                self.get_logger().warn(
                    'ABORT LOCALIZATION CHECK | UNHEALTHY | '
                    f'bad={self.abort_health_bad_check_count}/'
                    f'{self.abort_health_bad_checks_required} | {evidence}'
                )
                self.abort_health_last_log_time_sec = now
        else:
            self.abort_health_good_check_count += 1
            self.abort_health_bad_check_count = 0
            if (
                self.abort_health_last_log_time_sec is None
                or now - self.abort_health_last_log_time_sec
                >= self.abort_health_log_interval_sec
            ):
                self.get_logger().info(
                    'ABORT LOCALIZATION CHECK | HEALTHY | '
                    f'good={self.abort_health_good_check_count}/'
                    f'{self.abort_health_good_checks_required} | {evidence}'
                )
                self.abort_health_last_log_time_sec = now

        if (
            self.abort_health_bad_check_count
            >= self.abort_health_bad_checks_required
        ):
            goal_id_hex = self.abort_health_goal_id_hex or 'unknown'
            reason = (
                'NavigateToPose aborted and fresh post-abort localization evidence '
                'remained unhealthy for '
                f'{self.abort_health_bad_check_count} consecutive checks. '
                f'goal_id={goal_id_hex}. {evidence}. '
                f'GT arbitration used={gt_fresh}.'
            )

            self.get_logger().error('==========================================')
            self.get_logger().error(
                'NAVIGATION ABORT CLASSIFIED AS LOCALIZATION FAILURE'
            )
            self.get_logger().error(reason)
            self.get_logger().error(
                'Starting global relocalization automatically. The captured aborted '
                'goal will be resumed after strict localization acceptance when available.'
            )
            self.get_logger().error('==========================================')

            # Preserve saved_navigation_goal / saved_navigation_was_active for resume.
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=False
            )
            self.begin_global_recovery(
                trigger_source='NAVIGATION_ABORT_LOCALIZATION_FAILURE',
                trigger_reason=reason,
            )
            return

        if (
            self.abort_health_good_check_count
            >= self.abort_health_good_checks_required
        ):
            self.get_logger().info('==========================================')
            self.get_logger().info(
                'NAVIGATION ABORT CLASSIFIED AS NON-LOCALIZATION FAILURE'
            )
            self.get_logger().info(
                'Fresh post-abort localization evidence is healthy. Global '
                'relocalization will NOT run because the abort may instead be caused '
                'by planning, controller, progress-checker, obstacle, or costmap logic.'
            )
            self.get_logger().info(f'Evidence: {evidence}')
            self.get_logger().info('==========================================')

            self.clear_abort_health_check_state(
                clear_saved_navigation_state=True
            )
            return

        if elapsed >= self.abort_health_check_timeout_sec:
            self.get_logger().warn('==========================================')
            self.get_logger().warn('NAVIGATION ABORT DIAGNOSIS TIMED OUT')
            self.get_logger().warn(
                'The required consecutive healthy or unhealthy evidence count was '
                'not reached before timeout. The abort alone will not force global '
                'relocalization.'
            )
            self.get_logger().warn(
                f'Last evidence: {evidence}'
            )
            self.get_logger().warn('==========================================')
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=True
            )

    def navigation_plan_callback(self, msg: Path):
        if not msg.poses:
            return
        self.latest_plan_goal = self.copy_pose_stamped(msg.poses[-1])
        self.latest_plan_goal_receive_time_sec = self.now_sec()

    def navigation_smoothed_plan_callback(self, msg: Path):
        if not msg.poses:
            return
        self.latest_smoothed_plan_goal = self.copy_pose_stamped(msg.poses[-1])
        self.latest_smoothed_plan_goal_receive_time_sec = self.now_sec()

    def navigation_goal_pose_callback(self, msg: PoseStamped):
        self.latest_goal_pose = self.copy_pose_stamped(msg)
        self.latest_goal_pose_receive_time_sec = self.now_sec()

    def navigation_goal_is_from_current_active_epoch(
        self,
        receive_time_sec: Optional[float],
    ) -> bool:
        if receive_time_sec is None:
            return False
        if self.navigation_active_since_sec is None:
            return True
        # Allow a small ordering tolerance because the goal / plan and action-status
        # callbacks may arrive in either order during the same startup instant.
        return receive_time_sec >= (self.navigation_active_since_sec - 1.0)

    def capture_navigation_goal_for_recovery(self) -> bool:
        candidates = [
            (
                self.latest_smoothed_plan_goal,
                self.latest_smoothed_plan_goal_receive_time_sec,
                self.navigation_smoothed_plan_topic,
            ),
            (
                self.latest_plan_goal,
                self.latest_plan_goal_receive_time_sec,
                self.navigation_plan_topic,
            ),
            (
                self.latest_goal_pose,
                self.latest_goal_pose_receive_time_sec,
                self.navigation_goal_pose_topic,
            ),
        ]

        for pose, receive_time, source in candidates:
            if pose is None:
                continue
            if not self.navigation_goal_is_from_current_active_epoch(receive_time):
                continue

            self.saved_navigation_goal = self.copy_pose_stamped(pose)
            self.saved_navigation_goal_source = source
            yaw = self.quaternion_to_yaw(
                float(pose.pose.orientation.x),
                float(pose.pose.orientation.y),
                float(pose.pose.orientation.z),
                float(pose.pose.orientation.w),
            )
            self.get_logger().warn(
                'Saved active navigation goal before localization recovery: '
                f'source={source}, frame={pose.header.frame_id}, '
                f'x={pose.pose.position.x:.4f}, y={pose.pose.position.y:.4f}, '
                f'yaw={yaw:.4f} rad ({math.degrees(yaw):.2f} deg)'
            )
            return True

        return False

    def begin_navigation_preemption_for_recovery(
        self,
        trigger_source: str,
        trigger_reason: str,
        post_cancel_action: str = PENDING_ACTION_GLOBAL_RECOVERY,
    ):
        self.pending_global_trigger_source = str(trigger_source)
        self.pending_global_trigger_reason = str(trigger_reason)
        self.pending_localization_action = str(post_cancel_action)
        self.saved_navigation_was_active = True
        self.publish_ready(False)

        self.get_logger().warn('==========================================')
        self.get_logger().warn('ACTIVE NAVIGATION DETECTED BEFORE LOCALIZATION ACTION')
        self.get_logger().warn(
            'The current NavigateToPose task will be saved and canceled before '
            f'localization action {self.pending_localization_action} takes ownership of robot motion.'
        )
        self.get_logger().warn('==========================================')

        if self.capture_navigation_goal_for_recovery():
            self.request_navigation_cancel()
            return

        self.navigation_goal_capture_start_time_sec = self.now_sec()
        self.publish_state(self.STATE_WAITING_FOR_NAV_GOAL_CAPTURE)
        self.get_logger().warn(
            'Active navigation is confirmed, but no current goal endpoint has been '
            'captured yet. Waiting up to '
            f'{self.navigation_goal_capture_timeout_sec:.2f} simulation seconds for '
            f'{self.navigation_smoothed_plan_topic}, {self.navigation_plan_topic}, '
            f'or {self.navigation_goal_pose_topic}.'
        )

    def request_navigation_cancel(self):
        self.navigation_goal_capture_start_time_sec = None
        self.navigation_cancel_start_time_sec = self.now_sec()
        self.navigation_cancel_request_sent = False
        self.navigation_cancel_future = None
        self.publish_state(self.STATE_WAITING_FOR_NAV_CANCEL)
        self.try_send_navigation_cancel_request()

    def try_send_navigation_cancel_request(self):
        if self.navigation_cancel_request_sent:
            return
        if not self.navigate_cancel_client.service_is_ready():
            now = self.now_sec()
            if (
                self.last_navigation_log_time_sec is None
                or now - self.last_navigation_log_time_sec
                >= self.navigation_log_interval_sec
            ):
                self.get_logger().warn(
                    'Waiting for NavigateToPose cancel service: '
                    f"{self.navigate_to_pose_action_name.rstrip('/')}/_action/cancel_goal"
                )
                self.last_navigation_log_time_sec = now
            return

        request = CancelGoal.Request()
        # The default all-zero GoalInfo requests cancellation of every active goal
        # on this action server. This is intentional because the supervisor is
        # taking exclusive recovery ownership of robot motion.
        self.navigation_cancel_request_sent = True
        self.navigation_cancel_future = self.navigate_cancel_client.call_async(request)
        self.navigation_cancel_future.add_done_callback(
            self.navigation_cancel_response_callback
        )
        self.get_logger().warn('Requested cancellation of active NavigateToPose goal.')

    def navigation_cancel_response_callback(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self.navigation_cancel_request_sent = False
            self.navigation_cancel_future = None
            self.get_logger().error(
                f'NavigateToPose cancel request failed: {exc}. Will retry while timeout remains.'
            )
            return

        self.navigation_cancel_future = None
        self.get_logger().warn(
            'NavigateToPose cancel response received: '
            f'return_code={response.return_code}, '
            f'goals_canceling={len(response.goals_canceling)}'
        )

    def finish_navigation_preemption_and_start_global_recovery(self):
        trigger_source = self.pending_global_trigger_source or 'UNKNOWN'
        trigger_reason = self.pending_global_trigger_reason or 'Localization action requested.'
        pending_action = self.pending_localization_action

        self.pending_global_trigger_source = None
        self.pending_global_trigger_reason = None
        self.pending_localization_action = self.PENDING_ACTION_GLOBAL_RECOVERY
        self.navigation_goal_capture_start_time_sec = None
        self.navigation_cancel_start_time_sec = None
        self.navigation_cancel_request_sent = False
        self.navigation_cancel_future = None

        self.get_logger().warn(
            'NavigateToPose is no longer active. Localization now owns robot motion.'
        )

        if pending_action == self.PENDING_ACTION_GT_POSE_COMMAND:
            self._start_gt_pose_from_gt_command_core(trigger_source, trigger_reason)
            return

        self._begin_global_recovery_core(trigger_source, trigger_reason)

    def clear_saved_navigation_resume_state(self):
        self.saved_navigation_goal = None
        self.saved_navigation_goal_source = 'NONE'
        self.saved_navigation_was_active = False
        self.navigation_resume_pending = False
        self.navigation_resume_send_in_flight = False
        self.navigation_resume_goal_handle = None
        self.navigation_resume_result_future = None
        self.navigation_resume_attempt_count = 0
        self.navigation_resume_retry_start_time_sec = None

    def schedule_navigation_resume_after_recovery(self):
        if not self.resume_navigation_after_recovery:
            self.get_logger().info(
                'Navigation auto-resume is disabled; the saved goal will not be resent.'
            )
            self.clear_saved_navigation_resume_state()
            return

        if not self.saved_navigation_was_active:
            return

        if self.saved_navigation_goal is None:
            self.get_logger().error(
                'Localization recovered, but an active navigation goal was not captured '
                'before preemption. Navigation cannot be resumed automatically.'
            )
            self.clear_saved_navigation_resume_state()
            return

        self.navigation_resume_pending = True
        self.navigation_resume_send_in_flight = False
        self.navigation_resume_attempt_count = 0
        self.navigation_resume_retry_start_time_sec = None
        self.get_logger().warn('==========================================')
        self.get_logger().warn('LOCALIZATION RECOVERED — NAVIGATION RESUME SCHEDULED')
        self.get_logger().warn(
            f'Saved goal source: {self.saved_navigation_goal_source}'
        )
        self.get_logger().warn('The saved NavigateToPose goal will now be resent automatically.')
        self.get_logger().warn('==========================================')

    def try_resume_saved_navigation(self):
        if not self.navigation_resume_pending:
            return
        if self.navigation_resume_send_in_flight:
            return

        now = self.now_sec()
        if self.navigation_resume_retry_start_time_sec is not None:
            if (
                now - self.navigation_resume_retry_start_time_sec
                < self.navigation_resume_retry_delay_sec
            ):
                return
            self.navigation_resume_retry_start_time_sec = None

        if self.navigation_active:
            self.get_logger().warn(
                'A NavigateToPose goal is already active before saved-goal resume. '
                'Assuming a newer user/mission goal has taken priority; discarding the old saved goal.'
            )
            self.clear_saved_navigation_resume_state()
            return

        if self.saved_navigation_goal is None:
            self.clear_saved_navigation_resume_state()
            return

        if not self.navigate_to_pose_client.server_is_ready():
            if (
                self.last_navigation_log_time_sec is None
                or now - self.last_navigation_log_time_sec
                >= self.navigation_log_interval_sec
            ):
                self.get_logger().warn(
                    f'Waiting for {self.navigate_to_pose_action_name} action server before resuming navigation.'
                )
                self.last_navigation_log_time_sec = now
            return

        self.navigation_resume_attempt_count += 1
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.copy_pose_stamped(self.saved_navigation_goal)
        goal_msg.behavior_tree = ''

        self.navigation_resume_send_in_flight = True
        self.get_logger().warn(
            'Resending saved NavigateToPose goal after localization recovery '
            f'(attempt {self.navigation_resume_attempt_count}/'
            f'{self.navigation_resume_max_attempts}).'
        )
        future = self.navigate_to_pose_client.send_goal_async(goal_msg)
        future.add_done_callback(self.navigation_resume_goal_response_callback)

    def navigation_resume_goal_response_callback(self, future):
        self.navigation_resume_send_in_flight = False
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Failed to resend saved NavigateToPose goal: {exc}')
            self.handle_navigation_resume_send_failure()
            return

        if not goal_handle.accepted:
            self.get_logger().error('Resumed NavigateToPose goal was rejected.')
            self.handle_navigation_resume_send_failure()
            return

        self.navigation_resume_goal_handle = goal_handle
        self.navigation_resume_result_future = goal_handle.get_result_async()
        self.navigation_resume_result_future.add_done_callback(
            self.navigation_resume_result_callback
        )
        self.navigation_resume_pending = False

        pose = self.saved_navigation_goal
        self.get_logger().warn('==========================================')
        self.get_logger().warn('NAVIGATION RESUMED AUTOMATICALLY')
        if pose is not None:
            self.get_logger().warn(
                f'Resumed goal: frame={pose.header.frame_id}, '
                f'x={pose.pose.position.x:.4f}, y={pose.pose.position.y:.4f}'
            )
        self.get_logger().warn('==========================================')

        # The action server owns the goal now. Clear the recovery-side saved copy
        # so it cannot accidentally be resent twice.
        self.saved_navigation_goal = None
        self.saved_navigation_goal_source = 'NONE'
        self.saved_navigation_was_active = False
        self.navigation_resume_attempt_count = 0
        self.navigation_resume_retry_start_time_sec = None

    def handle_navigation_resume_send_failure(self):
        if self.navigation_resume_attempt_count >= self.navigation_resume_max_attempts:
            self.get_logger().error(
                'Localization is healthy, but automatic navigation resume failed after '
                f'{self.navigation_resume_max_attempts} attempts. The robot remains localized and stopped.'
            )
            self.clear_saved_navigation_resume_state()
            return

        self.navigation_resume_retry_start_time_sec = self.now_sec()
        self.navigation_resume_pending = True
        self.get_logger().warn(
            'Will retry saved NavigateToPose goal in '
            f'{self.navigation_resume_retry_delay_sec:.2f} simulation seconds.'
        )

    def navigation_resume_result_callback(self, future):
        try:
            wrapped_result = future.result()
            status = int(wrapped_result.status)
        except Exception as exc:
            self.get_logger().error(f'Could not read resumed navigation result: {exc}')
            self.navigation_resume_goal_handle = None
            self.navigation_resume_result_future = None
            return

        self.navigation_resume_goal_handle = None
        self.navigation_resume_result_future = None

        status_names = {
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
        }
        status_name = status_names.get(status, str(status))
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Automatically resumed navigation reached the saved goal successfully.')
        else:
            self.get_logger().warn(
                f'Automatically resumed navigation finished with status={status_name}. '
                'Localization remains READY; normal Nav2 mission logic may decide the next action.'
            )

    def initialpose_callback(self, msg: PoseWithCovarianceStamped):
        now = self.now_sec()

        # Ignore exactly the internally published GT-fallback seed so this node
        # does not accidentally switch itself back into MANUAL_INITIALPOSE mode.
        if (
            self.internal_initialpose_signature is not None
            and self.internal_initialpose_ignore_until_sec is not None
            and now <= self.internal_initialpose_ignore_until_sec
        ):
            pose = msg.pose.pose
            msg_yaw = self.quaternion_to_yaw(
                float(pose.orientation.x),
                float(pose.orientation.y),
                float(pose.orientation.z),
                float(pose.orientation.w),
            )
            sig_x, sig_y, sig_yaw = self.internal_initialpose_signature
            if (
                abs(float(pose.position.x) - sig_x) <= 1.0e-6
                and abs(float(pose.position.y) - sig_y) <= 1.0e-6
                and abs(self.normalize_angle(msg_yaw - sig_yaw)) <= 1.0e-6
            ):
                self.internal_initialpose_signature = None
                self.internal_initialpose_ignore_until_sec = None
                self.get_logger().info(
                    'Internal supervisor-generated GT /initialpose was observed; '
                    'not switching to MANUAL_INITIALPOSE mode.'
                )
                return

        self.get_logger().info('New /initialpose detected from RViz.')
        self.get_logger().info('Starting automatic localization refinement in MANUAL_INITIALPOSE mode.')
        self.recovery_mode = self.MODE_MANUAL
        self.global_recovery_attempt_count = 0
        self.global_reinit_wait_start_time_sec = None
        self.global_reinit_settle_start_time_sec = None
        self.global_retry_start_time_sec = None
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
        self.global_recovery_attempt_count = 0
        self.global_reinit_wait_start_time_sec: Optional[float] = None
        self.global_reinit_settle_start_time_sec: Optional[float] = None
        self.global_retry_start_time_sec: Optional[float] = None
        self.global_reinit_future = None
        self.gt_fallback_wait_start_time_sec = None
        self.gt_fallback_settle_start_time_sec = None
        self.gt_fallback_trigger_reason = None
        self.reset_scan_validation_data()
        if self.spin_goal_handle is not None:
            self.get_logger().warn('A spin is already active. Cancelling it before processing the new initial pose.')
            self.pending_restart_after_cancel = True
            self.request_cancel_spin(success=False)
            return
        self.begin_settling()

    def recovery_is_active(self) -> bool:
        active_states = {
            self.STATE_SETTLING,
            self.STATE_WAITING_FOR_GLOBAL_REINIT_SERVICE,
            self.STATE_CALLING_GLOBAL_REINIT,
            self.STATE_SETTLING_AFTER_GLOBAL_REINIT,
            self.STATE_WAITING_TO_RETRY_GLOBAL,
            self.STATE_WAITING_FOR_GT_FALLBACK_DATA,
            self.STATE_SETTLING_AFTER_GT_INITIALPOSE,
            self.STATE_WAITING_FOR_NAV_GOAL_CAPTURE,
            self.STATE_WAITING_FOR_NAV_CANCEL,
            self.STATE_WAITING_FOR_SPIN_SERVER,
            self.STATE_WAITING_TO_RETRY_SPIN,
            self.STATE_SENDING_SPIN_GOAL,
            self.STATE_SPINNING,
            self.STATE_STOPPING,
            self.STATE_WAITING_FOR_STOP,
            self.STATE_POST_STOP_SETTLING,
            self.STATE_VERIFYING,
        }
        return self.state in active_states or self.spin_goal_handle is not None

    def begin_global_recovery(self, trigger_source: str, trigger_reason: str):
        """Enter global recovery, preempting active navigation first when needed."""
        if (
            self.cancel_navigation_before_recovery
            and self.navigation_active
        ):
            self.begin_navigation_preemption_for_recovery(
                trigger_source=trigger_source,
                trigger_reason=trigger_reason,
            )
            return

        self._begin_global_recovery_core(trigger_source, trigger_reason)

    def _begin_global_recovery_core(self, trigger_source: str, trigger_reason: str):
        """Start localization recovery after navigation motion ownership is safe."""
        self.global_recovery_trigger_source = str(trigger_source)
        self.global_recovery_trigger_reason = str(trigger_reason)

        # A manual/service/auto-health recovery may start while an abort diagnosis
        # flag is still pending. Stop the classifier, but preserve any saved aborted
        # goal so it can still be resumed after successful localization recovery.
        if self.abort_health_check_pending:
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=False
            )

        self.get_logger().warn('==========================================')
        self.get_logger().warn('GLOBAL LOCALIZATION RECOVERY REQUESTED')
        self.get_logger().warn(f'Trigger source: {self.global_recovery_trigger_source}')
        self.get_logger().warn(f'Trigger reason: {self.global_recovery_trigger_reason}')
        self.get_logger().warn(
            'AMCL will be globally reinitialized. The robot will run a full Nav2 spin, '
            'then strict stationary validation will accept or reject the converged hypothesis. '
            'If all probabilistic attempts fail, the simulation-only Gazebo GT fallback will run.'
        )
        self.get_logger().warn('==========================================')

        self.recovery_mode = self.MODE_GLOBAL
        self.publish_ready(False)
        self.global_recovery_attempt_count = 0
        self.global_reinit_wait_start_time_sec = None
        self.global_reinit_settle_start_time_sec = None
        self.global_retry_start_time_sec = None
        self.global_reinit_future = None
        self.gt_fallback_wait_start_time_sec = None
        self.gt_fallback_settle_start_time_sec = None
        self.gt_fallback_trigger_reason = None
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.auto_health_bad_check_count = 0
        self.last_auto_health_scan_time_sec = self.latest_scan_receive_time_sec
        self.reset_scan_validation_data()

        self.prepare_global_reinitialization()

    def start_global_recovery_callback(self, request, response):
        del request

        if self.recovery_is_active():
            response.success = False
            response.message = (
                f'Localization recovery is already active. '
                f'mode={self.recovery_mode}, state={self.state}'
            )
            return response

        self.begin_global_recovery(
            trigger_source='SERVICE_OR_LLM',
            trigger_reason='Explicit global localization recovery request.',
        )

        response.success = True
        response.message = (
            'Global localization recovery started. '
            f'Max AMCL attempts={self.max_global_recovery_attempts}; '
            f'GT fallback enabled={self.enable_gt_fallback}.'
        )
        return response

    def set_2d_pose_from_gt_callback(self, request, response):
        """High-level trusted 2D-pose command for future Mission Manager / LLM use.

        The caller does not provide x/y/yaw. The supervisor uses the latest fresh
        Gazebo ground-truth pose, transforms it into the Nav2 map frame using
        T_map_world, publishes /initialpose, then runs the same proven full-spin,
        physical-stop, and strict stationary-validation pipeline.
        """
        del request

        if self.recovery_is_active():
            response.success = False
            response.message = (
                'Localization recovery is already active. '
                f'mode={self.recovery_mode}, state={self.state}'
            )
            return response

        if not self.map_received:
            response.success = False
            response.message = (
                'Cannot set 2D pose from Gazebo GT because /map has not been received yet.'
            )
            return response

        if (
            self.latest_ground_truth_pose is None
            or self.latest_ground_truth_receive_time_sec is None
            or not self.is_recent(self.latest_ground_truth_receive_time_sec)
        ):
            response.success = False
            response.message = (
                'Cannot set 2D pose from Gazebo GT because fresh '
                '/omokai/robot_ground_truth_pose data is not available.'
            )
            return response

        self.begin_gt_pose_from_gt_command(
            trigger_source='SERVICE_OR_LLM_SET_2D_POSE_FROM_GT',
            trigger_reason=(
                'Explicit trusted 2D pose request: use fresh Gazebo GT, transform '
                'world -> map, publish /initialpose, then run full refinement and strict validation.'
            ),
        )

        response.success = True
        if self.navigation_active and self.cancel_navigation_before_recovery:
            response.message = (
                'Trusted GT 2D-pose localization started. Active NavigateToPose will be '
                'saved and canceled first, then resumed after successful localization.'
            )
        else:
            response.message = (
                'Trusted GT 2D-pose localization started. The supervisor will publish '
                '/initialpose from fresh Gazebo GT and run full strict refinement.'
            )
        return response

    def begin_gt_pose_from_gt_command(self, trigger_source: str, trigger_reason: str):
        """Start trusted GT 2D-pose initialization, preempting navigation when needed."""
        if (
            self.cancel_navigation_before_recovery
            and self.navigation_active
        ):
            self.begin_navigation_preemption_for_recovery(
                trigger_source=trigger_source,
                trigger_reason=trigger_reason,
                post_cancel_action=self.PENDING_ACTION_GT_POSE_COMMAND,
            )
            return

        self._start_gt_pose_from_gt_command_core(trigger_source, trigger_reason)

    def _start_gt_pose_from_gt_command_core(self, trigger_source: str, trigger_reason: str):
        """Publish trusted GT /initialpose and enter the normal full refinement pipeline."""
        if not self.map_received:
            self.fail_recovery(
                'Trusted GT 2D-pose command cannot continue because /map is unavailable.'
            )
            return

        if (
            self.latest_ground_truth_pose is None
            or self.latest_ground_truth_receive_time_sec is None
            or not self.is_recent(self.latest_ground_truth_receive_time_sec)
        ):
            self.fail_recovery(
                'Trusted GT 2D-pose command cannot continue because fresh '
                '/omokai/robot_ground_truth_pose data is unavailable.'
            )
            return

        gt_map_pose = self.transform_ground_truth_to_map_pose()
        if gt_map_pose is None:
            self.fail_recovery(
                'Trusted GT 2D-pose command could not transform Gazebo ground truth into map frame.'
            )
            return

        now = self.now_sec()
        gt_yaw = self.quaternion_to_yaw(
            float(gt_map_pose.orientation.x),
            float(gt_map_pose.orientation.y),
            float(gt_map_pose.orientation.z),
            float(gt_map_pose.orientation.w),
        )

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose = gt_map_pose
        msg.pose.covariance = [0.0] * 36
        msg.pose.covariance[0] = self.gt_fallback_xy_std ** 2
        msg.pose.covariance[7] = self.gt_fallback_xy_std ** 2
        msg.pose.covariance[35] = self.gt_fallback_yaw_std ** 2

        # Prevent our own published /initialpose from being interpreted as a new
        # external RViz/manual initial-pose request.
        self.internal_initialpose_signature = (
            float(gt_map_pose.position.x),
            float(gt_map_pose.position.y),
            gt_yaw,
        )
        self.internal_initialpose_ignore_until_sec = now + 2.0

        self.recovery_mode = self.MODE_GT_POSE_COMMAND
        self.global_recovery_trigger_source = str(trigger_source)
        self.global_recovery_trigger_reason = str(trigger_reason)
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
        self.global_recovery_attempt_count = 0
        self.global_reinit_wait_start_time_sec = None
        self.global_reinit_settle_start_time_sec = None
        self.global_retry_start_time_sec = None
        self.global_reinit_future = None
        self.gt_fallback_wait_start_time_sec = None
        self.gt_fallback_settle_start_time_sec = None
        self.gt_fallback_trigger_reason = None
        self.auto_health_bad_check_count = 0
        self.last_auto_health_scan_time_sec = self.latest_scan_receive_time_sec
        self.reset_scan_validation_data()

        if self.abort_health_check_pending:
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=False
            )

        self.initialpose_pub.publish(msg)

        self.get_logger().warn('==========================================')
        self.get_logger().warn('TRUSTED GAZEBO GT 2D POSE ESTIMATE PUBLISHED')
        self.get_logger().warn(f'Trigger source: {trigger_source}')
        self.get_logger().warn(f'Trigger reason: {trigger_reason}')
        self.get_logger().warn(
            f'map pose: x={gt_map_pose.position.x:.4f} m, '
            f'y={gt_map_pose.position.y:.4f} m, '
            f'yaw={gt_yaw:.6f} rad ({math.degrees(gt_yaw):.2f} deg)'
        )
        self.get_logger().warn(
            'The pose came from fresh Gazebo ground truth transformed with T_map_world. '
            'AMCL will now receive the same proven full-spin and strict stationary-validation pipeline.'
        )
        self.get_logger().warn('==========================================')

        self.begin_settling()

    def evaluate_ready_health_and_maybe_trigger_recovery(self):
        """Continuously monitor an already-accepted localization and auto-trigger global recovery.

        In simulation, fresh Gazebo GT is treated as the strongest independent signal.
        When fresh GT is unavailable or explicitly disabled, scan-map geometry becomes
        the trigger source. Each new scan is evaluated only once, and several
        consecutive unhealthy scans are required before recovery starts.
        """
        if not self.auto_health_monitor_enabled:
            return
        if self.state != self.STATE_READY or not self.localization_ready:
            return
        if self.abort_health_check_pending:
            # Abort-aware diagnosis owns the localization decision until it reaches
            # HEALTHY, UNHEALTHY, or timeout. This prevents two recovery triggers
            # from racing on the same evidence.
            return

        now = self.now_sec()
        if (
            self.auto_health_monitor_resume_time_sec is not None
            and now < self.auto_health_monitor_resume_time_sec
        ):
            return

        # Do not count the same scan multiple times at the control-loop rate.
        if self.latest_scan_receive_time_sec is None:
            return
        if (
            self.last_auto_health_scan_time_sec is not None
            and self.latest_scan_receive_time_sec <= self.last_auto_health_scan_time_sec
        ):
            return
        self.last_auto_health_scan_time_sec = self.latest_scan_receive_time_sec

        if not self.is_recent(self.latest_scan_receive_time_sec):
            return
        if (
            self.latest_scan_match_ratio is None
            or self.latest_scan_mean_obstacle_distance is None
        ):
            return

        scan_bad = (
            self.latest_scan_match_ratio < self.auto_health_scan_match_ratio_min
            and self.latest_scan_mean_obstacle_distance
            > self.auto_health_scan_mean_obstacle_distance_max
        )

        gt_fresh = (
            self.auto_health_use_ground_truth_when_available
            and self.latest_gt_position_error is not None
            and self.latest_gt_yaw_error is not None
            and self.latest_ground_truth_receive_time_sec is not None
            and self.is_recent(self.latest_ground_truth_receive_time_sec)
        )
        gt_bad = False
        if gt_fresh:
            gt_bad = (
                self.latest_gt_position_error > self.auto_health_gt_position_error_max
                or self.latest_gt_yaw_error > self.auto_health_gt_yaw_error_max
            )

        # In Gazebo, fresh GT is the independent arbiter and avoids false triggers
        # from temporary dynamic obstacles. Without fresh GT, fall back to scan geometry.
        unhealthy = gt_bad if gt_fresh else scan_bad

        evidence = (
            f'scan_match={self.latest_scan_match_ratio:.4f}, '
            f'scan_mean_dist={self.latest_scan_mean_obstacle_distance:.4f} m'
        )
        if gt_fresh:
            evidence += (
                f', gt_pos={self.latest_gt_position_error:.4f} m, '
                f'gt_yaw={self.latest_gt_yaw_error:.4f} rad'
            )

        if unhealthy:
            self.auto_health_bad_check_count += 1
            if (
                self.last_auto_health_log_time_sec is None
                or now - self.last_auto_health_log_time_sec
                >= self.auto_health_log_interval_sec
            ):
                self.get_logger().warn(
                    'AUTO HEALTH MONITOR | UNHEALTHY | '
                    f'bad={self.auto_health_bad_check_count}/'
                    f'{self.auto_health_bad_checks_required} | {evidence}'
                )
                self.last_auto_health_log_time_sec = now
        else:
            if self.auto_health_bad_check_count > 0:
                self.get_logger().info(
                    'AUTO HEALTH MONITOR | RECOVERED BEFORE TRIGGER | '
                    f'bad counter reset from {self.auto_health_bad_check_count} to 0 | '
                    f'{evidence}'
                )
            elif (
                self.last_auto_health_log_time_sec is None
                or now - self.last_auto_health_log_time_sec
                >= self.auto_health_log_interval_sec
            ):
                # Periodic heartbeat so it is visible in the terminal that READY-state
                # health monitoring is actually receiving and evaluating fresh scans.
                self.get_logger().info(
                    'AUTO HEALTH MONITOR | HEALTHY | '
                    f'bad=0/{self.auto_health_bad_checks_required} | {evidence}'
                )
                self.last_auto_health_log_time_sec = now
            self.auto_health_bad_check_count = 0

        if self.auto_health_bad_check_count < self.auto_health_bad_checks_required:
            return

        reason = (
            'Persistent localization-health failure detected for '
            f'{self.auto_health_bad_check_count} consecutive fresh scans. {evidence}. '
            f'GT arbitration used={gt_fresh}.'
        )
        self.get_logger().error('==========================================')
        self.get_logger().error('AUTOMATIC GHOSTING / LOCALIZATION FAILURE DETECTED')
        self.get_logger().error(reason)
        self.get_logger().error('Starting the proven global recovery pipeline automatically.')
        self.get_logger().error('==========================================')

        self.begin_global_recovery(
            trigger_source='AUTO_HEALTH_MONITOR',
            trigger_reason=reason,
        )

    def prepare_global_reinitialization(self):
        if self.recovery_mode != self.MODE_GLOBAL:
            self.fail_recovery('Global reinitialization requested while recovery mode is not GLOBAL_RECOVERY')
            return

        if self.global_recovery_attempt_count >= self.max_global_recovery_attempts:
            self.start_gt_fallback(
                'Global localization recovery exhausted all '
                f'{self.max_global_recovery_attempts} probabilistic AMCL attempts '
                'without a valid localization.'
            )
            return

        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.spin_retry_start_time_sec = None
        self.global_retry_start_time_sec = None
        self.global_reinit_settle_start_time_sec = None
        self.reset_scan_validation_data()

        if not self.global_reinit_client.service_is_ready():
            self.global_reinit_wait_start_time_sec = self.now_sec()
            self.publish_state(self.STATE_WAITING_FOR_GLOBAL_REINIT_SERVICE)
            self.get_logger().warn(
                'Waiting for /reinitialize_global_localization service before starting '
                f'global recovery attempt {self.global_recovery_attempt_count + 1}/'
                f'{self.max_global_recovery_attempts}...'
            )
            return

        self.call_global_reinitialize_service()

    def call_global_reinitialize_service(self):
        if not self.global_reinit_client.service_is_ready():
            if self.global_reinit_wait_start_time_sec is None:
                self.global_reinit_wait_start_time_sec = self.now_sec()
            self.publish_state(self.STATE_WAITING_FOR_GLOBAL_REINIT_SERVICE)
            return

        self.global_recovery_attempt_count += 1
        self.global_reinit_wait_start_time_sec = None
        self.recovery_start_time_sec = self.now_sec()
        self.reset_scan_validation_data()
        self.publish_ready(False)
        self.publish_state(self.STATE_CALLING_GLOBAL_REINIT)

        self.get_logger().warn(
            'GLOBAL RECOVERY ATTEMPT '
            f'{self.global_recovery_attempt_count}/{self.max_global_recovery_attempts}: '
            'calling /reinitialize_global_localization'
        )

        self.global_reinit_future = self.global_reinit_client.call_async(Empty.Request())
        self.global_reinit_future.add_done_callback(self.global_reinit_response_callback)

    def global_reinit_response_callback(self, future):
        if self.recovery_mode != self.MODE_GLOBAL:
            self.get_logger().warn(
                'Ignoring a late /reinitialize_global_localization response because '
                'global recovery is no longer the active mode.'
            )
            return

        try:
            future.result()
        except Exception as exc:
            self.fail_recovery(
                'Failed to call /reinitialize_global_localization on '
                f'global attempt {self.global_recovery_attempt_count}: {exc}'
            )
            return

        self.recovery_start_time_sec = self.now_sec()
        self.global_reinit_settle_start_time_sec = self.now_sec()
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.reset_scan_validation_data()
        self.publish_state(self.STATE_SETTLING_AFTER_GLOBAL_REINIT)

        self.get_logger().warn(
            'AMCL global reinitialization completed for attempt '
            f'{self.global_recovery_attempt_count}/{self.max_global_recovery_attempts}. '
            f'Waiting {self.global_reinit_settle_delay_sec:.2f} simulation seconds '
            'before starting the full localization spin.'
        )

    def schedule_global_retry(self, reason: str):
        if self.recovery_mode != self.MODE_GLOBAL:
            self.fail_recovery(reason)
            return

        if self.global_recovery_attempt_count >= self.max_global_recovery_attempts:
            self.start_gt_fallback(
                f'{reason}. Global localization recovery exhausted all '
                f'{self.max_global_recovery_attempts} probabilistic AMCL attempts.'
            )
            return

        self.publish_ready(False)
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.spin_retry_start_time_sec = None
        self.global_retry_start_time_sec = self.now_sec()
        self.reset_scan_validation_data()
        self.publish_state(self.STATE_WAITING_TO_RETRY_GLOBAL)

        next_attempt = self.global_recovery_attempt_count + 1
        self.get_logger().warn('==========================================')
        self.get_logger().warn('GLOBAL LOCALIZATION HYPOTHESIS REJECTED')
        self.get_logger().warn(reason)
        self.get_logger().warn(
            f'Will globally reinitialize and retry in {self.global_retry_delay_sec:.2f} '
            f'simulation seconds (next attempt {next_attempt}/{self.max_global_recovery_attempts}).'
        )
        self.get_logger().warn('==========================================')

    def transform_ground_truth_to_map_pose(self) -> Optional[Pose]:
        """Transform Gazebo world-frame GT pose into Nav2 map frame using T_map_world."""
        if self.latest_ground_truth_pose is None:
            return None

        gt = self.latest_ground_truth_pose
        world_x = float(gt.position.x)
        world_y = float(gt.position.y)
        world_yaw = self.quaternion_to_yaw(
            float(gt.orientation.x),
            float(gt.orientation.y),
            float(gt.orientation.z),
            float(gt.orientation.w),
        )

        c = math.cos(self.map_from_world_yaw)
        s = math.sin(self.map_from_world_yaw)

        map_x = self.map_from_world_x + c * world_x - s * world_y
        map_y = self.map_from_world_y + s * world_x + c * world_y
        map_yaw = self.normalize_angle(world_yaw + self.map_from_world_yaw)

        qz, qw = self.yaw_to_quaternion_z_w(map_yaw)

        pose = Pose()
        pose.position.x = map_x
        pose.position.y = map_y
        pose.position.z = 0.0
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def start_gt_fallback(self, reason: str):
        """Start the bounded simulation-only deterministic fallback."""
        if not self.enable_gt_fallback:
            self.fail_recovery(
                f'{reason} GT fallback is disabled, so no deterministic simulation fallback is available.'
            )
            return

        self.recovery_mode = self.MODE_GT_FALLBACK
        self.publish_ready(False)
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.spin_retry_start_time_sec = None
        self.gt_fallback_trigger_reason = reason
        self.gt_fallback_wait_start_time_sec = self.now_sec()
        self.gt_fallback_settle_start_time_sec = None
        self.recovery_start_time_sec = self.now_sec()
        self.reset_scan_validation_data()
        self.publish_state(self.STATE_WAITING_FOR_GT_FALLBACK_DATA)

        self.get_logger().error('==========================================')
        self.get_logger().error('ALL PROBABILISTIC GLOBAL AMCL ATTEMPTS FAILED')
        self.get_logger().error(reason)
        self.get_logger().warn('Starting SIMULATION-ONLY GAZEBO GT FALLBACK.')
        self.get_logger().warn(
            'The supervisor will transform /omokai/robot_ground_truth_pose into map frame, '
            'publish one trusted /initialpose to AMCL, run a full slow 360-degree spin, '
            'then require the same strict stationary scan-map validation.'
        )
        self.get_logger().warn(
            'This fallback is deterministic only when T_map_world is configured correctly. '
            'A bad calibration will be rejected by the final validators.'
        )
        self.get_logger().error('==========================================')

    def publish_gt_fallback_initialpose(self):
        gt_map_pose = self.transform_ground_truth_to_map_pose()
        if gt_map_pose is None:
            return

        now = self.now_sec()
        gt_yaw = self.quaternion_to_yaw(
            float(gt_map_pose.orientation.x),
            float(gt_map_pose.orientation.y),
            float(gt_map_pose.orientation.z),
            float(gt_map_pose.orientation.w),
        )

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose = gt_map_pose
        msg.pose.covariance = [0.0] * 36
        msg.pose.covariance[0] = self.gt_fallback_xy_std ** 2
        msg.pose.covariance[7] = self.gt_fallback_xy_std ** 2
        msg.pose.covariance[35] = self.gt_fallback_yaw_std ** 2

        self.internal_initialpose_signature = (
            float(gt_map_pose.position.x),
            float(gt_map_pose.position.y),
            gt_yaw,
        )
        self.internal_initialpose_ignore_until_sec = now + 2.0

        self.recovery_start_time_sec = now
        self.gt_fallback_wait_start_time_sec = None
        self.gt_fallback_settle_start_time_sec = now
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.reset_scan_validation_data()
        self.publish_ready(False)
        self.publish_state(self.STATE_SETTLING_AFTER_GT_INITIALPOSE)

        self.initialpose_pub.publish(msg)

        self.get_logger().warn('==========================================')
        self.get_logger().warn('GAZEBO GT FALLBACK INITIAL POSE PUBLISHED')
        self.get_logger().warn(
            f'map pose: x={gt_map_pose.position.x:.4f} m, '
            f'y={gt_map_pose.position.y:.4f} m, '
            f'yaw={gt_yaw:.6f} rad ({math.degrees(gt_yaw):.2f} deg)'
        )
        self.get_logger().warn(
            f'covariance seed: xy_std={self.gt_fallback_xy_std:.3f} m, '
            f'yaw_std={self.gt_fallback_yaw_std:.3f} rad'
        )
        self.get_logger().warn(
            f'Waiting {self.gt_fallback_settle_delay_sec:.2f} simulation seconds '
            'for AMCL to accept the trusted GT seed before the full refinement spin.'
        )
        self.get_logger().warn('==========================================')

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
        # Keep scoring scans not only during localization recovery, but also while
        # localization is READY. The automatic health monitor runs in STATE_READY
        # and needs continuously refreshed scan-map metrics to detect ghosting.
        if self.state not in (
            self.STATE_SPINNING,
            self.STATE_VERIFYING,
            self.STATE_READY,
        ):
            return
        if not self.map_received:
            return
        self.pending_scans.append(msg)

    def process_pending_scan(self):
        # STATE_READY must remain enabled here for the same reason as scan_callback:
        # without fresh scored scans, evaluate_ready_health_and_maybe_trigger_recovery()
        # never receives a new health sample and therefore cannot auto-trigger.
        if self.state not in (
            self.STATE_SPINNING,
            self.STATE_VERIFYING,
            self.STATE_READY,
        ):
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
        gt_pose = self.transform_ground_truth_to_map_pose()
        if gt_pose is None:
            return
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
        reason = f'Spin ended unexpectedly. Action status={status_text}'
        if self.recovery_mode == self.MODE_GLOBAL:
            self.schedule_global_retry(reason)
        else:
            self.fail_recovery(reason)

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
        self.auto_health_bad_check_count = 0
        if self.abort_health_check_pending:
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=False
            )
        self.last_auto_health_scan_time_sec = self.latest_scan_receive_time_sec
        self.auto_health_monitor_resume_time_sec = (
            self.now_sec() + self.auto_health_cooldown_sec
        )
        self.publish_state(self.STATE_READY)
        self.publish_ready(True)
        self.get_logger().info('==========================================')
        self.get_logger().info('LOCALIZATION ACCEPTED')
        self.get_logger().info('Acceptance was made only after physical stop and fresh stationary scan validation.')
        self.get_logger().info(f'Recovery mode: {self.recovery_mode}')
        if self.recovery_mode == self.MODE_GLOBAL:
            self.get_logger().info(
                'Global recovery accepted on attempt '
                f'{self.global_recovery_attempt_count}/{self.max_global_recovery_attempts}'
            )
        elif self.recovery_mode == self.MODE_GT_FALLBACK:
            self.get_logger().info(
                'Simulation-only Gazebo GT fallback accepted after all '
                f'{self.max_global_recovery_attempts} probabilistic AMCL attempts failed.'
            )
            self.get_logger().info(
                'Accepted GT fallback T_map_world: '
                f'x={self.map_from_world_x:.4f} m, '
                f'y={self.map_from_world_y:.4f} m, '
                f'yaw={self.map_from_world_yaw:.6f} rad'
            )
        elif self.recovery_mode == self.MODE_GT_POSE_COMMAND:
            self.get_logger().info(
                'Trusted Gazebo-GT 2D pose command accepted after full refinement '
                'and strict stationary validation.'
            )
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
        if self.global_recovery_trigger_source != 'NONE':
            self.get_logger().info(
                'Most recent global-recovery trigger source: '
                f'{self.global_recovery_trigger_source}'
            )
        if self.auto_health_monitor_enabled:
            self.get_logger().info(
                'Automatic health monitoring will resume after '
                f'{self.auto_health_cooldown_sec:.2f} simulation seconds.'
            )
        self.get_logger().info('==========================================')

        self.schedule_navigation_resume_after_recovery()

    def fail_recovery(self, reason: str):
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_retry_start_time_sec = None
        if self.abort_health_check_pending:
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=False
            )
        self.publish_state(self.STATE_FAILED)
        self.publish_ready(False)
        self.get_logger().error('==========================================')
        self.get_logger().error('LOCALIZATION NOT ACCEPTED')
        self.get_logger().error(f'Recovery mode: {self.recovery_mode}')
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
        global_attempt_text = (
            f'{self.global_recovery_attempt_count}/{self.max_global_recovery_attempts}'
            if self.recovery_mode in (self.MODE_GLOBAL, self.MODE_GT_FALLBACK)
            else 'N/A'
        )
        self.get_logger().info(
            f'AUTO LOCALIZATION | {status} | mode={self.recovery_mode} | '
            f'global_attempt={global_attempt_text} | state={self.state} | '
            f'stable={self.stable_check_count}/{self.stable_checks_required} | '
            f'particle_pos={fmt(self.latest_particle_position_spread)} m | '
            f'particle_yaw={fmt(self.latest_particle_yaw_spread)} rad | '
            f'amcl_pos_std={fmt(self.latest_amcl_position_std)} m | '
            f'amcl_yaw_std={fmt(self.latest_amcl_yaw_std)} rad | '
            f'gt_pos={fmt(self.latest_gt_position_error)} m | '
            f'gt_yaw={fmt(self.latest_gt_yaw_error)} rad | '
            f'scan_match={fmt(self.latest_scan_match_ratio)} | '
            f'scan_mean_dist={fmt(self.latest_scan_mean_obstacle_distance)} m | '
            f'failures=[{failure_text}]'
        )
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
        if self.state == self.STATE_READY:
            self.try_resume_saved_navigation()
            self.evaluate_abort_health_check_and_maybe_recover()
            self.evaluate_ready_health_and_maybe_trigger_recovery()
            return
        if self.state in (self.STATE_IDLE, self.STATE_FAILED):
            return

        if self.state == self.STATE_WAITING_FOR_NAV_GOAL_CAPTURE:
            if not self.navigation_active:
                self.get_logger().warn(
                    'Navigation ended before recovery cancellation was needed. '
                    'Starting localization recovery without a resumable active goal.'
                )
                self.finish_navigation_preemption_and_start_global_recovery()
                return

            if self.capture_navigation_goal_for_recovery():
                self.request_navigation_cancel()
                return

            if self.navigation_goal_capture_start_time_sec is None:
                self.navigation_goal_capture_start_time_sec = self.now_sec()
                return

            elapsed = self.now_sec() - self.navigation_goal_capture_start_time_sec
            if elapsed >= self.navigation_goal_capture_timeout_sec:
                self.get_logger().error(
                    'Active navigation goal capture timed out. Recovery will still cancel '
                    'navigation and proceed safely, but automatic resume will not be possible '
                    'for this recovery cycle.'
                )
                self.saved_navigation_goal = None
                self.saved_navigation_goal_source = 'NONE'
                self.request_navigation_cancel()
            return

        if self.state == self.STATE_WAITING_FOR_NAV_CANCEL:
            if not self.navigation_active:
                self.finish_navigation_preemption_and_start_global_recovery()
                return

            self.try_send_navigation_cancel_request()

            if self.navigation_cancel_start_time_sec is None:
                self.navigation_cancel_start_time_sec = self.now_sec()
                return

            elapsed = self.now_sec() - self.navigation_cancel_start_time_sec
            if elapsed >= self.navigation_cancel_timeout_sec:
                self.fail_recovery(
                    'Could not confirm NavigateToPose cancellation within '
                    f'{self.navigation_cancel_timeout_sec:.2f} simulation seconds. '
                    'Localization recovery will not spin while navigation may still own robot motion.'
                )
            return

        if self.state == self.STATE_WAITING_FOR_GT_FALLBACK_DATA:
            gt_is_ready = (
                self.latest_ground_truth_pose is not None
                and self.latest_ground_truth_receive_time_sec is not None
                and self.is_recent(self.latest_ground_truth_receive_time_sec)
                and self.map_received
            )
            if gt_is_ready:
                self.publish_gt_fallback_initialpose()
                return

            if self.gt_fallback_wait_start_time_sec is None:
                self.gt_fallback_wait_start_time_sec = self.now_sec()
                return

            waited = self.now_sec() - self.gt_fallback_wait_start_time_sec
            if waited >= self.gt_fallback_wait_timeout_sec:
                self.fail_recovery(
                    'Gazebo GT fallback could not start because fresh ground-truth data '
                    f'and /map were not both available within {self.gt_fallback_wait_timeout_sec:.2f} '
                    'simulation seconds.'
                )
            return

        if self.state == self.STATE_SETTLING_AFTER_GT_INITIALPOSE:
            if self.gt_fallback_settle_start_time_sec is None:
                return
            elapsed = self.now_sec() - self.gt_fallback_settle_start_time_sec
            if elapsed >= self.gt_fallback_settle_delay_sec:
                self.start_spin()
            return

        if self.state == self.STATE_WAITING_FOR_GLOBAL_REINIT_SERVICE:
            if self.global_reinit_client.service_is_ready():
                self.call_global_reinitialize_service()
                return
            if self.global_reinit_wait_start_time_sec is None:
                self.global_reinit_wait_start_time_sec = self.now_sec()
                return
            waited = self.now_sec() - self.global_reinit_wait_start_time_sec
            if waited >= self.global_reinit_service_wait_timeout_sec:
                self.fail_recovery(
                    '/reinitialize_global_localization service did not become available within '
                    f'{self.global_reinit_service_wait_timeout_sec:.2f} simulation seconds.'
                )
            return
        if self.state == self.STATE_CALLING_GLOBAL_REINIT:
            return
        if self.state == self.STATE_SETTLING_AFTER_GLOBAL_REINIT:
            if self.global_reinit_settle_start_time_sec is None:
                return
            elapsed = self.now_sec() - self.global_reinit_settle_start_time_sec
            if elapsed >= self.global_reinit_settle_delay_sec:
                self.start_spin()
            return
        if self.state == self.STATE_WAITING_TO_RETRY_GLOBAL:
            if self.global_retry_start_time_sec is None:
                self.global_retry_start_time_sec = self.now_sec()
                return
            elapsed = self.now_sec() - self.global_retry_start_time_sec
            if elapsed >= self.global_retry_delay_sec:
                self.prepare_global_reinitialization()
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
                reason = f'Stationary post-spin verification failed. Failures=[{failure_text}]'
                if self.recovery_mode == self.MODE_GLOBAL:
                    self.schedule_global_retry(reason)
                elif self.recovery_mode == self.MODE_GT_FALLBACK:
                    self.fail_recovery(
                        f'{reason}. Simulation-only Gazebo GT fallback also failed strict validation. '
                        'Check T_map_world calibration, GT topic freshness, scan-map timing, and map consistency.'
                    )
                elif (
                    self.recovery_mode == self.MODE_MANUAL
                    and self.auto_global_after_manual_failure
                ):
                    self.get_logger().warn('==========================================')
                    self.get_logger().warn(
                        'MANUAL 2D POSE REFINEMENT FAILED STRICT VALIDATION'
                    )
                    self.get_logger().warn(
                        'Automatically escalating to GLOBAL_RECOVERY. '
                        'No second RViz 2D Pose Estimate or terminal service call is required.'
                    )
                    self.get_logger().warn('==========================================')
                    self.begin_global_recovery(
                        trigger_source='AUTO_AFTER_MANUAL_INITIALPOSE_FAILURE',
                        trigger_reason=reason,
                    )
                elif self.recovery_mode == self.MODE_GT_POSE_COMMAND:
                    self.get_logger().warn('==========================================')
                    self.get_logger().warn(
                        'TRUSTED GT 2D POSE COMMAND FAILED STRICT VALIDATION'
                    )
                    self.get_logger().warn(
                        'Automatically escalating to GLOBAL_RECOVERY so the robot does not '
                        'remain in an untrusted localization state.'
                    )
                    self.get_logger().warn('==========================================')
                    self.begin_global_recovery(
                        trigger_source='AUTO_AFTER_GT_POSE_COMMAND_FAILURE',
                        trigger_reason=reason,
                    )
                else:
                    self.fail_recovery(reason)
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
