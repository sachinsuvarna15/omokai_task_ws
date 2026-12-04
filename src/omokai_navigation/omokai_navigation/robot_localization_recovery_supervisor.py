#!/usr/bin/env python3
# OMOKAI_TEST_C7_V2_NO_POST_ESCAPE_ALIGNMENT_ESCAPE_FOLLOWPATH_GT_GUARD

import copy
import fcntl
import heapq
import math
import time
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
            -> do NOT spin in GT fallback mode
            -> force map/scan alignment by bounded coarse-to-fine local scan-pose refinement if needed
            -> accept only after fresh LaserScan-to-map alignment is proven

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
    PENDING_ACTION_GT_FALLBACK = 'GT_FALLBACK'
    PENDING_ACTION_GT_POSE_COMMAND = 'GT_POSE_COMMAND'

    STATE_IDLE = 'IDLE'
    STATE_SETTLING = 'SETTLING_AFTER_INITIALPOSE'
    STATE_WAITING_FOR_GLOBAL_REINIT_SERVICE = 'WAITING_FOR_GLOBAL_REINIT_SERVICE'
    STATE_CALLING_GLOBAL_REINIT = 'CALLING_GLOBAL_REINITIALIZATION'
    STATE_SETTLING_AFTER_GLOBAL_REINIT = 'SETTLING_AFTER_GLOBAL_REINITIALIZATION'
    STATE_WAITING_TO_RETRY_GLOBAL = 'WAITING_TO_RETRY_GLOBAL_RECOVERY'
    STATE_WAITING_FOR_GT_FALLBACK_STOP = 'WAITING_FOR_GAZEBO_GT_FALLBACK_PHYSICAL_STOP'
    STATE_WAITING_FOR_GT_FALLBACK_DATA = 'WAITING_FOR_GAZEBO_GT_FALLBACK_DATA'
    STATE_SETTLING_AFTER_GT_INITIALPOSE = 'SETTLING_AFTER_GAZEBO_GT_INITIALPOSE'
    STATE_VERIFYING_GT_ALIGNMENT = 'VERIFYING_GAZEBO_GT_SCAN_ALIGNMENT'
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
        self.declare_parameter('max_global_recovery_attempts', 1)
        self.declare_parameter('global_reinit_settle_delay_sec', 1.0)
        self.declare_parameter('global_retry_delay_sec', 1.0)
        self.declare_parameter('global_reinit_service_wait_timeout_sec', 10.0)

        # Automatic escalation and continuous localization-health monitoring.
        #
        # The READY-state monitor is intentionally conservative:
        #   - fresh Gazebo GT is the primary independent arbiter in simulation;
        #   - scan mismatch alone never triggers while fresh GT is available;
        #   - without GT, scan mismatch must agree with AMCL/particle uncertainty;
        #   - scan-only evidence is suppressed during faster rotation;
        #   - failure must remain continuous for a minimum duration before recovery.
        self.declare_parameter('auto_global_after_manual_failure', True)
        self.declare_parameter('auto_health_monitor_enabled', True)
        self.declare_parameter('auto_health_bad_checks_required', 5)
        self.declare_parameter('auto_health_failure_duration_sec', 20.0)
        self.declare_parameter('auto_health_cooldown_sec', 10.0)

        # Scan-only fallback thresholds (used only when fresh GT is unavailable).
        self.declare_parameter('auto_health_scan_match_ratio_min', 0.70)
        self.declare_parameter('auto_health_scan_mean_obstacle_distance_max', 0.15)
        self.declare_parameter('auto_health_scan_only_amcl_position_std_min', 0.20)
        self.declare_parameter('auto_health_scan_only_amcl_yaw_std_min', 0.15)
        self.declare_parameter('auto_health_scan_only_particle_position_spread_min', 0.40)
        self.declare_parameter('auto_health_scan_only_particle_yaw_spread_min', 0.40)
        self.declare_parameter('auto_health_scan_only_max_angular_speed', 0.20)

        # GT failure thresholds and lower recovery thresholds provide hysteresis.
        self.declare_parameter('auto_health_gt_position_error_max', 0.80)
        self.declare_parameter('auto_health_gt_yaw_error_max', 0.20)
        self.declare_parameter('auto_health_gt_position_recovery_max', 0.40)
        self.declare_parameter('auto_health_gt_yaw_recovery_max', 0.10)
        self.declare_parameter('auto_health_use_ground_truth_when_available', True)
        self.declare_parameter('auto_health_log_interval_sec', 2.0)

        # Navigation-time scan-alignment guard.
        # While a NavigateToPose goal is active, severe scan/map deviation is first
        # given a grace window to recover naturally. If the deviation remains
        # continuous, navigation is saved and canceled, the robot is stopped, and
        # the no-spin GT fallback is used to force map->odom / laser alignment before
        # the same saved goal is resumed.
        self.declare_parameter('navigation_scan_guard_enabled', True)
        self.declare_parameter('navigation_scan_guard_match_ratio_min', 0.55)
        self.declare_parameter('navigation_scan_guard_mean_distance_max', 0.20)
        self.declare_parameter('navigation_scan_guard_grace_sec', 8.0)
        self.declare_parameter('navigation_scan_guard_bad_checks_required', 5)
        self.declare_parameter('navigation_scan_guard_max_angular_speed', 0.20)
        self.declare_parameter('navigation_scan_guard_log_interval_sec', 1.0)

        # STATIONARY_LOCALIZATION_GUARD_V1_1
        # Keep low-rate scan/GT validation active after Nav2 reports REACHED.
        # This detects map->odom corruption while MotionLock still owns the
        # proven anti-creep hold, before any later goal is allowed to move.
        self.declare_parameter('stationary_ready_guard_enabled', True)
        self.declare_parameter('stationary_ready_guard_grace_sec', 2.0)
        self.declare_parameter('stationary_ready_guard_bad_checks_required', 3)
        self.declare_parameter('stationary_ready_guard_log_interval_sec', 1.0)
        self.declare_parameter('pre_goal_fail_closed_enabled', True)
        self.declare_parameter('router_navigation_status_topic', '/omokai/navigation/robot_1/status')
        self.declare_parameter('router_escape_follow_path_status', 'ESCAPE_PATH_FOLLOWING')
        # RECOVERY_AWARE_SCAN_ISOLATION_V1
        # Each robot owns its own AMCL and localization recovery. A recovery on one
        # robot must not force healthy neighbours into a synchronized GT reseed.
        self.declare_parameter('independent_robot_localization_recovery', True)

        # Small hysteresis / hold window for mission-active topics. This makes the
        # recovery decision tolerant of very brief false samples while route/follow/
        # docking state changes are propagating. It does not replace fixing duplicate
        # publishers if multiple nodes are publishing the same activity topic.
        self.declare_parameter('mission_active_false_grace_sec', 3.0)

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
        self.declare_parameter('gt_fallback_alignment_timeout_sec', 20.0)
        self.declare_parameter('gt_fallback_alignment_checks_required', 1)
        # Dedicated acceptance thresholds for no-spin GT fallback.
        # These are intentionally separate from the stricter general final-localization
        # thresholds because trusted GT already provides the pose; here we only need
        # to prove that the resulting map->odom transform places /scan consistently
        # on the map before resuming the saved navigation goal.
        self.declare_parameter('gt_fallback_scan_match_ratio_min', 0.85)
        self.declare_parameter('gt_fallback_scan_mean_obstacle_distance_max', 0.10)
        # GT_ALIGNMENT_UNINTERRUPTED_WINDOW_V1
        self.declare_parameter('gt_fallback_republish_interval_sec', 25.0)
        self.declare_parameter('gt_fallback_alignment_max_reseed_cycles', 3)

        # PHYSICAL_RECOVERY_DYNAMIC_GEOMETRY_OVERRIDE_V1_3
        # During physical repose recovery, a movable object may be visible in
        # LaserScan but absent from the static map. In simulation, fresh Gazebo
        # GT + AMCL agreement remains the independent pose authority.
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_override_enabled',
            True,
        )
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_checks_required',
            3,
        )
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_gt_position_error_max',
            0.15,
        )
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_gt_yaw_error_max',
            0.12,
        )
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_amcl_position_std_max',
            0.15,
        )
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_amcl_yaw_std_max',
            0.12,
        )
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_scan_match_ratio_min',
            0.55,
        )
        self.declare_parameter(
            'physical_recovery_dynamic_geometry_scan_mean_distance_max',
            0.25,
        )

        # Local scan-to-map refinement used only when the trusted GT seed does
        # not itself place the LaserScan correctly on the static Nav2 map.
        # The search is bounded around the frozen post-stop GT seed and uses
        # the occupancy-map distance field plus fresh stationary scan points.
        self.declare_parameter('gt_fallback_local_refinement_enabled', True)
        self.declare_parameter('gt_fallback_refinement_base_frame', 'base_footprint')
        self.declare_parameter('gt_fallback_refinement_trigger_bad_scans', 3)
        self.declare_parameter('gt_fallback_refinement_max_attempts', 3)
        self.declare_parameter('gt_fallback_refinement_max_beams', 48)
        self.declare_parameter('gt_fallback_refinement_coarse_xy_radius', 3.0)
        self.declare_parameter('gt_fallback_refinement_coarse_xy_step', 0.50)
        self.declare_parameter('gt_fallback_refinement_coarse_yaw_radius_deg', 90.0)
        self.declare_parameter('gt_fallback_refinement_coarse_yaw_step_deg', 15.0)
        self.declare_parameter('gt_fallback_refinement_fine_xy_radius', 0.60)
        self.declare_parameter('gt_fallback_refinement_fine_xy_step', 0.10)
        self.declare_parameter('gt_fallback_refinement_fine_yaw_radius_deg', 15.0)
        self.declare_parameter('gt_fallback_refinement_fine_yaw_step_deg', 3.0)
        self.declare_parameter('gt_fallback_refinement_prior_weight', 0.03)
        self.declare_parameter('gt_fallback_refinement_min_match_improvement', 0.03)
        self.declare_parameter('gt_fallback_refinement_min_distance_improvement', 0.01)
        self.declare_parameter('gt_fallback_refinement_settle_delay_sec', 1.5)
        self.declare_parameter('gt_fallback_refinement_expansion_per_attempt', 1.35)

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

        # CPU_OPT_PHASE1_ADAPTIVE_SCAN_SCORING
        # Healthy navigation uses a low-rate scan score. Suspected mismatch and
        # every recovery state automatically return to the original 5 Hz rate.
        self.declare_parameter('healthy_scan_score_rate_hz', 2.0)
        self.declare_parameter('recovery_scan_score_rate_hz', 5.0)
        self.declare_parameter('diagnostic_publish_rate_hz', 1.0)
        self.declare_parameter('healthy_particle_process_rate_hz', 1.0)
        self.declare_parameter('recovery_particle_process_rate_hz', 5.0)

        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        self.declare_parameter('scan_monitor_active_only', True)
        self.declare_parameter('active_scan_max_beams', 36)
        self.declare_parameter('idle_control_work_rate_hz', 1.0)
        self.declare_parameter('idle_particle_processing_enabled', False)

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
        self.auto_health_failure_duration_sec = float(
            self.get_parameter('auto_health_failure_duration_sec').value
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
        self.auto_health_scan_only_amcl_position_std_min = float(
            self.get_parameter('auto_health_scan_only_amcl_position_std_min').value
        )
        self.auto_health_scan_only_amcl_yaw_std_min = float(
            self.get_parameter('auto_health_scan_only_amcl_yaw_std_min').value
        )
        self.auto_health_scan_only_particle_position_spread_min = float(
            self.get_parameter('auto_health_scan_only_particle_position_spread_min').value
        )
        self.auto_health_scan_only_particle_yaw_spread_min = float(
            self.get_parameter('auto_health_scan_only_particle_yaw_spread_min').value
        )
        self.auto_health_scan_only_max_angular_speed = float(
            self.get_parameter('auto_health_scan_only_max_angular_speed').value
        )
        self.auto_health_gt_position_error_max = float(
            self.get_parameter('auto_health_gt_position_error_max').value
        )
        self.auto_health_gt_yaw_error_max = float(
            self.get_parameter('auto_health_gt_yaw_error_max').value
        )
        self.auto_health_gt_position_recovery_max = float(
            self.get_parameter('auto_health_gt_position_recovery_max').value
        )
        self.auto_health_gt_yaw_recovery_max = float(
            self.get_parameter('auto_health_gt_yaw_recovery_max').value
        )
        self.auto_health_use_ground_truth_when_available = bool(
            self.get_parameter('auto_health_use_ground_truth_when_available').value
        )
        self.auto_health_log_interval_sec = float(
            self.get_parameter('auto_health_log_interval_sec').value
        )

        self.navigation_scan_guard_enabled = bool(
            self.get_parameter('navigation_scan_guard_enabled').value
        )
        self.navigation_scan_guard_match_ratio_min = float(
            self.get_parameter('navigation_scan_guard_match_ratio_min').value
        )
        self.navigation_scan_guard_mean_distance_max = float(
            self.get_parameter('navigation_scan_guard_mean_distance_max').value
        )
        self.navigation_scan_guard_grace_sec = float(
            self.get_parameter('navigation_scan_guard_grace_sec').value
        )
        self.navigation_scan_guard_bad_checks_required = int(
            self.get_parameter('navigation_scan_guard_bad_checks_required').value
        )
        self.navigation_scan_guard_max_angular_speed = float(
            self.get_parameter('navigation_scan_guard_max_angular_speed').value
        )
        self.navigation_scan_guard_log_interval_sec = float(
            self.get_parameter('navigation_scan_guard_log_interval_sec').value
        )
        self.stationary_ready_guard_enabled = bool(
            self.get_parameter('stationary_ready_guard_enabled').value
        )
        self.stationary_ready_guard_grace_sec = float(
            self.get_parameter('stationary_ready_guard_grace_sec').value
        )
        self.stationary_ready_guard_bad_checks_required = int(
            self.get_parameter('stationary_ready_guard_bad_checks_required').value
        )
        self.stationary_ready_guard_log_interval_sec = float(
            self.get_parameter('stationary_ready_guard_log_interval_sec').value
        )
        self.pre_goal_fail_closed_enabled = bool(
            self.get_parameter('pre_goal_fail_closed_enabled').value
        )
        self.router_navigation_status_topic = str(
            self.get_parameter('router_navigation_status_topic').value
        ).strip()
        self.router_escape_follow_path_status = str(
            self.get_parameter('router_escape_follow_path_status').value
        ).strip().upper()
        self.independent_robot_localization_recovery = bool(
            self.get_parameter('independent_robot_localization_recovery').value
        )
        self.mission_active_false_grace_sec = float(
            self.get_parameter('mission_active_false_grace_sec').value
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
        self.gt_fallback_alignment_timeout_sec = float(
            self.get_parameter('gt_fallback_alignment_timeout_sec').value
        )
        self.gt_fallback_alignment_checks_required = int(
            self.get_parameter('gt_fallback_alignment_checks_required').value
        )
        self.gt_fallback_scan_match_ratio_min = float(
            self.get_parameter('gt_fallback_scan_match_ratio_min').value
        )
        self.gt_fallback_scan_mean_obstacle_distance_max = float(
            self.get_parameter('gt_fallback_scan_mean_obstacle_distance_max').value
        )
        self.gt_fallback_republish_interval_sec = float(
            self.get_parameter('gt_fallback_republish_interval_sec').value
        )
        self.gt_fallback_alignment_max_reseed_cycles = int(
            self.get_parameter('gt_fallback_alignment_max_reseed_cycles').value
        )

        self.physical_recovery_dynamic_geometry_override_enabled = bool(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_override_enabled'
            ).value
        )
        self.physical_recovery_dynamic_geometry_checks_required = int(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_checks_required'
            ).value
        )
        self.physical_recovery_dynamic_geometry_gt_position_error_max = float(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_gt_position_error_max'
            ).value
        )
        self.physical_recovery_dynamic_geometry_gt_yaw_error_max = float(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_gt_yaw_error_max'
            ).value
        )
        self.physical_recovery_dynamic_geometry_amcl_position_std_max = float(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_amcl_position_std_max'
            ).value
        )
        self.physical_recovery_dynamic_geometry_amcl_yaw_std_max = float(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_amcl_yaw_std_max'
            ).value
        )
        self.physical_recovery_dynamic_geometry_scan_match_ratio_min = float(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_scan_match_ratio_min'
            ).value
        )
        self.physical_recovery_dynamic_geometry_scan_mean_distance_max = float(
            self.get_parameter(
                'physical_recovery_dynamic_geometry_scan_mean_distance_max'
            ).value
        )

        self.gt_fallback_local_refinement_enabled = bool(
            self.get_parameter('gt_fallback_local_refinement_enabled').value
        )
        self.gt_fallback_refinement_base_frame = str(
            self.get_parameter('gt_fallback_refinement_base_frame').value
        ).strip()
        self.gt_fallback_refinement_trigger_bad_scans = int(
            self.get_parameter('gt_fallback_refinement_trigger_bad_scans').value
        )
        self.gt_fallback_refinement_max_attempts = int(
            self.get_parameter('gt_fallback_refinement_max_attempts').value
        )
        self.gt_fallback_refinement_max_beams = int(
            self.get_parameter('gt_fallback_refinement_max_beams').value
        )
        self.gt_fallback_refinement_coarse_xy_radius = float(
            self.get_parameter('gt_fallback_refinement_coarse_xy_radius').value
        )
        self.gt_fallback_refinement_coarse_xy_step = float(
            self.get_parameter('gt_fallback_refinement_coarse_xy_step').value
        )
        self.gt_fallback_refinement_coarse_yaw_radius = math.radians(float(
            self.get_parameter('gt_fallback_refinement_coarse_yaw_radius_deg').value
        ))
        self.gt_fallback_refinement_coarse_yaw_step = math.radians(float(
            self.get_parameter('gt_fallback_refinement_coarse_yaw_step_deg').value
        ))
        self.gt_fallback_refinement_fine_xy_radius = float(
            self.get_parameter('gt_fallback_refinement_fine_xy_radius').value
        )
        self.gt_fallback_refinement_fine_xy_step = float(
            self.get_parameter('gt_fallback_refinement_fine_xy_step').value
        )
        self.gt_fallback_refinement_fine_yaw_radius = math.radians(float(
            self.get_parameter('gt_fallback_refinement_fine_yaw_radius_deg').value
        ))
        self.gt_fallback_refinement_fine_yaw_step = math.radians(float(
            self.get_parameter('gt_fallback_refinement_fine_yaw_step_deg').value
        ))
        self.gt_fallback_refinement_prior_weight = float(
            self.get_parameter('gt_fallback_refinement_prior_weight').value
        )
        self.gt_fallback_refinement_min_match_improvement = float(
            self.get_parameter('gt_fallback_refinement_min_match_improvement').value
        )
        self.gt_fallback_refinement_min_distance_improvement = float(
            self.get_parameter('gt_fallback_refinement_min_distance_improvement').value
        )
        self.gt_fallback_refinement_settle_delay_sec = float(
            self.get_parameter('gt_fallback_refinement_settle_delay_sec').value
        )
        self.gt_fallback_refinement_expansion_per_attempt = float(
            self.get_parameter('gt_fallback_refinement_expansion_per_attempt').value
        )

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
        self.healthy_scan_score_rate_hz = float(
            self.get_parameter('healthy_scan_score_rate_hz').value
        )
        self.recovery_scan_score_rate_hz = float(
            self.get_parameter('recovery_scan_score_rate_hz').value
        )
        self.diagnostic_publish_rate_hz = float(
            self.get_parameter('diagnostic_publish_rate_hz').value
        )
        self.healthy_particle_process_rate_hz = float(
            self.get_parameter('healthy_particle_process_rate_hz').value
        )
        self.recovery_particle_process_rate_hz = float(
            self.get_parameter('recovery_particle_process_rate_hz').value
        )

        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        self.scan_monitor_active_only = bool(
            self.get_parameter('scan_monitor_active_only').value
        )
        self.active_scan_max_beams = int(
            self.get_parameter('active_scan_max_beams').value
        )
        self.idle_control_work_rate_hz = float(
            self.get_parameter('idle_control_work_rate_hz').value
        )
        self.idle_particle_processing_enabled = bool(
            self.get_parameter(
                'idle_particle_processing_enabled'
            ).value
        )
        self.require_particle_cloud = bool(self.get_parameter('require_particle_cloud').value)
        self.require_ground_truth = bool(self.get_parameter('require_ground_truth').value)
        self.require_scan_alignment = bool(self.get_parameter('require_scan_alignment').value)
        self.require_odom_for_stop = bool(self.get_parameter('require_odom_for_stop').value)
        if self.check_rate_hz <= 0.0:
            self.check_rate_hz = 5.0
        self.healthy_scan_score_rate_hz = max(
            0.2, self.healthy_scan_score_rate_hz
        )
        self.recovery_scan_score_rate_hz = max(
            self.healthy_scan_score_rate_hz,
            self.recovery_scan_score_rate_hz,
        )
        self.diagnostic_publish_rate_hz = max(
            0.2, self.diagnostic_publish_rate_hz
        )
        self.healthy_particle_process_rate_hz = max(
            0.2, self.healthy_particle_process_rate_hz
        )
        self.recovery_particle_process_rate_hz = max(
            self.healthy_particle_process_rate_hz,
            self.recovery_particle_process_rate_hz,
        )

        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        self.active_scan_max_beams = max(
            self.min_scan_beams,
            min(self.max_scan_beams, self.active_scan_max_beams),
        )
        self.idle_control_work_rate_hz = max(
            0.2,
            min(self.check_rate_hz, self.idle_control_work_rate_hz),
        )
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
        if self.auto_health_failure_duration_sec < 0.0:
            self.auto_health_failure_duration_sec = 0.0
        if self.auto_health_cooldown_sec < 0.0:
            self.auto_health_cooldown_sec = 0.0

        if self.auto_health_scan_match_ratio_min < 0.0:
            self.auto_health_scan_match_ratio_min = 0.0
        if self.auto_health_scan_match_ratio_min > 1.0:
            self.auto_health_scan_match_ratio_min = 1.0
        if self.auto_health_scan_mean_obstacle_distance_max < 0.0:
            self.auto_health_scan_mean_obstacle_distance_max = 0.0

        if self.auto_health_scan_only_amcl_position_std_min <= 0.0:
            self.auto_health_scan_only_amcl_position_std_min = 0.20
        if self.auto_health_scan_only_amcl_yaw_std_min <= 0.0:
            self.auto_health_scan_only_amcl_yaw_std_min = 0.15
        if self.auto_health_scan_only_particle_position_spread_min <= 0.0:
            self.auto_health_scan_only_particle_position_spread_min = 0.40
        if self.auto_health_scan_only_particle_yaw_spread_min <= 0.0:
            self.auto_health_scan_only_particle_yaw_spread_min = 0.40
        if self.auto_health_scan_only_max_angular_speed < 0.0:
            self.auto_health_scan_only_max_angular_speed = 0.0

        if self.auto_health_gt_position_recovery_max < 0.0:
            self.auto_health_gt_position_recovery_max = 0.0
        if self.auto_health_gt_yaw_recovery_max < 0.0:
            self.auto_health_gt_yaw_recovery_max = 0.0
        if (
            self.auto_health_gt_position_recovery_max
            > self.auto_health_gt_position_error_max
        ):
            self.auto_health_gt_position_recovery_max = (
                self.auto_health_gt_position_error_max
            )
        if (
            self.auto_health_gt_yaw_recovery_max
            > self.auto_health_gt_yaw_error_max
        ):
            self.auto_health_gt_yaw_recovery_max = (
                self.auto_health_gt_yaw_error_max
            )

        if self.auto_health_log_interval_sec < 0.0:
            self.auto_health_log_interval_sec = 0.0
        if self.navigation_scan_guard_match_ratio_min < 0.0:
            self.navigation_scan_guard_match_ratio_min = 0.0
        if self.navigation_scan_guard_match_ratio_min > 1.0:
            self.navigation_scan_guard_match_ratio_min = 1.0
        if self.navigation_scan_guard_mean_distance_max < 0.0:
            self.navigation_scan_guard_mean_distance_max = 0.0
        if self.navigation_scan_guard_grace_sec < 0.0:
            self.navigation_scan_guard_grace_sec = 0.0
        if self.navigation_scan_guard_bad_checks_required < 1:
            self.navigation_scan_guard_bad_checks_required = 1
        if self.navigation_scan_guard_max_angular_speed < 0.0:
            self.navigation_scan_guard_max_angular_speed = 0.0
        if self.navigation_scan_guard_log_interval_sec < 0.0:
            self.navigation_scan_guard_log_interval_sec = 0.0
        if self.stationary_ready_guard_grace_sec < 0.0:
            self.stationary_ready_guard_grace_sec = 0.0
        if self.stationary_ready_guard_bad_checks_required < 1:
            self.stationary_ready_guard_bad_checks_required = 1
        if self.stationary_ready_guard_log_interval_sec < 0.0:
            self.stationary_ready_guard_log_interval_sec = 0.0
        if self.mission_active_false_grace_sec < 0.0:
            self.mission_active_false_grace_sec = 0.0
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
        if self.gt_fallback_alignment_timeout_sec <= 0.0:
            self.gt_fallback_alignment_timeout_sec = 20.0
        if self.gt_fallback_alignment_checks_required < 1:
            self.gt_fallback_alignment_checks_required = 1
        if self.gt_fallback_scan_match_ratio_min < 0.0:
            self.gt_fallback_scan_match_ratio_min = 0.0
        if self.gt_fallback_scan_match_ratio_min > 1.0:
            self.gt_fallback_scan_match_ratio_min = 1.0
        if self.gt_fallback_scan_mean_obstacle_distance_max < 0.0:
            self.gt_fallback_scan_mean_obstacle_distance_max = 0.0
        if self.gt_fallback_republish_interval_sec <= 0.0:
            self.gt_fallback_republish_interval_sec = 1.0
        if self.gt_fallback_alignment_max_reseed_cycles < 0:
            self.gt_fallback_alignment_max_reseed_cycles = 0
        if self.physical_recovery_dynamic_geometry_checks_required < 1:
            self.physical_recovery_dynamic_geometry_checks_required = 1
        self.physical_recovery_dynamic_geometry_gt_position_error_max = max(
            0.0,
            self.physical_recovery_dynamic_geometry_gt_position_error_max,
        )
        self.physical_recovery_dynamic_geometry_gt_yaw_error_max = max(
            0.0,
            self.physical_recovery_dynamic_geometry_gt_yaw_error_max,
        )
        self.physical_recovery_dynamic_geometry_amcl_position_std_max = max(
            0.0,
            self.physical_recovery_dynamic_geometry_amcl_position_std_max,
        )
        self.physical_recovery_dynamic_geometry_amcl_yaw_std_max = max(
            0.0,
            self.physical_recovery_dynamic_geometry_amcl_yaw_std_max,
        )
        self.physical_recovery_dynamic_geometry_scan_match_ratio_min = min(
            1.0,
            max(
                0.0,
                self.physical_recovery_dynamic_geometry_scan_match_ratio_min,
            ),
        )
        self.physical_recovery_dynamic_geometry_scan_mean_distance_max = max(
            0.0,
            self.physical_recovery_dynamic_geometry_scan_mean_distance_max,
        )
        if not self.gt_fallback_refinement_base_frame:
            self.gt_fallback_refinement_base_frame = 'base_footprint'
        # Never let one isolated dynamic scan move AMCL away from a trusted
        # GT seed. Require at least three consecutive bad fresh scans even when an
        # older launch/YAML file still supplies the legacy value 1.
        if self.gt_fallback_refinement_trigger_bad_scans < 3:
            self.gt_fallback_refinement_trigger_bad_scans = 3
        if self.gt_fallback_refinement_max_attempts < 1:
            self.gt_fallback_refinement_max_attempts = 1
        if self.gt_fallback_refinement_max_beams < 12:
            self.gt_fallback_refinement_max_beams = 12
        if self.gt_fallback_refinement_coarse_xy_radius <= 0.0:
            self.gt_fallback_refinement_coarse_xy_radius = 3.0
        if self.gt_fallback_refinement_coarse_xy_step <= 0.0:
            self.gt_fallback_refinement_coarse_xy_step = 0.50
        if self.gt_fallback_refinement_coarse_yaw_radius <= 0.0:
            self.gt_fallback_refinement_coarse_yaw_radius = math.radians(90.0)
        if self.gt_fallback_refinement_coarse_yaw_step <= 0.0:
            self.gt_fallback_refinement_coarse_yaw_step = math.radians(15.0)
        if self.gt_fallback_refinement_fine_xy_radius <= 0.0:
            self.gt_fallback_refinement_fine_xy_radius = 0.60
        if self.gt_fallback_refinement_fine_xy_step <= 0.0:
            self.gt_fallback_refinement_fine_xy_step = 0.10
        if self.gt_fallback_refinement_fine_yaw_radius <= 0.0:
            self.gt_fallback_refinement_fine_yaw_radius = math.radians(15.0)
        if self.gt_fallback_refinement_fine_yaw_step <= 0.0:
            self.gt_fallback_refinement_fine_yaw_step = math.radians(3.0)
        if self.gt_fallback_refinement_prior_weight < 0.0:
            self.gt_fallback_refinement_prior_weight = 0.0
        if self.gt_fallback_refinement_min_match_improvement < 0.0:
            self.gt_fallback_refinement_min_match_improvement = 0.0
        if self.gt_fallback_refinement_min_distance_improvement < 0.0:
            self.gt_fallback_refinement_min_distance_improvement = 0.0
        if self.gt_fallback_refinement_settle_delay_sec < 0.0:
            self.gt_fallback_refinement_settle_delay_sec = 0.0
        if self.gt_fallback_refinement_expansion_per_attempt < 1.0:
            self.gt_fallback_refinement_expansion_per_attempt = 1.0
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
        self.gt_fallback_alignment_start_time_sec: Optional[float] = None
        self.gt_fallback_last_republish_time_sec: Optional[float] = None
        self.gt_fallback_last_alignment_scan_time_sec: Optional[float] = None
        self.gt_fallback_alignment_check_count = 0
        self.gt_fallback_alignment_reseed_cycle_count = 0
        self.frozen_gt_fallback_pose: Optional[Pose] = None
        self.frozen_gt_fallback_capture_time_sec: Optional[float] = None
        self.gt_fallback_current_seed_pose: Optional[Pose] = None
        self.gt_fallback_alignment_bad_scan_count = 0
        self.gt_fallback_refinement_attempt_count = 0
        self.gt_fallback_refinement_last_attempt_time_sec: Optional[float] = None
        self.gt_fallback_refinement_last_match_ratio: Optional[float] = None
        self.gt_fallback_refinement_last_mean_distance: Optional[float] = None
        self.gt_fallback_trigger_reason: Optional[str] = None

        # PHYSICAL_RECOVERY_DYNAMIC_GEOMETRY_OVERRIDE_V1_3
        self.logical_robot_id: Optional[str] = None
        self.latest_physical_stability_state: str = 'UNKNOWN'
        self.physical_recovery_dynamic_geometry_check_count = 0
        self.physical_recovery_dynamic_geometry_override_used = False

        self.internal_initialpose_signature: Optional[Tuple[float, float, float]] = None
        self.internal_initialpose_ignore_until_sec: Optional[float] = None

        # Automatic health-monitor state.
        #
        # A new unhealthy sample enters a SUSPECT window instead of triggering
        # immediately. Recovery starts only after the evidence stays continuously bad
        # for auto_health_failure_duration_sec AND reaches the minimum bad-sample count.
        self.auto_health_bad_check_count = 0
        self.auto_health_suspect_start_time_sec: Optional[float] = None
        self.auto_health_suspect_arbitration: str = 'NONE'
        self.auto_health_suspect_evidence: str = ''
        self.auto_health_monitor_resume_time_sec: Optional[float] = None
        self.last_auto_health_scan_time_sec: Optional[float] = None
        self.last_auto_health_log_time_sec: Optional[float] = None
        self.global_recovery_trigger_source: str = 'NONE'
        self.global_recovery_trigger_reason: str = ''

        # Navigation-time severe scan deviation watchdog.
        self.navigation_scan_guard_suspect_start_time_sec: Optional[float] = None
        self.navigation_scan_guard_bad_check_count = 0
        self.navigation_scan_guard_last_scan_time_sec: Optional[float] = None
        self.navigation_scan_guard_last_log_time_sec: Optional[float] = None
        self.router_navigation_status: str = 'UNKNOWN'
        self.router_escape_follow_path_active = False
        self.navigation_scan_guard_pause_start_time_sec: Optional[float] = None
        self.navigation_scan_guard_total_paused_sec = 0.0

        # Stationary READY-state guard. Uses fresh scan/GT evidence while no goal
        # is active so a post-goal map->odom failure is repaired before reuse.
        self.stationary_ready_guard_suspect_start_wall: Optional[float] = None
        self.stationary_ready_guard_bad_check_count = 0
        self.stationary_ready_guard_last_evidence_time_sec: Optional[float] = None
        self.stationary_ready_guard_last_log_wall: Optional[float] = None

        self.route_active = False
        self.follow_active = False
        self.docking_active = False
        self.last_route_active_true_time_sec: Optional[float] = None
        self.last_follow_active_true_time_sec: Optional[float] = None
        self.last_docking_active_true_time_sec: Optional[float] = None

        # Active NavigateToPose tracking and recovery-resume state.
        self.navigation_active = False
        # V6.12: NavigateToPose and FollowPath both count as active navigation
        # for scan-health monitoring. FollowPath does not invent a resume goal;
        # Fleet/router retries the same master-path suffix if safety aborts it.
        self.navigate_to_pose_active_v6_12 = False
        self.follow_path_active_v6_12 = False
        self.follow_path_action_name_v6_12 = ''  # OMOKAI_LOCALIZATION_FOLLOW_PATH_ACTIVITY_V6_12_1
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
        self.map_distance_field: Optional[List[float]] = None
        # Exact scan metric cache, indexed by endpoint map cell. The original
        # nearest-cell search depends only on this cell, so caching preserves
        # identical scores while avoiding repeated neighborhood scans.
        self.map_exact_distance_cache: Optional[List[float]] = None
        self.scan_search_offsets: List[Tuple[int, int, float]] = []
        self.latest_refinement_scan_points_base: List[Tuple[float, float]] = []
        self.latest_refinement_scan_receive_time_sec: Optional[float] = None
        self.latest_scan_match_ratio: Optional[float] = None
        self.latest_scan_mean_obstacle_distance: Optional[float] = None
        self.latest_scan_valid_beam_count = 0
        self.latest_scan_receive_time_sec: Optional[float] = None
        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        # A delayed scan score must always use the newest available sample.
        self.pending_scans: Deque[LaserScan] = deque(maxlen=1)
        self.last_scan_score_wall_time: Optional[float] = None
        self.last_idle_control_work_wall_time: Optional[float] = None
        self.last_particle_process_wall_time: Optional[float] = None
        self.last_diagnostic_publish_wall_time: Optional[float] = None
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
        
        self.route_active_sub = self.create_subscription(
        	Bool,
        	'/omokai/route/active',
        	self.route_active_callback,
        	10,
        )
        
        self.follow_active_sub = self.create_subscription(
        	Bool,
        	'/omokai/follow/active',
        	self.follow_active_callback,
        	10,
        )
        
        self.docking_active_sub = self.create_subscription(
        	Bool,
        	'/omokai/docking/active',
        	self.docking_active_callback,
        	10,
        )

        # PHYSICAL_RECOVERY_DYNAMIC_GEOMETRY_OVERRIDE_V1_3
        namespace_key = self.get_namespace().strip('/')
        logical_robot_map = {
            'robot_1': 'robot_1',
            'omokai_tb3_rgbd1': 'robot_2',
            'omokai_tb3_rgbd2': 'robot_3',
        }
        self.logical_robot_id = logical_robot_map.get(namespace_key)
        if self.logical_robot_id is None:
            action_name = self.navigate_to_pose_action_name
            if action_name.startswith('/robot_1/'):
                self.logical_robot_id = 'robot_1'
            elif action_name.startswith('/omokai_tb3_rgbd1/'):
                self.logical_robot_id = 'robot_2'
            elif action_name.startswith('/omokai_tb3_rgbd2/'):
                self.logical_robot_id = 'robot_3'

        self.physical_stability_state_sub = None
        if self.logical_robot_id is not None:
            self.physical_stability_state_sub = self.create_subscription(
                String,
                (
                    f'/omokai/{self.logical_robot_id}/'
                    'physical_stability/state'
                ),
                self.physical_stability_state_callback,
                10,
            )
        else:
            self.get_logger().warning(
                'Physical-recovery dynamic-geometry override is unavailable '
                'because the logical robot ID could not be inferred.'
            )

        self.navigation_status_sub = self.create_subscription(
            GoalStatusArray,
            f"{self.navigate_to_pose_action_name.rstrip('/')}/_action/status",
            self.navigation_status_callback,
            action_status_qos,
        )
        nav_prefix_v6_12 = self.navigate_to_pose_action_name.rsplit('/', 1)[0]
        self.follow_path_action_name_v6_12 = f"{nav_prefix_v6_12}/follow_path"
        self.follow_path_status_sub_v6_12 = self.create_subscription(
            GoalStatusArray,
            f"{self.follow_path_action_name_v6_12.rstrip('/')}/_action/status",
            self.follow_path_status_callback_v6_12,
            action_status_qos,
        )
        self.router_navigation_status_sub = self.create_subscription(
            String,
            self.router_navigation_status_topic,
            self.router_navigation_status_callback,
            retained_output_qos,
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
        # SYNCHRONIZED_THREE_ROBOT_GT_TRIGGER
        # A persistent mismatch on one robot asks every other ACTIVE robot that
        # currently has the same fresh severe mismatch to enter no-spin GT
        # recovery in the same callback interval.
        self.group_recovery_trigger_pub = self.create_publisher(
            String,
            '/omokai/localization/group_recovery_trigger',
            10,
        )
        self.group_recovery_trigger_sub = self.create_subscription(
            String,
            '/omokai/localization/group_recovery_trigger',
            self.group_recovery_trigger_callback,
            10,
        )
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
        self.get_logger().info(
            'Physical-recovery dynamic-geometry override: '
            f'enabled={self.physical_recovery_dynamic_geometry_override_enabled}, '
            f'robot={self.logical_robot_id}, '
            f'checks={self.physical_recovery_dynamic_geometry_checks_required}, '
            f'GT/AMCL <= '
            f'{self.physical_recovery_dynamic_geometry_gt_position_error_max:.3f} m / '
            f'{self.physical_recovery_dynamic_geometry_gt_yaw_error_max:.3f} rad, '
            f'scan guard >= '
            f'{self.physical_recovery_dynamic_geometry_scan_match_ratio_min:.3f} and <= '
            f'{self.physical_recovery_dynamic_geometry_scan_mean_distance_max:.3f} m.'
        )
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
            f'min_bad_checks={self.auto_health_bad_checks_required}, '
            f'continuous_failure_duration={self.auto_health_failure_duration_sec:.2f} sim s, '
            f'cooldown={self.auto_health_cooldown_sec:.2f} sim s'
        )
        self.get_logger().info(
            'READY-state scan scoring: enabled for diagnostics and no-GT fallback. '
            'Fresh scan mismatch alone is NOT allowed to trigger relocalization while '
            'fresh Gazebo GT is available.'
        )
        self.get_logger().info(
            'Automatic health GT policy: '
            f'FAIL when position > {self.auto_health_gt_position_error_max:.3f} m OR '
            f'yaw > {self.auto_health_gt_yaw_error_max:.3f} rad '
            f'({math.degrees(self.auto_health_gt_yaw_error_max):.1f} deg); '
            f'RECOVER only when position < {self.auto_health_gt_position_recovery_max:.3f} m AND '
            f'yaw < {self.auto_health_gt_yaw_recovery_max:.3f} rad '
            f'({math.degrees(self.auto_health_gt_yaw_recovery_max):.1f} deg).'
        )
        self.get_logger().info(
            'Automatic health no-GT fallback policy: '
            f'scan_match < {self.auto_health_scan_match_ratio_min:.3f} AND '
            f'scan_mean_distance > {self.auto_health_scan_mean_obstacle_distance_max:.3f} m '
            'AND AMCL/particle uncertainty is also high. '
            f'Scan-only evidence is suppressed when |angular_speed| > '
            f'{self.auto_health_scan_only_max_angular_speed:.3f} rad/s.'
        )
        self.get_logger().info(
            'Navigation scan-alignment guard: '
            f'enabled={self.navigation_scan_guard_enabled}, '
            f'severe when scan_match < {self.navigation_scan_guard_match_ratio_min:.3f} AND '
            f'scan_mean_distance > {self.navigation_scan_guard_mean_distance_max:.3f} m, '
            f'grace={self.navigation_scan_guard_grace_sec:.2f} sim s, '
            f'min_bad_checks={self.navigation_scan_guard_bad_checks_required}, '
            f'rotation_suppressed_above={self.navigation_scan_guard_max_angular_speed:.3f} rad/s, '
            f'independent_robot_recovery={self.independent_robot_localization_recovery}. '
            'With fresh healthy GT, scan-only mismatch is treated as dynamic geometry. '
            'Persistent genuine deviation while NavigateToPose is active causes safe goal '
            'save/cancel -> no-spin GT alignment -> same goal resume.'
        )
        self.get_logger().info(
            'Stationary post-goal alignment guard [STATIONARY_LOCALIZATION_GUARD_V1_1]: '
            f'enabled={self.stationary_ready_guard_enabled}, '
            f'grace={self.stationary_ready_guard_grace_sec:.2f} real s, '
            f'min_bad_checks={self.stationary_ready_guard_bad_checks_required}, '
            f'pre_goal_fail_closed={self.pre_goal_fail_closed_enabled}. '
            'Fresh healthy GT suppresses scan-only dynamic-obstacle false alarms; '
            'confirmed stationary divergence uses direct no-spin GT alignment.'
        )
        self.get_logger().info(
            'GT fallback policy: '
            f'enabled={self.enable_gt_fallback}, '
            f'wait_timeout={self.gt_fallback_wait_timeout_sec:.2f} sim s, '
            f'AMCL settle={self.gt_fallback_settle_delay_sec:.2f} sim s, '
            f'alignment_timeout={self.gt_fallback_alignment_timeout_sec:.2f} sim s, '
            f'alignment_checks={self.gt_fallback_alignment_checks_required}, '
            f'republish_interval={self.gt_fallback_republish_interval_sec:.2f} sim s, '
            'spin=DISABLED for GT fallback'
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
        self.get_logger().info(
            'GT fallback scan-alignment acceptance limits: '
            f'match_ratio >= {self.gt_fallback_scan_match_ratio_min:.3f}, '
            f'mean_distance <= {self.gt_fallback_scan_mean_obstacle_distance_max:.3f} m'
        )
        self.get_logger().info(
            'GT fallback local scan refinement: '
            f'enabled={self.gt_fallback_local_refinement_enabled}, '
            f'base_frame={self.gt_fallback_refinement_base_frame}, '
            f'max_attempts={self.gt_fallback_refinement_max_attempts}, '
            f'coarse_xy=±{self.gt_fallback_refinement_coarse_xy_radius:.2f} m, '
            f'coarse_yaw=±{math.degrees(self.gt_fallback_refinement_coarse_yaw_radius):.1f} deg.'
        )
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
            'Fresh post-abort GT/scan evidence decides whether recovery runs.'
        )
        self.get_logger().info(
            'Mission-aware recovery policy: confirmed localization failure during '
            'ROUTE / FOLLOW / DOCKING -> direct Gazebo GT fallback; otherwise -> '
            f'{self.max_global_recovery_attempts} probabilistic AMCL attempt(s) -> '
            'GT fallback on failure.'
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

    # ==================================================
    # AUTONOMOUS MISSION ACTIVITY
    # ==================================================


    # PHYSICAL_RECOVERY_DYNAMIC_GEOMETRY_OVERRIDE_V1_3
    def physical_stability_state_callback(self, msg: String):
        self.latest_physical_stability_state = str(msg.data).strip().upper()

    def evaluate_physical_recovery_dynamic_geometry_override(
        self,
    ) -> Tuple[bool, List[str]]:
        """Allow post-repose GT recovery to survive nearby movable geometry.

        This path is intentionally narrow. It is available only while the
        physical supervisor reports RELOCALIZING and only for the direct
        no-spin GT service used by physical recovery. Fresh GT/AMCL agreement,
        low covariance, physical stop, and a non-catastrophic scan score are
        all still required.
        """
        failures: List[str] = []

        if not self.physical_recovery_dynamic_geometry_override_enabled:
            failures.append('dynamic-geometry override disabled')
            return False, failures

        if self.latest_physical_stability_state != 'RELOCALIZING':
            failures.append(
                'physical supervisor is not in RELOCALIZING '
                f'({self.latest_physical_stability_state})'
            )

        if self.recovery_mode != self.MODE_GT_FALLBACK:
            failures.append(f'recovery mode is {self.recovery_mode}')

        if (
            self.global_recovery_trigger_source
            != 'SERVICE_DIRECT_NO_SPIN_GT_ALIGNMENT'
        ):
            failures.append(
                'trigger source is not direct no-spin GT alignment '
                f'({self.global_recovery_trigger_source})'
            )

        stopped, stop_reason = self.evaluate_robot_stopped()
        if not stopped:
            failures.append(stop_reason)

        if (
            self.latest_ground_truth_pose is None
            or self.latest_ground_truth_receive_time_sec is None
            or not self.is_recent(self.latest_ground_truth_receive_time_sec)
        ):
            failures.append('fresh Gazebo ground truth unavailable')

        if (
            self.latest_amcl_pose is None
            or self.latest_amcl_receive_time_sec is None
            or not self.is_recent(self.latest_amcl_receive_time_sec)
        ):
            failures.append('fresh AMCL pose unavailable')

        if self.latest_gt_position_error is None:
            failures.append('GT/AMCL position disagreement unavailable')
        elif (
            self.latest_gt_position_error
            > self.physical_recovery_dynamic_geometry_gt_position_error_max
        ):
            failures.append(
                'GT/AMCL position disagreement too large: '
                f'{self.latest_gt_position_error:.4f} > '
                f'{self.physical_recovery_dynamic_geometry_gt_position_error_max:.4f} m'
            )

        if self.latest_gt_yaw_error is None:
            failures.append('GT/AMCL yaw disagreement unavailable')
        elif (
            self.latest_gt_yaw_error
            > self.physical_recovery_dynamic_geometry_gt_yaw_error_max
        ):
            failures.append(
                'GT/AMCL yaw disagreement too large: '
                f'{self.latest_gt_yaw_error:.4f} > '
                f'{self.physical_recovery_dynamic_geometry_gt_yaw_error_max:.4f} rad'
            )

        if self.latest_amcl_position_std is None:
            failures.append('AMCL position std unavailable')
        elif (
            self.latest_amcl_position_std
            > self.physical_recovery_dynamic_geometry_amcl_position_std_max
        ):
            failures.append(
                'AMCL position std too large: '
                f'{self.latest_amcl_position_std:.4f} > '
                f'{self.physical_recovery_dynamic_geometry_amcl_position_std_max:.4f} m'
            )

        if self.latest_amcl_yaw_std is None:
            failures.append('AMCL yaw std unavailable')
        elif (
            self.latest_amcl_yaw_std
            > self.physical_recovery_dynamic_geometry_amcl_yaw_std_max
        ):
            failures.append(
                'AMCL yaw std too large: '
                f'{self.latest_amcl_yaw_std:.4f} > '
                f'{self.physical_recovery_dynamic_geometry_amcl_yaw_std_max:.4f} rad'
            )

        if (
            self.latest_scan_receive_time_sec is None
            or not self.is_recent(self.latest_scan_receive_time_sec)
        ):
            failures.append('fresh scored LaserScan unavailable')
        else:
            if self.latest_scan_match_ratio is None:
                failures.append('scan-map match ratio unavailable')
            elif (
                self.latest_scan_match_ratio
                < self.physical_recovery_dynamic_geometry_scan_match_ratio_min
            ):
                failures.append(
                    'scan mismatch is too severe for dynamic-geometry override: '
                    f'match={self.latest_scan_match_ratio:.4f} < '
                    f'{self.physical_recovery_dynamic_geometry_scan_match_ratio_min:.4f}'
                )

            if self.latest_scan_mean_obstacle_distance is None:
                failures.append('scan-map mean distance unavailable')
            elif (
                self.latest_scan_mean_obstacle_distance
                > self.physical_recovery_dynamic_geometry_scan_mean_distance_max
            ):
                failures.append(
                    'scan mismatch is too severe for dynamic-geometry override: '
                    f'mean={self.latest_scan_mean_obstacle_distance:.4f} > '
                    f'{self.physical_recovery_dynamic_geometry_scan_mean_distance_max:.4f} m'
                )

        return len(failures) == 0, failures

    def route_active_callback(self, msg: Bool):
        new_value = bool(msg.data)
        if new_value != self.route_active:
            self.get_logger().info(
                f'Route activity changed: {self.route_active} -> {new_value}'
            )
        self.route_active = new_value
        if new_value:
            self.last_route_active_true_time_sec = self.now_sec()

    def follow_active_callback(self, msg: Bool):
        new_value = bool(msg.data)
        if new_value != self.follow_active:
            self.get_logger().info(
                f'Follow activity changed: {self.follow_active} -> {new_value}'
            )
        self.follow_active = new_value
        if new_value:
            self.last_follow_active_true_time_sec = self.now_sec()

    def docking_active_callback(self, msg: Bool):
        new_value = bool(msg.data)
        if new_value != self.docking_active:
            self.get_logger().info(
                f'Docking activity changed: {self.docking_active} -> {new_value}'
            )
        self.docking_active = new_value
        if new_value:
            self.last_docking_active_true_time_sec = self.now_sec()

    def activity_effective(
        self,
        current_value: bool,
        last_true_time_sec: Optional[float],
    ) -> bool:
        if current_value:
            return True
        if last_true_time_sec is None:
            return False
        return (
            self.now_sec() - last_true_time_sec
            <= self.mission_active_false_grace_sec
        )

    def route_active_effective(self) -> bool:
        return self.activity_effective(
            self.route_active,
            self.last_route_active_true_time_sec,
        )

    def follow_active_effective(self) -> bool:
        return self.activity_effective(
            self.follow_active,
            self.last_follow_active_true_time_sec,
        )

    def docking_active_effective(self) -> bool:
        return self.activity_effective(
            self.docking_active,
            self.last_docking_active_true_time_sec,
        )

    def autonomous_mission_active(self) -> bool:
        """Return True when recovery should bypass probabilistic global AMCL."""
        return (
            self.route_active_effective()
            or self.follow_active_effective()
            or self.docking_active_effective()
        )

    def active_mission_names(self) -> List[str]:
        active: List[str] = []

        if self.route_active_effective():
            active.append('ROUTE')
        if self.follow_active_effective():
            active.append('FOLLOW')
        if self.docking_active_effective():
            active.append('DOCKING')

        return active

    @staticmethod
    def copy_pose_stamped(msg: PoseStamped) -> PoseStamped:
        return copy.deepcopy(msg)

    @staticmethod
    def goal_id_to_hex(goal_id) -> str:
        try:
            return ''.join(f'{int(value):02x}' for value in goal_id.uuid)
        except Exception:
            return 'unknown'

    def router_navigation_status_callback(self, msg: String):
        status_text = str(msg.data).strip()
        status_token = status_text.split('|', 1)[0].strip().upper()
        was_active = self.router_escape_follow_path_active
        self.router_navigation_status = status_token or 'UNKNOWN'
        self.router_escape_follow_path_active = (
            self.router_navigation_status
            == self.router_escape_follow_path_status
        )

        if self.router_escape_follow_path_active and not was_active:
            self.reset_navigation_scan_guard_state()
            self.get_logger().warn(
                'LOCALIZATION SCAN GUARD NOW WATCHING ESCAPE FOLLOWPATH | '
                f'status={self.router_navigation_status} | '
                'brief turning mismatch receives the normal grace window; only '
                'persistent severe mismatch can trigger GT fallback.'
            )
        elif was_active and not self.router_escape_follow_path_active:
            self.reset_navigation_scan_guard_state()
            self.get_logger().info(
                'Localization scan guard left escape FollowPath mode | '
                f'router_status={self.router_navigation_status}'
            )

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
        self.navigate_to_pose_active_v6_12 = len(active_entries) > 0
        self.navigation_active = bool(
            self.navigate_to_pose_active_v6_12 or self.follow_path_active_v6_12
        )
        self.latest_navigation_status_receive_time_sec = now

        if self.navigate_to_pose_active_v6_12:
            current_goal_id_hex = self.goal_id_to_hex(
                active_entries[-1].goal_info.goal_id
            )
            self.latest_navigation_goal_id_hex = current_goal_id_hex
            self.last_navigation_goal_id_hex = current_goal_id_hex

            if not was_active:
                if (
                    self.pre_goal_fail_closed_enabled
                    and self.state == self.STATE_READY
                    and self.localization_ready
                    and self.pre_goal_alignment_is_fail_closed_severe()
                ):
                    reason = (
                        'A new NavigateToPose goal became active while the latest fresh '
                        'stationary scan/GT evidence was already severely misaligned. '
                        'Fail-closed policy is canceling the backend before motion and '
                        'running direct no-spin GT alignment.'
                    )
                    self.get_logger().error('==========================================')
                    self.get_logger().error('PRE-GOAL LOCALIZATION FAIL-CLOSED')
                    self.get_logger().error(reason)
                    self.get_logger().error('==========================================')
                    self.reset_stationary_ready_guard_state()
                    self.begin_navigation_preemption_for_recovery(
                        trigger_source='PRE_GOAL_STATIONARY_ALIGNMENT_GUARD',
                        trigger_reason=reason,
                        post_cancel_action=self.PENDING_ACTION_GT_FALLBACK,
                    )
                    return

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

        # V6.12 shared FollowPath is not a NavigateToPose recovery backend.
        # Do not let a historical NavigateToPose ABORTED entry be reclassified
        # while the Fleet FollowPath action is the active navigation owner.
        if self.follow_path_active_v6_12:
            aborted_entries = []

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

    def follow_path_status_callback_v6_12(self, msg: GoalStatusArray):
        """Count Nav2 FollowPath as active motion for localization health guards.

        This callback intentionally does not create/synthesize a NavigateToPose
        resume goal. During a localization hold the recovery_cmd_vel gate remains
        the physical stop owner; if FollowPath aborts, the V6.12 Fleet coordinator
        redispatches the remaining suffix of the same frozen master path.
        """
        now = self.now_sec()
        active_statuses = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }
        active = any(int(status.status) in active_statuses for status in msg.status_list)
        was_combined = bool(self.navigation_active)
        was_follow = bool(self.follow_path_active_v6_12)
        self.follow_path_active_v6_12 = bool(active)
        self.navigation_active = bool(
            self.navigate_to_pose_active_v6_12 or self.follow_path_active_v6_12
        )
        self.latest_navigation_status_receive_time_sec = now
        if self.follow_path_active_v6_12 and not was_follow:
            if not was_combined:
                self.navigation_active_since_sec = now
            self.get_logger().info(
                'Active FollowPath goal detected for Fleet shared-path localization monitoring.'
            )
        elif was_follow and not self.follow_path_active_v6_12:
            self.get_logger().info(
                'FollowPath is no longer active for Fleet shared-path localization monitoring.'
            )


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
            'Abort diagnosis reuses the conservative automatic-health arbitration: '
            'fresh GT is primary; without GT, scan mismatch must agree with '
            'AMCL/particle uncertainty, and scan-only evidence is suppressed during '
            'faster rotation.'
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
        (
            unhealthy,
            recovered,
            gt_fresh,
            arbitration,
            evidence,
        ) = self.evaluate_runtime_health_evidence()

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
                    f'{self.abort_health_bad_checks_required} | '
                    f'{evidence}'
                )
                self.abort_health_last_log_time_sec = now

        elif recovered:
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
                    f'{self.abort_health_good_checks_required} | '
                    f'{evidence}'
                )
                self.abort_health_last_log_time_sec = now

        else:
            # Fresh GT is in the hysteresis dead-band: not bad enough to force
            # relocalization and not yet back inside the lower healthy thresholds.
            # Do not accumulate either a healthy or unhealthy decision.
            self.abort_health_bad_check_count = 0
            self.abort_health_good_check_count = 0

            if (
                self.abort_health_last_log_time_sec is None
                or now - self.abort_health_last_log_time_sec
                >= self.abort_health_log_interval_sec
            ):
                self.get_logger().info(
                    'ABORT LOCALIZATION CHECK | HYSTERESIS DEAD-BAND | '
                    f'arbitration={arbitration} | {evidence}'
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
                'Starting mission-aware localization recovery automatically. During '
                'ROUTE / FOLLOW / DOCKING this goes directly to Gazebo GT fallback; '
                'otherwise normal global AMCL recovery is used. The captured aborted '
                'goal will be resumed after strict localization acceptance when available.'
            )
            self.get_logger().error('==========================================')

            # Preserve saved_navigation_goal / saved_navigation_was_active for resume.
            self.clear_abort_health_check_state(
                clear_saved_navigation_state=False
            )
            self.begin_context_aware_localization_recovery(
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

        if pending_action == self.PENDING_ACTION_GT_FALLBACK:
            self.global_recovery_trigger_source = str(trigger_source)
            self.global_recovery_trigger_reason = str(trigger_reason)

            self.get_logger().warn('==========================================')
            self.get_logger().warn('MISSION-AWARE DIRECT GT FALLBACK AFTER NAVIGATION CANCELLATION')
            self.get_logger().warn(
                'NavigateToPose has been safely canceled. '
                'Because ROUTE / FOLLOW / DOCKING is active, probabilistic global '
                'AMCL recovery is intentionally skipped.'
            )
            self.get_logger().warn('Starting direct Gazebo GT fallback now.')
            self.get_logger().warn('==========================================')

            self.start_gt_fallback(trigger_reason)
            return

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

        # A captured saved goal is the authoritative resume signal. This is more
        # robust than relying only on saved_navigation_was_active, which may be reset
        # by an unrelated terminal-status path while the actual saved target still
        # exists.
        if self.saved_navigation_goal is None:
            if self.saved_navigation_was_active:
                self.get_logger().error(
                    'Localization recovered, but an active navigation goal was not captured '
                    'before preemption. Navigation cannot be resumed automatically.'
                )
                self.clear_saved_navigation_resume_state()
            return

        self.saved_navigation_was_active = True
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
        self.reset_auto_health_suspect_state()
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
            self.STATE_WAITING_FOR_GT_FALLBACK_STOP,
            self.STATE_WAITING_FOR_GT_FALLBACK_DATA,
            self.STATE_SETTLING_AFTER_GT_INITIALPOSE,
            self.STATE_VERIFYING_GT_ALIGNMENT,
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

    def begin_context_aware_localization_recovery(
        self,
        trigger_source: str,
        trigger_reason: str,
    ):
        """Choose recovery policy from the current autonomous mission context.

        ROUTE / FOLLOW / DOCKING active:
            confirmed localization failure
            -> save/cancel active NavigateToPose when necessary
            -> skip probabilistic global AMCL recovery
            -> direct Gazebo GT fallback
            -> strict refinement/validation
            -> resume the saved navigation goal when available

        No autonomous mission active:
            confirmed localization failure
            -> normal global recovery
            -> max_global_recovery_attempts probabilistic AMCL attempt(s)
            -> GT fallback if those attempts fail

        With the current default max_global_recovery_attempts=1, normal mode is:
            one AMCL global attempt -> GT fallback on failure.
        """
        if self.autonomous_mission_active():
            mission_names = self.active_mission_names()
            mission_text = (
                ', '.join(mission_names)
                if mission_names
                else 'UNKNOWN_AUTONOMOUS_MISSION'
            )

            direct_reason = (
                f'{trigger_reason} '
                f'Active autonomous mission={mission_text}. '
                'Probabilistic global AMCL recovery is intentionally skipped; '
                'using direct Gazebo GT fallback.'
            )

            self.get_logger().error('==========================================')
            self.get_logger().error('MISSION-AWARE LOCALIZATION RECOVERY')
            self.get_logger().error(f'Active mission(s): {mission_text}')
            self.get_logger().error('Confirmed localization failure detected.')
            self.get_logger().warn('Recovery policy: DIRECT GAZEBO GT FALLBACK.')
            self.get_logger().error('==========================================')

            # During an active NavigateToPose task, recovery must first save the
            # current goal and cancel navigation so the refinement spin has exclusive
            # ownership of robot motion.
            if (
                self.cancel_navigation_before_recovery
                and self.navigation_active
            ):
                self.begin_navigation_preemption_for_recovery(
                    trigger_source=trigger_source,
                    trigger_reason=direct_reason,
                    post_cancel_action=self.PENDING_ACTION_GT_FALLBACK,
                )
                return

            # No active NavigateToPose owns robot motion. Start the simulation-only
            # fallback immediately. An aborted route goal may already have been saved
            # by the abort classifier; that state is intentionally preserved so it can
            # be resumed after successful localization.
            self.global_recovery_trigger_source = str(trigger_source)
            self.global_recovery_trigger_reason = str(direct_reason)
            self.start_gt_fallback(direct_reason)
            return

        self.get_logger().warn(
            'No ROUTE / FOLLOW / DOCKING mission is active. '
            'Using normal localization-recovery policy: '
            f'{self.max_global_recovery_attempts} probabilistic AMCL global attempt(s), '
            'then Gazebo GT fallback if required.'
        )

        self.begin_global_recovery(
            trigger_source=trigger_source,
            trigger_reason=trigger_reason,
        )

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
        self.reset_auto_health_suspect_state()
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
        """Start the direct no-spin GT/LaserScan alignment pipeline.

        DIRECT_NO_SPIN_GT_ALIGNMENT_ONLY

        This is deliberately the same bounded path used by the active-navigation
        LaserScan guard:
          - save/cancel an active NavigateToPose goal when necessary;
          - wait until odometry proves the robot is stopped;
          - freeze one fresh Gazebo GT pose;
          - publish the GT-derived /initialpose;
          - wait for a completely fresh LaserScan;
          - locally refine x/y/yaw against /map when the raw GT seed is not aligned;
          - resume the exact saved goal only after scan alignment is proven.

        No AMCL global reinitialization and no Nav2 Spin action are used here.
        """
        del request

        if self.recovery_is_active():
            response.success = False
            response.message = (
                'GT LaserScan alignment is already active. '
                f'mode={self.recovery_mode}, state={self.state}'
            )
            return response

        if not self.map_received:
            response.success = False
            response.message = (
                'Cannot start direct GT LaserScan alignment because /map has not '
                'been received yet.'
            )
            return response

        if (
            self.latest_ground_truth_pose is None
            or self.latest_ground_truth_receive_time_sec is None
            or not self.is_recent(self.latest_ground_truth_receive_time_sec)
        ):
            response.success = False
            response.message = (
                'Cannot start direct GT LaserScan alignment because fresh Gazebo '
                'ground-truth data is unavailable.'
            )
            return response

        trigger_source = 'SERVICE_DIRECT_NO_SPIN_GT_ALIGNMENT'
        trigger_reason = (
            'Explicit direct GT LaserScan alignment request. Probabilistic AMCL '
            'global relocalization and recovery spin are intentionally disabled.'
        )

        if self.cancel_navigation_before_recovery and self.navigation_active:
            self.begin_navigation_preemption_for_recovery(
                trigger_source=trigger_source,
                trigger_reason=trigger_reason,
                post_cancel_action=self.PENDING_ACTION_GT_FALLBACK,
            )
            response.success = True
            response.message = (
                'Direct no-spin GT LaserScan alignment started. The active '
                'NavigateToPose goal will be saved and canceled first, then resumed '
                'only after fresh scan-to-map alignment is proven.'
            )
            return response

        self.global_recovery_trigger_source = trigger_source
        self.global_recovery_trigger_reason = trigger_reason
        self.start_gt_fallback(trigger_reason)

        response.success = True
        response.message = (
            'Direct no-spin GT LaserScan alignment started. The supervisor will '
            'wait for physical stop, seed AMCL from fresh GT, locally refine the '
            'pose against /map when needed, and accept only after a fresh LaserScan '
            'is aligned. No global relocalization or spin will run.'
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
        msg.header.stamp = Time().to_msg()  # latest available TF; avoids future extrapolation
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
        self.reset_auto_health_suspect_state()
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

    def reset_auto_health_suspect_state(self):
        """Clear the continuous-failure window used by READY-state health monitoring."""
        self.auto_health_bad_check_count = 0
        self.auto_health_suspect_start_time_sec = None
        self.auto_health_suspect_arbitration = 'NONE'
        self.auto_health_suspect_evidence = ''

    def reset_navigation_scan_guard_state(self):
        """Clear the navigation-time severe scan deviation grace window."""
        self.navigation_scan_guard_suspect_start_time_sec = None
        self.navigation_scan_guard_bad_check_count = 0
        self.navigation_scan_guard_last_log_time_sec = None
        self.navigation_scan_guard_pause_start_time_sec = None
        self.navigation_scan_guard_total_paused_sec = 0.0

    def navigation_alignment_is_severe_now(self) -> bool:
        """Return True only for genuine localization evidence.

        In simulation, fresh Gazebo GT is the independent arbiter. A severe scan
        mismatch with healthy GT is dynamic geometry (another robot, toppled robot,
        actor, or moved object), not proof that this robot's map->odom is wrong.
        """
        scan_score_fresh = (
            self.latest_scan_receive_time_sec is not None
            and self.is_recent(self.latest_scan_receive_time_sec)
            and self.latest_scan_match_ratio is not None
            and self.latest_scan_mean_obstacle_distance is not None
        )
        gt_error_fresh = (
            self.latest_ground_truth_receive_time_sec is not None
            and self.is_recent(self.latest_ground_truth_receive_time_sec)
            and self.latest_gt_position_error is not None
            and self.latest_gt_yaw_error is not None
        )

        severe_scan = bool(
            scan_score_fresh
            and self.latest_scan_match_ratio
            < self.navigation_scan_guard_match_ratio_min
            and self.latest_scan_mean_obstacle_distance
            > self.navigation_scan_guard_mean_distance_max
        )
        severe_gt = bool(
            gt_error_fresh
            and (
                self.latest_gt_position_error
                > self.auto_health_gt_position_error_max
                or self.latest_gt_yaw_error
                > self.auto_health_gt_yaw_error_max
            )
        )

        if gt_error_fresh:
            return severe_gt

        # Without fresh GT, retain the legacy scan-only fallback.
        return severe_scan

    def reset_stationary_ready_guard_state(self) -> None:
        self.stationary_ready_guard_suspect_start_wall = None
        self.stationary_ready_guard_bad_check_count = 0
        self.stationary_ready_guard_last_log_wall = None

    def stationary_ready_alignment_evidence(self):
        """Return fresh severe stationary evidence with GT as primary arbiter."""
        scan_fresh = bool(
            self.latest_scan_receive_time_sec is not None
            and self.is_recent(self.latest_scan_receive_time_sec)
            and self.latest_scan_match_ratio is not None
            and self.latest_scan_mean_obstacle_distance is not None
        )
        gt_fresh = bool(
            self.latest_ground_truth_receive_time_sec is not None
            and self.is_recent(self.latest_ground_truth_receive_time_sec)
            and self.latest_gt_position_error is not None
            and self.latest_gt_yaw_error is not None
        )

        severe_scan = bool(
            scan_fresh
            and self.latest_scan_match_ratio < self.navigation_scan_guard_match_ratio_min
            and self.latest_scan_mean_obstacle_distance
            > self.navigation_scan_guard_mean_distance_max
        )
        severe_gt = bool(
            gt_fresh
            and (
                self.latest_gt_position_error > self.auto_health_gt_position_error_max
                or self.latest_gt_yaw_error > self.auto_health_gt_yaw_error_max
            )
        )

        # Fresh GT is authoritative in simulation. Bad scan geometry with healthy GT
        # is another robot / actor / moved object, not localization failure.
        severe_bad = severe_gt if gt_fresh else severe_scan
        evidence_time = max(
            self.latest_scan_receive_time_sec if scan_fresh else -1.0,
            self.latest_ground_truth_receive_time_sec if gt_fresh else -1.0,
        )
        evidence = (
            f'severe_scan={severe_scan}, severe_gt={severe_gt}, '
            f'scan_match={self.latest_scan_match_ratio}, '
            f'scan_mean={self.latest_scan_mean_obstacle_distance}, '
            f'gt_pos={self.latest_gt_position_error}, '
            f'gt_yaw={self.latest_gt_yaw_error}'
        )
        return severe_bad, severe_scan, severe_gt, evidence_time, evidence

    def evaluate_stationary_ready_guard_and_maybe_trigger_alignment_recovery(self):
        if not self.stationary_ready_guard_enabled:
            self.reset_stationary_ready_guard_state()
            return
        if self.state != self.STATE_READY or not self.localization_ready:
            self.reset_stationary_ready_guard_state()
            return
        if self.navigation_active or self.recovery_is_active():
            self.reset_stationary_ready_guard_state()
            return
        if self.abort_health_check_pending:
            return

        stopped, _ = self.evaluate_robot_stopped()
        if not stopped:
            self.reset_stationary_ready_guard_state()
            return

        severe_bad, severe_scan, severe_gt, evidence_time, evidence = (
            self.stationary_ready_alignment_evidence()
        )
        if evidence_time < 0.0:
            return
        if (
            self.stationary_ready_guard_last_evidence_time_sec is not None
            and evidence_time <= self.stationary_ready_guard_last_evidence_time_sec
        ):
            return
        self.stationary_ready_guard_last_evidence_time_sec = evidence_time

        wall_now = time.monotonic()
        if not severe_bad:
            if self.stationary_ready_guard_suspect_start_wall is not None:
                self.get_logger().info(
                    'STATIONARY LOCALIZATION GUARD | RECOVERED NATURALLY | '
                    f'{evidence}'
                )
            self.reset_stationary_ready_guard_state()
            return

        if self.stationary_ready_guard_suspect_start_wall is None:
            self.stationary_ready_guard_suspect_start_wall = wall_now
            self.stationary_ready_guard_bad_check_count = 0
            self.get_logger().warn(
                'STATIONARY LOCALIZATION GUARD | POST-GOAL MISMATCH SUSPECTED | '
                f'grace={self.stationary_ready_guard_grace_sec:.2f} real s | '
                f'{evidence}'
            )

        self.stationary_ready_guard_bad_check_count += 1
        elapsed = max(
            0.0,
            wall_now - self.stationary_ready_guard_suspect_start_wall,
        )
        if (
            self.stationary_ready_guard_last_log_wall is None
            or wall_now - self.stationary_ready_guard_last_log_wall
            >= self.stationary_ready_guard_log_interval_sec
        ):
            self.get_logger().warn(
                'STATIONARY LOCALIZATION GUARD | VERIFYING | '
                f'bad={self.stationary_ready_guard_bad_check_count}/'
                f'{self.stationary_ready_guard_bad_checks_required} | '
                f'elapsed={elapsed:.2f}/'
                f'{self.stationary_ready_guard_grace_sec:.2f} real s | '
                f'{evidence}'
            )
            self.stationary_ready_guard_last_log_wall = wall_now

        if (
            elapsed < self.stationary_ready_guard_grace_sec
            or self.stationary_ready_guard_bad_check_count
            < self.stationary_ready_guard_bad_checks_required
        ):
            return

        reason = (
            'Robot remained physically stationary but localization stayed severely '
            f'misaligned for {elapsed:.2f} real seconds across '
            f'{self.stationary_ready_guard_bad_check_count} fresh checks. '
            f'{evidence}. The motion gate is being closed before any new goal, and '
            'direct no-spin Gazebo GT alignment will repair map->odom.'
        )
        self.get_logger().error('==========================================')
        self.get_logger().error('STATIONARY POST-GOAL LOCALIZATION FAILURE CONFIRMED')
        self.get_logger().error(reason)
        self.get_logger().error('==========================================')
        self.reset_stationary_ready_guard_state()
        self.global_recovery_trigger_source = 'STATIONARY_POST_GOAL_GUARD'
        self.global_recovery_trigger_reason = reason
        self.start_gt_fallback(reason)

    def pre_goal_alignment_is_fail_closed_severe(self) -> bool:
        severe_bad, severe_scan, severe_gt, _, _ = (
            self.stationary_ready_alignment_evidence()
        )
        # Fail closed immediately only when GT itself is severe, or when GT is
        # unavailable and scan geometry is severe. Healthy GT suppresses scan-only
        # dynamic-obstacle false alarms.
        return bool(severe_bad and (severe_gt or severe_scan))

    def publish_group_recovery_trigger(self, reason: str) -> None:
        if self.independent_robot_localization_recovery:
            return

        message = String()
        message.data = (
            f'{self.get_namespace()}|{time.monotonic():.6f}|{reason}'
        )
        self.group_recovery_trigger_pub.publish(message)

    def group_recovery_trigger_callback(self, message: String) -> None:
        """Join group recovery only when explicitly enabled."""
        if self.independent_robot_localization_recovery:
            return
        if not self.navigation_scan_guard_enabled:
            return
        if self.recovery_is_active():
            return
        if not self.navigation_active:
            return
        if self.abort_health_check_pending:
            return
        if not self.navigation_alignment_is_severe_now():
            return

        reason = (
            'Synchronized multi-robot GT fallback requested by '
            f'{message.data}. This active robot also has fresh severe '
            'scan/GT localization mismatch, so it is joining immediately.'
        )
        self.get_logger().error('==========================================')
        self.get_logger().error('SYNCHRONIZED GROUP GT ALIGNMENT TRIGGERED')
        self.get_logger().error(reason)
        self.get_logger().error('==========================================')
        self.reset_navigation_scan_guard_state()
        self.begin_navigation_preemption_for_recovery(
            trigger_source='SYNCHRONIZED_GROUP_GT_FALLBACK',
            trigger_reason=reason,
            post_cancel_action=self.PENDING_ACTION_GT_FALLBACK,
        )

    def evaluate_navigation_scan_guard_and_maybe_trigger_alignment_recovery(self):
        """Stop and repair persistent localization divergence during navigation.

        This guard is shared by robot_1, robot_2 and robot_3. It does not use global
        AMCL relocalization and it never starts a Spin action.
        """
        if not self.navigation_scan_guard_enabled:
            self.reset_navigation_scan_guard_state()
            return

        # Do not start a second alignment while one is already running.
        if self.recovery_is_active():
            return

        navigation_motion_active = (
            self.navigation_active
            or self.router_escape_follow_path_active
        )
        if not navigation_motion_active:
            self.reset_navigation_scan_guard_state()
            return

        if self.abort_health_check_pending:
            return

        now = self.now_sec()

        # WALL_CLOCK_TEN_SECOND_NAVIGATION_GUARD
        # The grace period is ten actual elapsed seconds, independent of
        # Gazebo real-time factor. ROS/simulation time is still used elsewhere.
        wall_now = time.monotonic()

        scan_score_fresh = (
            self.latest_scan_receive_time_sec is not None
            and self.is_recent(self.latest_scan_receive_time_sec)
            and self.latest_scan_match_ratio is not None
            and self.latest_scan_mean_obstacle_distance is not None
        )

        gt_error_fresh = (
            self.latest_ground_truth_receive_time_sec is not None
            and self.is_recent(self.latest_ground_truth_receive_time_sec)
            and self.latest_gt_position_error is not None
            and self.latest_gt_yaw_error is not None
        )

        if not scan_score_fresh and not gt_error_fresh:
            return

        evidence_time = max(
            self.latest_scan_receive_time_sec
            if scan_score_fresh and self.latest_scan_receive_time_sec is not None
            else -1.0,
            self.latest_ground_truth_receive_time_sec
            if gt_error_fresh and self.latest_ground_truth_receive_time_sec is not None
            else -1.0,
        )

        if (
            self.navigation_scan_guard_last_scan_time_sec is not None
            and evidence_time <= self.navigation_scan_guard_last_scan_time_sec
        ):
            return

        self.navigation_scan_guard_last_scan_time_sec = evidence_time

        # EXACT_TEN_SECOND_GT_ALIGNMENT_POLICY
        # Do not pause the 10-second mismatch window while the robot is turning.
        # A transient turn can still recover naturally inside the same 10-second grace.
        self.navigation_scan_guard_pause_start_time_sec = None
        self.navigation_scan_guard_total_paused_sec = 0.0

        severe_scan = bool(
            scan_score_fresh
            and self.latest_scan_match_ratio
            < self.navigation_scan_guard_match_ratio_min
            and self.latest_scan_mean_obstacle_distance
            > self.navigation_scan_guard_mean_distance_max
        )

        # This fallback closes the failure mode observed on all three robots:
        # the map pose can be many metres from Gazebo while exact-time scan scoring
        # is unavailable. Fresh GT is simulation ground truth and is safe to use as
        # independent evidence that AMCL / map->odom is wrong.
        severe_gt = bool(
            gt_error_fresh
            and (
                self.latest_gt_position_error
                > self.auto_health_gt_position_error_max
                or self.latest_gt_yaw_error
                > self.auto_health_gt_yaw_error_max
            )
        )

        # RECOVERY_AWARE_SCAN_ISOLATION_V1
        # Fresh healthy GT proves this robot's localization is still correct. A bad
        # scan in that case is dynamic geometry and must not reseed map->odom.
        scan_only_dynamic_geometry = bool(
            severe_scan
            and gt_error_fresh
            and not severe_gt
        )

        if scan_only_dynamic_geometry:
            if self.navigation_scan_guard_suspect_start_time_sec is not None:
                self.get_logger().info(
                    'NAVIGATION ALIGNMENT GUARD | DYNAMIC SCAN GEOMETRY | '
                    'fresh GT remains healthy; clearing scan-only suspicion without '
                    'changing AMCL.'
                )
            self.reset_navigation_scan_guard_state()
            return

        severe_bad = severe_gt or (severe_scan and not gt_error_fresh)

        if not severe_bad:
            if self.navigation_scan_guard_suspect_start_time_sec is not None:
                elapsed = max(
                    0.0,
                    wall_now - self.navigation_scan_guard_suspect_start_time_sec,
                )
                self.get_logger().info(
                    'NAVIGATION ALIGNMENT GUARD | RECOVERED NATURALLY | '
                    f'after={elapsed:.2f} real s | navigation continues.'
                )
            self.reset_navigation_scan_guard_state()
            return

        if self.navigation_scan_guard_suspect_start_time_sec is None:
            self.navigation_scan_guard_suspect_start_time_sec = wall_now
            self.navigation_scan_guard_bad_check_count = 0
            self.get_logger().warn(
                'NAVIGATION ALIGNMENT GUARD | PERSISTENT MISMATCH SUSPECTED | '
                f'grace={self.navigation_scan_guard_grace_sec:.2f} real s | '
                f'severe_scan={severe_scan} | severe_gt={severe_gt} | '
                f'scan_match={self.latest_scan_match_ratio} | '
                f'scan_mean={self.latest_scan_mean_obstacle_distance} | '
                f'gt_pos={self.latest_gt_position_error} m | '
                f'gt_yaw={self.latest_gt_yaw_error} rad'
            )

        self.navigation_scan_guard_bad_check_count += 1
        elapsed = max(
            0.0,
            wall_now - self.navigation_scan_guard_suspect_start_time_sec,
        )

        if (
            self.navigation_scan_guard_last_log_time_sec is None
            or wall_now - self.navigation_scan_guard_last_log_time_sec
            >= self.navigation_scan_guard_log_interval_sec
        ):
            self.get_logger().warn(
                'NAVIGATION ALIGNMENT GUARD | WAITING FOR NATURAL REALIGNMENT | '
                f'bad={self.navigation_scan_guard_bad_check_count}/'
                f'{self.navigation_scan_guard_bad_checks_required} | '
                f'elapsed={elapsed:.2f}/'
                f'{self.navigation_scan_guard_grace_sec:.2f} real s | '
                f'severe_scan={severe_scan} | severe_gt={severe_gt}'
            )
            self.navigation_scan_guard_last_log_time_sec = wall_now

        if (
            elapsed < self.navigation_scan_guard_grace_sec
            or self.navigation_scan_guard_bad_check_count
            < self.navigation_scan_guard_bad_checks_required
        ):
            return

        reason = (
            'Active navigation localization remained persistently misaligned for '
            f'{elapsed:.2f} real seconds across '
            f'{self.navigation_scan_guard_bad_check_count} fresh checks. '
            f'severe_scan={severe_scan}, severe_gt={severe_gt}, '
            f'scan_match={self.latest_scan_match_ratio}, '
            f'scan_mean_distance={self.latest_scan_mean_obstacle_distance}, '
            f'gt_position_error={self.latest_gt_position_error}, '
            f'gt_yaw_error={self.latest_gt_yaw_error}. '
            'The selected robot will stop, receive a direct no-spin GT seed, '
            'prove fresh LaserScan alignment, and then resume the saved goal.'
        )

        self.get_logger().error('==========================================')
        self.get_logger().error('DIRECT GT LASER ALIGNMENT TRIGGERED')
        self.get_logger().error(reason)
        self.get_logger().error('==========================================')

        # Independent mode (default) does not publish a cross-robot trigger.
        # The method is retained only for an explicitly enabled synchronized mode.
        self.publish_group_recovery_trigger(reason)
        self.reset_navigation_scan_guard_state()
        if self.router_escape_follow_path_active and not self.navigation_active:
            self.global_recovery_trigger_source = (
                'NAVIGATION_SCAN_ALIGNMENT_GUARD_ESCAPE_FOLLOW_PATH'
            )
            self.global_recovery_trigger_reason = reason
            self.get_logger().error(
                'ESCAPE FOLLOWPATH PERSISTENT MISALIGNMENT ACCEPTED | '
                'router will cancel direct FollowPath; starting independent GT fallback'
            )
            self.start_gt_fallback(reason)

        elif (
            self.follow_path_active_v6_12
            and not self.navigate_to_pose_active_v6_12
        ):
            # ==============================================================
            # OMOKAI_STAGE2K_P1_2R_FLEET_FOLLOWPATH_LOCALIZATION_RECOVERY
            # ==============================================================
            #
            # A Fleet formation follower owns a Nav2 FollowPath action, NOT a
            # NavigateToPose action.
            #
            # Do not enter the NavigateToPose save/cancel/resume pipeline:
            #
            #   - there may be no /goal_pose endpoint to capture;
            #   - the NavigateToPose cancel service owns a different action;
            #   - goals_canceling=0 is therefore expected, not a recovery
            #     failure.
            #
            # Localization recovery itself remains fully authoritative:
            #
            #   localization_ready=false
            #       -> recovery_cmd_vel_gate physically stops this robot
            #       -> GT/AMCL + fresh LaserScan alignment runs unchanged
            #       -> localization_ready=true releases physical motion
            #
            # The existing Fleet/Formation layer retains FollowPath ownership.
            # If FollowPath terminates during the localization hold, its
            # existing coordinator retry/redispatch logic remains responsible
            # for the shared master-path suffix.
            self.global_recovery_trigger_source = (
                'NAVIGATION_SCAN_ALIGNMENT_GUARD_FLEET_FOLLOW_PATH'
            )
            self.global_recovery_trigger_reason = reason

            # Explicitly discard NavigateToPose resume state. This recovery
            # cycle does not own, synthesize or resume a NavigateToPose goal.
            self.clear_saved_navigation_resume_state()
            self.saved_navigation_was_active = False

            self.get_logger().error(
                'OMOKAI STAGE2K P1.2R FLEET FOLLOWPATH LOCALIZATION '
                'RECOVERY | '
                f'robot={self.logical_robot_id} | '
                'FollowPath=ACTIVE | NavigateToPose=INACTIVE | '
                'NavigateToPose goal capture=CANCELLED_BY_DESIGN | '
                'NavigateToPose cancellation=CANCELLED_BY_DESIGN | '
                'physical_stop=RECOVERY_CMD_VEL_GATE | '
                'localization=INDEPENDENT_GT_ALIGNMENT'
            )

            self.start_gt_fallback(reason)

        else:
            self.begin_navigation_preemption_for_recovery(
                trigger_source='NAVIGATION_SCAN_ALIGNMENT_GUARD',
                trigger_reason=reason,
                post_cancel_action=self.PENDING_ACTION_GT_FALLBACK,
            )

    def evaluate_runtime_health_evidence(
        self,
    ) -> Tuple[bool, bool, bool, str, str]:
        """Evaluate runtime localization health using conservative arbitration.

        Returns:
            unhealthy:
                True only when current evidence is strong enough to count toward
                automatic global recovery.

            recovered:
                True when evidence is clearly back inside the healthy region.
                With fresh GT this uses lower recovery thresholds to provide
                hysteresis. The region between failure and recovery thresholds is
                deliberately a dead-band: it neither triggers nor declares recovery.

            gt_fresh:
                Whether fresh Gazebo GT is currently the independent arbiter.

            arbitration:
                Human-readable source of the decision.

            evidence:
                Compact diagnostic string for logs.

        Decision policy:
            1. When fresh GT exists, ONLY GT position/yaw disagreement may trigger
               automatic relocalization. Scan mismatch remains diagnostic, so a
               dynamic obstacle or temporary laser deformation cannot trigger recovery.

            2. Without fresh GT, scan mismatch must agree with independent
               AMCL/particle uncertainty. Scan mismatch alone is insufficient.

            3. Without GT, scan-only evidence is suppressed while the robot rotates
               faster than auto_health_scan_only_max_angular_speed because scan-map
               scoring is less trustworthy during stronger turns.
        """

        def fmt(value: Optional[float]) -> str:
            if value is None:
                return 'n/a'
            return f'{float(value):.4f}'

        scan_available = (
            self.latest_scan_match_ratio is not None
            and self.latest_scan_mean_obstacle_distance is not None
        )
        scan_bad = False
        if scan_available:
            scan_bad = (
                self.latest_scan_match_ratio
                < self.auto_health_scan_match_ratio_min
                and self.latest_scan_mean_obstacle_distance
                > self.auto_health_scan_mean_obstacle_distance_max
            )

        uncertainty_reasons: List[str] = []

        if (
            self.latest_amcl_position_std is not None
            and self.latest_amcl_position_std
            > self.auto_health_scan_only_amcl_position_std_min
        ):
            uncertainty_reasons.append(
                'amcl_pos_std>'
                f'{self.auto_health_scan_only_amcl_position_std_min:.3f}'
            )

        if (
            self.latest_amcl_yaw_std is not None
            and self.latest_amcl_yaw_std
            > self.auto_health_scan_only_amcl_yaw_std_min
        ):
            uncertainty_reasons.append(
                'amcl_yaw_std>'
                f'{self.auto_health_scan_only_amcl_yaw_std_min:.3f}'
            )

        if (
            self.latest_particle_position_spread is not None
            and self.latest_particle_position_spread
            > self.auto_health_scan_only_particle_position_spread_min
        ):
            uncertainty_reasons.append(
                'particle_pos>'
                f'{self.auto_health_scan_only_particle_position_spread_min:.3f}'
            )

        if (
            self.latest_particle_yaw_spread is not None
            and self.latest_particle_yaw_spread
            > self.auto_health_scan_only_particle_yaw_spread_min
        ):
            uncertainty_reasons.append(
                'particle_yaw>'
                f'{self.auto_health_scan_only_particle_yaw_spread_min:.3f}'
            )

        uncertainty_bad = len(uncertainty_reasons) > 0

        rotation_suppressed = (
            self.latest_angular_speed is not None
            and self.latest_angular_speed
            > self.auto_health_scan_only_max_angular_speed
        )

        gt_fresh = (
            self.auto_health_use_ground_truth_when_available
            and self.latest_gt_position_error is not None
            and self.latest_gt_yaw_error is not None
            and self.latest_ground_truth_receive_time_sec is not None
            and self.is_recent(self.latest_ground_truth_receive_time_sec)
        )

        if gt_fresh:
            gt_bad = (
                self.latest_gt_position_error
                > self.auto_health_gt_position_error_max
                or self.latest_gt_yaw_error
                > self.auto_health_gt_yaw_error_max
            )

            gt_recovered = (
                self.latest_gt_position_error
                < self.auto_health_gt_position_recovery_max
                and self.latest_gt_yaw_error
                < self.auto_health_gt_yaw_recovery_max
            )

            unhealthy = gt_bad
            recovered = gt_recovered
            arbitration = 'GAZEBO_GT'
        else:
            unhealthy = (
                scan_bad
                and uncertainty_bad
                and not rotation_suppressed
            )
            recovered = not unhealthy

            if rotation_suppressed:
                arbitration = 'SCAN_PLUS_UNCERTAINTY_SUPPRESSED_BY_ROTATION'
            else:
                arbitration = 'SCAN_PLUS_UNCERTAINTY'

        uncertainty_text = (
            ','.join(uncertainty_reasons)
            if uncertainty_reasons
            else 'none'
        )

        evidence = (
            f'arbitration={arbitration}, '
            f'scan_match={fmt(self.latest_scan_match_ratio)}, '
            f'scan_mean_dist={fmt(self.latest_scan_mean_obstacle_distance)} m, '
            f'scan_bad={scan_bad}, '
            f'amcl_pos_std={fmt(self.latest_amcl_position_std)} m, '
            f'amcl_yaw_std={fmt(self.latest_amcl_yaw_std)} rad, '
            f'particle_pos={fmt(self.latest_particle_position_spread)} m, '
            f'particle_yaw={fmt(self.latest_particle_yaw_spread)} rad, '
            f'uncertainty_bad={uncertainty_bad}({uncertainty_text}), '
            f'angular_speed={fmt(self.latest_angular_speed)} rad/s, '
            f'rotation_suppressed={rotation_suppressed}'
        )

        if gt_fresh:
            evidence += (
                f', gt_pos={fmt(self.latest_gt_position_error)} m, '
                f'gt_yaw={fmt(self.latest_gt_yaw_error)} rad'
            )

        return (
            unhealthy,
            recovered,
            gt_fresh,
            arbitration,
            evidence,
        )

    def evaluate_ready_health_and_maybe_trigger_recovery(self):
        """Monitor an accepted localization without overreacting to temporary noise.

        A temporary LaserScan deviation, a dynamic obstacle, or a short GT disagreement
        first enters a SUSPECT window. The robot gets a chance to recover naturally.

        Automatic global recovery starts only when:
          - strong unhealthy evidence stays continuous for
            auto_health_failure_duration_sec, AND
          - at least auto_health_bad_checks_required fresh samples agree.

        Fresh Gazebo GT is the primary simulation arbiter. Therefore, while fresh GT
        is available, a dynamic obstacle may distort scan-map scores but scan mismatch
        alone cannot trigger relocalization.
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

        # Evaluate every fresh scored scan only once.
        if self.latest_scan_receive_time_sec is None:
            return

        if (
            self.last_auto_health_scan_time_sec is not None
            and self.latest_scan_receive_time_sec
            <= self.last_auto_health_scan_time_sec
        ):
            return

        self.last_auto_health_scan_time_sec = self.latest_scan_receive_time_sec

        if not self.is_recent(self.latest_scan_receive_time_sec):
            return

        (
            unhealthy,
            recovered,
            gt_fresh,
            arbitration,
            evidence,
        ) = self.evaluate_runtime_health_evidence()

        if unhealthy:
            if self.auto_health_suspect_start_time_sec is None:
                self.auto_health_suspect_start_time_sec = now
                self.auto_health_bad_check_count = 0
                self.auto_health_suspect_arbitration = arbitration
                self.auto_health_suspect_evidence = evidence

                self.get_logger().warn(
                    'AUTO HEALTH MONITOR | ENTERING SUSPECT WINDOW | '
                    f'giving localization up to '
                    f'{self.auto_health_failure_duration_sec:.2f} sim s of '
                    'continuous bad evidence before recovery can trigger | '
                    f'{evidence}'
                )

            self.auto_health_bad_check_count += 1
            self.auto_health_suspect_arbitration = arbitration
            self.auto_health_suspect_evidence = evidence

            suspect_elapsed = (
                now - self.auto_health_suspect_start_time_sec
                if self.auto_health_suspect_start_time_sec is not None
                else 0.0
            )

            if (
                self.last_auto_health_log_time_sec is None
                or now - self.last_auto_health_log_time_sec
                >= self.auto_health_log_interval_sec
            ):
                self.get_logger().warn(
                    'AUTO HEALTH MONITOR | SUSPECT / UNHEALTHY | '
                    f'bad={self.auto_health_bad_check_count}/'
                    f'{self.auto_health_bad_checks_required} minimum | '
                    f'continuous_bad={suspect_elapsed:.2f}/'
                    f'{self.auto_health_failure_duration_sec:.2f} sim s | '
                    f'{evidence}'
                )
                self.last_auto_health_log_time_sec = now

            duration_ready = (
                suspect_elapsed >= self.auto_health_failure_duration_sec
            )
            sample_count_ready = (
                self.auto_health_bad_check_count
                >= self.auto_health_bad_checks_required
            )

            if not duration_ready or not sample_count_ready:
                return

            reason = (
                'Persistent localization-health failure remained continuously '
                f'unhealthy for {suspect_elapsed:.2f} simulation seconds across '
                f'{self.auto_health_bad_check_count} fresh samples. '
                f'{evidence}. GT arbitration used={gt_fresh}.'
            )

            self.get_logger().error('==========================================')
            self.get_logger().error(
                'AUTOMATIC GHOSTING / LOCALIZATION FAILURE DETECTED'
            )
            self.get_logger().error(reason)
            self.get_logger().error(
                'Starting mission-aware localization recovery automatically.'
            )
            self.get_logger().error('==========================================')

            self.begin_context_aware_localization_recovery(
                trigger_source='AUTO_HEALTH_MONITOR',
                trigger_reason=reason,
            )
            return

        if recovered:
            had_suspect_window = (
                self.auto_health_suspect_start_time_sec is not None
                or self.auto_health_bad_check_count > 0
            )

            if had_suspect_window:
                self.get_logger().info(
                    'AUTO HEALTH MONITOR | RECOVERED NATURALLY BEFORE TRIGGER | '
                    'continuous-failure timer and bad counter reset | '
                    f'{evidence}'
                )

            self.reset_auto_health_suspect_state()

            if (
                not had_suspect_window
                and (
                    self.last_auto_health_log_time_sec is None
                    or now - self.last_auto_health_log_time_sec
                    >= self.auto_health_log_interval_sec
                )
            ):
                self.get_logger().info(
                    'AUTO HEALTH MONITOR | HEALTHY | '
                    f'{evidence}'
                )
                self.last_auto_health_log_time_sec = now

            return

        # Fresh GT can be between the high failure thresholds and the lower recovery
        # thresholds. That hysteresis dead-band is intentionally neither failure nor
        # recovery. Crucially, it also breaks continuity of the failure timer, so a
        # few borderline samples cannot accumulate into a false recovery trigger.
        if self.auto_health_suspect_start_time_sec is not None:
            self.get_logger().info(
                'AUTO HEALTH MONITOR | HYSTERESIS DEAD-BAND | '
                'continuous bad evidence was broken; recovery trigger timer reset | '
                f'{evidence}'
            )

        self.reset_auto_health_suspect_state()

        if (
            self.last_auto_health_log_time_sec is None
            or now - self.last_auto_health_log_time_sec
            >= self.auto_health_log_interval_sec
        ):
            self.get_logger().info(
                'AUTO HEALTH MONITOR | WATCHING HYSTERESIS DEAD-BAND | '
                f'{evidence}'
            )
            self.last_auto_health_log_time_sec = now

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
        """Start simulation-only GT fallback without any recovery spin.

        The trusted Gazebo pose is transformed into the Nav2 map frame and published
        as /initialpose. The supervisor then waits for the map->odom / scan transform
        to reflect that trusted seed and verifies the resulting LaserScan directly
        against /map. If the scan is still misaligned, the trusted GT seed is
        republished at a bounded interval until alignment is proven or timeout occurs.

        Important: the raw LaserScan measurements are never modified. "Forcing the
        scan to align" means forcing the localization transform by reseeding AMCL with
        the correct GT-derived map pose, then proving that fresh scan endpoints align
        with the static map before navigation is resumed.
        """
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
        self.gt_fallback_alignment_start_time_sec = None
        self.gt_fallback_last_republish_time_sec = None
        self.gt_fallback_last_alignment_scan_time_sec = None
        self.gt_fallback_alignment_check_count = 0
        self.gt_fallback_alignment_reseed_cycle_count = 0
        self.frozen_gt_fallback_pose = None
        self.frozen_gt_fallback_capture_time_sec = None
        self.gt_fallback_current_seed_pose = None
        self.gt_fallback_alignment_bad_scan_count = 0
        self.gt_fallback_refinement_attempt_count = 0
        self.gt_fallback_refinement_last_attempt_time_sec = None
        self.gt_fallback_refinement_last_match_ratio = None
        self.gt_fallback_refinement_last_mean_distance = None
        self.physical_recovery_dynamic_geometry_check_count = 0
        self.physical_recovery_dynamic_geometry_override_used = False
        self.latest_refinement_scan_points_base = []
        self.latest_refinement_scan_receive_time_sec = None
        self.reset_navigation_scan_guard_state()
        self.recovery_start_time_sec = self.now_sec()
        self.stop_wait_start_time_sec = self.now_sec()
        self.stop_check_count = 0
        self.reset_scan_validation_data()
        self.publish_state(self.STATE_WAITING_FOR_GT_FALLBACK_STOP)

        self.get_logger().error('==========================================')
        self.get_logger().error('GAZEBO GT FALLBACK STARTED — NO SPIN')
        self.get_logger().error(reason)
        self.get_logger().warn(
            'The supervisor will first wait for /odom to prove that the robot is '
            'physically stationary. Only then will it capture one fresh Gazebo GT '
            'pose, transform it into the Nav2 map frame, freeze that pose for this '
            'recovery cycle, and publish it as trusted /initialpose to AMCL.'
        )
        self.get_logger().warn(
            'No 360-degree recovery spin will run. After the GT seed settles, fresh '
            'LaserScan data will be scored against /map directly.'
        )
        self.get_logger().warn(
            'If the raw frozen GT seed does not align the scan, the supervisor '
            'will run a bounded coarse-to-fine local scan-to-map pose search around '
            'that frozen GT prior, publish the best corrected pose, and verify it '
            'with a completely fresh LaserScan before navigation can resume.'
        )
        self.get_logger().warn(
            'The raw /scan measurements are never altered. Alignment is forced through '
            'the localization transform (map->odom) by reseeding AMCL.'
        )
        self.get_logger().warn(
            'This fallback is deterministic only when T_map_world is configured correctly. '
            'Fresh scan-map validation remains mandatory before navigation resumes.'
        )
        self.get_logger().error('==========================================')

    def capture_frozen_gt_fallback_pose(self) -> bool:
        """Capture exactly one trusted GT-derived map pose after physical stop.

        Every retry in the same GT fallback cycle reuses this frozen pose. This
        prevents AMCL from being repeatedly reseeded toward a moving target while
        the robot is still coasting or while live GT continues to change slightly.
        """
        if (
            self.latest_ground_truth_pose is None
            or self.latest_ground_truth_receive_time_sec is None
            or not self.is_recent(self.latest_ground_truth_receive_time_sec)
            or not self.map_received
        ):
            return False

        gt_map_pose = self.transform_ground_truth_to_map_pose()
        if gt_map_pose is None:
            return False

        self.frozen_gt_fallback_pose = copy.deepcopy(gt_map_pose)
        self.gt_fallback_current_seed_pose = copy.deepcopy(gt_map_pose)
        self.frozen_gt_fallback_capture_time_sec = self.now_sec()

        gt_yaw = self.quaternion_to_yaw(
            float(gt_map_pose.orientation.x),
            float(gt_map_pose.orientation.y),
            float(gt_map_pose.orientation.z),
            float(gt_map_pose.orientation.w),
        )

        self.get_logger().warn('==========================================')
        self.get_logger().warn('GAZEBO GT FALLBACK POSE FROZEN AFTER PHYSICAL STOP')
        self.get_logger().warn(
            f'frozen map pose: x={gt_map_pose.position.x:.4f} m, '
            f'y={gt_map_pose.position.y:.4f} m, '
            f'yaw={gt_yaw:.6f} rad ({math.degrees(gt_yaw):.2f} deg)'
        )
        self.get_logger().warn(
            'All GT fallback reseeds in this recovery cycle will reuse exactly this '
            'same frozen pose until scan alignment is accepted or recovery fails.'
        )
        self.get_logger().warn('==========================================')
        return True

    def publish_gt_fallback_initialpose(self, preserve_alignment_window: bool = False):
        """Publish the frozen trusted GT-derived /initialpose for no-spin fallback."""
        if self.frozen_gt_fallback_pose is None:
            self.get_logger().error(
                'GT fallback initialpose publish requested before a frozen post-stop '
                'GT pose was captured. Refusing to seed AMCL with live moving GT.'
            )
            return

        if self.gt_fallback_current_seed_pose is None:
            self.gt_fallback_current_seed_pose = copy.deepcopy(
                self.frozen_gt_fallback_pose
            )

        gt_map_pose = copy.deepcopy(self.gt_fallback_current_seed_pose)
        now = self.now_sec()
        gt_yaw = self.quaternion_to_yaw(
            float(gt_map_pose.orientation.x),
            float(gt_map_pose.orientation.y),
            float(gt_map_pose.orientation.z),
            float(gt_map_pose.orientation.w),
        )

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = Time().to_msg()  # latest available TF; avoids future extrapolation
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
        if not preserve_alignment_window or self.gt_fallback_alignment_start_time_sec is None:
            self.gt_fallback_alignment_start_time_sec = now
            self.gt_fallback_alignment_check_count = 0
        self.gt_fallback_last_republish_time_sec = now
        self.gt_fallback_last_alignment_scan_time_sec = None
        self.stable_check_count = 0
        self.stop_check_count = 0
        self.spin_goal_attempt_count = 0
        self.spin_convergence_logged = False
        self.reset_scan_validation_data()
        self.publish_ready(False)
        self.publish_state(self.STATE_SETTLING_AFTER_GT_INITIALPOSE)

        self.initialpose_pub.publish(msg)

        action_text = 'FROZEN POSE REPUBLISHED' if preserve_alignment_window else 'FROZEN POSE PUBLISHED'
        self.get_logger().warn('==========================================')
        self.get_logger().warn(f'GAZEBO GT FALLBACK INITIAL POSE {action_text}')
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
            f'Waiting {self.current_gt_fallback_settle_delay():.2f} simulation seconds '
            'for the current GT/refined seed to update the localization transform. '
            'No spin will be performed.'
        )
        self.get_logger().warn('==========================================')

    def begin_gt_fallback_alignment_verification(self):
        """Begin direct fresh-scan validation after a trusted GT seed; no spin."""
        if self.gt_fallback_alignment_start_time_sec is None:
            self.gt_fallback_alignment_start_time_sec = self.now_sec()

        self.gt_fallback_alignment_check_count = 0
        self.gt_fallback_alignment_bad_scan_count = 0
        self.gt_fallback_last_alignment_scan_time_sec = None
        self.reset_scan_validation_data()
        self.publish_state(self.STATE_VERIFYING_GT_ALIGNMENT)

        self.get_logger().warn('==========================================')
        self.get_logger().warn('VERIFYING GAZEBO GT LASER ALIGNMENT — NO SPIN')
        self.get_logger().warn(
            'Fresh /scan data must align with /map before localization is accepted '
            'and the saved navigation goal is resumed.'
        )
        self.get_logger().warn(
            f'Required consecutive aligned scans: '
            f'{self.gt_fallback_alignment_checks_required}'
        )
        self.get_logger().warn(
            f'Alignment timeout per reseed cycle: '
            f'{self.gt_fallback_alignment_timeout_sec:.2f} simulation seconds; '
            f'max extra reseed cycles={self.gt_fallback_alignment_max_reseed_cycles}.'
        )
        self.get_logger().warn('==========================================')

    def evaluate_gt_fallback_alignment(self) -> Tuple[bool, List[str]]:
        """Validate GT fallback using physical stop + fresh GT + fresh scan-map alignment.

        Particle spread and AMCL covariance are intentionally not convergence gates in
        this mode. The trusted GT seed provides the pose, while fresh scan-map geometry
        proves that the resulting map->odom / laser transform is actually aligned.
        """
        failures: List[str] = []

        stopped, stop_reason = self.evaluate_robot_stopped()
        if not stopped:
            failures.append(stop_reason)

        if self.frozen_gt_fallback_pose is None:
            failures.append('frozen post-stop GT fallback pose unavailable')

        if (
            self.latest_ground_truth_pose is None
            or self.latest_ground_truth_receive_time_sec is None
            or not self.is_recent(self.latest_ground_truth_receive_time_sec)
        ):
            failures.append('fresh Gazebo ground truth unavailable')

        if self.latest_scan_receive_time_sec is None or not self.is_recent(
            self.latest_scan_receive_time_sec
        ):
            failures.append('waiting for fresh scored LaserScan')
        else:
            if self.latest_scan_match_ratio is None:
                failures.append('fresh scan-map match ratio unavailable')
            elif self.latest_scan_match_ratio < self.gt_fallback_scan_match_ratio_min:
                failures.append(
                    'scan-map match ratio too low: '
                    f'{self.latest_scan_match_ratio:.4f} < '
                    f'{self.gt_fallback_scan_match_ratio_min:.4f}'
                )

            if self.latest_scan_mean_obstacle_distance is None:
                failures.append('fresh scan-map mean obstacle distance unavailable')
            elif (
                self.latest_scan_mean_obstacle_distance
                > self.gt_fallback_scan_mean_obstacle_distance_max
            ):
                failures.append(
                    'scan-map mean obstacle distance too large: '
                    f'{self.latest_scan_mean_obstacle_distance:.4f} > '
                    f'{self.gt_fallback_scan_mean_obstacle_distance_max:.4f} m'
                )

        aligned = len(failures) == 0
        return aligned, failures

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
        wall_now = time.monotonic()
        recovery_active = self.state not in (
            self.STATE_READY,
            self.STATE_IDLE,
            self.STATE_FAILED,
        )

        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        # The configured multi-robot policy uses GT + scan alignment while
        # navigating. Full AMCL particle statistics are required only during
        # explicit recovery / verification or an abort-health diagnosis.
        if (
            not recovery_active
            and not self.abort_health_check_pending
            and not self.idle_particle_processing_enabled
        ):
            return
        rate_hz = (
            self.recovery_particle_process_rate_hz
            if recovery_active
            else self.healthy_particle_process_rate_hz
        )
        if (
            self.last_particle_process_wall_time is not None
            and wall_now - self.last_particle_process_wall_time
            < 1.0 / rate_hz
        ):
            return
        self.last_particle_process_wall_time = wall_now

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
        self.map_exact_distance_cache = [math.nan] * (
            self.map_width * self.map_height
        )
        self.build_scan_search_offsets()
        self.build_map_distance_field()
        self.map_received = True
        if not self.map_logged_once:
            self.get_logger().info(f'Received /map successfully: {self.map_width}x{self.map_height}, resolution={self.map_resolution:.3f} m, origin=[{self.map_origin_x:.3f}, {self.map_origin_y:.3f}, {self.map_origin_yaw:.3f}]')
            self.map_logged_once = True

    def build_map_distance_field(self):
        """Precompute occupied-cell distance for fast local scan-pose search.

        A bounded multi-source Dijkstra transform is used so candidate scoring is
        O(number_of_beams) instead of repeatedly scanning neighboring map cells.
        Distances are only required up to scan_search_max_distance because larger
        values are intentionally capped by the existing scan scorer as well.
        """
        self.map_distance_field = None
        if (
            self.map_occupied is None
            or self.map_width <= 0
            or self.map_height <= 0
            or self.map_resolution <= 0.0
        ):
            return

        started = time.perf_counter()
        cell_count = self.map_width * self.map_height
        max_distance = max(
            self.scan_search_max_distance,
            self.gt_fallback_scan_mean_obstacle_distance_max,
            self.scan_match_distance,
        )
        distances = [math.inf] * cell_count
        heap: List[Tuple[float, int]] = []

        for index, occupied in enumerate(self.map_occupied):
            if occupied:
                distances[index] = 0.0
                heap.append((0.0, index))

        if not heap:
            self.get_logger().warn(
                'Cannot build scan-refinement distance field: /map has no occupied cells.'
            )
            return

        heapq.heapify(heap)
        diagonal = self.map_resolution * math.sqrt(2.0)
        neighbors = (
            (-1, 0, self.map_resolution),
            (1, 0, self.map_resolution),
            (0, -1, self.map_resolution),
            (0, 1, self.map_resolution),
            (-1, -1, diagonal),
            (-1, 1, diagonal),
            (1, -1, diagonal),
            (1, 1, diagonal),
        )

        while heap:
            distance, index = heapq.heappop(heap)
            if distance != distances[index]:
                continue
            if distance >= max_distance:
                continue

            grid_y, grid_x = divmod(index, self.map_width)
            for dx, dy, move_cost in neighbors:
                nx = grid_x + dx
                ny = grid_y + dy
                if (
                    nx < 0
                    or ny < 0
                    or nx >= self.map_width
                    or ny >= self.map_height
                ):
                    continue

                neighbor_index = ny * self.map_width + nx
                next_distance = distance + move_cost
                if (
                    next_distance < distances[neighbor_index]
                    and next_distance <= max_distance
                ):
                    distances[neighbor_index] = next_distance
                    heapq.heappush(
                        heap,
                        (next_distance, neighbor_index),
                    )

        self.map_distance_field = distances
        elapsed = time.perf_counter() - started
        self.get_logger().info(
            'Built scan-refinement occupancy distance field | '
            f'cells={cell_count} | cap={max_distance:.3f} m | '
            f'wall_time={elapsed:.3f} s'
        )

    def distance_field_obstacle_distance(
        self,
        x_map: float,
        y_map: float,
    ) -> float:
        """Return bounded obstacle distance for fast candidate scoring."""
        if self.map_distance_field is None:
            nearest = self.nearest_occupied_distance(x_map, y_map)
            return (
                self.scan_search_max_distance
                if nearest is None
                else min(nearest, self.scan_search_max_distance)
            )

        grid = self.map_position_to_grid(x_map, y_map)
        if grid is None:
            return self.scan_search_max_distance

        grid_x, grid_y = grid
        index = grid_y * self.map_width + grid_x
        distance = self.map_distance_field[index]
        if not math.isfinite(distance):
            return self.scan_search_max_distance
        return min(distance, self.scan_search_max_distance)

    @staticmethod
    def centered_values(radius: float, step: float) -> List[float]:
        """Symmetric deterministic offsets including both boundaries and zero."""
        radius = max(0.0, float(radius))
        step = max(1.0e-9, float(step))
        count = int(math.floor(radius / step + 1.0e-9))
        values = [float(index) * step for index in range(-count, count + 1)]
        if not values:
            values = [0.0]
        if values[0] > -radius + 1.0e-9:
            values.insert(0, -radius)
        if values[-1] < radius - 1.0e-9:
            values.append(radius)
        if not any(abs(value) <= 1.0e-12 for value in values):
            values.append(0.0)
            values.sort()
        return values

    def pose_yaw(self, pose: Pose) -> float:
        return self.quaternion_to_yaw(
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        )

    def make_planar_pose(self, x: float, y: float, yaw: float) -> Pose:
        qz, qw = self.yaw_to_quaternion_z_w(self.normalize_angle(yaw))
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = 0.0
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def current_gt_fallback_settle_delay(self) -> float:
        if self.gt_fallback_refinement_attempt_count > 0:
            return self.gt_fallback_refinement_settle_delay_sec
        return self.gt_fallback_settle_delay_sec

    def score_refinement_candidate(
        self,
        x: float,
        y: float,
        yaw: float,
        points_base: List[Tuple[float, float]],
        prior_pose: Pose,
        xy_radius_for_prior: float,
        yaw_radius_for_prior: float,
    ) -> Tuple[float, float, float]:
        """Score one candidate base pose against the static occupancy map.

        Returns (quality, match_ratio, mean_obstacle_distance). The quality keeps
        scan geometry dominant while applying a small GT-prior regularizer so a
        repeated bookstore aisle is not preferred merely because it looks similar.
        """
        if not points_base:
            return (-math.inf, 0.0, self.scan_search_max_distance)

        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        matched = 0
        total_distance = 0.0

        for point_x, point_y in points_base:
            endpoint_x = x + cosine * point_x - sine * point_y
            endpoint_y = y + sine * point_x + cosine * point_y
            distance = self.distance_field_obstacle_distance(
                endpoint_x,
                endpoint_y,
            )
            total_distance += distance
            if distance <= self.scan_match_distance:
                matched += 1

        beam_count = len(points_base)
        match_ratio = matched / float(beam_count)
        mean_distance = total_distance / float(beam_count)

        prior_x = float(prior_pose.position.x)
        prior_y = float(prior_pose.position.y)
        prior_yaw = self.pose_yaw(prior_pose)
        position_offset = math.hypot(x - prior_x, y - prior_y)
        yaw_offset = abs(self.normalize_angle(yaw - prior_yaw))

        normalized_position = position_offset / max(xy_radius_for_prior, 1.0e-6)
        normalized_yaw = yaw_offset / max(yaw_radius_for_prior, 1.0e-6)
        distance_term = mean_distance / max(self.scan_search_max_distance, 1.0e-6)

        quality = (
            match_ratio
            - 0.30 * distance_term
            - self.gt_fallback_refinement_prior_weight
            * (normalized_position + normalized_yaw)
        )
        return (quality, match_ratio, mean_distance)

    def select_refinement_points(
        self,
    ) -> Optional[List[Tuple[float, float]]]:
        if (
            not self.latest_refinement_scan_points_base
            or self.latest_refinement_scan_receive_time_sec is None
            or not self.is_recent(self.latest_refinement_scan_receive_time_sec)
        ):
            return None

        points = self.latest_refinement_scan_points_base
        max_beams = max(1, self.gt_fallback_refinement_max_beams)
        if len(points) <= max_beams:
            return list(points)

        selected: List[Tuple[float, float]] = []
        step = len(points) / float(max_beams)
        for sample_index in range(max_beams):
            source_index = min(
                int(sample_index * step),
                len(points) - 1,
            )
            selected.append(points[source_index])
        return selected

    def run_refinement_stage(
        self,
        center_pose: Pose,
        prior_pose: Pose,
        points_base: List[Tuple[float, float]],
        xy_radius: float,
        xy_step: float,
        yaw_radius: float,
        yaw_step: float,
        stage_name: str,
    ) -> Tuple[Pose, float, float, float, int]:
        center_x = float(center_pose.position.x)
        center_y = float(center_pose.position.y)
        center_yaw = self.pose_yaw(center_pose)

        xy_offsets = self.centered_values(xy_radius, xy_step)
        yaw_offsets = self.centered_values(yaw_radius, yaw_step)

        best_pose = copy.deepcopy(center_pose)
        best_quality, best_match, best_mean = self.score_refinement_candidate(
            center_x,
            center_y,
            center_yaw,
            points_base,
            prior_pose,
            max(self.gt_fallback_refinement_coarse_xy_radius, xy_radius),
            max(self.gt_fallback_refinement_coarse_yaw_radius, yaw_radius),
        )
        candidate_count = 1

        for dx in xy_offsets:
            candidate_x = center_x + dx
            for dy in xy_offsets:
                candidate_y = center_y + dy
                for dyaw in yaw_offsets:
                    if (
                        abs(dx) <= 1.0e-12
                        and abs(dy) <= 1.0e-12
                        and abs(dyaw) <= 1.0e-12
                    ):
                        continue

                    candidate_yaw = self.normalize_angle(center_yaw + dyaw)
                    quality, match_ratio, mean_distance = (
                        self.score_refinement_candidate(
                            candidate_x,
                            candidate_y,
                            candidate_yaw,
                            points_base,
                            prior_pose,
                            max(self.gt_fallback_refinement_coarse_xy_radius, xy_radius),
                            max(self.gt_fallback_refinement_coarse_yaw_radius, yaw_radius),
                        )
                    )
                    candidate_count += 1

                    if (
                        quality > best_quality + 1.0e-12
                        or (
                            abs(quality - best_quality) <= 1.0e-12
                            and (
                                match_ratio > best_match + 1.0e-12
                                or (
                                    abs(match_ratio - best_match) <= 1.0e-12
                                    and mean_distance < best_mean
                                )
                            )
                        )
                    ):
                        best_quality = quality
                        best_match = match_ratio
                        best_mean = mean_distance
                        best_pose = self.make_planar_pose(
                            candidate_x,
                            candidate_y,
                            candidate_yaw,
                        )

        best_yaw = self.pose_yaw(best_pose)
        self.get_logger().info(
            f'GT LOCAL REFINEMENT | {stage_name} COMPLETE | '
            f'candidates={candidate_count} | '
            f'best_pose=({best_pose.position.x:.3f}, '
            f'{best_pose.position.y:.3f}, '
            f'{math.degrees(best_yaw):.2f} deg) | '
            f'predicted_match={best_match:.4f} | '
            f'predicted_mean_dist={best_mean:.4f} m | '
            f'quality={best_quality:.5f}'
        )
        return (
            best_pose,
            best_quality,
            best_match,
            best_mean,
            candidate_count,
        )

    def run_gt_fallback_local_refinement(self) -> bool:
        # Run this robot's bounded trusted-GT refinement independently.
        # Raw GT seeding and the reduced local scan search can run in parallel
        # for robot_1, robot_2 and robot_3. There is no shared cross-robot lock.
        # PARALLEL_FAST_GT_REFINEMENT
        return self._run_gt_fallback_local_refinement_unlocked()

    def _run_gt_fallback_local_refinement_unlocked(self) -> bool:
        """Search a bounded map pose around frozen GT and publish the best candidate.

        Returns True only when a refined pose was actually published. The new pose is
        never accepted from predicted score alone; a completely fresh post-publish
        LaserScan must still pass the normal GT-fallback alignment thresholds.
        """
        if not self.gt_fallback_local_refinement_enabled:
            return False
        if self.frozen_gt_fallback_pose is None:
            return False
        if self.map_distance_field is None:
            self.get_logger().warn(
                'GT local refinement skipped: occupancy distance field is unavailable.'
            )
            return False
        if (
            self.gt_fallback_refinement_attempt_count
            >= self.gt_fallback_refinement_max_attempts
        ):
            return False

        points_base = self.select_refinement_points()
        if points_base is None or len(points_base) < self.min_scan_beams:
            self.get_logger().warn(
                'GT local refinement waiting for enough fresh LaserScan points in '
                f'{self.gt_fallback_refinement_base_frame}.'
            )
            return False

        self.gt_fallback_refinement_attempt_count += 1
        attempt = self.gt_fallback_refinement_attempt_count
        expansion = self.gt_fallback_refinement_expansion_per_attempt ** (attempt - 1)

        center_pose = copy.deepcopy(
            self.gt_fallback_current_seed_pose
            if self.gt_fallback_current_seed_pose is not None
            else self.frozen_gt_fallback_pose
        )
        prior_pose = copy.deepcopy(self.frozen_gt_fallback_pose)

        current_quality, current_match, current_mean = self.score_refinement_candidate(
            float(center_pose.position.x),
            float(center_pose.position.y),
            self.pose_yaw(center_pose),
            points_base,
            prior_pose,
            self.gt_fallback_refinement_coarse_xy_radius * expansion,
            min(math.pi, self.gt_fallback_refinement_coarse_yaw_radius * expansion),
        )

        coarse_xy_radius = self.gt_fallback_refinement_coarse_xy_radius * expansion
        coarse_yaw_radius = min(
            math.pi,
            self.gt_fallback_refinement_coarse_yaw_radius * expansion,
        )

        self.get_logger().error('==========================================')
        self.get_logger().error(
            'GT FALLBACK LOCAL SCAN-TO-MAP REFINEMENT STARTED'
        )
        self.get_logger().error(
            f'attempt={attempt}/{self.gt_fallback_refinement_max_attempts} | '
            f'fresh_beams={len(points_base)} | '
            f'coarse_xy_radius=±{coarse_xy_radius:.2f} m | '
            f'coarse_yaw_radius=±{math.degrees(coarse_yaw_radius):.1f} deg'
        )
        self.get_logger().warn(
            f'Current seed predicted score: match={current_match:.4f}, '
            f'mean_distance={current_mean:.4f} m, quality={current_quality:.5f}'
        )
        self.get_logger().error('==========================================')

        started = time.perf_counter()
        coarse_pose, _, coarse_match, coarse_mean, coarse_count = (
            self.run_refinement_stage(
                center_pose=center_pose,
                prior_pose=prior_pose,
                points_base=points_base,
                xy_radius=coarse_xy_radius,
                xy_step=self.gt_fallback_refinement_coarse_xy_step,
                yaw_radius=coarse_yaw_radius,
                yaw_step=self.gt_fallback_refinement_coarse_yaw_step,
                stage_name='COARSE',
            )
        )

        fine_pose, fine_quality, fine_match, fine_mean, fine_count = (
            self.run_refinement_stage(
                center_pose=coarse_pose,
                prior_pose=prior_pose,
                points_base=points_base,
                xy_radius=self.gt_fallback_refinement_fine_xy_radius,
                xy_step=self.gt_fallback_refinement_fine_xy_step,
                yaw_radius=self.gt_fallback_refinement_fine_yaw_radius,
                yaw_step=self.gt_fallback_refinement_fine_yaw_step,
                stage_name='FINE',
            )
        )
        elapsed_wall = time.perf_counter() - started

        match_improvement = fine_match - current_match
        distance_improvement = current_mean - fine_mean
        clearly_better = (
            match_improvement >= self.gt_fallback_refinement_min_match_improvement
            or distance_improvement
            >= self.gt_fallback_refinement_min_distance_improvement
            or fine_match >= self.gt_fallback_scan_match_ratio_min
            or fine_mean <= self.gt_fallback_scan_mean_obstacle_distance_max
        )

        fine_yaw = self.pose_yaw(fine_pose)
        prior_yaw = self.pose_yaw(prior_pose)
        position_correction = math.hypot(
            float(fine_pose.position.x) - float(prior_pose.position.x),
            float(fine_pose.position.y) - float(prior_pose.position.y),
        )
        yaw_correction = abs(self.normalize_angle(fine_yaw - prior_yaw))

        self.get_logger().warn('==========================================')
        self.get_logger().warn('GT FALLBACK LOCAL REFINEMENT RESULT')
        self.get_logger().warn(
            f'candidate_evaluations={coarse_count + fine_count} | '
            f'wall_time={elapsed_wall:.3f} s'
        )
        self.get_logger().warn(
            f'best corrected pose: x={fine_pose.position.x:.4f} m, '
            f'y={fine_pose.position.y:.4f} m, '
            f'yaw={fine_yaw:.6f} rad ({math.degrees(fine_yaw):.2f} deg)'
        )
        self.get_logger().warn(
            f'correction from frozen GT: position={position_correction:.3f} m, '
            f'yaw={math.degrees(yaw_correction):.2f} deg'
        )
        self.get_logger().warn(
            f'predicted score: match {current_match:.4f} -> {fine_match:.4f} '
            f'(delta {match_improvement:+.4f}), '
            f'mean_distance {current_mean:.4f} -> {fine_mean:.4f} m '
            f'(improvement {distance_improvement:+.4f} m), '
            f'quality={fine_quality:.5f}'
        )
        self.get_logger().warn('==========================================')

        self.gt_fallback_refinement_last_attempt_time_sec = self.now_sec()
        self.gt_fallback_refinement_last_match_ratio = fine_match
        self.gt_fallback_refinement_last_mean_distance = fine_mean

        if not clearly_better:
            self.get_logger().warn(
                'GT local refinement did not find a meaningfully better candidate. '
                'The robot remains stopped; the supervisor will wait for another fresh '
                'scan or a later bounded refinement attempt instead of publishing a '
                'worse pose.'
            )
            return False

        self.gt_fallback_current_seed_pose = copy.deepcopy(fine_pose)
        self.gt_fallback_alignment_bad_scan_count = 0
        self.get_logger().error(
            'Publishing the locally scan-refined pose as /initialpose now. '
            'This predicted score is NOT accepted yet; a completely fresh LaserScan '
            'must prove alignment before the saved goal can resume.'
        )
        self.publish_gt_fallback_initialpose(
            preserve_alignment_window=True
        )
        return True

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
        center_index = center_y * self.map_width + center_x

        if self.map_exact_distance_cache is not None:
            cached = self.map_exact_distance_cache[center_index]
            if not math.isnan(cached):
                return None if math.isinf(cached) else cached

        result = None
        for offset_x, offset_y, distance in self.scan_search_offsets:
            test_x = center_x + offset_x
            test_y = center_y + offset_y
            if test_x < 0 or test_y < 0 or test_x >= self.map_width or (test_y >= self.map_height):
                continue
            index = test_y * self.map_width + test_x
            if self.map_occupied[index]:
                result = distance
                break

        if self.map_exact_distance_cache is not None:
            self.map_exact_distance_cache[center_index] = (
                math.inf if result is None else result
            )
        return result

    def scan_monitoring_needed(self) -> bool:
        recovery_active = self.state not in (
            self.STATE_READY,
            self.STATE_IDLE,
            self.STATE_FAILED,
        )

        stationary_ready_monitoring = bool(
            self.stationary_ready_guard_enabled
            and self.state == self.STATE_READY
            and self.localization_ready
        )

        return bool(
            recovery_active
            or self.navigation_active
            or stationary_ready_monitoring
            or self.navigation_scan_guard_suspect_start_time_sec is not None
            or self.stationary_ready_guard_suspect_start_wall is not None
            or self.abort_health_check_pending
        )

    def scan_callback(self, msg: LaserScan):
        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        if not self.map_received:
            return

        if (
            self.scan_monitor_active_only
            and not self.scan_monitoring_needed()
        ):
            self.pending_scans.clear()
            return

        # deque(maxlen=1) retains only the newest scan.
        self.pending_scans.append(msg)

    def process_pending_scan(self):
        """Score delayed scans at an adaptive CPU-safe rate."""
        if not self.pending_scans or not self.map_received:
            return

        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        if (
            self.scan_monitor_active_only
            and not self.scan_monitoring_needed()
        ):
            self.pending_scans.clear()
            return

        wall_now = time.monotonic()
        high_rate_needed = (
            self.state not in (
                self.STATE_READY,
                self.STATE_IDLE,
                self.STATE_FAILED,
            )
            or self.navigation_scan_guard_suspect_start_time_sec is not None
            or self.abort_health_check_pending
        )
        rate_hz = (
            self.recovery_scan_score_rate_hz
            if high_rate_needed
            else self.healthy_scan_score_rate_hz
        )
        if (
            self.last_scan_score_wall_time is not None
            and wall_now - self.last_scan_score_wall_time < 1.0 / rate_hz
        ):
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

        self.last_scan_score_wall_time = wall_now
        beam_limit = (
            self.max_scan_beams
            if high_rate_needed
            else self.active_scan_max_beams
        )
        self.score_scan_against_map(
            selected_scan,
            max_beams=beam_limit,
        )

    def score_scan_against_map(
        self,
        msg: LaserScan,
        max_beams: Optional[int] = None,
    ):
        scan_frame = msg.header.frame_id.strip()
        if not scan_frame:
            return
        scan_time = Time.from_msg(msg.header.stamp)
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                scan_frame,
                scan_time,
                timeout=Duration(seconds=self.scan_tf_timeout_sec),
            )
        except Exception as exact_exc:
            try:
                # ros_gz scan stamps and AMCL / odom TF publication can be offset by
                # a small amount. Use the latest coherent transform rather than
                # dropping every scan score. The 10-second persistent guard prevents
                # one approximate sample from triggering recovery.
                transform = self.tf_buffer.lookup_transform(
                    'map',
                    scan_frame,
                    Time(),
                    timeout=Duration(seconds=self.scan_tf_timeout_sec),
                )
            except Exception as latest_exc:
                self.log_scan_tf_warning(
                    f'exact={exact_exc}; latest={latest_exc}'
                )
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
        beam_limit = (
            self.max_scan_beams
            if max_beams is None
            else max(
                self.min_scan_beams,
                min(self.max_scan_beams, int(max_beams)),
            )
        )

        if len(valid_indices) > beam_limit:
            selected_indices = []
            step = len(valid_indices) / float(beam_limit)
            for sample_index in range(beam_limit):
                source_index = int(sample_index * step)
                source_index = min(source_index, len(valid_indices) - 1)
                selected_indices.append(valid_indices[source_index])
        else:
            selected_indices = valid_indices

        # Build base-frame scan points only while GT fallback is actually
        # settling/verifying. The second TF lookup and point conversion are not
        # needed during normal healthy navigation.
        refinement_needed = (
            self.gt_fallback_local_refinement_enabled
            and self.state in (
                self.STATE_SETTLING_AFTER_GT_INITIALPOSE,
                self.STATE_VERIFYING_GT_ALIGNMENT,
            )
        )
        if refinement_needed:
            refinement_points_base: List[Tuple[float, float]] = []
            try:
                try:
                    base_scan_transform = self.tf_buffer.lookup_transform(
                        self.gt_fallback_refinement_base_frame,
                        scan_frame,
                        scan_time,
                        timeout=Duration(seconds=self.scan_tf_timeout_sec),
                    )
                except Exception:
                    base_scan_transform = self.tf_buffer.lookup_transform(
                        self.gt_fallback_refinement_base_frame,
                        scan_frame,
                        Time(),
                        timeout=Duration(seconds=self.scan_tf_timeout_sec),
                    )
                base_translation = base_scan_transform.transform.translation
                base_rotation = base_scan_transform.transform.rotation
                base_scan_x = float(base_translation.x)
                base_scan_y = float(base_translation.y)
                base_scan_yaw = self.quaternion_to_yaw(
                    float(base_rotation.x),
                    float(base_rotation.y),
                    float(base_rotation.z),
                    float(base_rotation.w),
                )
                base_cos = math.cos(base_scan_yaw)
                base_sin = math.sin(base_scan_yaw)

                for beam_index in selected_indices:
                    scan_range = float(msg.ranges[beam_index])
                    beam_angle = (
                        float(msg.angle_min)
                        + float(beam_index) * float(msg.angle_increment)
                    )
                    scan_x = scan_range * math.cos(beam_angle)
                    scan_y = scan_range * math.sin(beam_angle)
                    refinement_points_base.append((
                        base_scan_x + base_cos * scan_x - base_sin * scan_y,
                        base_scan_y + base_sin * scan_x + base_cos * scan_y,
                    ))
            except Exception as exc:
                now_for_warning = self.now_sec()
                if (
                    self.last_scan_tf_warning_time_sec is None
                    or now_for_warning - self.last_scan_tf_warning_time_sec >= 2.0
                ):
                    self.get_logger().warn(
                        'Could not prepare base-frame scan points for local GT '
                        f'fallback refinement: {exc}'
                    )
                    self.last_scan_tf_warning_time_sec = now_for_warning

            if len(refinement_points_base) >= self.min_scan_beams:
                self.latest_refinement_scan_points_base = refinement_points_base
                self.latest_refinement_scan_receive_time_sec = self.now_sec()

        matched_count = 0
        obstacle_distances = []
        for beam_index in selected_indices:
            scan_range = float(msg.ranges[beam_index])
            beam_angle = float(msg.angle_min) + float(beam_index) * float(msg.angle_increment)
            scan_x = scan_range * math.cos(beam_angle)
            scan_y = scan_range * math.sin(beam_angle)
            endpoint_map_x = transform_x + transform_cos * scan_x - transform_sin * scan_y
            endpoint_map_y = transform_y + transform_sin * scan_x + transform_cos * scan_y
            nearest_distance = self.nearest_occupied_distance(
                endpoint_map_x, endpoint_map_y
            )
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
        # Keep the internal GT error current for safety decisions, but publish
        # diagnostic-only topics at a lower rate to reduce Python + DDS load.
        if self.latest_amcl_pose is not None and self.latest_ground_truth_pose is not None:
            amcl_pose = self.latest_amcl_pose
            gt_pose = self.transform_ground_truth_to_map_pose()
            if gt_pose is not None:
                dx = float(amcl_pose.position.x) - float(gt_pose.position.x)
                dy = float(amcl_pose.position.y) - float(gt_pose.position.y)
                self.latest_gt_position_error = math.hypot(dx, dy)
                amcl_yaw = self.quaternion_to_yaw(
                    float(amcl_pose.orientation.x),
                    float(amcl_pose.orientation.y),
                    float(amcl_pose.orientation.z),
                    float(amcl_pose.orientation.w),
                )
                gt_yaw = self.quaternion_to_yaw(
                    float(gt_pose.orientation.x),
                    float(gt_pose.orientation.y),
                    float(gt_pose.orientation.z),
                    float(gt_pose.orientation.w),
                )
                self.latest_gt_yaw_error = abs(
                    self.normalize_angle(amcl_yaw - gt_yaw)
                )

        wall_now = time.monotonic()
        if (
            self.last_diagnostic_publish_wall_time is not None
            and wall_now - self.last_diagnostic_publish_wall_time
            < 1.0 / self.diagnostic_publish_rate_hz
        ):
            return
        self.last_diagnostic_publish_wall_time = wall_now

        diagnostic_values = (
            (self.latest_amcl_position_std, self.amcl_position_std_pub),
            (self.latest_amcl_yaw_std, self.amcl_yaw_std_pub),
            (self.latest_particle_position_spread, self.particle_position_spread_pub),
            (self.latest_particle_yaw_spread, self.particle_yaw_spread_pub),
            (self.latest_particle_effective_ratio, self.particle_effective_ratio_pub),
            (self.latest_gt_position_error, self.gt_position_error_pub),
            (self.latest_gt_yaw_error, self.gt_yaw_error_pub),
        )
        for value, publisher in diagnostic_values:
            if value is not None:
                publisher.publish(self.make_float_msg(value))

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
        self.reset_auto_health_suspect_state()
        self.reset_navigation_scan_guard_state()
        self.reset_stationary_ready_guard_state()
        self.stationary_ready_guard_last_evidence_time_sec = None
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
        if self.recovery_mode == self.MODE_GT_FALLBACK:
            if self.physical_recovery_dynamic_geometry_override_used:
                self.get_logger().info(
                    'Acceptance was made after trusted GT pose injection, physical-stop '
                    'confirmation, strict fresh GT/AMCL agreement, low AMCL covariance, '
                    'and a bounded non-catastrophic scan check. A nearby movable object '
                    'was classified as dynamic geometry; no recovery spin or scan-driven '
                    'pose shift was used.'
                )
            else:
                self.get_logger().info(
                    'Acceptance was made after trusted GT pose injection, physical-stop '
                    'confirmation, and fresh LaserScan-to-map alignment validation; no '
                    'recovery spin was performed.'
                )
        else:
            self.get_logger().info(
                'Acceptance was made only after physical stop and fresh stationary scan validation.'
            )
        self.get_logger().info(f'Recovery mode: {self.recovery_mode}')
        if self.recovery_mode == self.MODE_GLOBAL:
            self.get_logger().info(
                'Global recovery accepted on attempt '
                f'{self.global_recovery_attempt_count}/{self.max_global_recovery_attempts}'
            )
        elif self.recovery_mode == self.MODE_GT_FALLBACK:
            if self.physical_recovery_dynamic_geometry_override_used:
                self.get_logger().info(
                    'Simulation-only Gazebo GT fallback accepted for physical recovery '
                    'using strict GT/AMCL agreement while tolerating bounded movable '
                    'geometry in LaserScan.'
                )
            else:
                self.get_logger().info(
                    'Simulation-only Gazebo GT fallback accepted without a recovery spin. '
                    'The trusted GT-derived /initialpose was applied and fresh LaserScan '
                    'alignment with /map was proven before navigation resume.'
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

        if self.saved_navigation_goal is not None:
            self.get_logger().warn(
                'A saved navigation target is still available after localization '
                'acceptance. It will now be resumed before route progression can advance.'
            )
        self.schedule_navigation_resume_after_recovery()

        # Try immediately as well as from the READY-state control loop. This removes
        # an unnecessary one-cycle delay and gives the supervisor first ownership of
        # resuming the exact saved target before route progression can advance.
        self.try_resume_saved_navigation()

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
        # CPU_PHASE3_ACTIVE_ONLY_MONITORING
        terminal_state = self.state in (
            self.STATE_READY,
            self.STATE_IDLE,
            self.STATE_FAILED,
        )
        completely_idle = bool(
            terminal_state
            and not self.navigation_active
            and self.navigation_scan_guard_suspect_start_time_sec is None
            and not self.abort_health_check_pending
            and not self.navigation_resume_pending
            and not self.navigation_resume_send_in_flight
            and self.saved_navigation_goal is None
        )

        if completely_idle:
            wall_now = time.monotonic()
            if (
                self.last_idle_control_work_wall_time is not None
                and (
                    wall_now - self.last_idle_control_work_wall_time
                    < 1.0 / self.idle_control_work_rate_hz
                )
            ):
                return
            self.last_idle_control_work_wall_time = wall_now

        self.process_pending_scan()
        self.update_derived_metrics()

        # EXACT_TEN_SECOND_GT_ALIGNMENT_POLICY
        # Runtime alignment protection must also operate when a supervisor remained
        # IDLE or FAILED after startup. A robot can still receive a NavigateToPose goal
        # in those states, so the guard cannot be restricted to LOCALIZATION_READY.
        if self.state == self.STATE_READY:
            self.try_resume_saved_navigation()

        if self.state in (
            self.STATE_READY,
            self.STATE_IDLE,
            self.STATE_FAILED,
        ):
            self.evaluate_navigation_scan_guard_and_maybe_trigger_alignment_recovery()

            # The guard changes state immediately when the 10-second grace expires.
            if self.state not in (
                self.STATE_READY,
                self.STATE_IDLE,
                self.STATE_FAILED,
            ):
                return

            if self.state == self.STATE_READY:
                self.evaluate_stationary_ready_guard_and_maybe_trigger_alignment_recovery()
                if self.state != self.STATE_READY:
                    return

                self.evaluate_abort_health_check_and_maybe_recover()
                if self.state != self.STATE_READY:
                    return

                self.evaluate_ready_health_and_maybe_trigger_recovery()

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

        if self.state == self.STATE_WAITING_FOR_GT_FALLBACK_STOP:
            stopped, reason = self.evaluate_robot_stopped()
            if stopped:
                self.stop_check_count += 1
            else:
                self.stop_check_count = 0

            self.log_stop_status(stopped, reason)

            if self.stop_check_count >= self.stop_checks_required:
                self.get_logger().warn(
                    'GT FALLBACK | PHYSICAL STOP CONFIRMED | '
                    f'{self.stop_check_count}/{self.stop_checks_required} consecutive '
                    'stationary checks passed. Capturing one frozen GT pose now.'
                )

                if self.capture_frozen_gt_fallback_pose():
                    self.publish_gt_fallback_initialpose()
                    return

                self.gt_fallback_wait_start_time_sec = self.now_sec()
                self.publish_state(self.STATE_WAITING_FOR_GT_FALLBACK_DATA)
                self.get_logger().warn(
                    'Robot is physically stopped, but fresh GT and /map are not both '
                    'available yet. Waiting for data before freezing the recovery pose.'
                )
                return

            if self.stop_wait_start_time_sec is None:
                self.stop_wait_start_time_sec = self.now_sec()
                return

            elapsed = self.now_sec() - self.stop_wait_start_time_sec
            if elapsed >= self.stop_timeout_sec:
                self.fail_recovery(
                    'GT fallback could not start because the robot did not become '
                    f'physically stationary within {self.stop_timeout_sec:.2f} '
                    f'simulation seconds. Last stop status: {reason}. The supervisor '
                    'will not capture a moving GT pose or reseed AMCL toward a moving target.'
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
                if self.frozen_gt_fallback_pose is None:
                    if not self.capture_frozen_gt_fallback_pose():
                        return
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
            if elapsed >= self.current_gt_fallback_settle_delay():
                self.begin_gt_fallback_alignment_verification()
            return

        if self.state == self.STATE_VERIFYING_GT_ALIGNMENT:
            now = self.now_sec()

            # Evaluate each freshly scored scan at most once.
            have_new_scan = (
                self.latest_scan_receive_time_sec is not None
                and (
                    self.gt_fallback_last_alignment_scan_time_sec is None
                    or self.latest_scan_receive_time_sec
                    > self.gt_fallback_last_alignment_scan_time_sec
                )
            )

            last_failures: List[str] = []

            if have_new_scan:
                self.gt_fallback_last_alignment_scan_time_sec = (
                    self.latest_scan_receive_time_sec
                )
                dynamic_geometry_ok, dynamic_geometry_failures = (
                    self.evaluate_physical_recovery_dynamic_geometry_override()
                )

                if dynamic_geometry_ok:
                    self.physical_recovery_dynamic_geometry_check_count += 1
                    self.get_logger().warning(
                        'PHYSICAL RECOVERY DYNAMIC GEOMETRY | '
                        'GT/AMCL AGREEMENT HEALTHY | '
                        f'stable='
                        f'{self.physical_recovery_dynamic_geometry_check_count}/'
                        f'{self.physical_recovery_dynamic_geometry_checks_required} | '
                        f'gt_pos={self.latest_gt_position_error:.4f} m | '
                        f'gt_yaw={self.latest_gt_yaw_error:.4f} rad | '
                        f'scan_match={self.latest_scan_match_ratio:.4f} | '
                        f'scan_mean='
                        f'{self.latest_scan_mean_obstacle_distance:.4f} m'
                    )

                    if (
                        self.physical_recovery_dynamic_geometry_check_count
                        >= self.physical_recovery_dynamic_geometry_checks_required
                    ):
                        self.physical_recovery_dynamic_geometry_override_used = True
                        self.get_logger().warning(
                            'PHYSICAL RECOVERY DYNAMIC GEOMETRY OVERRIDE ACCEPTED | '
                            'The robot is grounded and stationary, fresh Gazebo GT '
                            'and AMCL agree within strict limits, and the remaining '
                            'moderate scan mismatch is classified as movable geometry '
                            'rather than a map-pose error. Local scan refinement is '
                            'suppressed so it cannot drag AMCL away from trusted GT.'
                        )
                        self.complete_success()
                        return
                else:
                    if self.physical_recovery_dynamic_geometry_check_count > 0:
                        self.get_logger().warning(
                            'PHYSICAL RECOVERY DYNAMIC GEOMETRY sequence reset | '
                            f'failures=[{" ; ".join(dynamic_geometry_failures)}]'
                        )
                    self.physical_recovery_dynamic_geometry_check_count = 0

                aligned, last_failures = self.evaluate_gt_fallback_alignment()

                if aligned:
                    self.gt_fallback_alignment_bad_scan_count = 0
                    self.gt_fallback_alignment_check_count += 1
                    self.get_logger().info(
                        'GT FALLBACK LASER ALIGNMENT | ALIGNED | '
                        f'stable={self.gt_fallback_alignment_check_count}/'
                        f'{self.gt_fallback_alignment_checks_required} | '
                        f'scan_match={self.latest_scan_match_ratio:.4f} | '
                        f'scan_mean_dist='
                        f'{self.latest_scan_mean_obstacle_distance:.4f} m'
                    )
                else:
                    self.gt_fallback_alignment_check_count = 0

                    scan_geometry_bad = bool(
                        self.latest_scan_match_ratio is not None
                        and self.latest_scan_mean_obstacle_distance is not None
                        and (
                            self.latest_scan_match_ratio
                            < self.gt_fallback_scan_match_ratio_min
                            or self.latest_scan_mean_obstacle_distance
                            > self.gt_fallback_scan_mean_obstacle_distance_max
                        )
                    )

                    if scan_geometry_bad:
                        self.gt_fallback_alignment_bad_scan_count += 1
                    else:
                        # Stop/GT freshness failures are not evidence for changing
                        # x/y/yaw and therefore break the consecutive scan sequence.
                        self.gt_fallback_alignment_bad_scan_count = 0

                    self.get_logger().warn(
                        'GT FALLBACK LASER ALIGNMENT | NOT ALIGNED | '
                        f'consecutive_bad_fresh_scans='
                        f'{self.gt_fallback_alignment_bad_scan_count}/'
                        f'{self.gt_fallback_refinement_trigger_bad_scans} | '
                        f'failures=[{" ; ".join(last_failures)}]'
                    )

                    if (
                        scan_geometry_bad
                        and self.gt_fallback_local_refinement_enabled
                        and self.gt_fallback_alignment_bad_scan_count
                        >= self.gt_fallback_refinement_trigger_bad_scans
                        and self.gt_fallback_refinement_attempt_count
                        < self.gt_fallback_refinement_max_attempts
                    ):
                        if self.run_gt_fallback_local_refinement():
                            return

                if (
                    self.gt_fallback_alignment_check_count
                    >= self.gt_fallback_alignment_checks_required
                ):
                    self.get_logger().info(
                        'Fresh LaserScan is aligned with /map after trusted GT seed. '
                        'No recovery spin was required.'
                    )
                    self.complete_success()
                    return

            if self.gt_fallback_alignment_start_time_sec is None:
                self.gt_fallback_alignment_start_time_sec = now

            alignment_elapsed = (
                now - self.gt_fallback_alignment_start_time_sec
            )

            # When local refinement is enabled, do not keep blindly publishing the
            # same bad seed after every failed scan. A bounded scan-to-map search gets
            # first ownership of correction. Re-publishing the current seed remains a
            # fallback only after refinement attempts are exhausted or unavailable.
            republish_due = (
                self.gt_fallback_last_republish_time_sec is None
                or now - self.gt_fallback_last_republish_time_sec
                >= self.gt_fallback_republish_interval_sec
            )

            refinement_available = (
                self.gt_fallback_local_refinement_enabled
                and self.gt_fallback_refinement_attempt_count
                < self.gt_fallback_refinement_max_attempts
            )

            if (
                have_new_scan
                # ALIGNMENT_PROGRESS_GUARD_V1:
                # Never republish /initialpose after an aligned sequence has begun.
                # Republishing resets AMCL settling and the consecutive 1/N...N/N
                # verification sequence even though the scan is already healthy.
                and self.gt_fallback_alignment_check_count == 0
                # A republish is allowed only for persistent fresh scan-map failure,
                # not merely because the short republish timer elapsed.
                and self.gt_fallback_alignment_bad_scan_count
                >= self.gt_fallback_refinement_trigger_bad_scans
                and republish_due
                and alignment_elapsed < self.gt_fallback_alignment_timeout_sec
                and not refinement_available
            ):
                if self.gt_fallback_current_seed_pose is not None:
                    self.get_logger().warn(
                        'GT local refinement attempts are exhausted/unavailable and '
                        'persistent bad fresh scans remain with no aligned-sequence '
                        'progress. Republishing the current best GT/refined pose while '
                        'the robot remains stopped, then requiring a new scan for '
                        'verification.'
                    )
                    self.publish_gt_fallback_initialpose(
                        preserve_alignment_window=True
                    )
                    return

            if alignment_elapsed >= self.gt_fallback_alignment_timeout_sec:
                failure_text = (
                    ' ; '.join(last_failures)
                    if last_failures
                    else 'fresh aligned scan count was not reached'
                )

                if (
                    self.gt_fallback_alignment_reseed_cycle_count
                    < self.gt_fallback_alignment_max_reseed_cycles
                ):
                    self.gt_fallback_alignment_reseed_cycle_count += 1
                    self.get_logger().error('==========================================')
                    self.get_logger().error(
                        'GT FALLBACK ALIGNMENT WINDOW EXPIRED — RESEEDING AGAIN'
                    )
                    self.get_logger().error(
                        f'cycle={self.gt_fallback_alignment_reseed_cycle_count}/'
                        f'{self.gt_fallback_alignment_max_reseed_cycles} | '
                        f'last_failures=[{failure_text}]'
                    )
                    self.get_logger().warn(
                        'Robot remains stopped. Resetting the local scan-refinement '
                        'attempt budget, returning to the frozen GT prior, and opening '
                        'a new alignment window. The next failed fresh scan will run '
                        'another coarse-to-fine search with the configured expansion.'
                    )
                    self.get_logger().error('==========================================')
                    self.gt_fallback_current_seed_pose = copy.deepcopy(
                        self.frozen_gt_fallback_pose
                    )
                    self.gt_fallback_refinement_attempt_count = 0
                    self.gt_fallback_alignment_bad_scan_count = 0
                    self.publish_gt_fallback_initialpose(
                        preserve_alignment_window=False
                    )
                    return

                self.fail_recovery(
                    'Gazebo GT fallback repeatedly published the trusted robot pose '
                    'without a spin, but fresh LaserScan alignment with /map could not '
                    'be proven after all bounded reseed cycles. '
                    f'Last failures=[{failure_text}]. Check T_map_world, map->odom, '
                    'base_scan TF, scan timestamps, and map consistency. The saved '
                    'navigation goal is intentionally NOT resumed while scan alignment '
                    'remains unproven.'
                )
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
