#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)

from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory,
)


def generate_launch_description():

    home = os.path.expanduser('~')


    # ==================================================
    # PACKAGE PATHS
    # ==================================================

    omokai_navigation_share = (
        get_package_share_directory(
            'omokai_navigation'
        )
    )


    nav2_launch_dir = os.path.join(
        get_package_share_directory(
            'nav2_bringup'
        ),
        'launch'
    )


    # ==================================================
    # BOOKSTORE SIMULATION LAUNCH
    # ==================================================

    single_robot_bookstore_launch = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'launch',
        'single_robot_bookstore.launch.py'
    )


    # ==================================================
    # ROBOT MAP
    # ==================================================

    map_yaml = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'maps',
        'aws_bookstore_map.yaml'
    )


    # ==================================================
    # ROBOT NAV2 PARAMETERS
    # ==================================================

    robot_nav2_params = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
        'nav2_params.yaml'
    )


    # ==================================================
    # AWS BOOKSTORE ROUTE YAML
    # ==================================================

    bookstore_route_yaml = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
        'bookstore_route.yaml'
    )


    # ==================================================
    # GENERIC AGENT DOCKING CONFIG
    #
    # Contains:
    #   - robot_1 home pose + robot NavigateToPose action
    #   - human_1 home pose + human NavigateToPose action
    #
    # The human collision proxy is never navigated independently.
    # ==================================================

    agent_docks_yaml = os.path.join(
        omokai_navigation_share,
        'config',
        'agent_docks.yaml'
    )


    agent_stays_yaml = os.path.join(
        omokai_navigation_share,
        'config',
        'agent_stays.yaml'
    )


    # ==================================================
    # HUMAN NAV2 PARAMETERS
    # ==================================================

    human_nav2_params = os.path.join(
        omokai_navigation_share,
        'config',
        'human_nav2_params.yaml'
    )


    # ==================================================
    # HUMAN NAV2 BEHAVIOR TREE
    # ==================================================

    human_bt_xml = os.path.join(
        omokai_navigation_share,
        'behavior_trees',
        'human_nav2_smooth_replanning.xml'
    )


    # ==================================================
    # RVIZ CONFIG
    # ==================================================

    rviz_config = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'rviz',
        'single_robot_nav2_bookstore.rviz'
    )


    # ==================================================
    # STANDARD ROBOT NAV2 LAUNCH FILES
    # ==================================================

    localization_launch = os.path.join(
        nav2_launch_dir,
        'localization_launch.py'
    )


    navigation_launch = os.path.join(
        nav2_launch_dir,
        'navigation_launch.py'
    )


    # ==================================================
    # HUMAN NAV2 NAMESPACE
    # ==================================================

    human_nav_namespace = 'human_nav2'


    # ==================================================
    # HUMAN ACTOR ODOMETRY
    #
    # Input:
    #     /walking_person_1/pose
    #
    # Output:
    #     /human/odom
    #
    # No TF is published here.
    #
    # TF remains owned by:
    #
    #     human_actor_tf_broadcaster
    # ==================================================

    human_actor_odom_publisher = Node(

        package='omokai_navigation',

        executable='human_actor_odom_publisher',

        name='human_actor_odom_publisher',

        output='screen',

        parameters=[
            {
                'use_sim_time': True
            }
        ]
    )


    # ==================================================
    # HUMAN SMAC PLANNER SERVER
    # ==================================================

    human_planner_server = Node(

        package='nav2_planner',

        executable='planner_server',

        namespace=human_nav_namespace,

        name='planner_server',

        output='screen',

        parameters=[
            human_nav2_params
        ]
    )


    # ==================================================
    # HUMAN SMOOTHER SERVER
    #
    # Plugin:
    #
    #     SimpleSmoother
    # ==================================================

    human_smoother_server = Node(

        package='nav2_smoother',

        executable='smoother_server',

        namespace=human_nav_namespace,

        name='smoother_server',

        output='screen',

        parameters=[
            human_nav2_params
        ]
    )


    # ==================================================
    # HUMAN MPPI CONTROLLER SERVER
    #
    # Raw MPPI command:
    #
    #     /human_nav2/cmd_vel_nav
    #
    # This does NOT directly command the actor.
    # ==================================================

    human_controller_server = Node(

        package='nav2_controller',

        executable='controller_server',

        namespace=human_nav_namespace,

        name='controller_server',

        output='screen',

        parameters=[
            human_nav2_params
        ],

        remappings=[
            (
                'cmd_vel',
                'cmd_vel_nav'
            )
        ]
    )


    # ==================================================
    # HUMAN BT NAVIGATOR
    #
    # Pipeline:
    #
    #     SmacPlanner2D
    #          ↓
    #     SimpleSmoother
    #          ↓
    #     MPPI
    #
    # Global replanning:
    #
    #     1 Hz
    # ==================================================

    human_bt_navigator = Node(

        package='nav2_bt_navigator',

        executable='bt_navigator',

        namespace=human_nav_namespace,

        name='bt_navigator',

        output='screen',

        parameters=[

            human_nav2_params,

            {
                'default_nav_to_pose_bt_xml':
                    human_bt_xml
            }
        ]
    )


    # ==================================================
    # HUMAN VELOCITY SMOOTHER
    #
    # Input:
    #
    #     /human_nav2/cmd_vel_nav
    #
    # Output:
    #
    #     /human_actor/cmd_vel
    #
    # This is the ONLY navigation node that should
    # directly command the Gazebo actor.
    # ==================================================

    human_velocity_smoother = Node(

        package='nav2_velocity_smoother',

        executable='velocity_smoother',

        namespace=human_nav_namespace,

        name='velocity_smoother',

        output='screen',

        parameters=[
            human_nav2_params
        ],

        remappings=[

            (
                'cmd_vel',
                'cmd_vel_nav'
            ),

            (
                'cmd_vel_smoothed',
                '/human_actor/cmd_vel'
            ),
        ]
    )


    # ==================================================
    # HUMAN NAV2 LIFECYCLE MANAGER
    #
    # Starts after Human Nav2 servers are already created.
    # ==================================================

    human_lifecycle_manager = Node(

        package='nav2_lifecycle_manager',

        executable='lifecycle_manager',

        namespace=human_nav_namespace,

        name='lifecycle_manager_navigation',

        output='screen',

        parameters=[

            {
                'use_sim_time': True
            },

            {
                'autostart': True
            },

            {
                'node_names': [

                    'planner_server',

                    'smoother_server',

                    'controller_server',

                    'bt_navigator',

                    'velocity_smoother',
                ]
            },
        ]
    )


    # ==================================================
    # HUMAN NAV2 GOAL BRIDGE
    #
    # Input:
    #
    #     /human/goal_pose_actor_odom
    #
    # Action output:
    #
    #     /human_nav2/navigate_to_pose
    # ==================================================

    human_nav2_goal_bridge = Node(

        package='omokai_navigation',

        executable='human_nav2_goal_bridge',

        name='human_nav2_goal_bridge',

        output='screen',

        parameters=[
            {
                'use_sim_time': True
            }
        ]
    )



    # ==================================================
    # AGENT NAVIGATION ARBITER
    #
    # Central ownership authority for:
    #
    #     robot_1
    #     human_1
    #
    # Priority policy:
    #
    #     DOCKING    = 100
    #     STAYING    = 80
    #     FOLLOW     = 70
    #     DIRECT_NAV = 60
    #     ROUTE      = 50
    #     NONE       = 0
    #
    # The node starts before route and docking managers.
    # In the next integration step, those managers acquire and
    # release ownership through its services.
    # ==================================================

    agent_navigation_arbiter = Node(

        package='omokai_navigation',

        executable='agent_navigation_arbiter',

        name='agent_navigation_arbiter',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,

                'agents': [
                    'robot_1',
                    'human_1',
                ],

                'status_publish_hz': 2.0,

                'release_requires_requester_match': True,
            }
        ]
    )


    # ==================================================
    # HUMAN ROUTE MANAGER
    #
    # Uses the same AWS Bookstore route YAML as the robot.
    #
    # Human navigation action:
    #
    #     /human_nav2/navigate_to_pose
    #
    # Services:
    #
    #     /omokai/human_route/start
    #     /omokai/human_route/pause
    #     /omokai/human_route/resume
    #     /omokai/human_route/stop
    #
    # Topics:
    #
    #     /omokai/human_route/status
    #     /omokai/human_route/active
    #     /omokai/human_route/current_waypoint
    #
    # auto_start is intentionally false so simply launching
    # the system does not make the human begin moving.
    # ==================================================

    human_route_manager = Node(

        package='omokai_navigation',

        executable='human_route_manager',

        name='human_route_manager',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,

                'route_file': bookstore_route_yaml,

                'frame_id': 'map',

                # First validation behavior:
                # P1 -> P2 -> ... -> P12 -> P1
                #
                # Change to '' later to use the YAML mode.
                'mode_override': 'loop',

                'auto_start': False,

                'navigate_to_pose_action_name':
                    '/human_nav2/navigate_to_pose',

                'navigate_to_pose_status_topic':
                    '/human_nav2/navigate_to_pose/_action/status',

                'max_waypoint_retries': 2,

                'failure_policy': 'retry_then_skip',

                'inter_waypoint_delay_sec': 0.5,

                'avoid_immediate_random_repeat': True,

                'random_seed': 0,

                'status_publish_hz': 1.0,

                # Navigation arbiter ownership.
                'arbiter_enabled': True,
                'arbiter_agent_id': 'human_1',
                'arbiter_requester': 'human_route_manager',
                'arbiter_acquire_service':
                    '/omokai/navigation_arbiter/acquire',
                'arbiter_release_service':
                    '/omokai/navigation_arbiter/release',
                'arbiter_owner_topic':
                    '/omokai/agents/human_1/navigation_owner',
                'arbiter_service_wait_sec': 0.5,
            }
        ]
    )


    # ==================================================
    # ROBOT LOCALIZATION RECOVERY SUPERVISOR
    #
    # Responsibilities:
    #
    # - manual RViz 2D Pose Estimate refinement
    # - automatic ghosting / wrong-world-path detection
    # - automatic global AMCL relocalization
    # - Gazebo GT fallback after all AMCL attempts fail
    # - active NavigateToPose goal save / cancel / resume
    # - abort-aware conditional recovery
    #
    # This replaces the old standalone
    # localization_health_monitor node so there is only one
    # localization-health authority for the robot.
    # ==================================================

    robot_localization_recovery_supervisor = Node(

        package='omokai_navigation',

        executable='robot_localization_recovery_supervisor',

        name='robot_localization_recovery_supervisor',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,

                # --------------------------------------------------
                # Core validation / recovery timing
                # --------------------------------------------------
                'check_rate_hz': 5.0,
                'settle_delay_sec': 1.0,
                'stable_checks_required': 5,
                'post_stop_settle_delay_sec': 1.5,
                'stop_linear_velocity_max': 0.03,
                'stop_angular_velocity_max': 0.03,
                'stop_checks_required': 3,
                'stop_timeout_sec': 5.0,

                # --------------------------------------------------
                # Full-spin recovery policy
                # --------------------------------------------------
                'max_spin_goal_attempts': 5,
                'spin_retry_delay_sec': 1.0,

                # --------------------------------------------------
                # Global AMCL recovery
                # --------------------------------------------------
                'max_global_recovery_attempts': 1,
                'global_reinit_settle_delay_sec': 1.0,
                'global_retry_delay_sec': 1.0,

                # --------------------------------------------------
                # Automatic escalation / ghosting detection
                # --------------------------------------------------
                'auto_global_after_manual_failure': True,
                'auto_health_monitor_enabled': True,
                'auto_health_bad_checks_required': 5,
                'auto_health_failure_duration_sec': 20.0,
                'auto_health_cooldown_sec': 10.0,
                'auto_health_scan_match_ratio_min': 0.70,
                'auto_health_scan_mean_obstacle_distance_max': 0.15,
                'auto_health_scan_only_amcl_position_std_min': 0.20,
                'auto_health_scan_only_amcl_yaw_std_min': 0.15,
                'auto_health_scan_only_particle_position_spread_min': 0.40,
                'auto_health_scan_only_particle_yaw_spread_min': 0.40,
                'auto_health_scan_only_max_angular_speed': 0.20,
                'auto_health_gt_position_error_max': 0.80,
                'auto_health_gt_yaw_error_max': 0.20,
                'auto_health_gt_position_recovery_max': 0.40,
                'auto_health_gt_yaw_recovery_max': 0.10,
                'auto_health_use_ground_truth_when_available': True,
                'auto_health_log_interval_sec': 2.0,

                # --------------------------------------------------
                # Active-navigation severe LaserScan guard
                #
                # While NavigateToPose is active, a severe scan/map
                # deviation first receives a natural-recovery grace
                # period. If it remains severe continuously, the
                # supervisor saves the goal, cancels navigation so the
                # robot stops, runs direct no-spin GT alignment, and
                # resumes the exact saved goal after alignment succeeds.
                # --------------------------------------------------
                'navigation_scan_guard_enabled': True,
                'navigation_scan_guard_match_ratio_min': 0.55,
                'navigation_scan_guard_mean_distance_max': 0.20,
                'navigation_scan_guard_grace_sec': 10.0,
                'navigation_scan_guard_bad_checks_required': 5,
                'navigation_scan_guard_max_angular_speed': 0.20,
                'navigation_scan_guard_log_interval_sec': 1.0,

                # --------------------------------------------------
                # Mission activity robustness
                #
                # A short false sample from /omokai/route/active,
                # /omokai/follow/active, or /omokai/docking/active
                # does not immediately clear mission-aware recovery.
                # --------------------------------------------------
                'mission_active_false_grace_sec': 3.0,

                # --------------------------------------------------
                # Active NavigateToPose preservation / resume
                # --------------------------------------------------
                'cancel_navigation_before_recovery': True,
                'resume_navigation_after_recovery': True,
                'navigate_to_pose_action_name': '/navigate_to_pose',
                'navigation_plan_topic': '/plan',
                'navigation_smoothed_plan_topic': '/plan_smoothed',
                'navigation_goal_pose_topic': '/goal_pose',
                'navigation_goal_capture_timeout_sec': 2.0,
                'navigation_cancel_timeout_sec': 5.0,
                'navigation_resume_max_attempts': 3,
                'navigation_resume_retry_delay_sec': 1.0,

                # --------------------------------------------------
                # Abort-aware recovery
                # --------------------------------------------------
                'abort_recovery_enabled': True,
                'abort_health_bad_checks_required': 3,
                'abort_health_good_checks_required': 3,
                'abort_health_check_timeout_sec': 4.0,

                # --------------------------------------------------
                # Simulation-only Gazebo GT fallback
                # --------------------------------------------------
                'enable_gt_fallback': True,
                'gt_fallback_wait_timeout_sec': 10.0,
                'gt_fallback_settle_delay_sec': 1.0,
                # No-spin GT fallback alignment:
                # keep the robot stopped, seed from frozen post-stop GT,
                # then locally refine x/y/yaw against the static map when
                # the raw GT seed itself does not align the LaserScan.
                'gt_fallback_alignment_timeout_sec': 20.0,
                'gt_fallback_alignment_checks_required': 1,

                # Dedicated no-spin GT-fallback scan acceptance thresholds.
                'gt_fallback_scan_match_ratio_min': 0.85,
                'gt_fallback_scan_mean_obstacle_distance_max': 0.10,

                # --------------------------------------------------
                # Coarse-to-fine local scan-to-map refinement
                # --------------------------------------------------
                # This is the key correction for the case where T_map_world
                # identity is close enough to seed recovery but not accurate
                # enough everywhere in the Bookstore map.
                'gt_fallback_local_refinement_enabled': True,
                'gt_fallback_refinement_base_frame': 'base_footprint',

                # Start searching after the first fresh failed post-seed scan.
                'gt_fallback_refinement_trigger_bad_scans': 1,
                'gt_fallback_refinement_max_attempts': 3,
                'gt_fallback_refinement_max_beams': 48,

                # Coarse search around the current/frozen GT prior.
                'gt_fallback_refinement_coarse_xy_radius': 3.0,
                'gt_fallback_refinement_coarse_xy_step': 0.50,
                'gt_fallback_refinement_coarse_yaw_radius_deg': 90.0,
                'gt_fallback_refinement_coarse_yaw_step_deg': 15.0,

                # Fine search around the best coarse candidate.
                'gt_fallback_refinement_fine_xy_radius': 0.60,
                'gt_fallback_refinement_fine_xy_step': 0.10,
                'gt_fallback_refinement_fine_yaw_radius_deg': 15.0,
                'gt_fallback_refinement_fine_yaw_step_deg': 3.0,

                # Keep GT as a prior so a repeated aisle is not selected merely
                # because it looks similar.
                'gt_fallback_refinement_prior_weight': 0.03,
                'gt_fallback_refinement_min_match_improvement': 0.03,
                'gt_fallback_refinement_min_distance_improvement': 0.01,
                'gt_fallback_refinement_settle_delay_sec': 1.5,
                'gt_fallback_refinement_expansion_per_attempt': 1.35,

                'gt_fallback_republish_interval_sec': 1.0,
                'gt_fallback_alignment_max_reseed_cycles': 3,
                'map_from_world_x': 0.0,
                'map_from_world_y': 0.0,
                'map_from_world_yaw': 0.0,

                # --------------------------------------------------
                # Final strict localization acceptance
                # --------------------------------------------------
                'final_scan_match_ratio_min': 0.90,
                'final_scan_mean_obstacle_distance_max': 0.07,
                'max_scan_beams': 72,
                'scan_processing_delay_sec': 0.05,

                'require_particle_cloud': True,
                'require_ground_truth': True,
                'require_scan_alignment': True,
                'require_odom_for_stop': True,
            }
        ]
    )


    # ==================================================
    # ROBOT ROUTE MANAGER
    #
    # Reads the AWS Bookstore route YAML and sends one
    # NavigateToPose waypoint at a time.
    #
    # Recovery integration:
    # - waits for /omokai/localization_ready
    # - preserves current waypoint across localization recovery
    # - detects the supervisor-resumed NavigateToPose goal
    # - waits for abort-aware localization classification
    # - retries / skips only when localization is healthy
    #
    # mode_override='loop' is used for the first validation
    # pass so all 12 poses are tested in order. Change it to
    # '' to use the YAML's original mode: random.
    # ==================================================

    robot_route_manager = Node(

        package='omokai_navigation',

        executable='robot_route_manager',

        name='robot_route_manager',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,
                'route_file': bookstore_route_yaml,
                'frame_id': 'map',

                # First verification: P1 -> P2 -> ... -> P12 -> P1
                # Set to '' later to use mode: random from the AWS YAML.
                'mode_override': 'loop',
                'auto_start': False,

                'navigate_to_pose_action_name': '/navigate_to_pose',
                'localization_ready_topic': '/omokai/localization_ready',
                'navigate_to_pose_status_topic': '/navigate_to_pose/_action/status',

                'max_waypoint_retries': 2,
                'failure_policy': 'retry_then_skip',
                'inter_waypoint_delay_sec': 0.5,

                # Matches the supervisor's current abort classifier timing.
                'abort_decision_wait_sec': 4.5,
                'cancel_decision_wait_sec': 1.0,

                # Give the recovery supervisor first chance to resend
                # the interrupted route waypoint.
                'supervisor_resume_wait_sec': 10.0,

                'avoid_immediate_random_repeat': True,
                'random_seed': 0,
                'status_publish_hz': 1.0,

                # Navigation arbiter ownership.
                'arbiter_enabled': True,
                'arbiter_agent_id': 'robot_1',
                'arbiter_requester': 'robot_route_manager',
                'arbiter_acquire_service':
                    '/omokai/navigation_arbiter/acquire',
                'arbiter_release_service':
                    '/omokai/navigation_arbiter/release',
                'arbiter_owner_topic':
                    '/omokai/agents/robot_1/navigation_owner',
                'arbiter_service_wait_sec': 0.5,
            }
        ]
    )



    # ==================================================
    # ROBOT DIRECT NAV MANAGER
    #
    # External one-shot navigation interface used by:
    #   - RViz Nav2 Goal
    #   - future LLM / Mission Manager commands
    #
    # It acquires DIRECT_NAV ownership, forwards the goal
    # to the internal /navigate_to_pose Nav2 action, then
    # releases ownership so auto-docking can start its
    # 10-second countdown.
    # ==================================================

    robot_direct_nav_manager = Node(

        package='omokai_navigation',

        executable='robot_direct_nav_manager',

        name='robot_direct_nav_manager',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,
                'agent_id': 'robot_1',
                'external_action_name': '/omokai/direct_nav',
                'navigate_to_pose_action_name': '/navigate_to_pose',

                'arbiter_acquire_service':
                    '/omokai/navigation_arbiter/acquire',
                'arbiter_release_service':
                    '/omokai/navigation_arbiter/release',
                'arbiter_owner_topic':
                    '/omokai/agents/robot_1/navigation_owner',
                'arbiter_requester': 'robot_direct_nav_manager',

                'allow_preempt': True,
                'service_timeout_sec': 3.0,
                'navigation_server_timeout_sec': 10.0,
                'poll_hz': 20.0,
            }
        ]
    )



    # ==================================================
    # GENERIC AGENT DOCKING MANAGER
    #
    # Reads:
    #
    #     agent_docks.yaml
    #
    # Supports:
    #
    #     robot_1
    #       -> /navigate_to_pose
    #
    #     human_1
    #       -> /human_nav2/navigate_to_pose
    #
    # The human collision proxy follows walking_person_1
    # automatically and never receives its own navigation goal.
    #
    # Current docking meaning:
    #     return to configured home pose and verify position/yaw.
    #
    # Important:
    #     Per-agent route/docking arbitration is the next step.
    #     Until then, do not command ROUTE and DOCK for the same
    #     agent at exactly the same time.
    # ==================================================

    agent_docking_manager = Node(

        package='omokai_navigation',

        executable='agent_docking_manager',

        name='agent_docking_manager',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,

                'config_file': agent_docks_yaml,

                'navigation_server_timeout': 10.0,

                'verification_tf_timeout': 2.0,

                'abort_decision_wait_sec': 4.5,

                'cancel_decision_wait_sec': 1.0,

                'supervisor_resume_wait_sec': 10.0,

                'poll_hz': 10.0,

                'precision_max_attempts': 3,

                'settle_time_sec': 0.75,

                'correction_retry_delay_sec': 0.50,

                # Live docking telemetry / timing diagnostics.
                'telemetry_log_interval_sec': 1.0,
                'telemetry_publish_hz': 5.0,
                'telemetry_tf_timeout_sec': 0.03,
                'near_goal_distance_m': 0.50,

                # Navigation arbiter ownership.
                'arbiter_enabled': True,
                'arbiter_requester': 'agent_docking_manager',
                'arbiter_acquire_service':
                    '/omokai/navigation_arbiter/acquire',
                'arbiter_release_service':
                    '/omokai/navigation_arbiter/release',
                'arbiter_service_timeout_sec': 3.0,
            }
        ]
    )



    # ==================================================
    # GENERIC AGENT AUTO DOCK MANAGER
    #
    # Watches per-agent navigation ownership:
    #
    #     /omokai/agents/robot_1/navigation_owner
    #     /omokai/agents/human_1/navigation_owner
    #
    # Behavior:
    #
    #     eligible mission owner -> NONE
    #         ↓
    #     wait 10 seconds
    #         ↓
    #     still NONE and route inactive?
    #         ↓
    #     send DockAgent(agent_id)
    #
    # A new owner during the countdown cancels auto-docking.
    #
    # Startup NONE does not trigger docking.
    #
    # STAYING and DOCKING are intentionally excluded from
    # automatic-dock triggers.
    # ==================================================

    agent_auto_dock_manager = Node(

        package='omokai_navigation',

        executable='agent_auto_dock_manager',

        name='agent_auto_dock_manager',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,

                'agents': [
                    'robot_1',
                    'human_1',
                ],

                'owner_topics': [
                    '/omokai/agents/robot_1/navigation_owner',
                    '/omokai/agents/human_1/navigation_owner',
                ],

                'route_active_topics': [
                    '/omokai/route/active',
                    '/omokai/human_route/active',
                ],

                'countdown_sec': 10.0,

                'eligible_previous_owners': [
                    'ROUTE',
                    'DIRECT_NAV',
                    'FOLLOW',
                ],

                'dock_action_name':
                    '/omokai/dock_agent',

                'dock_server_wait_timeout_sec': 10.0,

                'tick_hz': 10.0,

                'status_publish_hz': 2.0,

                'enabled_by_default': True,
            }
        ]
    )



    # ==================================================
    # GENERIC AGENT STAY MANAGER
    #
    # Supports:
    #     robot_1
    #     human_1
    #
    # STAYING priority = 80.
    #
    # It may preempt:
    #     ROUTE       = 50
    #     DIRECT_NAV  = 60
    #     FOLLOW      = 70
    #
    # It may be preempted by:
    #     DOCKING     = 100
    #
    # After reaching the requested pose, STAYING ownership
    # is held indefinitely and auto-docking is suppressed.
    # ==================================================

    agent_stay_manager = Node(

        package='omokai_navigation',

        executable='agent_stay_manager',

        name='agent_stay_manager',

        output='screen',

        emulate_tty=True,

        parameters=[
            {
                'use_sim_time': True,

                'config_file': agent_stays_yaml,

                'arbiter_acquire_service':
                    '/omokai/navigation_arbiter/acquire',

                'arbiter_release_service':
                    '/omokai/navigation_arbiter/release',

                'arbiter_requester':
                    'agent_stay_manager',

                'stay_action_name':
                    '/omokai/stay_agent',

                'navigation_server_timeout_sec': 10.0,

                'arbiter_timeout_sec': 3.0,

                'poll_hz': 10.0,

                'telemetry_publish_hz': 5.0,

                'telemetry_tf_timeout_sec': 0.03,
            }
        ]
    )


    # ==================================================
    # LAUNCH DESCRIPTION
    # ==================================================

    return LaunchDescription([


        # ==================================================
        # 1. BOOKSTORE SIMULATION
        #
        # Starts:
        #
        # - Gazebo Bookstore
        # - Robot
        # - Human actor
        # - Human collision proxy
        # - 3D LiDAR
        # - Human TF
        # - Human occupancy processing
        # - Objects
        # ==================================================

        IncludeLaunchDescription(

            PythonLaunchDescriptionSource(
                single_robot_bookstore_launch
            )
        ),


        # ==================================================
        # 2. HUMAN ODOMETRY
        #
        # Actor/support nodes start around 28 seconds
        # inside single_robot_bookstore.launch.py.
        #
        # Start odometry slightly later.
        # ==================================================

        TimerAction(

            period=30.0,

            actions=[

                human_actor_odom_publisher

            ]
        ),


        # ==================================================
        # 3. HUMAN NAV2 SERVERS
        #
        # Start after:
        #
        # - actor exists
        # - actor TF exists
        # - 3D point cloud exists
        # - human occupancy grid exists
        # - human odometry exists
        # ==================================================

        TimerAction(

            period=34.0,

            actions=[

                human_planner_server,

                human_smoother_server,

                human_controller_server,

                human_bt_navigator,

                human_velocity_smoother,
            ]
        ),


        # ==================================================
        # 4. ROBOT NAV2 LOCALIZATION
        #
        # map_server + AMCL
        # ==================================================

        TimerAction(

            period=35.0,

            actions=[

                IncludeLaunchDescription(

                    PythonLaunchDescriptionSource(
                        localization_launch
                    ),

                    launch_arguments={

                        'map':
                            map_yaml,

                        'use_sim_time':
                            'true',

                        'params_file':
                            robot_nav2_params,

                        'autostart':
                            'true',

                    }.items()
                )
            ]
        ),


        # ==================================================
        # 5. ACTIVATE HUMAN NAV2
        #
        # Lifecycle manager starts after Human Nav2
        # servers have had time to create lifecycle
        # services.
        # ==================================================

        TimerAction(

            period=36.0,

            actions=[

                human_lifecycle_manager

            ]
        ),


        # ==================================================
        # 6. HUMAN NAV2 GOAL BRIDGE
        #
        # Start after Human Nav2 lifecycle activation begins.
        # ==================================================

        TimerAction(

            period=37.0,

            actions=[

                human_nav2_goal_bridge

            ]
        ),


        # ==================================================
        # 7. AGENT NAVIGATION ARBITER
        #
        # Starts before all route and docking managers so the
        # ownership authority is available before missions begin.
        # ==================================================

        TimerAction(

            period=37.5,

            actions=[

                agent_navigation_arbiter

            ]
        ),


        # ==================================================
        # 8. HUMAN ROUTE MANAGER
        #
        # Starts after Human Nav2 and the goal bridge.
        #
        # auto_start is false, so the human moves only after:
        #
        #   ros2 service call /omokai/human_route/start \
        #       std_srvs/srv/Trigger "{}"
        # ==================================================

        TimerAction(

            period=38.0,

            actions=[

                human_route_manager

            ]
        ),


        # ==================================================
        # 9. ROBOT NAV2 NAVIGATION
        #
        # Robot planner + controller + BT navigator
        # ==================================================

        TimerAction(

            period=40.0,

            actions=[

                IncludeLaunchDescription(

                    PythonLaunchDescriptionSource(
                        navigation_launch
                    ),

                    launch_arguments={

                        'use_sim_time':
                            'true',

                        'params_file':
                            robot_nav2_params,

                        'autostart':
                            'true',

                    }.items()
                )
            ]
        ),


        # ==================================================
        # 10. ROBOT LOCALIZATION RECOVERY SUPERVISOR
        #
        # Starts after robot Nav2 navigation so the /spin and
        # /navigate_to_pose action servers exist. It still starts
        # before RViz, so it is already listening before the user
        # can send a 2D Pose Estimate or navigation goal.
        # ==================================================

        TimerAction(

            period=42.0,

            actions=[

                robot_localization_recovery_supervisor

            ]
        ),


        # ==================================================
        # 11. ROBOT ROUTE MANAGER
        #
        # Starts after the localization supervisor and Nav2.
        # auto_start is false, so it only begins moving after:
        #
        #   ros2 service call /omokai/route/start
        #       std_srvs/srv/Trigger "{}"
        # ==================================================

        TimerAction(

            period=43.0,

            actions=[

                robot_route_manager

            ]
        ),


        # ==================================================
        # 12. ROBOT DIRECT NAV MANAGER
        #
        # Starts after the arbiter, Robot Nav2, localization
        # supervisor, and route manager are available.
        # ==================================================

        TimerAction(

            period=43.5,

            actions=[

                robot_direct_nav_manager

            ]
        ),


        # ==================================================
        # 13. GENERIC AGENT DOCKING MANAGER
        #
        # Starts after both Human Nav2 and Robot Nav2 exist,
        # and after the robot localization supervisor is active.
        #
        # It serves docking requests for robot_1 and human_1.
        # ==================================================

        TimerAction(

            period=44.0,

            actions=[

                agent_docking_manager

            ]
        ),


        # ==================================================
        # 14. GENERIC AGENT AUTO DOCK MANAGER
        #
        # Starts after the generic docking manager so its
        # DockAgent action server is already available.
        # ==================================================

        TimerAction(

            period=44.5,

            actions=[

                agent_auto_dock_manager

            ]
        ),


        # ==================================================
        # 15. GENERIC AGENT STAY MANAGER
        #
        # Starts after arbiter, route managers, docking,
        # and auto-dock infrastructure.
        # ==================================================

        TimerAction(

            period=44.7,

            actions=[

                agent_stay_manager

            ]
        ),


        # ==================================================
        # 16. RVIZ
        # ==================================================

        TimerAction(

            period=45.0,

            actions=[

                Node(

                    package='rviz2',

                    executable='rviz2',


                    output='screen',

                    parameters=[
                        {
                            'use_sim_time': True
                        }
                    ],

                    arguments=[
                        '-d',
                        rviz_config
                    ],

                    # Route the RViz Nav2 Goal action through the
                    # arbiter-aware DIRECT_NAV proxy. Internal managers
                    # continue using /navigate_to_pose directly.
                    remappings=[
                        (
                            '/navigate_to_pose',
                            '/omokai/direct_nav'
                        )
                    ]
                )
            ]
        ),
    ])
