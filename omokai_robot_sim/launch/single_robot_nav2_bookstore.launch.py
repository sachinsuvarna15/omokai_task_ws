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

                # --------------------------------------------------
                # Full-spin recovery policy
                # --------------------------------------------------
                'max_spin_goal_attempts': 5,
                'spin_retry_delay_sec': 1.0,

                # --------------------------------------------------
                # Global AMCL recovery
                # --------------------------------------------------
                'max_global_recovery_attempts': 3,
                'global_reinit_settle_delay_sec': 1.0,
                'global_retry_delay_sec': 1.0,

                # --------------------------------------------------
                # Automatic escalation / ghosting detection
                # --------------------------------------------------
                'auto_global_after_manual_failure': True,
                'auto_health_monitor_enabled': True,
                'auto_health_bad_checks_required': 5,
                'auto_health_cooldown_sec': 10.0,
                'auto_health_scan_match_ratio_min': 0.80,
                'auto_health_scan_mean_obstacle_distance_max': 0.12,
                'auto_health_gt_position_error_max': 0.80,
                'auto_health_gt_yaw_error_max': 0.20,
                'auto_health_use_ground_truth_when_available': True,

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
        # 7. ROBOT NAV2 NAVIGATION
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
        # 8. ROBOT LOCALIZATION RECOVERY SUPERVISOR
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
        # 9. RVIZ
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
                    ]
                )
            ]
        ),
    ])
