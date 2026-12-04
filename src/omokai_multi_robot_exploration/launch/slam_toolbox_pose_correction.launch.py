#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import EmitEvent, LogInfo, RegisterEventHandler
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def make_slam_node(
    namespace,
    odom_frame,
    map_frame,
    base_frame,
    scan_topic,
):
    parameters = {
        'use_sim_time': True,

        # Frames / topics.
        'odom_frame': odom_frame,
        'map_frame': map_frame,
        'base_frame': base_frame,
        'scan_topic': scan_topic,
        'mode': 'mapping',

        # Keep this layer focused on pose correction.
        # Its OccupancyGrid outputs are namespaced and are not used by Nav2.
        'use_map_saver': False,
        'enable_interactive_mode': False,
        'debug_logging': False,

        # CPU controls: process only every third filtered scan and only
        # accept a new graph node after meaningful motion.
        'throttle_scans': 1,
        'scan_queue_size': 1,
        'minimum_time_interval': 0.20,
        'minimum_travel_distance': 0.10,
        'minimum_travel_heading': 0.10,
        'map_update_interval': 20.0,

        # TF and scan matching.
        'transform_publish_period': 0.05,
        'transform_timeout': 0.20,
        'tf_buffer_duration': 30.0,
        'restamp_tf': False,
        'resolution': 0.05,
        'max_laser_range': 5.5,
        'use_scan_matching': True,
        'use_scan_barycenter': True,

        # Retain loop closure but keep a small recent-scan buffer.
        'do_loop_closing': True,
        'use_response_expansion': False,
        'loop_match_minimum_response_fine': 0.70,
        'loop_match_minimum_response_coarse': 0.55,
        'loop_match_maximum_variance_coarse': 0.75,
        'loop_match_minimum_chain_size': 20,
        'scan_buffer_size': 10,
        'scan_buffer_maximum_scan_distance': 10.0,
        'loop_search_maximum_distance': 1.5,

        # Official default solver family.
        'solver_plugin': 'solver_plugins::CeresSolver',
        'ceres_linear_solver': 'SPARSE_NORMAL_CHOLESKY',
        'ceres_preconditioner': 'SCHUR_JACOBI',
        'ceres_trust_strategy': 'LEVENBERG_MARQUARDT',
        'ceres_dogleg_type': 'TRADITIONAL_DOGLEG',
        'ceres_loss_function': 'None',
    }

    node = LifecycleNode(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        namespace=namespace,
        name='slam_toolbox',
        output='screen',
        parameters=[parameters],
        remappings=[
            # Prevent three SLAM nodes from competing on /map.
            ('/map', 'map'),
            ('/map_metadata', 'map_metadata'),

            # All robot TF trees remain on the common TF bus.
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )

    configure = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(
                    msg=[
                        '[SLAM POSE CORRECTION] Activating /',
                        namespace,
                        '/slam_toolbox',
                    ]
                ),
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                ),
            ],
        )
    )

    return node, configure, activate


def generate_launch_description():
    robot_1_slam, robot_1_configure, robot_1_activate = make_slam_node(
        namespace='robot_1',
        odom_frame='odom',
        map_frame='robot_1/slam_map',
        base_frame='base_footprint',
        scan_topic='/robot_1/scan_slam',
    )

    robot_2_slam, robot_2_configure, robot_2_activate = make_slam_node(
        namespace='omokai_tb3_rgbd1',
        odom_frame='omokai_tb3_rgbd1/odom',
        map_frame='omokai_tb3_rgbd1/slam_map',
        base_frame='omokai_tb3_rgbd1/base_footprint',
        scan_topic='/omokai_tb3_rgbd1/scan_slam',
    )

    robot_3_slam, robot_3_configure, robot_3_activate = make_slam_node(
        namespace='omokai_tb3_rgbd2',
        odom_frame='omokai_tb3_rgbd2/odom',
        map_frame='omokai_tb3_rgbd2/slam_map',
        base_frame='omokai_tb3_rgbd2/base_footprint',
        scan_topic='/omokai_tb3_rgbd2/scan_slam',
    )

    # Known initial offsets align each local SLAM frame into the one common
    # global map frame. SLAM Toolbox then publishes the dynamic
    # local_slam_map -> odom correction.
    map_to_robot_1_slam = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_robot_1_slam_map',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'robot_1/slam_map',
        ],
    )

    map_to_robot_2_slam = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_omokai_tb3_rgbd1_slam_map',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '0.8', '--z', '0.0',
            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'omokai_tb3_rgbd1/slam_map',
        ],
    )

    map_to_robot_3_slam = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_omokai_tb3_rgbd2_slam_map',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '-0.8', '--z', '0.0',
            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'omokai_tb3_rgbd2/slam_map',
        ],
    )

    return LaunchDescription([
        # Register activation handlers before configuring the nodes.
        robot_1_activate,
        robot_2_activate,
        robot_3_activate,

        map_to_robot_1_slam,
        map_to_robot_2_slam,
        map_to_robot_3_slam,

        robot_1_slam,
        robot_2_slam,
        robot_3_slam,

        robot_1_configure,
        robot_2_configure,
        robot_3_configure,
    ])
