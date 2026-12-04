import os

from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    # FULL_FAST_SAFE_BASE_STARTUP_V2
    # Every original feature remains enabled. Only fixed
    # startup waits have been shortened.

    home = os.path.expanduser('~')

    # ==================================================
    # PATHS
    # ==================================================

    omokai_plugin_path = os.path.join(
        home,
        'omokai_ws',
        'install',
        'omokai_gz_plugins',
        'lib'
    )

    actor_plugin_path = os.path.join(
        home,
        'omokai_ws',
        'install',
        'gazebo_ros_actor_plugin',
        'lib'
    )

    system_plugin_path = ':'.join([
        actor_plugin_path,
        omokai_plugin_path
    ])

    world_file = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'worlds',
        'omokai_bookstore.world'
    )

    local_omokai_description = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_description'
    )

    omokai_description_models = os.path.join(
        local_omokai_description,
        'models'
    )

    aws_bookstore_models = os.path.join(
        omokai_description_models,
        'aws_bookstore_models'
    )

    walking_actor_path = os.path.join(
        omokai_description_models,
        'walking_actor'
    )

    omokai_tb3_model = os.path.join(
        omokai_description_models,
        'omokai_tb3_rgbd'
    )

    robot_sdf = os.path.join(
        omokai_tb3_model,
        'model.sdf'
    )

    bridge_launch = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'launch',
        'bookstore_bridge.launch.py'
    )

    spawn_objects_launch = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'launch',
        'spawn_bookstore_objects.launch.py'
    )

    resource_path = ':'.join([
        '/opt/ros/jazzy/share',
        walking_actor_path,
        omokai_description_models,
        aws_bookstore_models,
    ])

    # ==================================================
    # RVIZ ROBOT MODEL: LOCAL OMOKAI TURTLEBOT3 BURGER URDF
    # ==================================================

    burger_urdf = os.path.join(
        omokai_tb3_model,
        'urdf',
        'omokai_tb3_burger.urdf'
    )

    with open(burger_urdf, 'r') as infp:
        robot_description_xml = infp.read()

    robot_description_xml = robot_description_xml.replace('${namespace}', '')

    robot_description_xml = robot_description_xml.replace(
        'package://turtlebot3_description',
        'file://' + omokai_tb3_model
    )

    robot_description = {
        'robot_description': robot_description_xml
    }

    # ==================================================
    # LAUNCH DESCRIPTION
    # ==================================================

    return LaunchDescription([

        # ==================================================
        # 1. ENVIRONMENT
        # ==================================================

        SetEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value=system_plugin_path
        ),

        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=resource_path
        ),

        SetEnvironmentVariable(
            name='GAZEBO_MODEL_PATH',
            value=resource_path
        ),

        # ==================================================
        # 2. GAZEBO WORLD
        # ==================================================

        ExecuteProcess(
            cmd=[
                'gz',
                'sim',
                '-r',
                '-v',
                '2',
                world_file
            ],
            output='screen'
        ),

        # ==================================================
        # 3. ROS-GAZEBO BRIDGE
        # Start early so /clock, /odom, /scan,
        # /walking_person_1/pose and /human_actor/cmd_vel are available.
        # ==================================================

        TimerAction(
            period=1.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        bridge_launch
                    )
                )
            ]
        ),

        # ==================================================
        # 4. ROBOT MODEL FOR RVIZ
        # These are ROS-side TF/model publishers.
        # ==================================================

        TimerAction(
            period=1.0,
            actions=[
                Node(
                    package='robot_state_publisher',
                    executable='robot_state_publisher',
                    name='robot_state_publisher',
                    output='screen',
                    parameters=[
                        robot_description,
                        {'use_sim_time': True}
                    ]
                ),

                Node(
                    package='joint_state_publisher',
                    executable='joint_state_publisher',
                    name='joint_state_publisher',
                    output='screen',
                    parameters=[
                        {'use_sim_time': True}
                    ]
                ),

                # Camera TF for custom RGB-D camera on Burger
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='camera_link_tf',
                    arguments=[
                        '0.12',
                        '0.0',
                        '0.16',
                        '0.0',
                        '0.0',
                        '0.0',
                        'base_link',
                        'camera_link'
                    ],
                    output='screen'
                ),

                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='camera_optical_tf',
                    arguments=[
                        '0.0',
                        '0.0',
                        '0.0',
                        '-1.5708',
                        '0.0',
                        '-1.5708',
                        'camera_link',
                        'camera_optical_frame'
                    ],
                    output='screen'
                ),
            ]
        ),

        # ==================================================
        # 5. ODOM TF BROADCASTER
        #
        # Gazebo provides /odom.
        # This node converts /odom into TF:
        # odom -> base_footprint
        #
        # robot_state_publisher provides:
        # base_footprint -> base_link -> base_scan
        #
        # This avoids using Gazebo /tf directly and keeps laser TF stable.
        # ==================================================

        TimerAction(
            period=1.5,
            actions=[
                Node(
                    package='omokai_navigation',
                    executable='odom_tf_broadcaster',
                    name='odom_tf_broadcaster',
                    output='screen',
                    parameters=[
                        {'use_sim_time': True},
                        {'odom_topic': '/odom'},
                        {'odom_frame': 'odom'},
                        {'base_frame': 'base_footprint'}
                    ]
                )
            ]
        ),

        # ==================================================
        # 5. BOOKSTORE OBJECTS + HUMAN ACTOR SPAWN
        # walking_person_1 should come from this launch file.
        # ==================================================

        TimerAction(
            period=20.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        spawn_objects_launch
                    )
                )
            ]
        ),

        # ==================================================
        # 6. SPAWN CUSTOM TURTLEBOT3 BURGER RGB-D
        # ==================================================

        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    name='spawn_omokai_tb3_rgbd',
                    arguments=[
                        '-world',
                        'default',
                        '-file',
                        robot_sdf,
                        '-name',
                        'omokai_tb3_rgbd',
                        '-x',
                        '-2.4569501876831055',
                        '-y',
                        '6.801538944244385',
                        '-z',
                        '0.04',
                        '-Y',
                        '-1.57'
                    ],
                    output='screen'
                )
            ]
        ),

        # ==================================================
        # 7. HUMAN ACTOR CONTROL
        # Start after actor spawn and bridge are available.
        # ==================================================

        TimerAction(
            period=6.0,
            actions=[

                # ------------------------------------------
                # SHARED GLOBAL TF
                #
                # map -> actor_odom
                #
                # The actor_odom frame remains independent
                # from the robot odom frame.
                # ------------------------------------------

                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='map_to_actor_odom_tf',
                    arguments=[
                        '--x', '0.0',
                        '--y', '0.0',
                        '--z', '0.0',
                        '--roll', '0.0',
                        '--pitch', '0.0',
                        '--yaw', '0.0',
                        '--frame-id', 'map',
                        '--child-frame-id', 'actor_odom',
                    ],
                    output='screen'
                ),

                Node(
                    package='omokai_navigation',
                    executable='human_actor_tf_broadcaster',
                    name='human_actor_tf_broadcaster',
                    output='screen',
                    parameters=[
                        {'use_sim_time': True}
                    ]
                ),
                
                Node(
                	package='omokai_navigation',
                	executable='human_occupancy_grid',
                	name='human_occupancy_grid',
                	output='screen',
                	parameters=[
                    {
                        'use_sim_time': True,

                        # CPU_SAFE_HUMAN_ACTIVE_CLOUD_PARAMS
                        # Preserve original single-robot responsiveness while
                        # retaining low-cost processing when no human goal is active.
                        'active_cloud_rate_hz': 10.0,
                        'active_point_stride': 3,
                        'active_grid_publish_period_sec': 0.50,

                        'idle_cloud_rate_hz': 1.0,
                        'idle_point_stride': 8,
                        'idle_grid_publish_period_sec': 2.0,
                    }
                ]
                ),
            ]
        ),

        # ==================================================
        # 8. HUMAN MARKER
        # ==================================================

        TimerAction(
            period=6.5,
            actions=[
                Node(
                    package='omokai_navigation',
                    executable='human_marker_publisher',
                    name='human_marker_publisher',
                    output='screen',
                    parameters=[
                        {'use_sim_time': True}
                    ]
                )
            ]
        ),

        # ==================================================
        # 9. BOOKSTORE DYNAMIC OBJECT TRACKER
        # Start last, after objects are spawned.
        # ==================================================

        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='omokai_navigation',
                    executable='bookstore_dynamic_object_tracker',
                    name='bookstore_dynamic_object_tracker',
                    output='screen',
                    parameters=[
                        {'frame_id': 'actor_odom'},
                        {'use_sim_time': True},

                        # CPU_PHASE2_MARKER_RATES
                        # Visualization only; not used by human Nav2 control.
                        {'marker_publish_rate_hz': 1.0},
                    ]
                )
            ]
        ),
    ])
