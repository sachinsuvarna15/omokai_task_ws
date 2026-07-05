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

        # Gazebo plugin paths
        SetEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value=system_plugin_path
        ),

        # Gazebo model/resource paths
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=resource_path
        ),

        SetEnvironmentVariable(
            name='GAZEBO_MODEL_PATH',
            value=resource_path
        ),

        # ==================================================
        # ROBOT MODEL FOR RVIZ
        # ==================================================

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

        Node(
            package='omokai_navigation',
            executable='odom_tf_broadcaster',
            name='odom_tf_broadcaster',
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
                '0.12', '0.0', '0.16',
                '0.0', '0.0', '0.0',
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
                '0.0', '0.0', '0.0',
                '-1.5708', '0.0', '-1.5708',
                'camera_link',
                'camera_optical_frame'
            ],
            output='screen'
        ),

        # ==================================================
        # GAZEBO WORLD
        # ==================================================

        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '-v', '4', world_file],
            output='screen'
        ),

        # Spawn custom TurtleBot3 Burger RGB-D Gazebo SDF
        TimerAction(
            period=20.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    name='spawn_omokai_tb3_rgbd',
                    arguments=[
                        '-world', 'default',
                        '-file', robot_sdf,
                        '-name', 'omokai_tb3_rgbd',
                        '-x', '0.0',
                        '-y', '0.0',
                        '-z', '0.20'
                    ],
                    output='screen'
                )
            ]
        ),

        # ==================================================
        # HUMAN ACTOR CONTROL
        # ==================================================

        Node(
            package='omokai_navigation',
            executable='human_astar_planner',
            name='human_astar_planner',
            output='screen',
            parameters=[
                {'use_sim_time': True}
            ]
        ),

        Node(
            package='omokai_navigation',
            executable='human_pure_pursuit_controller',
            name='human_pure_pursuit_controller',
            output='screen',
            parameters=[
                {'use_sim_time': True}
            ]
        ),

        TimerAction(
            period=12.0,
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

        TimerAction(
            period=35.0,
            actions=[
                Node(
                    package='omokai_navigation',
                    executable='bookstore_dynamic_object_tracker',
                    name='bookstore_dynamic_object_tracker',
                    output='screen',
                    parameters=[
                        {'frame_id': 'odom'},
                        {'use_sim_time': True}
                    ]
                )
            ]
        ),

        # ==================================================
        # ROS-GAZEBO BRIDGE
        # ==================================================

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bridge_launch)
        ),

        # ==================================================
        # BOOKSTORE OBJECTS + HUMAN ACTOR SPAWN
        # ==================================================

        TimerAction(
            period=10.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(spawn_objects_launch)
                )
            ]
        ),
    ])
