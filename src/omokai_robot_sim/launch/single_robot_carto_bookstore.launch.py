import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    home = os.path.expanduser('~')

    # ==================================================
    # PATHS
    # ==================================================

    single_robot_bookstore_launch = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'launch',
        'single_robot_bookstore.launch.py'
    )

    config_dir = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config'
    )
    
    rviz_config = os.path.join(
    	home,
    	'omokai_ws',
    	'src',
    	'omokai_robot_sim',
    	'rviz',
    	'single_robot_carto_bookstore.rviz'
    )

    # ==================================================
    # LAUNCH DESCRIPTION
    # ==================================================

    return LaunchDescription([

        # ==================================================
        # 1. FULL BOOKSTORE SIMULATION
        # ==================================================

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                single_robot_bookstore_launch
            )
        ),

        # ==================================================
        # 2. CARTOGRAPHER SLAM
        #    Delayed so Gazebo, /scan, /odom and TF are ready
        # ==================================================

        TimerAction(
            period=18.0,
            actions=[
                Node(
                    package='cartographer_ros',
                    executable='cartographer_node',
                    name='cartographer_node',
                    output='screen',
                    parameters=[
                        {'use_sim_time': True}
                    ],
                    arguments=[
                        '-configuration_directory', config_dir,
                        '-configuration_basename', 'omokai_bookstore_2d.lua'
                    ],
                    remappings=[
                        ('scan', '/scan'),
                        ('odom', '/odom'),
                    ]
                ),

                Node(
                    package='cartographer_ros',
                    executable='cartographer_occupancy_grid_node',
                    name='occupancy_grid_node',
                    output='screen',
                    parameters=[
                        {'use_sim_time': True}
                    ],
                    arguments=[
                        '-resolution', '0.05',
                        '-publish_period_sec', '1.0'
                    ]
                ),
            ]
        ),

        # ==================================================
        # 3. RVIZ
        # ==================================================

        TimerAction(
            period=22.0,
            actions=[
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    output='screen',
                    parameters=[
                        {'use_sim_time': True}
                    ],
                    arguments=[
                        '-d',
                        rviz_config
                    ]
                )
            ]
        ),
    ])
