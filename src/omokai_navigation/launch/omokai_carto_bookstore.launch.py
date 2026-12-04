import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    config_dir = os.path.join(
        get_package_share_directory('omokai_navigation'),
        'config'
    )
    
    rviz_config = os.path.join(
    	home,
    	'omokai_ws',
    	'src',
    	'omokai_robot_sim',
    	'rviz',
    	'single_robot_slam_bookstore.rviz'
    )

    return LaunchDescription([

        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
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
            parameters=[{'use_sim_time': True}],
            arguments=[
                '-resolution', '0.05',
                '-publish_period_sec', '1.0'
            ]
        ),


        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_scan_static_tf',
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', '0.15',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'base_footprint',
                '--child-frame-id', 'base_scan'
            ],
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=['-d', rviz_config]
        ),
    ])
