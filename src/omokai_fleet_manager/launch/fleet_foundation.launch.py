#!/usr/bin/env python3
# OMOKAI_FLEET_F2_COLUMN_FORMATION_LAUNCH_V1

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory('omokai_fleet_manager')
    default_params = os.path.join(package_share, 'config', 'fleet_foundation.yaml')

    params_file = LaunchConfiguration('params_file')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value=default_params,
                description='Fleet foundation and F2 formation parameter file',
            ),
            Node(
                package='omokai_fleet_manager',
                executable='fleet_state_manager',
                name='omokai_fleet_state_manager',
                output='screen',
                parameters=[params_file],
            ),
            Node(
                package='omokai_fleet_manager',
                executable='resource_reservation_manager',
                name='omokai_resource_reservation_manager',
                output='screen',
                parameters=[params_file],
            ),
            Node(
                package='omokai_fleet_manager',
                executable='column_formation_coordinator',
                name='omokai_column_formation_coordinator',
                output='screen',
                emulate_tty=True,
                parameters=[params_file],
            ),
        ]
    )
