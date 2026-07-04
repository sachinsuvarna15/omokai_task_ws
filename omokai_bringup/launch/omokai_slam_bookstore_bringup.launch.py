import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    robot_sim_launch = os.path.join(
        get_package_share_directory('omokai_robot_sim'),
        'launch',
        'single_robot_bookstore.launch.py'
    )

    slam_launch = os.path.join(
        get_package_share_directory('omokai_navigation'),
        'launch',
        'omokai_slam_bookstore.launch.py'
    )

    return LaunchDescription([

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_sim_launch)
        ),

        TimerAction(
            period=8.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(slam_launch)
                )
            ]
        ),
    ])
