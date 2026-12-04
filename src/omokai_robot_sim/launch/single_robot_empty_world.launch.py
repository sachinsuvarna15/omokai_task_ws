import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    turtlebot3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')

    tb3_empty_world_launch = os.path.join(
        turtlebot3_gazebo_share,
        'launch',
        'empty_world.launch.py'
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            name='TURTLEBOT3_MODEL',
            value='burger'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(tb3_empty_world_launch)
        )
    ])
