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
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    home = os.path.expanduser('~')
    
    plugin_path = os.path.join(
    	home,
    	'omokai_ws',
    	'install',
    	'omokai_gz_plugins',
    	'lib'
    )

    world_file = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'worlds',
        'omokai_bookstore.world'
    )

    bookstore_path = os.path.join(
        home,
        'omokai_ws',
        'src',
        'aws-robomaker-bookstore-world'
    )

    aws_models_path = os.path.join(
        bookstore_path,
        'models'
    )

    omokai_description_models = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_description',
        'models'
    )

    # Parent folder of "Walking actor"
    walking_actor_path = os.path.join(
        omokai_description_models,
        'walking_actor'
    )

    turtlebot3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    turtlebot3_description = get_package_share_directory('turtlebot3_description')

    turtlebot3_models = os.path.join(
        turtlebot3_gazebo,
        'models'
    )

    robot_sdf = os.path.join(
        omokai_description_models,
        'omokai_tb3_rgbd',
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
        aws_models_path,
        bookstore_path,
        turtlebot3_models,
        turtlebot3_description,
    ])

    return LaunchDescription([
    
    	SetEnvironmentVariable(
    		name='GZ_SIM_SYSTEM_PLUGIN_PATH',
    		value=plugin_path
    	),

        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=resource_path
        ),

        SetEnvironmentVariable(
            name='GAZEBO_MODEL_PATH',
            value=resource_path
        ),

        # Launch AWS Bookstore world
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '-v', '4', world_file],
            output='screen'
        ),

        # Spawn TurtleBot3 RGB-D after Gazebo starts
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    arguments=[
                        '-world', 'default',
                        '-file', robot_sdf,
                        '-name', 'omokai_tb3_rgbd',
                        '-x', '0.0',
                        '-y', '0.0',
                        '-z', '0.05'
                    ],
                    output='screen'
                )
            ]
        ),
                
#        TimerAction(
 #       	period=30.0,
  #      	actions=[
 #       		Node(
  #      			package='omokai_navigation',
   #     			executable='human_path_planner',
   #     			name='human_path_planner',
   #     			output='screen'
   #     		)
    #    	]
    #    ),
        
        TimerAction(
            period=31.0,
            actions=[
                Node(
                    package='omokai_navigation',
                    executable='human_marker_publisher',
                    name='human_marker_publisher',
                    output='screen'
                )
            ]
        ),
        
        Node(
        	package='omokai_navigation',
        	executable='human_actor_velocity_controller',
        	name='human_actor_velocity_controller',
        	output='screen'
        ),
        
#        Node(
#        	package='omokai_navigation',
 #       	executable='human_path_to_cmd_path',
 #       	name='human_path_to_cmd_path',
 #       	output='screen'
  #      ),
        
        TimerAction(
            period=31.5,
            actions=[
                Node(
                    package='omokai_navigation',
                    executable='bookstore_dynamic_object_tracker',
                    name='bookstore_dynamic_object_tracker',
                    output='screen',
                    parameters=[
                        {'frame_id': 'odom'}
                    ]
                )
            ]
        ),

        # Start all ROS-Gazebo bridges from separate launch file
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bridge_launch)
        ),

        # Spawn human + bottle + lunch bag + dry bag after world is stable
        TimerAction(
            period=26.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(spawn_objects_launch)
                )
            ]
        ),
    ])
