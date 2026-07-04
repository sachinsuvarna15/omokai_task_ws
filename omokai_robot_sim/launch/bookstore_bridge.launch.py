from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                # Simulation time
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

                # Robot control
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',

                # Robot state and sensors
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',

                # Gazebo object/world poses
                '/world/default/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',

                # RGB camera
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',

                # Human actor path command: ROS -> Gazebo
                '/cmd_path@geometry_msgs/msg/PoseArray]gz.msgs.Pose_V',

                # Animated actor pose: Gazebo -> ROS
                '/walking_person_1/pose@geometry_msgs/msg/Pose[gz.msgs.Pose',
                '/human_actor/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            ],
            output='screen'
        ),
    ])
