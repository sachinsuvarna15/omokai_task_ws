from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # ==================================================
    # GAZEBO <-> ROS BRIDGE
    # ==================================================
    #
    # Important:
    #
    # Gazebo's native /clock is remapped on the ROS side to:
    #
    #     /clock_raw
    #
    # This prevents all ROS nodes from directly receiving the
    # original ~300+ Hz clock stream.
    #
    # A separate topic_tools throttle node below republishes:
    #
    #     /clock_raw -> /clock
    #
    # at a maximum of 100 Hz wall time.
    # ==================================================

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',

        arguments=[
        	'/omokai/robot_ground_truth_pose@geometry_msgs/msg/Pose[gz.msgs.Pose',

            # ==================================================
            # SIMULATION TIME
            # ==================================================

            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',


            # ==================================================
            # ROBOT CONTROL
            # ==================================================

            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',


            # ==================================================
            # ROBOT STATE AND SENSORS
            # ==================================================

            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',

            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',


            # ==================================================
            # HUMAN 3D LIDAR
            # ==================================================

            '/human/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',

            '/human/scan/points@sensor_msgs/msg/PointCloud2'
            '[gz.msgs.PointCloudPacked',

            # ==================================================
            # RGB CAMERA
            # ==================================================

            '/camera/image_raw'
            '@sensor_msgs/msg/Image'
            '[gz.msgs.Image',

            '/camera/camera_info'
            '@sensor_msgs/msg/CameraInfo'
            '[gz.msgs.CameraInfo',


            # ==================================================
            # HUMAN ACTOR PATH COMMAND
            # ROS -> GAZEBO
            # ==================================================

            '/cmd_path'
            '@geometry_msgs/msg/PoseArray'
            ']gz.msgs.Pose_V',


            # ==================================================
            # ANIMATED ACTOR POSE
            # GAZEBO -> ROS
            # ==================================================

            '/walking_person_1/pose'
            '@geometry_msgs/msg/Pose'
            '[gz.msgs.Pose',


            # ==================================================
            # HUMAN VELOCITY COMMAND
            # ROS -> GAZEBO
            # ==================================================

            '/human_actor/cmd_vel'
            '@geometry_msgs/msg/Twist'
            ']gz.msgs.Twist',


            # ==================================================
            # COMPACT BOOKSTORE OBJECT POSES
            # GAZEBO -> ROS
            # ==================================================

            '/bookstore/water_bottle_1/pose'
            '@geometry_msgs/msg/Pose'
            '[gz.msgs.Pose',

            '/bookstore/lunch_bag_1/pose'
            '@geometry_msgs/msg/Pose'
            '[gz.msgs.Pose',

            '/bookstore/dry_bag_1/pose'
            '@geometry_msgs/msg/Pose'
            '[gz.msgs.Pose',
        ],


        # ==================================================
        # ROS-SIDE CLOCK REMAPPING
        # ==================================================
        #
        # Gazebo topic:
        #
        #     /clock
        #
        # ROS bridge output:
        #
        #     /clock_raw
        #
        # The Gazebo-side topic itself remains /clock.
        # ==================================================

        remappings=[
            ('/clock', '/clock_raw'),
        ],

        output='screen',
    )


    # ==================================================
    # CLOCK THROTTLE
    # ==================================================
    #
    # Input:
    #
    #     /clock_raw
    #
    # Output:
    #
    #     /clock
    #
    # Maximum output:
    #
    #     100 messages/sec wall time
    #
    # This keeps:
    #
    #     Nav2
    #     AMCL
    #     TF
    #     simulation timers
    #
    # on simulation time while reducing unnecessary ROS/DDS
    # clock traffic.
    # ==================================================

    clock_throttle = Node(
        package='topic_tools',
        executable='throttle',
        name='clock_throttle',

        arguments=[
            'messages',
            '/clock_raw',
            '100.0',
            '/clock',
        ],

        parameters=[
            {
                # Do not let the throttle rate depend on /clock,
                # because this node is generating /clock itself.
                'use_wall_clock': True,

                # Explicitly remain on system time internally.
                'use_sim_time': False,
            }
        ],

        output='screen',
    )


    # ==================================================
    # LAUNCH DESCRIPTION
    # ==================================================

    return LaunchDescription([

        ros_gz_bridge,

        clock_throttle,

    ])
