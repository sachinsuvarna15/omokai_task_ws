import os

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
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

    nav2_launch_dir = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch'
    )

    localization_launch = os.path.join(
        nav2_launch_dir,
        'localization_launch.py'
    )

    map_yaml = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'maps',
        'aws_bookstore_map.yaml'
    )

    nav2_params = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
        'nav2_params.yaml'
    )

    rviz_config = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'rviz',
        'single_robot_nav2_bookstore.rviz'
    )

    # ==================================================
    # 1. BASE SIMULATION
    # ==================================================

    base_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            single_robot_bookstore_launch
        )
    )

    # ==================================================
    # 2. WAIT UNTIL ROBOT IS READY
    # ==================================================

    wait_for_robot_ready = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            '''
            echo "[WAIT] Waiting for robot topics and TF..."

            until ros2 topic echo /scan --once --qos-reliability best_effort > /dev/null 2>&1; do
                echo "[WAIT] Waiting for /scan..."
                sleep 1
            done

            echo "[OK] /scan is publishing"

            until ros2 topic echo /odom --once > /dev/null 2>&1; do
                echo "[WAIT] Waiting for /odom..."
                sleep 1
            done

            echo "[OK] /odom is publishing"

            until timeout 3s ros2 run tf2_ros tf2_echo odom base_footprint 2>/dev/null | grep -q "Translation:"; do
                echo "[WAIT] Waiting for TF odom -> base_footprint..."
                sleep 1
            done

            echo "[OK] Robot ready: /scan, /odom, and odom -> base_footprint are available"
            '''
        ],
        output='screen'
    )

    # ==================================================
    # 3. LOCALIZATION
    # ==================================================

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            localization_launch
        ),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': 'true',
            'params_file': nav2_params,
            'autostart': 'true'
        }.items()
    )

    # ==================================================
    # 4. WAIT UNTIL LOCALIZATION NODES ARE READY
    #
    # Important:
    # This does NOT wait for map -> odom.
    # map -> odom appears only after manual 2D Pose Estimate.
    # ==================================================

    wait_for_localization_ready = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            '''
            echo "[WAIT] Waiting for localization nodes..."

            until ros2 lifecycle get /map_server 2>/dev/null | grep -q "active"; do
                echo "[WAIT] Waiting for /map_server active..."
                sleep 1
            done

            echo "[OK] /map_server active"

            until ros2 lifecycle get /amcl 2>/dev/null | grep -q "active"; do
                echo "[WAIT] Waiting for /amcl active..."
                sleep 1
            done

            echo "[OK] /amcl active"

            until ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable > /dev/null 2>&1; do
                echo "[WAIT] Waiting for /map..."
                sleep 1
            done

            echo "[OK] /map is publishing"
            echo "[ACTION REQUIRED] RViz will open now. Use 2D Pose Estimate to set the robot initial pose."
            '''
        ],
        output='screen'
    )

    # ==================================================
    # 5. RVIZ EARLY
    #
    # RViz must open before waiting for map -> odom,
    # because user needs to manually publish /initialpose.
    # ==================================================

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        parameters=[
            {'use_sim_time': True}
        ],
        arguments=[
            '-d',
            rviz_config
        ]
    )

    # ==================================================
    # 6. WAIT FOR MANUAL INITIAL POSE
    #
    # User clicks 2D Pose Estimate in RViz.
    # Then AMCL publishes map -> odom.
    # ==================================================

    wait_for_manual_initial_pose = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            '''
            echo "[WAIT] Waiting for manual initial pose..."
            echo "[ACTION REQUIRED] In RViz:"
            echo "  1. Set Fixed Frame = map"
            echo "  2. Click 2D Pose Estimate"
            echo "  3. Click on the robot's real position and drag heading direction"

            until timeout 3s ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -q "Translation:"; do
                echo "[WAIT] Waiting for TF map -> odom after manual 2D Pose Estimate..."
                sleep 1
            done

            echo "[OK] Manual initial pose received. TF map -> odom is available."
            '''
        ],
        output='screen'
    )

    # ==================================================
    # 7. NAV2 CORE NODES
    # ==================================================

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[
            nav2_params,
            {'use_sim_time': True}
        ]
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[
            nav2_params,
            {'use_sim_time': True}
        ]
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[
            nav2_params,
            {'use_sim_time': True}
        ]
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[
            nav2_params,
            {'use_sim_time': True}
        ]
    )

    # ==================================================
    # 8. WAIT UNTIL NAV2 NODES EXIST
    # ==================================================

    wait_for_nav2_nodes = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            '''
            echo "[WAIT] Waiting for Nav2 core nodes..."

            until ros2 node list | grep -q "^/controller_server$"; do
                echo "[WAIT] Waiting for /controller_server..."
                sleep 1
            done

            until ros2 node list | grep -q "^/planner_server$"; do
                echo "[WAIT] Waiting for /planner_server..."
                sleep 1
            done

            until ros2 node list | grep -q "^/behavior_server$"; do
                echo "[WAIT] Waiting for /behavior_server..."
                sleep 1
            done

            until ros2 node list | grep -q "^/bt_navigator$"; do
                echo "[WAIT] Waiting for /bt_navigator..."
                sleep 1
            done

            echo "[OK] Nav2 core nodes exist"
            '''
        ],
        output='screen'
    )

    # ==================================================
    # 9. NAVIGATION LIFECYCLE MANAGER
    # ==================================================

    lifecycle_manager_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'bond_timeout': 4.0},
            {
                'node_names': [
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator'
                ]
            }
        ]
    )

    # ==================================================
    # 10. WAIT UNTIL NAV2 ACTIVE
    # ==================================================

    wait_for_nav2_active = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            '''
            echo "[WAIT] Waiting for Nav2 lifecycle nodes to become active..."

            until ros2 lifecycle get /controller_server 2>/dev/null | grep -q "active"; do
                echo "[WAIT] Waiting for /controller_server active..."
                sleep 1
            done

            until ros2 lifecycle get /planner_server 2>/dev/null | grep -q "active"; do
                echo "[WAIT] Waiting for /planner_server active..."
                sleep 1
            done

            until ros2 lifecycle get /behavior_server 2>/dev/null | grep -q "active"; do
                echo "[WAIT] Waiting for /behavior_server active..."
                sleep 1
            done

            until ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "active"; do
                echo "[WAIT] Waiting for /bt_navigator active..."
                sleep 1
            done

            echo "[OK] Nav2 is active. You can now send Nav2 goals from RViz."
            '''
        ],
        output='screen'
    )

    # ==================================================
    # EVENT-DRIVEN STARTUP CHAIN
    # ==================================================

    start_localization_after_robot_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_robot_ready,
            on_exit=[
                localization,
                wait_for_localization_ready
            ]
        )
    )

    start_rviz_and_wait_for_pose = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_localization_ready,
            on_exit=[
                rviz,
                wait_for_manual_initial_pose
            ]
        )
    )

    start_nav2_after_manual_pose = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_manual_initial_pose,
            on_exit=[
                controller_server,
                planner_server,
                behavior_server,
                bt_navigator,
                wait_for_nav2_nodes
            ]
        )
    )

    start_lifecycle_after_nav2_nodes_exist = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2_nodes,
            on_exit=[
                lifecycle_manager_navigation,
                wait_for_nav2_active
            ]
        )
    )

    return LaunchDescription([

        base_simulation,

        wait_for_robot_ready,

        start_localization_after_robot_ready,

        start_rviz_and_wait_for_pose,

        start_nav2_after_manual_pose,

        start_lifecycle_after_nav2_nodes_exist,
    ])
