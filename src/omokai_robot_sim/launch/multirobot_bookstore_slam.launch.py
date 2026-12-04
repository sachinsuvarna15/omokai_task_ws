#!/usr/bin/env python3

import os
import re
import shutil
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


# ============================================================
# MULTI-ROBOT BOOKSTORE GLOBAL OCCUPANCY MAPPING
#
# This launch preserves the already-working single-robot
# Bookstore launch and adds two extra robots named
# omokai_tb3_rgbd1 and omokai_tb3_rgbd2, plus three Nav2 instances, dynamic-agent scan filtering, one fixed-canvas
# global occupancy mapper, and one centralized frontier coordinator.
# ============================================================


def find_working_single_robot_bookstore_launch(
    launch_dir: str,
) -> str:
    preferred_names = [
        'single_robot_bookstore.launch.py',
    ]

    for filename in preferred_names:
        candidate = os.path.join(launch_dir, filename)

        if os.path.isfile(candidate):
            return candidate

    matches = []

    for path in sorted(Path(launch_dir).glob('*.launch.py')):
        filename_lower = path.name.lower()

        if 'multirobot' in filename_lower:
            continue

        try:
            text = path.read_text(
                encoding='utf-8',
                errors='ignore',
            )
        except OSError:
            continue

        required_markers = [
            'bookstore_bridge.launch.py',
            'spawn_bookstore_objects.launch.py',
            'spawn_omokai_tb3_rgbd',
        ]

        if all(marker in text for marker in required_markers):
            matches.append(str(path))

    if len(matches) == 1:
        return matches[0]

    if len(matches) > 1:
        raise RuntimeError(
            'More than one launch file looks like the working '
            'single-robot Bookstore launch. Matches:\n  - '
            + '\n  - '.join(matches)
            + '\nRename the intended base launch to '
              '"single_robot_bookstore.launch.py" so this launch '
              'can select it unambiguously.'
        )

    raise RuntimeError(
        'Could not find the working single-robot Bookstore launch '
        f'in: {launch_dir}\n'
        'Expected a file containing:\n'
        '  bookstore_bridge.launch.py\n'
        '  spawn_bookstore_objects.launch.py\n'
        '  spawn_omokai_tb3_rgbd\n'
        'Or rename that working launch to:\n'
        '  single_robot_bookstore.launch.py'
    )


def _prefix_topic_value(
    topic: str,
    robot_name: str,
) -> str:
    topic = (topic or '').strip()

    if not topic:
        return topic

    if topic.startswith(f'/{robot_name}/'):
        return topic

    if topic.startswith(f'{robot_name}/'):
        return topic

    if topic.startswith('/'):
        return f'/{robot_name}{topic}'

    return f'{robot_name}/{topic}'


def _prefix_frame_value(
    frame: str,
    robot_name: str,
) -> str:
    frame = (frame or '').strip()

    if not frame:
        return frame

    if frame.startswith(f'{robot_name}/'):
        return frame

    return f'{robot_name}/{frame.lstrip("/")}'


def _replace_tag_values_preserving_text(
    sdf_text: str,
    tag_name: str,
    transform,
) -> tuple[str, int]:
    pattern = re.compile(
        rf'(<{tag_name}\b[^>]*>)(.*?)(</{tag_name}>)',
        re.DOTALL,
    )

    count = 0

    def replace_match(match):
        nonlocal count

        original_value = match.group(2)
        stripped_value = original_value.strip()

        if not stripped_value:
            return match.group(0)

        transformed = transform(stripped_value)

        leading_len = (
            len(original_value)
            - len(original_value.lstrip())
        )

        trailing_len = (
            len(original_value)
            - len(original_value.rstrip())
        )

        leading = original_value[:leading_len]

        trailing = (
            original_value[
                len(original_value) - trailing_len:
            ]
            if trailing_len > 0
            else ''
        )

        count += 1

        return (
            match.group(1)
            + leading
            + transformed
            + trailing
            + match.group(3)
        )

    return pattern.sub(replace_match, sdf_text), count


def _patch_diff_drive_plugin_preserving_text(
    sdf_text: str,
    robot_name: str,
) -> str:
    plugin_pattern = re.compile(
        r'<plugin\b[^>]*>.*?</plugin>',
        re.DOTALL | re.IGNORECASE,
    )

    for match in plugin_pattern.finditer(sdf_text):
        plugin_block = match.group(0)
        lower_block = plugin_block.lower()

        is_diff_drive = any(
            marker in lower_block
            for marker in (
                'diffdrive',
                'diff_drive',
                'diff-drive',
            )
        )

        if not is_diff_drive:
            continue

        topic_pattern = re.compile(
            r'(<topic\b[^>]*>)(.*?)(</topic>)',
            re.DOTALL | re.IGNORECASE,
        )

        if topic_pattern.search(plugin_block):
            plugin_block = topic_pattern.sub(
                lambda m: (
                    m.group(1)
                    + f'{robot_name}/cmd_vel'
                    + m.group(3)
                ),
                plugin_block,
                count=1,
            )
        else:
            plugin_block = plugin_block.replace(
                '</plugin>',
                (
                    f'  <topic>{robot_name}/cmd_vel</topic>\n'
                    '</plugin>'
                ),
                1,
            )

        odom_pattern = re.compile(
            r'(<odom_topic\b[^>]*>)(.*?)(</odom_topic>)',
            re.DOTALL | re.IGNORECASE,
        )

        if odom_pattern.search(plugin_block):
            plugin_block = odom_pattern.sub(
                lambda m: (
                    m.group(1)
                    + f'{robot_name}/odom'
                    + m.group(3)
                ),
                plugin_block,
                count=1,
            )
        else:
            plugin_block = plugin_block.replace(
                '</plugin>',
                (
                    f'  <odom_topic>{robot_name}/odom</odom_topic>\n'
                    '</plugin>'
                ),
                1,
            )

        return (
            sdf_text[:match.start()]
            + plugin_block
            + sdf_text[match.end():]
        )

    raise RuntimeError(
        'Could not find the Gazebo DiffDrive plugin in '
        'the original robot SDF.'
    )



def _disable_camera_sensors_for_mapping(sdf_text: str) -> str:
    """Disable RGB / RGB-D camera sensors in mapping-only robot clones."""
    sensor_pattern = re.compile(
        r'<sensor\b[^>]*\btype\s*=\s*["\']'
        r'(?:camera|depth_camera|rgbd_camera|wideanglecamera)'
        r'["\'][^>]*>.*?</sensor>',
        re.DOTALL | re.IGNORECASE,
    )

    def patch_sensor(match):
        block = match.group(0)
        always_on_pattern = re.compile(
            r'<always_on\b[^>]*>.*?</always_on>',
            re.DOTALL | re.IGNORECASE,
        )
        update_rate_pattern = re.compile(
            r'<update_rate\b[^>]*>.*?</update_rate>',
            re.DOTALL | re.IGNORECASE,
        )
        if always_on_pattern.search(block):
            block = always_on_pattern.sub(
                '<always_on>false</always_on>', block, count=1)
        else:
            block = block.replace(
                '>', '>\n      <always_on>false</always_on>', 1)
        if update_rate_pattern.search(block):
            block = update_rate_pattern.sub(
                '<update_rate>0.0</update_rate>', block, count=1)
        else:
            block = block.replace(
                '>', '>\n      <update_rate>0.0</update_rate>', 1)
        return block

    return sensor_pattern.sub(patch_sensor, sdf_text)

def create_exact_robot_model_clone(
    source_model_dir: str,
    clone_root_dir: str,
    robot_name: str,
) -> str:
    """
    Create a COMPLETE copy of the exact working main robot model directory.

    Physical content is copied unchanged:
      - collision geometry
      - inertial values
      - wheel/caster structure
      - friction
      - meshes
      - joint structure
      - poses
      - sensor geometry

    Only external communication identity changes:
      - model name
      - topic names
      - externally visible frame metadata
      - DiffDrive cmd_vel / odom topics

    The whole model directory is cloned, not only model.sdf.
    """

    source_dir = Path(source_model_dir)
    target_dir = Path(clone_root_dir) / robot_name

    if not source_dir.is_dir():
        raise RuntimeError(
            f'Working main robot model directory not found: '
            f'{source_model_dir}'
        )

    if target_dir.exists():
        shutil.rmtree(target_dir)

    shutil.copytree(
        source_dir,
        target_dir,
        symlinks=True,
    )

    source_sdf = source_dir / 'model.sdf'
    target_sdf = target_dir / 'model.sdf'

    if not source_sdf.is_file():
        raise RuntimeError(
            f'Original model.sdf not found: {source_sdf}'
        )

    sdf_text = source_sdf.read_text(
        encoding='utf-8',
    )

    # Extra robots are mapping-only here; disable camera sensors.
    sdf_text = _disable_camera_sensors_for_mapping(sdf_text)

    # Change only the first model name.
    model_pattern = re.compile(
        r'(<model\b[^>]*\bname\s*=\s*["\'])'
        r'([^"\']+)'
        r'(["\'])',
        re.IGNORECASE,
    )

    sdf_text, model_name_changes = model_pattern.subn(
        lambda m: (
            m.group(1)
            + robot_name
            + m.group(3)
        ),
        sdf_text,
        count=1,
    )

    if model_name_changes != 1:
        raise RuntimeError(
            f'Could not uniquely replace model name for '
            f'{robot_name}.'
        )

    topic_tags = (
        'topic',
        'odom_topic',
        'odometry_topic',
        'command_topic',
        'cmd_vel_topic',
        'camera_info_topic',
        'image_topic',
        'depth_topic',
        'point_cloud_topic',
        'joint_state_topic',
        'tf_topic',
    )

    frame_tags = (
        'gz_frame_id',
        'frame_id',
        'child_frame_id',
        'odom_frame',
        'odometry_frame',
        'base_frame',
        'robot_base_frame',
    )

    topic_change_count = 0
    frame_change_count = 0

    for tag_name in topic_tags:
        sdf_text, count = _replace_tag_values_preserving_text(
            sdf_text=sdf_text,
            tag_name=tag_name,
            transform=lambda value, rn=robot_name:
                _prefix_topic_value(value, rn),
        )
        topic_change_count += count

    for tag_name in frame_tags:
        sdf_text, count = _replace_tag_values_preserving_text(
            sdf_text=sdf_text,
            tag_name=tag_name,
            transform=lambda value, rn=robot_name:
                _prefix_frame_value(value, rn),
        )
        frame_change_count += count

    sdf_text = _patch_diff_drive_plugin_preserving_text(
        sdf_text=sdf_text,
        robot_name=robot_name,
    )

    if topic_change_count < 2:
        raise RuntimeError(
            f'Only {topic_change_count} topic fields were found '
            f'for {robot_name}.'
        )

    if frame_change_count < 1:
        raise RuntimeError(
            f'No frame metadata was found for {robot_name}.'
        )

    target_sdf.write_text(
        sdf_text,
        encoding='utf-8',
    )

    return str(target_sdf)



def make_nav2_stack(namespace: str, params_file: str):
    """Create one complete namespaced Nav2 stack."""
    tf_remappings = [
        ('/tf', '/tf'),
        ('/tf_static', '/tf_static'),
        ('/merged_map', '/global_map'),
    ]

    common = {
        'namespace': namespace,
        'output': 'screen',
        'parameters': [params_file],
    }

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')],
        **common,
    )

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        remappings=tf_remappings,
        **common,
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        remappings=tf_remappings,
        **common,
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')],
        **common,
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        remappings=tf_remappings,
        **common,
    )

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        remappings=tf_remappings,
        **common,
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')],
        **common,
    )

    collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        remappings=tf_remappings,
        **common,
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        namespace=namespace,
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 10.0,
            'node_names': [
                'controller_server',
                'smoother_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
                'waypoint_follower',
                'velocity_smoother',
                'collision_monitor',
            ],
        }],
    )

    return [
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        collision_monitor,
        lifecycle_manager,
    ]


def generate_launch_description():

    home = os.path.expanduser('~')

    # ==================================================
    # PATHS
    # ==================================================

    launch_dir = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'launch',
    )

    working_single_robot_launch = (
        find_working_single_robot_bookstore_launch(
            launch_dir
        )
    )

    print(
        '[MULTIROBOT GLOBAL MAP] Using working single-robot base launch: '
        f'{working_single_robot_launch}'
    )

    omokai_description_models = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_description',
        'models',
    )

    omokai_tb3_model = os.path.join(
        omokai_description_models,
        'omokai_tb3_rgbd',
    )

    source_robot_sdf = os.path.join(
        omokai_tb3_model,
        'model.sdf',
    )

    burger_urdf = os.path.join(
        omokai_tb3_model,
        'urdf',
        'omokai_tb3_burger.urdf',
    )


    # ==================================================
    # HARD-CODED SPAWN POSITIONS
    # ==================================================

    omokai_tb3_rgbd1_pose = {
        'x': -1.6569501876831055,
        'y': 6.801538944244385,
        'z': 0.20,
        'yaw': -1.57,
    }

    omokai_tb3_rgbd2_pose = {
        'x': -3.2569501876831055,
        'y': 6.801538944244385,
        'z': 0.20,
        'yaw': -1.57,
    }

    # ==================================================
    # CLONE THE EXACT WORKING MAIN ROBOT MODEL DIRECTORY
    #
    # Unlike the earlier implementation, we do not create only a
    # temporary SDF file. We copy the full omokai_tb3_rgbd model
    # directory for each extra robot so its physical model structure
    # is the same as the working main robot.
    # ==================================================

    cloned_model_root = os.path.join(
        '/tmp',
        'omokai_exact_robot_clones',
    )

    omokai_tb3_rgbd1_sdf = create_exact_robot_model_clone(
        source_model_dir=omokai_tb3_model,
        clone_root_dir=cloned_model_root,
        robot_name='omokai_tb3_rgbd1',
    )

    omokai_tb3_rgbd2_sdf = create_exact_robot_model_clone(
        source_model_dir=omokai_tb3_model,
        clone_root_dir=cloned_model_root,
        robot_name='omokai_tb3_rgbd2',
    )

    # ==================================================
    # ROBOT DESCRIPTION FOR ROBOT_2 / ROBOT_3
    # ==================================================

    with open(
        burger_urdf,
        'r',
        encoding='utf-8',
    ) as infp:
        robot_description_xml = infp.read()

    robot_description_xml = robot_description_xml.replace(
        '${namespace}',
        '',
    )

    robot_description_xml = robot_description_xml.replace(
        'package://turtlebot3_description',
        'file://' + omokai_tb3_model,
    )

    robot_description = {
        'robot_description': robot_description_xml,
    }

    # ==================================================
    # 1. INCLUDE THE EXISTING WORKING SINGLE-ROBOT LAUNCH
    # ==================================================

    single_robot_bookstore_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            working_single_robot_launch
        )
    )

    # ==================================================
    # 2. EXTRA BRIDGE FOR ROBOT_2 AND ROBOT_3 ONLY
    # ==================================================

    extra_robot_bridge_arguments = []

    for robot_name in ['omokai_tb3_rgbd1', 'omokai_tb3_rgbd2']:
        extra_robot_bridge_arguments.extend([
            f'/{robot_name}/cmd_vel'
            '@geometry_msgs/msg/Twist]gz.msgs.Twist',

            f'/{robot_name}/odom'
            '@nav_msgs/msg/Odometry[gz.msgs.Odometry',

            f'/{robot_name}/scan'
            '@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',

        ])

    extra_robot_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='extra_multirobot_bridge',
        output='screen',
        arguments=extra_robot_bridge_arguments,
    )

    # ==================================================
    # 3. ROBOT_2 / ROBOT_3 TF PUBLISHERS
    # ==================================================

    omokai_tb3_rgbd1_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='omokai_tb3_rgbd1',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {
                'use_sim_time': True,
                'frame_prefix': 'omokai_tb3_rgbd1/',
            },
        ],
    )

    omokai_tb3_rgbd2_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='omokai_tb3_rgbd2',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {
                'use_sim_time': True,
                'frame_prefix': 'omokai_tb3_rgbd2/',
            },
        ],
    )

    omokai_tb3_rgbd1_odom_tf = Node(
        package='omokai_navigation',
        executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster_omokai_tb3_rgbd1',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'odom_topic': '/omokai_tb3_rgbd1/odom'},
            {'odom_frame': 'omokai_tb3_rgbd1/odom'},
            {'base_frame': 'omokai_tb3_rgbd1/base_footprint'},
        ],
    )

    omokai_tb3_rgbd2_odom_tf = Node(
        package='omokai_navigation',
        executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster_omokai_tb3_rgbd2',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'odom_topic': '/omokai_tb3_rgbd2/odom'},
            {'odom_frame': 'omokai_tb3_rgbd2/odom'},
            {'base_frame': 'omokai_tb3_rgbd2/base_footprint'},
        ],
    )

    # ==================================================
    # 4. SPAWN ROBOT_2 AND ROBOT_3 LIKE THE MAIN ROBOT
    #
    # Same ros_gz_sim create mechanism.
    # Same original physical model directory content.
    # Only topics / frames / entity names are unique.
    # ==================================================

    spawn_omokai_tb3_rgbd1 = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_omokai_tb3_rgbd1',
        arguments=[
            '-world', 'default',
            '-file', omokai_tb3_rgbd1_sdf,
            '-name', 'omokai_tb3_rgbd1',
            '-x', str(omokai_tb3_rgbd1_pose['x']),
            '-y', str(omokai_tb3_rgbd1_pose['y']),
            '-z', str(omokai_tb3_rgbd1_pose['z']),
            '-Y', str(omokai_tb3_rgbd1_pose['yaw']),
        ],
        output='screen',
    )

    spawn_omokai_tb3_rgbd2 = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_omokai_tb3_rgbd2',
        arguments=[
            '-world', 'default',
            '-file', omokai_tb3_rgbd2_sdf,
            '-name', 'omokai_tb3_rgbd2',
            '-x', str(omokai_tb3_rgbd2_pose['x']),
            '-y', str(omokai_tb3_rgbd2_pose['y']),
            '-z', str(omokai_tb3_rgbd2_pose['z']),
            '-Y', str(omokai_tb3_rgbd2_pose['yaw']),
        ],
        output='screen',
    )

    # ==================================================
    # 5. READINESS CHECK
    # ==================================================

    wait_for_all_three_robots = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            echo "=============================================="
            echo "[CHECK] MAIN ROBOT / LOGICAL robot_1"
            echo "=============================================="

            echo "[WAIT] Waiting for /scan..."
            until timeout 3s ros2 topic echo /scan --once \
                > /dev/null 2>&1; do
                sleep 1
            done
            echo "[OK] /scan is publishing."

            echo "[WAIT] Waiting for /odom..."
            until timeout 3s ros2 topic echo /odom --once \
                > /dev/null 2>&1; do
                sleep 1
            done
            echo "[OK] /odom is publishing."

            echo "[WAIT] Waiting for TF odom -> base_footprint..."
            until timeout 3s ros2 run tf2_ros tf2_echo \
                odom base_footprint 2>/dev/null \
                | grep -q "Translation:"; do
                sleep 1
            done
            echo "[OK] TF odom -> base_footprint is available."

            for ROBOT in omokai_tb3_rgbd1 omokai_tb3_rgbd2; do

                echo "=============================================="
                echo "[CHECK] ${ROBOT}"
                echo "=============================================="

                echo "[WAIT] Waiting for /${ROBOT}/scan..."
                until timeout 3s ros2 topic echo \
                    /${ROBOT}/scan --once \
                    > /dev/null 2>&1; do
                    sleep 1
                done
                echo "[OK] /${ROBOT}/scan is publishing."

                echo "[WAIT] Waiting for /${ROBOT}/odom..."
                until timeout 3s ros2 topic echo \
                    /${ROBOT}/odom --once \
                    > /dev/null 2>&1; do
                    sleep 1
                done
                echo "[OK] /${ROBOT}/odom is publishing."

                echo "[WAIT] Waiting for TF ${ROBOT}/odom -> ${ROBOT}/base_footprint..."
                until timeout 3s ros2 run tf2_ros tf2_echo \
                    ${ROBOT}/odom \
                    ${ROBOT}/base_footprint \
                    2>/dev/null \
                    | grep -q "Translation:"; do
                    sleep 1
                done
                echo "[OK] TF ${ROBOT}/odom -> ${ROBOT}/base_footprint is available."
            done

            echo "=============================================="
            echo "[OK] ALL THREE ROBOTS ARE READY FOR SLAM."
            echo "=============================================="
            ''',
        ],
        output='screen',
    )

    # ==================================================
    # 6. DYNAMIC-AGENT SCAN FILTERS FOR SLAM ONLY
    # ==================================================

    scan_filter_robot_1 = Node(
        package='omokai_multi_robot_exploration',
        executable='dynamic_scan_filter',
        name='scan_filter_robot_1',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'input_topic': '/scan',
            'output_topic': '/robot_1/scan_slam',
            'dynamic_frames': [
                'omokai_tb3_rgbd1/base_footprint',
                'omokai_tb3_rgbd2/base_footprint',
                'walking_person_collision_1',
            ],
            'dynamic_radii': [0.48, 0.48, 0.60],
        }],
    )

    scan_filter_robot_2 = Node(
        package='omokai_multi_robot_exploration',
        executable='dynamic_scan_filter',
        name='scan_filter_omokai_tb3_rgbd1',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'input_topic': '/omokai_tb3_rgbd1/scan',
            'output_topic': '/omokai_tb3_rgbd1/scan_slam',
            'dynamic_frames': [
                'base_footprint',
                'omokai_tb3_rgbd2/base_footprint',
                'walking_person_collision_1',
            ],
            'dynamic_radii': [0.48, 0.48, 0.60],
        }],
    )

    scan_filter_robot_3 = Node(
        package='omokai_multi_robot_exploration',
        executable='dynamic_scan_filter',
        name='scan_filter_omokai_tb3_rgbd2',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'input_topic': '/omokai_tb3_rgbd2/scan',
            'output_topic': '/omokai_tb3_rgbd2/scan_slam',
            'dynamic_frames': [
                'base_footprint',
                'omokai_tb3_rgbd1/base_footprint',
                'walking_person_collision_1',
            ],
            'dynamic_radii': [0.48, 0.48, 0.60],
        }],
    )

    # ==================================================
    # 7. C++ REPLACEABLE PER-ROBOT MAP-LAYER FUSER
    #
    # Each SLAM Toolbox OccupancyGrid replaces the previous layer from that
    # robot. Loop-closure corrections therefore remove old misplaced cells
    # instead of permanently accumulating them. Quarantined robot layers are
    # removed from /global_map and require a fresh map after release.
    # ==================================================

    replaceable_layer_fuser_params = os.path.join(
        get_package_share_directory('omokai_map_fusion_cpp'),
        'config',
        'replaceable_layer_fuser.yaml',
    )

    replaceable_layer_fuser = Node(
        package='omokai_map_fusion_cpp',
        executable='replaceable_layer_fuser',
        name='replaceable_layer_fuser',
        output='screen',
        parameters=[replaceable_layer_fuser_params],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )

    slam_safety_params = os.path.join(
        get_package_share_directory(
            'omokai_multi_robot_exploration'
        ),
        'config',
        'slam_safety.yaml',
    )

    slam_loop_safety_supervisor = Node(
        package='omokai_multi_robot_exploration',
        executable='slam_loop_safety_supervisor',
        name='slam_loop_safety_supervisor',
        output='screen',
        parameters=[slam_safety_params],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )

    # ==================================================
    # 8. SENSOR-BASED POSE CORRECTION
    #
    # Three CPU-throttled SLAM Toolbox nodes publish:
    #   local_slam_map -> robot odom
    #
    # Static initial alignment publishes:
    #   global map -> local_slam_map
    #
    # The existing shared mapper continues to own /global_map.
    # ==================================================

    slam_toolbox_pose_correction = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                home,
                'omokai_ws',
                'src',
                'omokai_multi_robot_exploration',
                'launch',
                'slam_toolbox_pose_correction.launch.py',
            )
        )
    )

    # ==================================================
    # 8. COMMON MAP -> ROBOT ODOM TRANSFORMS
    #
    # Gazebo odometry starts at zero for each robot. The known spawn offsets
    # place all three odometry trees directly into one deterministic map
    # frame. These transforms replace all SLAM map->odom transforms.
    # ==================================================

    map_to_robot_1_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_robot_1_odom_tf',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'odom',
        ],
    )

    map_to_robot_2_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_omokai_tb3_rgbd1_odom_tf',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '0.8', '--z', '0.0',
            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'omokai_tb3_rgbd1/odom',
        ],
    )

    map_to_robot_3_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_omokai_tb3_rgbd2_odom_tf',
        output='screen',
        arguments=[
            '--x', '0.0', '--y', '-0.8', '--z', '0.0',
            '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'omokai_tb3_rgbd2/odom',
        ],
    )

    # ==================================================
    # 9. THREE NAV2 STACKS USING /global_map
    #
    # robot_1 is the original Gazebo robot:
    #   entity: omokai_tb3_rgbd
    #
    # Nav2 namespace:
    #   /robot_1
    #
    # Physical interfaces remain global:
    #   /scan
    #   /odom
    #   /cmd_vel
    #
    # The parameters are copied from the proven single-robot
    # nav2_params.yaml and adapted by:
    #
    #   prepare_robot1_nav2_slam_params.py
    #
    # No AMCL or map_server is launched. The shared mapper owns
    # the common map, and Nav2 plans in the common map frame
    # using the live /global_map OccupancyGrid.
    # ==================================================

    robot_1_nav2_params = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
        'multirobot_nav2_slam_robot1.yaml',
    )

    robot_2_nav2_params = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
        'multirobot_nav2_slam_robot2.yaml',
    )

    robot_3_nav2_params = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
        'multirobot_nav2_slam_robot3.yaml',
    )

    nav2_tf_remappings = [
        ('/tf', '/tf'),
        ('/tf_static', '/tf_static'),
        ('/merged_map', '/global_map'),
    ]

    robot_1_controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        namespace='robot_1',
        name='controller_server',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings + [
            ('cmd_vel', 'cmd_vel_nav'),
        ],
    )

    robot_1_smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        namespace='robot_1',
        name='smoother_server',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings,
    )

    robot_1_planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        namespace='robot_1',
        name='planner_server',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings,
    )

    robot_1_behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        namespace='robot_1',
        name='behavior_server',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings + [
            ('cmd_vel', 'cmd_vel_nav'),
        ],
    )

    robot_1_bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        namespace='robot_1',
        name='bt_navigator',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings,
    )

    robot_1_waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        namespace='robot_1',
        name='waypoint_follower',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings,
    )

    robot_1_velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        namespace='robot_1',
        name='velocity_smoother',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings + [
            ('cmd_vel', 'cmd_vel_nav'),
        ],
    )

    robot_1_collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        namespace='robot_1',
        name='collision_monitor',
        output='screen',
        parameters=[robot_1_nav2_params],
        remappings=nav2_tf_remappings,
    )

    robot_1_nav2_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        namespace='robot_1',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'autostart': True,
                'bond_timeout': 10.0,
                'node_names': [
                    'controller_server',
                    'smoother_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'waypoint_follower',
                    'velocity_smoother',
                    'collision_monitor',
                ],
            },
        ],
    )

    robot_2_nav2_stack = make_nav2_stack(
        namespace='omokai_tb3_rgbd1',
        params_file=robot_2_nav2_params,
    )

    robot_3_nav2_stack = make_nav2_stack(
        namespace='omokai_tb3_rgbd2',
        params_file=robot_3_nav2_params,
    )

    # ==================================================
    # 12. CENTRALIZED MULTI-ROBOT FRONTIER COORDINATOR
    # ==================================================

    coordinator_params = os.path.join(
        get_package_share_directory('omokai_multi_robot_exploration'),
        'config',
        'coordinator.yaml',
    )

    frontier_coordinator = Node(
        package='omokai_multi_robot_exploration',
        executable='multi_robot_frontier_coordinator',
        name='multi_robot_frontier_coordinator',
        output='screen',
        parameters=[coordinator_params],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )

    # ==================================================
    # 12A. THREE-ROBOT DOCKING MANAGER
    # ==================================================

    multi_robot_docks_yaml = os.path.join(
        get_package_share_directory('omokai_navigation'),
        'config',
        'multi_robot_agent_docks.yaml',
    )

    agent_docking_manager = Node(
        package='omokai_navigation',
        executable='agent_docking_manager',
        name='agent_docking_manager',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'use_sim_time': True,
                'config_file': multi_robot_docks_yaml,
                'navigation_server_timeout': 15.0,
                'verification_tf_timeout': 2.0,
                'poll_hz': 10.0,
                'precision_max_attempts': 4,
                'settle_time_sec': 0.75,
                'correction_retry_delay_sec': 0.50,
                # The frontier coordinator is paused before docking, so a
                # second ownership arbiter is intentionally not required.
                'arbiter_enabled': False,
            }
        ],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )

    # ==================================================
    # 12B. POST-EXPLORATION MISSION PIPELINE
    # ==================================================

    post_exploration_params = os.path.join(
        get_package_share_directory('omokai_multi_robot_exploration'),
        'config',
        'post_exploration.yaml',
    )

    post_exploration_manager = Node(
        package='omokai_multi_robot_exploration',
        executable='post_exploration_manager',
        name='post_exploration_manager',
        output='screen',
        emulate_tty=True,
        parameters=[post_exploration_params],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
        ],
    )

    wait_for_three_nav2_actions = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            NAMESPACES="
            robot_1
            omokai_tb3_rgbd1
            omokai_tb3_rgbd2
            "

            REQUIRED_NODES="
            planner_server
            controller_server
            bt_navigator
            "

            lifecycle_state() {
                local namespace="$1"
                local node="$2"

                timeout 8s ros2 lifecycle get \
                    "/${namespace}/${node}" 2>/dev/null || true
            }

            all_required_nodes_active() {
                local namespace="$1"
                local node
                local state

                for node in ${REQUIRED_NODES}; do
                    state="$(lifecycle_state "${namespace}" "${node}")"

                    if ! printf '%s\n' "${state}" \
                        | grep -q "active \[3\]"; then
                        return 1
                    fi
                done

                return 0
            }

            for NS in ${NAMESPACES}; do
                MANAGER="/${NS}/lifecycle_manager_navigation/manage_nodes"

                echo "[WAIT] Waiting for lifecycle manager ${MANAGER}..."
                until timeout 8s ros2 service list 2>/dev/null \
                    | grep -qx "${MANAGER}"; do
                    sleep 1
                done

                ATTEMPT=1
                until all_required_nodes_active "${NS}"; do
                    echo "[RECOVERY] Starting ${NS} Nav2 lifecycle "
                    echo "           attempt ${ATTEMPT}..."

                    timeout 25s ros2 service call \
                        "${MANAGER}" \
                        nav2_msgs/srv/ManageLifecycleNodes \
                        "{command: 0}" || true

                    sleep 3
                    ATTEMPT=$((ATTEMPT + 1))
                done

                echo "[OK] ${NS} Nav2 lifecycle nodes are active."
            done

            ACTIONS="
            /robot_1/navigate_to_pose
            /omokai_tb3_rgbd1/navigate_to_pose
            /omokai_tb3_rgbd2/navigate_to_pose
            /robot_1/compute_path_to_pose
            /omokai_tb3_rgbd1/compute_path_to_pose
            /omokai_tb3_rgbd2/compute_path_to_pose
            "

            for ACTION in ${ACTIONS}; do
                echo "[WAIT] Waiting for active Nav2 action ${ACTION}..."
                until timeout 8s ros2 action list 2>/dev/null \
                    | grep -qx "${ACTION}"; do
                    sleep 1
                done
                echo "[OK] ${ACTION} is available."
            done

            echo "[WAIT] Waiting for /global_map..."
            until timeout 8s ros2 topic info /global_map 2>/dev/null \
                | grep -q "Publisher count: 1"; do
                sleep 1
            done

            echo "[OK] All Nav2 lifecycle nodes, actions, and /global_map "
            echo "     are ready. Coordinator may start."
            ''',
        ],
        output='screen',
    )

    start_coordinator_after_nav2_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_three_nav2_actions,
            on_exit=[
                frontier_coordinator,
                agent_docking_manager,
                post_exploration_manager,
            ],
        )
    )

    # ==================================================
    # 13. RVIZ
    # ==================================================

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_multirobot_slam',
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ],
    )

    # ==================================================
    # LAUNCH DESCRIPTION
    # ==================================================

    return LaunchDescription([

        # Existing proven working Bookstore setup:
        # world + original main robot + actor + proxy + objects.
        single_robot_bookstore_base,

        # Extra bridge for omokai_tb3_rgbd1 and omokai_tb3_rgbd2.
        TimerAction(
            period=8.0,
            actions=[
                extra_robot_bridge,
            ],
        ),

        # Extra robot TF publishers.
        TimerAction(
            period=10.0,
            actions=[
                omokai_tb3_rgbd1_state_publisher,
                omokai_tb3_rgbd2_state_publisher,
            ],
        ),

        TimerAction(
            period=12.0,
            actions=[
                omokai_tb3_rgbd1_odom_tf,
                omokai_tb3_rgbd2_odom_tf,
            ],
        ),

        # Original main robot is spawned by the base launch at 22 s.

        # omokai_tb3_rgbd1 - LEFT.
        TimerAction(
            period=24.0,
            actions=[
                spawn_omokai_tb3_rgbd1,
            ],
        ),

        # omokai_tb3_rgbd2 - RIGHT.
        TimerAction(
            period=26.0,
            actions=[
                spawn_omokai_tb3_rgbd2,
            ],
        ),

        # Verify all three robots.
        TimerAction(
            period=30.0,
            actions=[
                wait_for_all_three_robots,
            ],
        ),

        # Start dynamic-agent filters before the shared mapper.
        TimerAction(
            period=34.0,
            actions=[
                scan_filter_robot_1,
                scan_filter_robot_2,
                scan_filter_robot_3,
            ],
        ),

        # Start scan-matching pose correction instead of fixed map->odom.
        TimerAction(
            period=35.0,
            actions=[slam_toolbox_pose_correction],
        ),

        # Start the C++ replaceable-layer fuser for all three local maps.
        TimerAction(
            period=36.0,
            actions=[
                replaceable_layer_fuser,
                slam_loop_safety_supervisor,
            ],
        ),

        # Start all three Nav2 stacks after the global map and common TF tree exist. Staggering startup lowers lifecycle and CPU spikes.
        TimerAction(
            period=42.0,
            actions=[
                robot_1_controller_server,
                robot_1_smoother_server,
                robot_1_planner_server,
                robot_1_behavior_server,
                robot_1_bt_navigator,
                robot_1_waypoint_follower,
                robot_1_velocity_smoother,
                robot_1_collision_monitor,
                robot_1_nav2_lifecycle_manager,
            ],
        ),

        TimerAction(
            period=45.0,
            actions=robot_2_nav2_stack,
        ),

        TimerAction(
            period=48.0,
            actions=robot_3_nav2_stack,
        ),

        # Start RViz before autonomous motion.
        TimerAction(
            period=50.0,
            actions=[rviz],
        ),

        # Register readiness-driven coordinated exploration startup.
        start_coordinator_after_nav2_ready,

        TimerAction(
            period=52.0,
            actions=[wait_for_three_nav2_actions],
        ),
    ])
