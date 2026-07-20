#!/usr/bin/env python3

import os
import re
import shutil
from pathlib import Path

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
# MULTI-ROBOT BOOKSTORE STATIC-MAP NAV2 — PHASE 1
# Revision: staggered, respawn-capable AMCL lifecycle management
#
# Starts:
#   - the proven Bookstore simulation and original robot
#   - two exact robot clones
#   - one shared static /map
#   - three independent AMCL localizers
#   - three namespaced Nav2 stacks
#
# TF ownership:
#   /robot_1/amcl          publishes map -> odom
#   /omokai_tb3_rgbd1/amcl publishes map -> omokai_tb3_rgbd1/odom
#   /omokai_tb3_rgbd2/amcl publishes map -> omokai_tb3_rgbd2/odom
#
# Never add static map -> odom publishers to this launch.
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


def make_amcl_stack(
    namespace: str,
    params_file: str,
):
    """
    Create one AMCL node and one localization lifecycle manager.

    The two launch actions are returned separately so that AMCL can
    start before its manager. Both processes are respawn-enabled.
    """

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        namespace=namespace,
        name='amcl',
        output='screen',
        parameters=[
            params_file,
        ],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
            ('map', '/map'),
        ],
        respawn=True,
        respawn_delay=2.0,
    )

    localization_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        namespace=namespace,
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'autostart': True,

                # Increase tolerance for a heavily loaded Gazebo/Nav2
                # simulation before declaring a bond failure.
                'bond_timeout': 20.0,

                # Reconnect and reactivate managed nodes when they
                # respawn after a process failure.
                'attempt_respawn_reconnection': True,
                'bond_respawn_max_duration': 30.0,

                'node_names': [
                    'amcl',
                ],
            },
        ],
        respawn=True,
        respawn_delay=2.0,
    )

    return (
        amcl,
        localization_lifecycle_manager,
    )


def make_nav2_stack(namespace: str, params_file: str):
    """Create one complete namespaced Nav2 navigation stack."""

    tf_remappings = [
        ('/tf', '/tf'),
        ('/tf_static', '/tf_static'),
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

    launch_dir = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'launch',
    )

    single_robot_bookstore_launch = (
        find_working_single_robot_bookstore_launch(launch_dir)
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

    burger_urdf = os.path.join(
        omokai_tb3_model,
        'urdf',
        'omokai_tb3_burger.urdf',
    )

    map_yaml = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'maps',
        'aws_bookstore_map.yaml',
    )

    nav_config_dir = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
    )

    robot_1_params = os.path.join(
        nav_config_dir,
        'multirobot_nav2_robot1.yaml',
    )

    robot_2_params = os.path.join(
        nav_config_dir,
        'multirobot_nav2_robot2.yaml',
    )

    robot_3_params = os.path.join(
        nav_config_dir,
        'multirobot_nav2_robot3.yaml',
    )

    rviz_config = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'rviz',
        'multirobot_bookstore_nav2.rviz',
    )

    required_files = [
        single_robot_bookstore_launch,
        burger_urdf,
        map_yaml,
        robot_1_params,
        robot_2_params,
        robot_3_params,
        rviz_config,
    ]

    missing = [path for path in required_files if not os.path.isfile(path)]

    if missing:
        raise RuntimeError(
            'Required multi-robot Nav2 files are missing:\n  - '
            + '\n  - '.join(missing)
        )

    robot_2_pose = {
        'x': -1.6569501876831055,
        'y': 6.801538944244385,
        'z': 0.20,
        'yaw': -1.57,
    }

    robot_3_pose = {
        'x': -3.2569501876831055,
        'y': 6.801538944244385,
        'z': 0.20,
        'yaw': -1.57,
    }

    cloned_model_root = os.path.join(
        '/tmp',
        'omokai_exact_robot_clones_nav2',
    )

    robot_2_sdf = create_exact_robot_model_clone(
        source_model_dir=omokai_tb3_model,
        clone_root_dir=cloned_model_root,
        robot_name='omokai_tb3_rgbd1',
    )

    robot_3_sdf = create_exact_robot_model_clone(
        source_model_dir=omokai_tb3_model,
        clone_root_dir=cloned_model_root,
        robot_name='omokai_tb3_rgbd2',
    )

    with open(burger_urdf, 'r', encoding='utf-8') as infp:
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

    # The base launch owns the Bookstore world, original robot, human actor,
    # collision proxy, objects, original bridges, and original odom TF.
    single_robot_bookstore_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            single_robot_bookstore_launch
        )
    )

    extra_bridge_arguments = []

    for robot_name in ['omokai_tb3_rgbd1', 'omokai_tb3_rgbd2']:
        extra_bridge_arguments.extend([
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
        name='extra_multirobot_nav2_bridge',
        output='screen',
        arguments=extra_bridge_arguments,
    )

    robot_2_state_publisher = Node(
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

    robot_3_state_publisher = Node(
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


    # ==================================================
    # JOINT STATES FOR EXTRA ROBOT WHEELS
    #
    # These publishers provide positions for:
    #   wheel_left_joint
    #   wheel_right_joint
    #
    # Their relative joint_states topics become:
    #   /omokai_tb3_rgbd1/joint_states
    #   /omokai_tb3_rgbd2/joint_states
    # ==================================================

    robot_2_joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        namespace='omokai_tb3_rgbd1',
        name='joint_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {
                'use_sim_time': True,
                'rate': 30.0,
            },
        ],
    )

    robot_3_joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        namespace='omokai_tb3_rgbd2',
        name='joint_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {
                'use_sim_time': True,
                'rate': 30.0,
            },
        ],
    )

    robot_2_odom_tf = Node(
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

    robot_3_odom_tf = Node(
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

    spawn_robot_2 = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_omokai_tb3_rgbd1_nav2',
        arguments=[
            '-world', 'default',
            '-file', robot_2_sdf,
            '-name', 'omokai_tb3_rgbd1',
            '-x', str(robot_2_pose['x']),
            '-y', str(robot_2_pose['y']),
            '-z', str(robot_2_pose['z']),
            '-Y', str(robot_2_pose['yaw']),
        ],
        output='screen',
    )

    spawn_robot_3 = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_omokai_tb3_rgbd2_nav2',
        arguments=[
            '-world', 'default',
            '-file', robot_3_sdf,
            '-name', 'omokai_tb3_rgbd2',
            '-x', str(robot_3_pose['x']),
            '-y', str(robot_3_pose['y']),
            '-z', str(robot_3_pose['z']),
            '-Y', str(robot_3_pose['yaw']),
        ],
        output='screen',
    )

    wait_for_all_three_robots = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            wait_topic() {
                local topic="$1"
                echo "[WAIT] ${topic}"
                until timeout 3s ros2 topic echo "${topic}" --once \
                    > /dev/null 2>&1; do
                    sleep 1
                done
                echo "[OK] ${topic}"
            }

            wait_tf() {
                local parent="$1"
                local child="$2"
                echo "[WAIT] TF ${parent} -> ${child}"
                until timeout 3s ros2 run tf2_ros tf2_echo \
                    "${parent}" "${child}" 2>/dev/null \
                    | grep -q "Translation:"; do
                    sleep 1
                done
                echo "[OK] TF ${parent} -> ${child}"
            }

            wait_topic /scan
            wait_topic /odom
            wait_tf odom base_footprint

            for ROBOT in omokai_tb3_rgbd1 omokai_tb3_rgbd2; do
                wait_topic "/${ROBOT}/scan"
                wait_topic "/${ROBOT}/odom"
                wait_tf "${ROBOT}/odom" "${ROBOT}/base_footprint"
            done

            echo "[OK] All three robots are ready for localization."
            ''',
        ],
        output='screen',
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': map_yaml,
            'topic_name': 'map',
            'frame_id': 'map',
        }],
    )

    map_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 10.0,
            'node_names': ['map_server'],
        }],
    )

    (
        robot_1_amcl,
        robot_1_localization_lifecycle_manager,
    ) = make_amcl_stack(
        namespace='robot_1',
        params_file=robot_1_params,
    )

    (
        robot_2_amcl,
        robot_2_localization_lifecycle_manager,
    ) = make_amcl_stack(
        namespace='omokai_tb3_rgbd1',
        params_file=robot_2_params,
    )

    (
        robot_3_amcl,
        robot_3_localization_lifecycle_manager,
    ) = make_amcl_stack(
        namespace='omokai_tb3_rgbd2',
        params_file=robot_3_params,
    )

    initial_pose_bootstrap = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            wait_active() {
                local node="$1"
                echo "[WAIT] ${node} active"
                until timeout 8s ros2 lifecycle get "${node}" 2>/dev/null \
                    | grep -q "active \[3\]"; do
                    sleep 1
                done
            }

            wait_initialpose_subscriber() {
                local topic="$1"
                echo "[WAIT] subscriber on ${topic}"
                until timeout 5s ros2 topic info "${topic}" 2>/dev/null \
                    | grep -Eq "Subscription count: [1-9]"; do
                    sleep 1
                done
            }

            publish_pose() {
                local topic="$1"
                local x="$2"
                local y="$3"
                local qz="$4"
                local qw="$5"

                local msg="{header: {frame_id: map}, pose: {pose: {position: {x: ${x}, y: ${y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: ${qz}, w: ${qw}}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}"

                echo "[INIT] ${topic}: x=${x}, y=${y}"
                ros2 topic pub --once "${topic}" \
                    geometry_msgs/msg/PoseWithCovarianceStamped \
                    "${msg}" > /dev/null
            }

            until timeout 5s ros2 topic echo /map --once \
                > /dev/null 2>&1; do
                echo "[WAIT] /map"
                sleep 1
            done

            wait_active /robot_1/amcl
            wait_active /omokai_tb3_rgbd1/amcl
            wait_active /omokai_tb3_rgbd2/amcl

            wait_initialpose_subscriber /robot_1/initialpose
            wait_initialpose_subscriber /omokai_tb3_rgbd1/initialpose
            wait_initialpose_subscriber /omokai_tb3_rgbd2/initialpose

            publish_pose \
                /robot_1/initialpose \
                -2.464 \
                6.774 \
                -0.725664721743 \
                0.688048480572

            publish_pose \
                /omokai_tb3_rgbd1/initialpose \
                -1.6569501876831055 \
                6.801538944244385 \
                -0.706825181105 \
                0.707388269167

            publish_pose \
                /omokai_tb3_rgbd2/initialpose \
                -3.2569501876831055 \
                6.801538944244385 \
                -0.706825181105 \
                0.707388269167

            sleep 1
            echo "[OK] Initial AMCL poses published."
            ''',
        ],
        output='screen',
    )

    wait_for_localization_ready = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            wait_tf() {
                local parent="$1"
                local child="$2"
                echo "[WAIT] TF ${parent} -> ${child}"
                until timeout 5s ros2 run tf2_ros tf2_echo \
                    "${parent}" "${child}" 2>/dev/null \
                    | grep -q "Translation:"; do
                    sleep 1
                done
                echo "[OK] TF ${parent} -> ${child}"
            }

            wait_tf map odom
            wait_tf map omokai_tb3_rgbd1/odom
            wait_tf map omokai_tb3_rgbd2/odom

            echo "[OK] All AMCL map -> odom transforms are available."
            ''',
        ],
        output='screen',
    )

    robot_1_nav2 = make_nav2_stack(
        namespace='robot_1',
        params_file=robot_1_params,
    )

    robot_2_nav2 = make_nav2_stack(
        namespace='omokai_tb3_rgbd1',
        params_file=robot_2_params,
    )

    robot_3_nav2 = make_nav2_stack(
        namespace='omokai_tb3_rgbd2',
        params_file=robot_3_params,
    )

    wait_for_nav2_actions = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            ACTIONS="
            /robot_1/navigate_to_pose
            /omokai_tb3_rgbd1/navigate_to_pose
            /omokai_tb3_rgbd2/navigate_to_pose
            /robot_1/compute_path_to_pose
            /omokai_tb3_rgbd1/compute_path_to_pose
            /omokai_tb3_rgbd2/compute_path_to_pose
            "

            for ACTION in ${ACTIONS}; do
                echo "[WAIT] ${ACTION}"
                until timeout 5s ros2 action list 2>/dev/null \
                    | grep -qx "${ACTION}"; do
                    sleep 1
                done
                echo "[OK] ${ACTION}"
            done

            echo "[OK] Three-robot static-map Nav2 is ready."
            ''',
        ],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_multirobot_nav2',
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ],
        arguments=[
            '-d',
            rviz_config,
        ],
        # Visualization only. Multi-robot goal selection is
        # handled by the agent navigation manager.
    )

    start_localization_after_robots = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_all_three_robots,
            on_exit=[
                map_server,
                map_lifecycle_manager,
                # Start each AMCL node before its lifecycle manager.
                #
                # Staggering prevents all three lifecycle managers from
                # discovering services, creating bonds and activating AMCL
                # at exactly the same time.
                TimerAction(
                    period=2.0,
                    actions=[
                        robot_1_amcl,
                    ],
                ),

                TimerAction(
                    period=3.0,
                    actions=[
                        robot_1_localization_lifecycle_manager,
                    ],
                ),

                TimerAction(
                    period=4.0,
                    actions=[
                        robot_2_amcl,
                    ],
                ),

                TimerAction(
                    period=5.0,
                    actions=[
                        robot_2_localization_lifecycle_manager,
                    ],
                ),

                TimerAction(
                    period=6.0,
                    actions=[
                        robot_3_amcl,
                    ],
                ),

                TimerAction(
                    period=7.0,
                    actions=[
                        robot_3_localization_lifecycle_manager,
                    ],
                ),

                # All three managers must activate AMCL before the
                # initial-pose bootstrap starts.
                TimerAction(
                    period=11.0,
                    actions=[
                        initial_pose_bootstrap,
                    ],
                ),
            ],
        )
    )

    start_localization_check_after_initial_pose = RegisterEventHandler(
        OnProcessExit(
            target_action=initial_pose_bootstrap,
            on_exit=[
                wait_for_localization_ready,
            ],
        )
    )

    start_nav2_after_localization = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_localization_ready,
            on_exit=[
                *robot_1_nav2,
                TimerAction(
                    period=3.0,
                    actions=robot_2_nav2,
                ),
                TimerAction(
                    period=6.0,
                    actions=robot_3_nav2,
                ),
                TimerAction(
                    period=8.0,
                    actions=[rviz],
                ),
                TimerAction(
                    period=10.0,
                    actions=[wait_for_nav2_actions],
                ),
            ],
        )
    )

    return LaunchDescription([
        single_robot_bookstore_base,

        TimerAction(
            period=8.0,
            actions=[extra_robot_bridge],
        ),

        TimerAction(
            period=10.0,
            actions=[
                robot_2_state_publisher,
                robot_3_state_publisher,

                # Publish the continuous wheel-joint states required by
                # robot_state_publisher and the RViz Robot Model display.
                robot_2_joint_state_publisher,
                robot_3_joint_state_publisher,
            ],
        ),

        TimerAction(
            period=12.0,
            actions=[
                robot_2_odom_tf,
                robot_3_odom_tf,
            ],
        ),

        TimerAction(
            period=24.0,
            actions=[spawn_robot_2],
        ),

        TimerAction(
            period=26.0,
            actions=[spawn_robot_3],
        ),

        start_localization_after_robots,
        start_localization_check_after_initial_pose,
        start_nav2_after_localization,

        TimerAction(
            period=30.0,
            actions=[wait_for_all_three_robots],
        ),
    ])
