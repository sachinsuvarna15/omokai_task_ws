#!/usr/bin/env python3
# OMOKAI_FLEET_F2_ISOLATED_CONTINUOUS_FORMATION_V7_1_LAUNCH
# OMOKAI_RVIZ_STALE_TF_DROP_FIX_V3

import os
import re
import shutil
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


# ============================================================
# MULTI-ROBOT BOOKSTORE STATIC-MAP NAV2 — COMPLETE DETERMINISTIC STARTUP
# Revision: V3.3.3 — temporary original shelf-escape trial restore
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

    # FAST_MODEL_CLONE
    #
    # The original implementation copied every mesh twice on every launch.
    # Use hard links when /home and /tmp are on the same filesystem, falling
    # back to a normal metadata-preserving copy when hard linking is not
    # available. model.sdf is detached before it is patched below.
    def link_or_copy(source: str, destination: str):
        try:
            os.link(source, destination)
            return destination
        except OSError:
            return shutil.copy2(source, destination)

    shutil.copytree(
        source_dir,
        target_dir,
        symlinks=True,
        copy_function=link_or_copy,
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

    # DETERMINISTIC_CLONE_VISUAL_ASSETS_V1
    #
    # The working robot SDF uses model://omokai_tb3_rgbd/... mesh URIs.
    # Resolve those meshes explicitly to the copied clone directory so
    # Gazebo GUI rendering does not depend on model-path lookup order.
    source_model_uri = 'model://omokai_tb3_rgbd/'
    clone_file_uri = f'file://{target_dir.as_posix()}/'
    model_uri_replacements = sdf_text.count(source_model_uri)
    sdf_text = sdf_text.replace(source_model_uri, clone_file_uri)

    if model_uri_replacements < 1:
        raise RuntimeError(
            f'No visual mesh URI using {source_model_uri} was found while '
            f'building {robot_name}. Refusing to spawn a clone whose visual '
            'assets cannot be verified.'
        )

    visual_count = len(
        re.findall(r'<visual\b', sdf_text, re.IGNORECASE)
    )

    if visual_count < 3:
        raise RuntimeError(
            f'Clone {robot_name} contains only {visual_count} visual blocks; '
            'the robot would be physically present but not fully visible.'
        )

    clone_file_uris = re.findall(
        r'<uri>\s*file://(.*?)\s*</uri>',
        sdf_text,
        re.IGNORECASE | re.DOTALL,
    )

    missing_clone_assets = [
        uri.strip()
        for uri in clone_file_uris
        if '/meshes/' in uri and not Path(uri.strip()).is_file()
    ]

    if missing_clone_assets:
        raise RuntimeError(
            f'Clone {robot_name} has missing visual mesh files:\n  - '
            + '\n  - '.join(missing_clone_assets)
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

    # target_sdf may currently be a hard link to the working source SDF.
    # Unlink it before writing so the source model is never modified.
    if target_sdf.exists():
        target_sdf.unlink()

    target_sdf.write_text(
        sdf_text,
        encoding='utf-8',
    )

    # Keep clone metadata consistent with the SDF entity name. This avoids
    # ambiguous identity in Gazebo resource and GUI tooling.
    target_config = target_dir / 'model.config'

    if target_config.is_file():
        config_text = target_config.read_text(
            encoding='utf-8',
            errors='ignore',
        )
        config_text, config_name_changes = re.subn(
            r'(<name>).*?(</name>)',
            lambda match: (
                match.group(1)
                + robot_name
                + match.group(2)
            ),
            config_text,
            count=1,
            flags=re.DOTALL,
        )

        if config_name_changes == 1:
            # target_config may currently be a hard link to the source.
            target_config.unlink()
            target_config.write_text(
                config_text,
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


def make_nav2_stack(namespace: str, params_file: str, use_formation_mux: bool = False):
    """Create one complete namespaced Nav2 stack; V7.1 only isolates R2/R3 command ownership outside Nav2."""

    tf_remappings = [
        ('/tf', '/tf'),
        ('/tf_static', '/tf_static'),
    ]

    common = {
        'namespace': namespace,
        'output': 'screen',
        'parameters': [params_file],
    }

    nav2_raw_command_topic = 'cmd_vel_nav2_raw' if use_formation_mux else 'cmd_vel_nav'

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        remappings=tf_remappings + [('cmd_vel', nav2_raw_command_topic)],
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
        remappings=tf_remappings + [('cmd_vel', nav2_raw_command_topic)],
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
            'bond_timeout': 20.0,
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

    servers = [
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        collision_monitor,
    ]

    return {
        'servers': servers,
        'lifecycle_manager': lifecycle_manager,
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
    }


def stagger_nodes(nodes, step_sec: float = 0.35):
    """Start one process at a time to avoid a DDS/service creation burst."""

    actions = []

    for index, node in enumerate(nodes):
        if index == 0:
            actions.append(node)
        else:
            actions.append(
                TimerAction(
                    period=index * step_sec,
                    actions=[node],
                )
            )

    return actions


def make_nav2_service_gate(
    namespace: str,
    node_names: list[str],
    settle_sec: float = 1.50,
):
    """
    Wait for every lifecycle service before starting LifecycleManager.

    The lifecycle manager is deliberately not launched together with its managed
    nodes. Under the three-robot Gazebo/MPPI load, a get_state request could race
    service creation and abort the entire stack.
    """

    namespace = namespace.strip('/')

    expected_services = '\n'.join(
        service
        for node_name in node_names
        for service in (
            f'/{namespace}/{node_name}/get_state',
            f'/{namespace}/{node_name}/change_state',
        )
    )

    script = f"""
        set -e

        EXPECTED='
{expected_services}
        '

        echo "[WAIT] /{namespace} Nav2 lifecycle services"

        warning_deadline=$((SECONDS + 90))

        while true; do
            AVAILABLE="$(
                timeout 8s ros2 service list 2>/dev/null || true
            )"

            READY=true

            for SERVICE in ${{EXPECTED}}; do
                if ! grep -Fxq "${{SERVICE}}" <<< "${{AVAILABLE}}"; then
                    READY=false
                    break
                fi
            done

            if ${{READY}}; then
                echo "[OK] /{namespace} all lifecycle services exist"
                sleep {settle_sec:.2f}
                echo "[OK] /{namespace} lifecycle services settled"
                exit 0
            fi

            if (( SECONDS >= warning_deadline )); then
                echo "[WARN] /{namespace} still waiting for lifecycle services"
                warning_deadline=$((SECONDS + 90))
            fi

            sleep 0.25
        done
    """

    return ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            script,
        ],
        output='screen',
    )



def make_nav2_ready_gate(
    namespace: str,
    node_names: list[str],
):
    """
    Wait until one complete Nav2 stack is genuinely ACTIVE.

    Readiness checks are deliberately sequential and low-load.
    The next stack still starts only after the current stack is
    active and both costmap publishers exist.
    """

    namespace = namespace.strip('/')

    lifecycle_nodes = '\n'.join(
        f'/{namespace}/{node_name}'
        for node_name in node_names
    )

    costmap_topics = '\n'.join([
        f'/{namespace}/global_costmap/costmap',
        f'/{namespace}/local_costmap/costmap',
    ])

    script = f"""
        set -e

        NODES='
{lifecycle_nodes}
        '

        COSTMAP_TOPICS='
{costmap_topics}
        '

        echo "[WAIT] /{namespace} Nav2 lifecycle nodes ACTIVE"

        wait_lifecycle_node() {{
            local node="$1"
            local state=""

            echo "[WAIT] ${{node}} active"

            while true; do
                state="$(
                    timeout 6s \
                    ros2 lifecycle get "${{node}}" \
                    2>/dev/null \
                    || true
                )"

                if grep -Fq 'active [3]' <<< "${{state}}"; then
                    echo "[OK] ${{node}} active"
                    return 0
                fi

                sleep 0.25
            done
        }}

        # Check one node at a time. A confirmed node is never
        # queried again during this startup gate.
        for NODE in ${{NODES}}; do
            wait_lifecycle_node "${{NODE}}"
        done

        echo "[WAIT] /{namespace} costmap publishers"

        for TOPIC in ${{COSTMAP_TOPICS}}; do
            echo "[WAIT] publisher on ${{TOPIC}}"

            while true; do
                INFO="$(
                    timeout 6s \
                    ros2 topic info "${{TOPIC}}" \
                    2>/dev/null \
                    || true
                )"

                if grep -Eq \
                    'Publisher count: [1-9]' \
                    <<< "${{INFO}}"; then

                    echo "[OK] publisher on ${{TOPIC}}"
                    break
                fi

                sleep 0.25
            done
        done

        echo "[OK] /{namespace} Nav2 ACTIVE; global and local costmaps publish."
    """

    return ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            script,
        ],
        output='screen',
    )


def make_human_nav2_stack(
    params_file: str,
    behavior_tree_file: str,
):
    """Create the same human Nav2 pipeline used by the single-robot launch."""

    namespace = 'human_nav2'

    actor_odom = Node(
        package='omokai_navigation',
        executable='human_actor_odom_publisher',
        name='human_actor_odom_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        namespace=namespace,
        name='planner_server',
        output='screen',
        parameters=[params_file],
    )

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        namespace=namespace,
        name='smoother_server',
        output='screen',
        parameters=[params_file],
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        namespace=namespace,
        name='controller_server',
        output='screen',
        parameters=[params_file],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        namespace=namespace,
        name='bt_navigator',
        output='screen',
        parameters=[
            params_file,
            {'default_nav_to_pose_bt_xml': behavior_tree_file},
        ],
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        namespace=namespace,
        name='velocity_smoother',
        output='screen',
        parameters=[params_file],
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'),
            ('cmd_vel_smoothed', '/human_actor/cmd_vel'),
        ],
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
            'bond_timeout': 20.0,
            'node_names': [
                'planner_server',
                'smoother_server',
                'controller_server',
                'bt_navigator',
                'velocity_smoother',
            ],
        }],
    )

    goal_bridge = Node(
        package='omokai_navigation',
        executable='human_nav2_goal_bridge',
        name='human_nav2_goal_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[{'use_sim_time': True}],
        respawn=True,
        respawn_delay=2.0,
    )

    return {
        'actor_odom': actor_odom,
        'servers': [
            planner_server,
            smoother_server,
            controller_server,
            bt_navigator,
            velocity_smoother,
        ],
        'lifecycle_manager': lifecycle_manager,
        'goal_bridge': goal_bridge,
    }


def make_localization_supervisor(
    robot_id: str,
    namespace: str,
    scan_topic: str,
    odom_topic: str,
    base_frame: str,
    ground_truth_topic: str,
):
    """Create one isolated GT-fallback and scan-alignment supervisor."""
    # FAST_GT_SMALL_SEARCH_ROUTER_RESUME

    nav_prefix = f'/{namespace}'
    localization_prefix = f'/omokai/{robot_id}/localization'

    return Node(
        package='omokai_navigation',
        executable='robot_localization_recovery_supervisor',
        namespace=namespace,
        name='localization_recovery_supervisor',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': True,

            # CPU_OPT_PHASE1_LAUNCH_PARAMS
            'check_rate_hz': 5.0,
            'healthy_scan_score_rate_hz': 2.0,
            'recovery_scan_score_rate_hz': 5.0,
            'diagnostic_publish_rate_hz': 0.5,
            'healthy_particle_process_rate_hz': 1.0,
            'recovery_particle_process_rate_hz': 5.0,

            # CPU_PHASE3_ACTIVE_ONLY_LAUNCH_PARAMS
            'scan_monitor_active_only': True,
            'active_scan_max_beams': 36,
            'idle_control_work_rate_hz': 1.0,
            'idle_particle_processing_enabled': False,
            'settle_delay_sec': 1.0,
            'stable_checks_required': 5,
            'post_stop_settle_delay_sec': 1.5,
            'stop_linear_velocity_max': 0.03,
            'stop_angular_velocity_max': 0.03,
            'stop_checks_required': 3,
            'stop_timeout_sec': 5.0,

            'max_spin_goal_attempts': 5,
            'spin_retry_delay_sec': 1.0,

            'max_global_recovery_attempts': 1,
            'global_reinit_settle_delay_sec': 1.0,
            'global_retry_delay_sec': 1.0,

            'auto_global_after_manual_failure': False,
            'auto_health_monitor_enabled': False,
            'auto_health_bad_checks_required': 5,
            'auto_health_failure_duration_sec': 20.0,
            'auto_health_cooldown_sec': 10.0,
            'auto_health_scan_match_ratio_min': 0.70,
            'auto_health_scan_mean_obstacle_distance_max': 0.15,
            'auto_health_scan_only_amcl_position_std_min': 0.20,
            'auto_health_scan_only_amcl_yaw_std_min': 0.15,
            'auto_health_scan_only_particle_position_spread_min': 0.40,
            'auto_health_scan_only_particle_yaw_spread_min': 0.40,
            'auto_health_scan_only_max_angular_speed': 0.20,
            'auto_health_gt_position_error_max': 0.80,
            'auto_health_gt_yaw_error_max': 0.20,
            'auto_health_gt_position_recovery_max': 0.40,
            'auto_health_gt_yaw_recovery_max': 0.10,
            'auto_health_use_ground_truth_when_available': True,
            'auto_health_log_interval_sec': 2.0,

            'navigation_scan_guard_enabled': True,
            'navigation_scan_guard_match_ratio_min': 0.55,
            'navigation_scan_guard_mean_distance_max': 0.20,
            'navigation_scan_guard_grace_sec': 10.0,
            'navigation_scan_guard_bad_checks_required': 1,
            'navigation_scan_guard_max_angular_speed': 100.0,
            'navigation_scan_guard_log_interval_sec': 1.0,

            'mission_active_false_grace_sec': 3.0,

            'cancel_navigation_before_recovery': True,
            'resume_navigation_after_recovery': False,
            'navigate_to_pose_action_name':
                f'{nav_prefix}/navigate_to_pose',
            'navigation_plan_topic': f'{nav_prefix}/plan',
            'navigation_smoothed_plan_topic':
                f'{nav_prefix}/plan_smoothed',
            'navigation_goal_pose_topic': f'{nav_prefix}/goal_pose',
            'navigation_goal_capture_timeout_sec': 2.0,
            'navigation_cancel_timeout_sec': 5.0,
            'navigation_resume_max_attempts': 3,
            'navigation_resume_retry_delay_sec': 1.0,

            'abort_recovery_enabled': False,
            'abort_health_bad_checks_required': 3,
            'abort_health_good_checks_required': 3,
            'abort_health_check_timeout_sec': 4.0,

            'enable_gt_fallback': True,
            'gt_fallback_wait_timeout_sec': 10.0,
            'gt_fallback_settle_delay_sec': 0.2,
            'gt_fallback_alignment_timeout_sec': 20.0,
            'gt_fallback_alignment_checks_required': 1,
            'gt_fallback_scan_match_ratio_min': 0.85,
            'gt_fallback_scan_mean_obstacle_distance_max': 0.10,

            'gt_fallback_local_refinement_enabled': True,
            'gt_fallback_refinement_base_frame': base_frame,
            'gt_fallback_refinement_trigger_bad_scans': 1,
            'gt_fallback_refinement_max_attempts': 2,
            'gt_fallback_refinement_max_beams': 48,
            'gt_fallback_refinement_coarse_xy_radius': 3.0,
            'gt_fallback_refinement_coarse_xy_step': 0.50,
            'gt_fallback_refinement_coarse_yaw_radius_deg': 90.0,
            'gt_fallback_refinement_coarse_yaw_step_deg': 15.0,
            'gt_fallback_refinement_fine_xy_radius': 0.60,
            'gt_fallback_refinement_fine_xy_step': 0.10,
            'gt_fallback_refinement_fine_yaw_radius_deg': 15.0,
            'gt_fallback_refinement_fine_yaw_step_deg': 3.0,
            'gt_fallback_refinement_prior_weight': 0.03,
            'gt_fallback_refinement_min_match_improvement': 0.03,
            'gt_fallback_refinement_min_distance_improvement': 0.01,
            'gt_fallback_refinement_settle_delay_sec': 0.2,
            'gt_fallback_refinement_expansion_per_attempt': 1.0,
            'gt_fallback_republish_interval_sec': 1.0,
            'gt_fallback_alignment_max_reseed_cycles': 3,

            'map_from_world_x': 0.0,
            'map_from_world_y': 0.0,
            'map_from_world_yaw': 0.0,

            'final_scan_match_ratio_min': 0.90,
            'final_scan_mean_obstacle_distance_max': 0.07,
            'max_scan_beams': 72,
            'scan_processing_delay_sec': 0.05,

            'require_particle_cloud': True,
            'require_ground_truth': True,
            'require_scan_alignment': True,
            'require_odom_for_stop': True,
        }],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),
            ('/map', '/map'),
            ('/scan', scan_topic),
            ('/odom', odom_topic),
            ('/initialpose', f'{nav_prefix}/initialpose'),
            ('/amcl_pose', f'{nav_prefix}/amcl_pose'),
            ('/particle_cloud', f'{nav_prefix}/particle_cloud'),
            ('/spin', f'{nav_prefix}/spin'),
            (
                '/reinitialize_global_localization',
                f'{nav_prefix}/reinitialize_global_localization',
            ),
            ('/omokai/robot_ground_truth_pose', ground_truth_topic),
            (
                '/omokai/start_global_localization_recovery',
                f'{localization_prefix}/start_global_recovery',
            ),
            (
                '/omokai/set_2d_pose_from_gt',
                f'{localization_prefix}/set_2d_pose_from_gt',
            ),
            (
                '/omokai/localization_state',
                f'{localization_prefix}/state',
            ),
            (
                '/omokai/localization_ready',
                f'{localization_prefix}/ready',
            ),
            (
                '/omokai/particle_position_spread',
                f'{localization_prefix}/particle_position_spread',
            ),
            (
                '/omokai/particle_yaw_spread',
                f'{localization_prefix}/particle_yaw_spread',
            ),
            (
                '/omokai/particle_effective_ratio',
                f'{localization_prefix}/particle_effective_ratio',
            ),
            (
                '/omokai/recovery_amcl_position_std',
                f'{localization_prefix}/amcl_position_std',
            ),
            (
                '/omokai/recovery_amcl_yaw_std',
                f'{localization_prefix}/amcl_yaw_std',
            ),
            (
                '/omokai/recovery_gt_position_error',
                f'{localization_prefix}/gt_position_error',
            ),
            (
                '/omokai/recovery_gt_yaw_error',
                f'{localization_prefix}/gt_yaw_error',
            ),
            (
                '/omokai/scan_match_ratio',
                f'{localization_prefix}/scan_match_ratio',
            ),
            (
                '/omokai/scan_mean_obstacle_distance',
                f'{localization_prefix}/scan_mean_obstacle_distance',
            ),
            (
                '/omokai/route/active',
                f'/omokai/{robot_id}/route/active',
            ),
            (
                '/omokai/follow/active',
                f'/omokai/{robot_id}/follow/active',
            ),
            (
                '/omokai/docking/active',
                f'/omokai/{robot_id}/docking/active',
            ),
        ],
        respawn=True,
        respawn_delay=2.0,
    )


def generate_launch_description():
    home = os.path.expanduser('~')

    # OMOKAI_GAZEBO_MOTION_LOCK_EXPLICIT_PATH_V1
    #
    # Set this before the included single-robot launch starts Gazebo.
    # This guarantees that all three model plugins can be discovered,
    # even if the shell environment hook was not loaded correctly.
    motion_lock_plugin_lib_dir = os.path.join(
        home,
        'omokai_ws',
        'install',
        'omokai_gazebo_motion_lock',
        'lib',
    )

    if not os.path.isfile(
        os.path.join(
            motion_lock_plugin_lib_dir,
            'libomokai_gazebo_motion_lock_system.so',
        )
    ):
        raise RuntimeError(
            'Omokai Gazebo Motion Lock library is missing: '
            + motion_lock_plugin_lib_dir
        )

    existing_plugin_path = os.environ.get(
        'GZ_SIM_SYSTEM_PLUGIN_PATH',
        '',
    )

    if existing_plugin_path:
        motion_lock_plugin_search_path = (
            motion_lock_plugin_lib_dir
            + os.pathsep
            + existing_plugin_path
        )
    else:
        motion_lock_plugin_search_path = (
            motion_lock_plugin_lib_dir
        )

    set_motion_lock_plugin_path = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value=motion_lock_plugin_search_path,
    )

    # SAFE_RELEASE_V4_HYBRID_RESTORE
    #
    # Gazebo Motion Lock now uses the exact previous SAFE_RELEASE_V4
    # navigation-status + physical-stability-state ownership model.
    # No coordinator pose-lock permission or staged-unlock environment
    # variables are used.

    # MULTI_ROBOT_ROUTE_MANAGER_PHASE1_V1_PATH
    bookstore_route_yaml = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'config',
        'bookstore_route.yaml',
    )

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

    human_nav2_params = os.path.join(
        nav_config_dir,
        'human_nav2_params.yaml',
    )

    human_bt_xml = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_navigation',
        'behavior_trees',
        'human_nav2_smooth_replanning.xml',
    )

    rviz_config = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_robot_sim',
        'rviz',
        'multirobot_bookstore_nav2.rviz',
    )

    # FLEET_FOUNDATION_IN_MAIN_LAUNCH_V6_10_1
    # Fleet foundation is now owned by this main bringup. The include is
    # registered before its bootstrap target executes and starts only after
    # the one-shot GT alignment process exits. Existing Nav2/recovery wiring
    # in this launch remains untouched.
    fleet_foundation_launch = os.path.join(
        home,
        'omokai_ws',
        'src',
        'omokai_fleet_manager',
        'launch',
        'fleet_foundation.launch.py',
    )

    required_files = [
        fleet_foundation_launch,
        single_robot_bookstore_launch,
        burger_urdf,
        map_yaml,
        robot_1_params,
        robot_2_params,
        robot_3_params,
        human_nav2_params,
        human_bt_xml,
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
        'z': 0.04,
        'yaw': -1.57,
    }

    robot_3_pose = {
        'x': -3.2569501876831055,
        'y': 6.801538944244385,
        'z': 0.04,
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

    existing_resource_path = os.environ.get(
        'GZ_SIM_RESOURCE_PATH',
        '',
    )
    deterministic_resource_paths = [
        cloned_model_root,
        omokai_description_models,
    ]

    if existing_resource_path:
        deterministic_resource_paths.append(existing_resource_path)

    set_clone_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join(deterministic_resource_paths),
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

    # PHYSICAL_STABILITY_SET_POSE_BRIDGE_V1
    # ROS service used by the physical-stability supervisor to
    # restore a toppled Gazebo model to an upright pose.
    extra_bridge_arguments = [
        '/world/default/set_pose'
        '@ros_gz_interfaces/srv/SetEntityPose',
    ]

    # OMOKAI_GAZEBO_MOTION_LOCK_BRIDGES_V1
    #
    # Router and physical-stability states:
    #   ROS -> Gazebo
    #
    # Physical lock state:
    #   Gazebo -> ROS
    for robot_id in [
        'robot_1',
        'robot_2',
        'robot_3',
    ]:
        extra_bridge_arguments.extend([
            f'/omokai/navigation/{robot_id}/status'
            '@std_msgs/msg/String]gz.msgs.StringMsg',

            f'/omokai/{robot_id}/physical_stability/state'
            '@std_msgs/msg/String]gz.msgs.StringMsg',

            f'/omokai/{robot_id}/gazebo_motion_lock/active'
            '@std_msgs/msg/Bool[gz.msgs.Boolean',
        ])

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

    # Event-driven world readiness replaces the old fixed 24-30 second
    # spawn delay. /clock only publishes after the Gazebo world is running.
    wait_for_gazebo_ready = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            echo "[WAIT] Gazebo simulation clock"

            until timeout 2s ros2 topic echo /clock --once \
                --qos-reliability best_effort \
                > /dev/null 2>&1; do
                sleep 0.25
            done

            echo "[OK] Gazebo world is running."
            ''',
        ],
        output='screen',
    )

    # The base single-robot launch owns the original robot and starts it
    # after the Bookstore world and its bridge are ready. Do not spawn the
    # two clones merely because /clock exists: /clock can appear several
    # seconds before the original robot model is created.
    #
    # This readiness gate makes the visual/model order deterministic:
    #   1. original omokai_tb3_rgbd
    #   2. omokai_tb3_rgbd1
    #   3. omokai_tb3_rgbd2
    wait_for_original_robot_ready = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            wait_topic() {
                local topic="$1"
                echo "[WAIT] original robot ${topic}"

                until timeout 2s ros2 topic echo "${topic}" --once \
                    --qos-reliability best_effort \
                    > /dev/null 2>&1; do
                    sleep 0.25
                done

                echo "[OK] original robot ${topic}"
            }

            wait_tf() {
                echo "[WAIT] original robot TF odom -> base_footprint"

                until timeout 2s ros2 run tf2_ros tf2_echo \
                    odom base_footprint 2>/dev/null \
                    | grep -q "Translation:"; do
                    sleep 0.25
                done

                echo "[OK] original robot TF odom -> base_footprint"
            }

            wait_topic /scan &
            p_scan=$!

            wait_topic /odom &
            p_odom=$!

            wait_tf &
            p_tf=$!

            wait "${p_scan}"
            wait "${p_odom}"
            wait "${p_tf}"

            echo "[OK] Original robot is physically spawned and publishing."
            ''',
        ],
        output='screen',
    )

    # FULL_FAST_SAFE_COMPLETE_STARTUP_V2
    # The original robot has already passed its dedicated readiness gate.
    # This gate waits only for /map and both clone robots.
    # This gate starts only after the final clone spawn process exits. All
    # independent topic and TF checks run concurrently instead of serially.
    # It also verifies /map, so AMCL starts only when both the robots and the
    # shared static map are genuinely ready.
    wait_for_all_three_robots = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            wait_topic() {
                local topic="$1"
                echo "[WAIT] ${topic}"

                until timeout 2s ros2 topic echo "${topic}" --once \
                    --qos-reliability best_effort \
                    > /dev/null 2>&1; do
                    sleep 0.25
                done

                echo "[OK] ${topic}"
            }

            wait_map() {
                echo "[WAIT] transient-local /map"

                until timeout 3s ros2 topic echo /map --once \
                    --qos-durability transient_local \
                    --qos-reliability reliable \
                    > /dev/null 2>&1; do
                    sleep 0.25
                done

                echo "[OK] /map"
            }

            wait_tf() {
                local parent="$1"
                local child="$2"
                echo "[WAIT] TF ${parent} -> ${child}"

                until timeout 2s ros2 run tf2_ros tf2_echo \
                    "${parent}" "${child}" 2>/dev/null \
                    | grep -q "Translation:"; do
                    sleep 0.25
                done

                echo "[OK] TF ${parent} -> ${child}"
            }

            wait_map &
            p_map=$!

            wait_topic /omokai_tb3_rgbd1/scan &
            p_scan_2=$!

            wait_topic /omokai_tb3_rgbd1/odom &
            p_odom_2=$!

            wait_tf \
                omokai_tb3_rgbd1/odom \
                omokai_tb3_rgbd1/base_footprint &
            p_tf_2=$!

            wait_topic /omokai_tb3_rgbd2/scan &
            p_scan_3=$!

            wait_topic /omokai_tb3_rgbd2/odom &
            p_odom_3=$!

            wait_tf \
                omokai_tb3_rgbd2/odom \
                omokai_tb3_rgbd2/base_footprint &
            p_tf_3=$!

            # Model-level GT proves the clone entity exists in Gazebo.
            wait_topic /omokai/robot_2/ground_truth_pose &
            p_gt_2=$!

            wait_topic /omokai/robot_3/ground_truth_pose &
            p_gt_3=$!

            wait "${p_map}"
            wait "${p_scan_2}"
            wait "${p_odom_2}"
            wait "${p_tf_2}"
            wait "${p_scan_3}"
            wait "${p_odom_3}"
            wait "${p_tf_3}"
            wait "${p_gt_2}"
            wait "${p_gt_3}"

            echo "[OK] Shared map and all three Gazebo robot entities are ready."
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
        respawn=True,
        respawn_delay=2.0,
    )

    map_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 20.0,
            'attempt_respawn_reconnection': True,
            'bond_respawn_max_duration': 30.0,
            'node_names': ['map_server'],
        }],
        respawn=True,
        respawn_delay=2.0,
    )

    # MAP_SERVER_ACTIVE_GATE
    #
    # Do not start AMCL merely because map_server and its lifecycle manager
    # processes were launched. Verify that map_server reached ACTIVE and that
    # the transient-local /map sample can actually be retrieved.
    #
    # Under heavy Gazebo load, the lifecycle manager can time out while the
    # map server is loading the image. If that leaves map_server unconfigured
    # or inactive, this gate retries the missing transition.
    wait_for_map_ready = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set +e

            echo "[WAIT] map_server lifecycle services"

            until ros2 service list 2>/dev/null \
                | grep -qx '/map_server/get_state'; do
                sleep 1
            done

            until ros2 service list 2>/dev/null \
                | grep -qx '/map_server/change_state'; do
                sleep 1
            done

            echo "[OK] map_server lifecycle services are available."

            while true; do
                STATE="$(
                    timeout 3s ros2 lifecycle get /map_server \
                        2>/dev/null
                )"

                if echo "${STATE}" | grep -Fq 'active [3]'; then
                    echo "[WAIT] transient-local /map sample"

                    if timeout 4s ros2 topic echo /map --once \
                        --qos-durability transient_local \
                        --qos-reliability reliable \
                        > /dev/null 2>&1; then
                        echo "[OK] map_server is active and /map is available."
                        exit 0
                    fi

                    echo "[RETRY] map_server is active, but /map was not received."

                elif echo "${STATE}" | grep -q 'unconfigured \[1\]'; then
                    echo "[RECOVER] Configuring map_server."
                    timeout 12s ros2 lifecycle set \
                        /map_server configure || true

                elif echo "${STATE}" | grep -q 'inactive \[2\]'; then
                    echo "[RECOVER] Activating map_server."
                    timeout 12s ros2 lifecycle set \
                        /map_server activate || true

                else
                    echo "[WAIT] map_server state: ${STATE:-unavailable}"
                fi

                sleep 0.25
            done
            ''',
        ],
        output='screen',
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

    # AMCL_LIFECYCLE_SERIALIZATION_V1
    #
    # Configure and activate only one AMCL lifecycle manager at a time.
    # Starting all three managers simultaneously can cause lifecycle service
    # response timeouts under Gazebo / DDS startup load, leaving clone AMCL
    # nodes inactive forever while the initial-pose gate waits.
    def make_amcl_active_gate(node_name: str):
        return ExecuteProcess(
            cmd=[
                'bash',
                '-lc',
                f'''
                set -e

                NODE="{node_name}"

                echo "[WAIT] ${{NODE}} active"

                until timeout 3s ros2 lifecycle get "${{NODE}}" 2>/dev/null \
                    | grep -q "active \\[3\\]"; do
                    sleep 0.20
                done

                echo "[OK] ${{NODE}} active"
                ''',
            ],
            output='screen',
        )

    robot_1_amcl_active_gate = make_amcl_active_gate(
        '/robot_1/amcl',
    )

    robot_2_amcl_active_gate = make_amcl_active_gate(
        '/omokai_tb3_rgbd1/amcl',
    )

    robot_3_amcl_active_gate = make_amcl_active_gate(
        '/omokai_tb3_rgbd2/amcl',
    )

    # Wait until all AMCL lifecycle services exist before starting the first
    # manager. Service discovery alone does not prove that three concurrent
    # lifecycle transitions can be serviced reliably.
    wait_for_amcl_services = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            SERVICES="
            /robot_1/amcl/get_state
            /omokai_tb3_rgbd1/amcl/get_state
            /omokai_tb3_rgbd2/amcl/get_state
            "

            echo "[WAIT] AMCL lifecycle services"

            while true; do
                AVAILABLE="$(
                    timeout 2s ros2 service list 2>/dev/null || true
                )"
                READY=true

                for SERVICE in ${SERVICES}; do
                    if ! grep -qx "${SERVICE}" <<< "${AVAILABLE}"; then
                        READY=false
                        break
                    fi
                done

                if ${READY}; then
                    break
                fi

                sleep 0.20
            done

            echo "[OK] All AMCL lifecycle services are available."
            ''',
        ],
        output='screen',
    )

    # ALL_THREE_AMCL_SEED_BARRIER_V3
    #
    # AMCL initial poses are published one robot at a time. Each robot must
    # produce a fresh amcl_pose and map->odom TF before the next robot is
    # seeded. This avoids three concurrent ros2 CLI publishers competing for
    # DDS discovery under simulator load.
    #
    # These processes never exit on a transient failure. OnProcessExit is used
    # as a success edge, so every gate below exits only after its condition is
    # actually satisfied.
    initial_pose_bootstrap = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set +e

            wait_active() {
                local node="$1"

                echo "[AMCL SEED WAIT] ${node} active"

                while true; do
                    if timeout 4s ros2 lifecycle get "${node}" 2>/dev/null \
                        | grep -q "active \[3\]"; then
                        echo "[AMCL SEED OK] ${node} active"
                        return 0
                    fi

                    sleep 0.50
                done
            }

            wait_initialpose_subscriber() {
                local topic="$1"

                echo "[AMCL SEED WAIT] subscriber on ${topic}"

                while true; do
                    if timeout 4s ros2 topic info "${topic}" 2>/dev/null \
                        | grep -Eq "Subscription count: [1-9]"; then
                        echo "[AMCL SEED OK] subscriber on ${topic}"
                        return 0
                    fi

                    sleep 0.50
                done
            }

            wait_topic_sample() {
                local topic="$1"
                local label="$2"
                local deadline=$((SECONDS + 35))

                while (( SECONDS < deadline )); do
                    if timeout 5s ros2 topic echo "${topic}" --once \
                        >/dev/null 2>&1; then
                        echo "[AMCL SEED OK] ${label}: ${topic}"
                        return 0
                    fi

                    sleep 0.50
                done

                return 1
            }

            wait_tf() {
                local parent="$1"
                local child="$2"
                local deadline=$((SECONDS + 35))

                while (( SECONDS < deadline )); do
                    if timeout 4s ros2 run tf2_ros tf2_echo \
                        "${parent}" "${child}" 2>/dev/null \
                        | grep -q "Translation:"; then
                        echo "[AMCL SEED OK] TF ${parent} -> ${child}"
                        return 0
                    fi

                    sleep 0.50
                done

                return 1
            }

            publish_pose_burst() {
                local topic="$1"
                local x="$2"
                local y="$3"
                local qz="$4"
                local qw="$5"

                local msg="{header: {frame_id: map}, pose: {pose: {position: {x: ${x}, y: ${y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: ${qz}, w: ${qw}}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}"

                echo "[AMCL SEED] ${topic}: x=${x}, y=${y}"

                sleep 0.75

                for publication in 1 2 3; do
                    echo "[AMCL SEED] ${topic}: publication ${publication}/3"

                    timeout 8s ros2 topic pub --once "${topic}" \
                        geometry_msgs/msg/PoseWithCovarianceStamped \
                        "${msg}" >/dev/null 2>&1 || true

                    sleep 0.60
                done
            }

            seed_robot() {
                local robot="$1"
                local amcl_node="$2"
                local initialpose_topic="$3"
                local amcl_pose_topic="$4"
                local odom_frame="$5"
                local x="$6"
                local y="$7"
                local qz="$8"
                local qw="$9"
                local cycle=0

                wait_active "${amcl_node}"
                wait_initialpose_subscriber "${initialpose_topic}"

                while true; do
                    cycle=$((cycle + 1))

                    echo "============================================================"
                    echo "[AMCL SEED] ${robot}: cycle ${cycle}"
                    echo "============================================================"

                    publish_pose_burst \
                        "${initialpose_topic}" \
                        "${x}" "${y}" "${qz}" "${qw}"

                    if wait_topic_sample \
                        "${amcl_pose_topic}" \
                        "${robot} fresh amcl_pose" \
                        && wait_tf map "${odom_frame}"; then

                        echo "[AMCL SEED READY] ${robot}"
                        return 0
                    fi

                    echo "[AMCL SEED RETRY] ${robot} did not produce both"
                    echo "  fresh amcl_pose and map->odom TF."

                    sleep 1.50
                done
            }

            echo "[AMCL SEED] Seeding all three robots in deterministic order."

            seed_robot \
                robot_1 \
                /robot_1/amcl \
                /robot_1/initialpose \
                /robot_1/amcl_pose \
                odom \
                -2.464 \
                6.774 \
                -0.725664721743 \
                0.688048480572

            seed_robot \
                robot_2 \
                /omokai_tb3_rgbd1/amcl \
                /omokai_tb3_rgbd1/initialpose \
                /omokai_tb3_rgbd1/amcl_pose \
                omokai_tb3_rgbd1/odom \
                -1.6569501876831055 \
                6.801538944244385 \
                -0.706825181105 \
                0.707388269167

            seed_robot \
                robot_3 \
                /omokai_tb3_rgbd2/amcl \
                /omokai_tb3_rgbd2/initialpose \
                /omokai_tb3_rgbd2/amcl_pose \
                omokai_tb3_rgbd2/odom \
                -3.2569501876831055 \
                6.801538944244385 \
                -0.706825181105 \
                0.707388269167

            echo "============================================================"
            echo "[AMCL SEED COMPLETE] all three AMCL poses and TFs are ready"
            echo "============================================================"
            ''',
        ],
        output='screen',
    )

    # V3_2_AMCL_SEED_SUCCESS_EDGE
    #
    # initial_pose_bootstrap already exits only after every robot has produced:
    #   - a fresh amcl_pose sample
    #   - a valid map -> odom transform
    #
    # Do not run a second ros2 topic echo barrier here. The second barrier used
    # short-lived volatile CLI subscribers and could falsely report one missing
    # robot after the first process had already verified all three.


    # ================================================================
    # OMOKAI SELECTED-LEADER STAGE 1 V3
    # ISOLATED ROBOT-1 FORMATION CONTROLLER SERVER
    #
    # IMPORTANT:
    #   - normal /robot_1/controller_server remains completely unchanged
    #   - this server has its own namespace and lifecycle
    #   - its output is deliberately routed to a dead diagnostic topic
    #   - no mux / formation_follower / coordinator ownership is wired yet
    # ================================================================

    robot_1_formation_params = os.path.join(
        nav_config_dir,
        'multirobot_nav2_robot1_formation_isolated.yaml',
    )

    robot_1_formation_controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        namespace='robot_1_formation',
        name='controller_server',
        output='screen',
        parameters=[robot_1_formation_params],
        remappings=[
            ('/tf', '/tf'),
            ('/tf_static', '/tf_static'),

            # Stage-1 V3 safety isolation:
            # this MUST NOT enter the physical command chain.
            ('cmd_vel', '/omokai/robot_1/formation_isolated/cmd_vel_dead'),
        ],
    )

    robot_1_formation_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        namespace='robot_1_formation',
        name='lifecycle_manager_formation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 20.0,
            'node_names': [
                'controller_server',
            ],
        }],
    )

    robot_1_nav2 = make_nav2_stack(
        namespace='robot_1',
        params_file=robot_1_params,
        use_formation_mux=True,
    )

    robot_2_nav2 = make_nav2_stack(
        namespace='omokai_tb3_rgbd1',
        params_file=robot_2_params,
        use_formation_mux=True,
    )

    robot_3_nav2 = make_nav2_stack(
        namespace='omokai_tb3_rgbd2',
        params_file=robot_3_params,
        use_formation_mux=True,
    )

    human_nav2 = make_human_nav2_stack(
        params_file=human_nav2_params,
        behavior_tree_file=human_bt_xml,
    )

    robot_1_nav2_services_ready = make_nav2_service_gate(
        namespace='robot_1',
        node_names=robot_1_nav2['node_names'],
    )

    robot_2_nav2_services_ready = make_nav2_service_gate(
        namespace='omokai_tb3_rgbd1',
        node_names=robot_2_nav2['node_names'],
    )

    robot_3_nav2_services_ready = make_nav2_service_gate(
        namespace='omokai_tb3_rgbd2',
        node_names=robot_3_nav2['node_names'],
    )

    human_nav2_services_ready = make_nav2_service_gate(
        namespace='human_nav2',
        node_names=[
            'planner_server',
            'smoother_server',
            'controller_server',
            'bt_navigator',
            'velocity_smoother',
        ],
    )

    ground_truth_pose_publisher = Node(
        package='omokai_navigation',
        executable='multi_robot_ground_truth_pose_publisher',
        name='multi_robot_ground_truth_pose_publisher',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': True,
            'pose_info_topic': '/world/default/pose/info',
            'model_names': [
                'omokai_tb3_rgbd',
                'omokai_tb3_rgbd1',
                'omokai_tb3_rgbd2',
            ],
            'output_topics': [
                '/omokai/robot_1/ground_truth_pose',
                '/omokai/robot_2/ground_truth_pose',
                '/omokai/robot_3/ground_truth_pose',
            ],
            'max_input_rate_hz': 10,
            'publish_rate_hz': 10.0,
        }],
        respawn=True,
        respawn_delay=2.0,
    )

    robot_1_localization_supervisor = make_localization_supervisor(
        robot_id='robot_1',
        namespace='robot_1',
        scan_topic='/scan',
        odom_topic='/odom',
        base_frame='base_footprint',
        ground_truth_topic='/omokai/robot_1/ground_truth_pose',
    )

    robot_2_localization_supervisor = make_localization_supervisor(
        robot_id='robot_2',
        namespace='omokai_tb3_rgbd1',
        scan_topic='/omokai_tb3_rgbd1/scan',
        odom_topic='/omokai_tb3_rgbd1/odom',
        base_frame='omokai_tb3_rgbd1/base_footprint',
        ground_truth_topic='/omokai/robot_2/ground_truth_pose',
    )

    robot_3_localization_supervisor = make_localization_supervisor(
        robot_id='robot_3',
        namespace='omokai_tb3_rgbd2',
        scan_topic='/omokai_tb3_rgbd2/scan',
        odom_topic='/omokai_tb3_rgbd2/odom',
        base_frame='omokai_tb3_rgbd2/base_footprint',
        ground_truth_topic='/omokai/robot_3/ground_truth_pose',
    )

    # ALL_THREE_GT_LOCALIZATION_BARRIER_V3_2
    #
    # Use one persistent rclpy process for the complete bootstrap.
    #
    # The V3 shell implementation repeatedly created short-lived
    # `ros2 topic echo --once` subscribers. Robot 3 actually published
    # localization_ready=true, but the shell poller missed the retained
    # sample and kept the launch blocked.
    #
    # This process creates each subscription and Trigger client once,
    # attempts every incomplete robot in round-robin order, and exits
    # only after all three retained readiness callbacks report true.
    fleet_foundation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(fleet_foundation_launch)
    )

    initial_gt_alignment_bootstrap = ExecuteProcess(
        cmd=[
            'python3',
            '-u',
            '-c',
            r"""
import time
from dataclasses import dataclass
from typing import Dict

import rclpy

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


@dataclass(frozen=True)
class RobotConfig:
    robot_id: str
    odom_topic: str
    scan_topic: str
    ground_truth_topic: str
    ready_topic: str
    trigger_service: str


ROBOTS = (
    RobotConfig(
        robot_id='robot_1',
        odom_topic='/odom',
        scan_topic='/scan',
        ground_truth_topic='/omokai/robot_1/ground_truth_pose',
        ready_topic='/omokai/robot_1/localization/ready',
        trigger_service='/omokai/robot_1/localization/set_2d_pose_from_gt',
    ),
    RobotConfig(
        robot_id='robot_2',
        odom_topic='/omokai_tb3_rgbd1/odom',
        scan_topic='/omokai_tb3_rgbd1/scan',
        ground_truth_topic='/omokai/robot_2/ground_truth_pose',
        ready_topic='/omokai/robot_2/localization/ready',
        trigger_service='/omokai/robot_2/localization/set_2d_pose_from_gt',
    ),
    RobotConfig(
        robot_id='robot_3',
        odom_topic='/omokai_tb3_rgbd2/odom',
        scan_topic='/omokai_tb3_rgbd2/scan',
        ground_truth_topic='/omokai/robot_3/ground_truth_pose',
        ready_topic='/omokai/robot_3/localization/ready',
        trigger_service='/omokai/robot_3/localization/set_2d_pose_from_gt',
    ),
)


class ThreeRobotLocalizationBootstrap(Node):
    def __init__(self):
        super().__init__('three_robot_localization_bootstrap')

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        reliable_volatile_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.ready: Dict[str, bool] = {
            config.robot_id: False
            for config in ROBOTS
        }

        self.sample_generation: Dict[str, Dict[str, int]] = {
            config.robot_id: {
                'ground_truth': 0,
                'odom': 0,
                'scan': 0,
            }
            for config in ROBOTS
        }

        # V3_3_1_RCLPY_RESERVED_PROPERTY_FIX
        #
        # rclpy.node.Node exposes read-only `clients` and `subscriptions`
        # properties. Use private ownership containers with distinct names.
        self.trigger_clients = {}
        self.input_subscriptions = []

        for config in ROBOTS:
            self.input_subscriptions.append(
                self.create_subscription(
                    Bool,
                    config.ready_topic,
                    lambda msg, rid=config.robot_id:
                    self.ready_callback(rid, msg),
                    retained_qos,
                )
            )

            self.input_subscriptions.append(
                self.create_subscription(
                    Pose,
                    config.ground_truth_topic,
                    lambda _msg, rid=config.robot_id:
                    self.sample_callback(rid, 'ground_truth'),
                    reliable_volatile_qos,
                )
            )

            self.input_subscriptions.append(
                self.create_subscription(
                    Odometry,
                    config.odom_topic,
                    lambda _msg, rid=config.robot_id:
                    self.sample_callback(rid, 'odom'),
                    sensor_qos,
                )
            )

            self.input_subscriptions.append(
                self.create_subscription(
                    LaserScan,
                    config.scan_topic,
                    lambda _msg, rid=config.robot_id:
                    self.sample_callback(rid, 'scan'),
                    sensor_qos,
                )
            )

            self.trigger_clients[config.robot_id] = self.create_client(
                Trigger,
                config.trigger_service,
            )

    def ready_callback(self, robot_id: str, msg: Bool):
        value = bool(msg.data)
        previous = self.ready[robot_id]
        self.ready[robot_id] = value

        if value != previous:
            print(
                f'[LOCALIZATION READY CALLBACK] '
                f'{robot_id}={str(value).lower()}',
                flush=True,
            )

    def sample_callback(self, robot_id: str, stream: str):
        self.sample_generation[robot_id][stream] += 1

    def spin_until(self, predicate, label: str, timeout_sec=None):
        start = time.monotonic()
        next_log = start

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.10)

            if predicate():
                print(f'[OK] {label}', flush=True)
                return True

            now = time.monotonic()

            if timeout_sec is not None and now - start >= timeout_sec:
                print(f'[TIMEOUT] {label}', flush=True)
                return False

            if now >= next_log:
                print(f'[WAIT] {label}', flush=True)
                next_log = now + 5.0

        return False

    def wait_for_service(self, config: RobotConfig):
        client = self.trigger_clients[config.robot_id]

        return self.spin_until(
            lambda: client.wait_for_service(timeout_sec=0.0),
            f'{config.robot_id} Trigger service '
            f'{config.trigger_service}',
            timeout_sec=None,
        )

    def wait_for_new_inputs(self, config: RobotConfig):
        robot_id = config.robot_id
        baseline = dict(self.sample_generation[robot_id])

        return self.spin_until(
            lambda: all(
                self.sample_generation[robot_id][stream]
                > baseline[stream]
                for stream in ('ground_truth', 'odom', 'scan')
            ),
            f'{robot_id} fresh ground-truth, odom and scan samples',
            timeout_sec=None,
        )

    def trigger(self, config: RobotConfig):
        client = self.trigger_clients[config.robot_id]
        future = client.call_async(Trigger.Request())

        completed = self.spin_until(
            future.done,
            f'{config.robot_id} localization Trigger response',
            timeout_sec=20.0,
        )

        if not completed:
            return False

        try:
            response = future.result()
        except Exception as exc:
            print(
                f'[LOCALIZATION SERVICE ERROR] '
                f'{config.robot_id}: {exc}',
                flush=True,
            )
            return False

        print(
            f'[LOCALIZATION SERVICE RESPONSE] '
            f'{config.robot_id} | '
            f'success={response.success} | '
            f'message={response.message}',
            flush=True,
        )

        return bool(response.success)

    def wait_ready(self, config: RobotConfig):
        return self.spin_until(
            lambda: self.ready[config.robot_id],
            f'{config.robot_id} retained localization ready=true',
            timeout_sec=90.0,
        )

    def attempt_robot(self, config: RobotConfig):
        robot_id = config.robot_id

        if self.ready[robot_id]:
            print(
                f'[LOCALIZATION SKIP] {robot_id} already READY',
                flush=True,
            )
            return True

        self.wait_for_service(config)
        self.wait_for_new_inputs(config)

        print(
            f'[LOCALIZATION TRIGGER] {robot_id}: '
            f'trusted GT no-spin alignment',
            flush=True,
        )

        if not self.trigger(config):
            print(
                f'[LOCALIZATION RETRY NEEDED] '
                f'{robot_id}: Trigger did not start',
                flush=True,
            )
            return False

        if self.wait_ready(config):
            print(
                f'[LOCALIZATION READY] {robot_id}',
                flush=True,
            )
            return True

        print(
            f'[LOCALIZATION RETRY NEEDED] '
            f'{robot_id}: ready=true was not observed',
            flush=True,
        )
        return False


def main():
    rclpy.init()
    node = ThreeRobotLocalizationBootstrap()

    print(
        '============================================================',
        flush=True,
    )
    print(
        '[LOCALIZATION BOOTSTRAP] '
        'persistent all-three round-robin barrier',
        flush=True,
    )
    print(
        '============================================================',
        flush=True,
    )

    round_number = 0

    try:
        while rclpy.ok():
            round_number += 1

            print(
                '============================================================',
                flush=True,
            )
            print(
                f'[LOCALIZATION ROUND] {round_number}',
                flush=True,
            )
            print(
                '============================================================',
                flush=True,
            )

            for config in ROBOTS:
                node.attempt_robot(config)

            print('[LOCALIZATION STATUS]', flush=True)

            for config in ROBOTS:
                print(
                    f'  {config.robot_id}='
                    f'{str(node.ready[config.robot_id]).lower()}',
                    flush=True,
                )

            if all(node.ready.values()):
                print(
                    '============================================================',
                    flush=True,
                )
                print(
                    '[ALL ROBOTS LOCALIZATION READY]',
                    flush=True,
                )
                print(
                    'robot_1=true | robot_2=true | robot_3=true',
                    flush=True,
                )
                print(
                    '============================================================',
                    flush=True,
                )
                break

            time.sleep(1.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


main()
""",
        ],
        output='screen',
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
            /human_nav2/navigate_to_pose
            "

            echo "[WAIT] Nav2 actions"

            while true; do
                AVAILABLE="$(
                    timeout 3s ros2 action list 2>/dev/null || true
                )"
                READY=true

                for ACTION in ${ACTIONS}; do
                    if ! grep -qx "${ACTION}" <<< "${AVAILABLE}"; then
                        READY=false
                        break
                    fi
                done

                if ${READY}; then
                    break
                fi

                sleep 0.25
            done

            for ACTION in ${ACTIONS}; do
                echo "[OK] ${ACTION}"
            done

            echo "[OK] Three-robot static-map Nav2 is ready."
            ''',
        ],
        output='screen',
    )


    robot_1_nav2_ready = make_nav2_ready_gate(
        namespace='robot_1',
        node_names=[
            'controller_server',
            'smoother_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
            'velocity_smoother',
            'collision_monitor',
        ],
    )

    robot_2_nav2_ready = make_nav2_ready_gate(
        namespace='omokai_tb3_rgbd1',
        node_names=[
            'controller_server',
            'smoother_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
            'velocity_smoother',
            'collision_monitor',
        ],
    )

    robot_3_nav2_ready = make_nav2_ready_gate(
        namespace='omokai_tb3_rgbd2',
        node_names=[
            'controller_server',
            'smoother_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
            'velocity_smoother',
            'collision_monitor',
        ],
    )

    human_nav2_ready = make_nav2_ready_gate(
        namespace='human_nav2',
        node_names=[
            'planner_server',
            'smoother_server',
            'controller_server',
            'bt_navigator',
            'velocity_smoother',
        ],
    )


    # RECOVERY_CMD_VEL_GATE_ALL_ROBOTS
    # collision_monitor -> recovery gate -> Gazebo cmd_vel
    #
    # The gate outputs zero immediately during:
    #   localization recovery, GT settling/refinement, SYNC_WAIT,
    #   goal replacement, cancellation and resume handoff.
    # It releases motion only after localization is accepted and the router
    # reports NAVIGATING for that robot.
    # OMOKAI_F2_PREDICTIVE_RENDEZVOUS_ENTRY_MANAGER_V1
    predictive_formation_entry_manager = Node(
        package='omokai_formation_control',
        executable='predictive_formation_entry_manager',
        name='predictive_formation_entry_manager',
        output='screen',
        parameters=[{'use_sim_time': True}],
        respawn=True,
        respawn_delay=1.0,
    )

    # Scale only normal R1 command AFTER Collision Monitor and BEFORE
    # recovery gate. Shelf-escape override remains a separate gate input.
    robot_1_entry_pace_proxy = Node(
        package='omokai_formation_control',
        executable='entry_pace_proxy',
        name='entry_pace_proxy_robot_1',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_id': 'robot_1',
            'raw_topic': '/robot_1/cmd_vel_collision_checked',
            'output_topic': '/robot_1/cmd_vel_entry_paced',
            'scale_topic': '/omokai/fleet/formation/leader_entry_pace_scale',
            'scale_timeout_sec': 0.60,
            'scale_down_per_sec': 0.80,
            'scale_up_per_sec': 0.30,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    # SELECTED-LEADER STAGE 2F-B1
    #
    # All robots now have the same physical leader-pace boundary after
    # Collision Monitor and before recovery_cmd_vel_gate. The proxy itself
    # applies leader scale only when its robot_id matches selected_leader.
    robot_2_entry_pace_proxy = Node(
        package='omokai_formation_control',
        executable='entry_pace_proxy',
        name='entry_pace_proxy_robot_2',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_id': 'robot_2',
            'raw_topic':
                '/omokai_tb3_rgbd1/cmd_vel_collision_checked',
            'output_topic':
                '/omokai_tb3_rgbd1/cmd_vel_entry_paced',
            'scale_topic':
                '/omokai/fleet/formation/leader_entry_pace_scale',
            'scale_timeout_sec': 0.60,
            'scale_down_per_sec': 0.80,
            'scale_up_per_sec': 0.30,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    robot_3_entry_pace_proxy = Node(
        package='omokai_formation_control',
        executable='entry_pace_proxy',
        name='entry_pace_proxy_robot_3',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_id': 'robot_3',
            'raw_topic':
                '/omokai_tb3_rgbd2/cmd_vel_collision_checked',
            'output_topic':
                '/omokai_tb3_rgbd2/cmd_vel_entry_paced',
            'scale_topic':
                '/omokai/fleet/formation/leader_entry_pace_scale',
            'scale_timeout_sec': 0.60,
            'scale_down_per_sec': 0.80,
            'scale_up_per_sec': 0.30,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    recovery_cmd_vel_gate_robot_1 = Node(
        package='omokai_navigation',
        executable='recovery_cmd_vel_gate',
        name='recovery_cmd_vel_gate_robot_1',
        output='screen',
        parameters=[{
            'input_topic': '/robot_1/cmd_vel_entry_paced',
            'output_topic': '/cmd_vel',
            'localization_state_topic':
                '/omokai/robot_1/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
            'navigation_status_topic':
                '/omokai/navigation/robot_1/status',
            'physical_stability_ready_topic':
                '/omokai/robot_1/physical_stability/ready',
            # V3_3_3_SHELF_ESCAPE_TRIAL_RESTORE
            'override_input_topic':
                '/omokai/robot_1/shelf_escape/cmd_vel',
            'override_active_topic':
                '/omokai/robot_1/shelf_escape/active',
            'override_input_timeout_sec': 0.20,
            'publish_rate_hz': 20.0,
            'input_timeout_sec': 0.35,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    recovery_cmd_vel_gate_robot_2 = Node(
        package='omokai_navigation',
        executable='recovery_cmd_vel_gate',
        name='recovery_cmd_vel_gate_robot_2',
        output='screen',
        parameters=[{
            'input_topic':
                '/omokai_tb3_rgbd1/cmd_vel_entry_paced',
            'output_topic': '/omokai_tb3_rgbd1/cmd_vel',
            'localization_state_topic':
                '/omokai/robot_2/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
            'navigation_status_topic':
                '/omokai/navigation/robot_2/status',
            'physical_stability_ready_topic':
                '/omokai/robot_2/physical_stability/ready',
            # V3_3_3_SHELF_ESCAPE_TRIAL_RESTORE
            'override_input_topic':
                '/omokai/robot_2/shelf_escape/cmd_vel',
            'override_active_topic':
                '/omokai/robot_2/shelf_escape/active',
            'override_input_timeout_sec': 0.20,
            'publish_rate_hz': 20.0,
            'input_timeout_sec': 0.35,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    recovery_cmd_vel_gate_robot_3 = Node(
        package='omokai_navigation',
        executable='recovery_cmd_vel_gate',
        name='recovery_cmd_vel_gate_robot_3',
        output='screen',
        parameters=[{
            'input_topic':
                '/omokai_tb3_rgbd2/cmd_vel_entry_paced',
            'output_topic': '/omokai_tb3_rgbd2/cmd_vel',
            'localization_state_topic':
                '/omokai/robot_3/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
            'navigation_status_topic':
                '/omokai/navigation/robot_3/status',
            'physical_stability_ready_topic':
                '/omokai/robot_3/physical_stability/ready',
            # V3_3_3_SHELF_ESCAPE_TRIAL_RESTORE
            'override_input_topic':
                '/omokai/robot_3/shelf_escape/cmd_vel',
            'override_active_topic':
                '/omokai/robot_3/shelf_escape/active',
            'override_input_timeout_sec': 0.20,
            'publish_rate_hz': 20.0,
            'input_timeout_sec': 0.35,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    # V3_3_3_SHELF_ESCAPE_TRIAL_RESTORE
    #
    # Temporary evidence-driven restoration of the original bounded shelf
    # escape layer. The algorithm and thresholds below are copied from the
    # untouched GitHub launch. This does not modify Nav2 planning, smoothing,
    # MPPI control, Behavior Trees, routes, AMCL, or LaserScan alignment.
    shelf_escape_robot_1 = Node(
        package='omokai_navigation',
        executable='safe_shelf_escape',
        name='safe_shelf_escape_robot_1',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_id': 'robot_1',
            'ground_truth_topic':
                '/omokai/robot_1/ground_truth_pose',
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'localization_state_topic':
                '/omokai/robot_1/localization/state',
            'navigation_status_topic':
                '/omokai/navigation/robot_1/status',
            'physical_stability_ready_topic':
                '/omokai/robot_1/physical_stability/ready',
            'command_topic':
                '/omokai/robot_1/shelf_escape/cmd_vel',
            'active_topic':
                '/omokai/robot_1/shelf_escape/active',
            'status_topic':
                '/omokai/robot_1/shelf_escape/status',
            'start_service':
                '/omokai/robot_1/shelf_escape/start',
            'reverse_speed_mps': -0.05,
            'max_reverse_distance_m': 0.12,
            'max_total_reverse_distance_m': 0.30,
            'front_release_clearance_m': 0.35,
            'dead_front_confirmation_freshness_wall_sec': 5.0,
            'dead_front_sector_half_angle_deg': 12.0,
            'dead_front_maximum_clearance_m': 0.18,
            'dead_front_minimum_valid_beams': 3,
            'automatic_mode_enabled': True,
            'front_sector_half_angle_deg': 70.0,
            'rear_sector_half_angle_deg': 60.0,
            'maximum_front_clearance_for_escape_m': 0.45,
            'minimum_valid_front_beams': 8,
            'required_start_clearance_m': 0.38,
            'stop_clearance_m': 0.25,
            'minimum_valid_rear_beams': 8,
            'input_freshness_wall_sec': 0.75,
            'timeout_wall_sec': 25.0,
            'command_rate_hz': 20.0,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    shelf_escape_robot_2 = Node(
        package='omokai_navigation',
        executable='safe_shelf_escape',
        name='safe_shelf_escape_robot_2',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_id': 'robot_2',
            'ground_truth_topic':
                '/omokai/robot_2/ground_truth_pose',
            'scan_topic': '/omokai_tb3_rgbd1/scan',
            'odom_topic': '/omokai_tb3_rgbd1/odom',
            'localization_state_topic':
                '/omokai/robot_2/localization/state',
            'navigation_status_topic':
                '/omokai/navigation/robot_2/status',
            'physical_stability_ready_topic':
                '/omokai/robot_2/physical_stability/ready',
            'command_topic':
                '/omokai/robot_2/shelf_escape/cmd_vel',
            'active_topic':
                '/omokai/robot_2/shelf_escape/active',
            'status_topic':
                '/omokai/robot_2/shelf_escape/status',
            'start_service':
                '/omokai/robot_2/shelf_escape/start',
            'reverse_speed_mps': -0.05,
            'max_reverse_distance_m': 0.12,
            'max_total_reverse_distance_m': 0.30,
            'front_release_clearance_m': 0.35,
            'dead_front_confirmation_freshness_wall_sec': 5.0,
            'dead_front_sector_half_angle_deg': 12.0,
            'dead_front_maximum_clearance_m': 0.18,
            'dead_front_minimum_valid_beams': 3,
            'automatic_mode_enabled': True,
            'front_sector_half_angle_deg': 70.0,
            'rear_sector_half_angle_deg': 60.0,
            'maximum_front_clearance_for_escape_m': 0.45,
            'minimum_valid_front_beams': 8,
            'required_start_clearance_m': 0.38,
            'stop_clearance_m': 0.25,
            'minimum_valid_rear_beams': 8,
            'input_freshness_wall_sec': 0.75,
            'timeout_wall_sec': 25.0,
            'command_rate_hz': 20.0,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    shelf_escape_robot_3 = Node(
        package='omokai_navigation',
        executable='safe_shelf_escape',
        name='safe_shelf_escape_robot_3',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_id': 'robot_3',
            'ground_truth_topic':
                '/omokai/robot_3/ground_truth_pose',
            'scan_topic': '/omokai_tb3_rgbd2/scan',
            'odom_topic': '/omokai_tb3_rgbd2/odom',
            'localization_state_topic':
                '/omokai/robot_3/localization/state',
            'navigation_status_topic':
                '/omokai/navigation/robot_3/status',
            'physical_stability_ready_topic':
                '/omokai/robot_3/physical_stability/ready',
            'command_topic':
                '/omokai/robot_3/shelf_escape/cmd_vel',
            'active_topic':
                '/omokai/robot_3/shelf_escape/active',
            'status_topic':
                '/omokai/robot_3/shelf_escape/status',
            'start_service':
                '/omokai/robot_3/shelf_escape/start',
            'reverse_speed_mps': -0.05,
            'max_reverse_distance_m': 0.12,
            'max_total_reverse_distance_m': 0.30,
            'front_release_clearance_m': 0.35,
            'dead_front_confirmation_freshness_wall_sec': 5.0,
            'dead_front_sector_half_angle_deg': 12.0,
            'dead_front_maximum_clearance_m': 0.18,
            'dead_front_minimum_valid_beams': 3,
            'automatic_mode_enabled': True,
            'front_sector_half_angle_deg': 70.0,
            'rear_sector_half_angle_deg': 60.0,
            'maximum_front_clearance_for_escape_m': 0.45,
            'minimum_valid_front_beams': 8,
            'required_start_clearance_m': 0.38,
            'stop_clearance_m': 0.25,
            'minimum_valid_rear_beams': 8,
            'input_freshness_wall_sec': 0.75,
            'timeout_wall_sec': 25.0,
            'command_rate_hz': 20.0,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    # V7.1 isolated formation control. Nav2 plugins and YAML stay unchanged.
    # R2/R3 raw Nav2 Twist and standalone formation Twist meet only in an
    # explicit source/status mux BEFORE the existing velocity smoother,
    # collision monitor, recovery gate and MotionLock chain.
    # SELECTED-LEADER STAGE 2C
    #
    # R1 follower uses only the isolated /robot_1_formation ControllerServer.
    # Its command path remains deliberately DEAD in Stage 2C.
    formation_follower_robot_1 = Node(
        package='omokai_formation_control', executable='formation_follower',
        name='formation_follower_robot_1', output='screen',
        parameters=[{
            'robot_id': 'robot_1',
            'target_topic': '/omokai/fleet/formation/robot_1/target',
            'owner_topic': '/omokai/fleet/formation/robot_1/owner',
            'odom_topic': '/odom',
            'follow_path_action': '/robot_1_formation/follow_path',
            'nav2_raw_command_topic':
                '/omokai/robot_1/formation_isolated/cmd_vel_dead',
            'command_topic':
                '/omokai/robot_1/formation/cmd_vel_raw',
            'physical_command_topic': '/robot_1/cmd_vel',
            'selected_leader_topic':
                '/omokai/fleet/formation/selected_leader',
            'controller_for_robot_1': '',
            'controller_for_robot_2': 'FormationControllerR2Leader',
            'controller_for_robot_3': 'FormationControllerR3Leader',
            'controller_id': '',
            'goal_checker_id': 'FormationGoalChecker',
            'progress_checker_id': 'FormationProgressChecker',
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    formation_follower_robot_2 = Node(
        package='omokai_formation_control', executable='formation_follower',
        name='formation_follower_robot_2', output='screen',
        parameters=[{
            'robot_id': 'robot_2',
            'target_topic': '/omokai/fleet/formation/robot_2/target',
            'owner_topic': '/omokai/fleet/formation/robot_2/owner',
            'pose_topic': '/omokai_tb3_rgbd1/amcl_pose',
            'odom_topic': '/omokai_tb3_rgbd1/odom',
            'predecessor_odom_topic': '/odom',
            'command_topic': '/omokai/robot_2/formation/cmd_vel_raw',
            'selected_leader_topic':
                '/omokai/fleet/formation/selected_leader',
            'controller_for_robot_1': 'FormationController',
            'controller_for_robot_2': '',
            'controller_for_robot_3': 'FormationControllerR3Leader',
            'controller_id': 'FormationController',
            'goal_checker_id': 'FormationGoalChecker',
            'progress_checker_id': 'FormationProgressChecker',
            'control_hz': 30.0,
        }], respawn=True, respawn_delay=1.0,
    )

    formation_follower_robot_3 = Node(
        package='omokai_formation_control', executable='formation_follower',
        name='formation_follower_robot_3', output='screen',
        parameters=[{
            'robot_id': 'robot_3',
            'target_topic': '/omokai/fleet/formation/robot_3/target',
            'owner_topic': '/omokai/fleet/formation/robot_3/owner',
            'pose_topic': '/omokai_tb3_rgbd2/amcl_pose',
            'odom_topic': '/omokai_tb3_rgbd2/odom',
            'predecessor_odom_topic': '/odom',
            'command_topic': '/omokai/robot_3/formation/cmd_vel_raw',
            'selected_leader_topic':
                '/omokai/fleet/formation/selected_leader',
            'controller_for_robot_1': 'FormationController',
            'controller_for_robot_2': 'FormationControllerR2Leader',
            'controller_for_robot_3': '',
            'controller_id': 'FormationController',
            'goal_checker_id': 'FormationGoalChecker',
            'progress_checker_id': 'FormationProgressChecker',
            'control_hz': 30.0,
        }], respawn=True, respawn_delay=1.0,
    )
    # SELECTED-LEADER STAGE 2E
    #
    # R1 now uses the same explicit NAV2/FORMATION source ownership
    # boundary as R2/R3. Both sources enter BEFORE the existing
    # velocity smoother, Collision Monitor, entry pace proxy,
    # recovery gate and MotionLock chain.
    #
    # Coordinator still retains the R1-only leader safety lock.
    formation_mux_robot_1 = Node(
        package='omokai_formation_control',
        executable='formation_cmd_status_mux',
        name='formation_cmd_status_mux_robot_1',
        output='screen',
        parameters=[{
            'robot_id': 'robot_1',
            'nav2_input_topic': '/robot_1/cmd_vel_nav2_raw',
            'formation_input_topic':
                '/omokai/robot_1/formation/cmd_vel_raw',
            'output_topic': '/robot_1/cmd_vel_nav',
            'owner_topic':
                '/omokai/fleet/formation/robot_1/owner',
            'router_status_topic':
                '/omokai/navigation/robot_1/router_status',
            'canonical_status_topic':
                '/omokai/navigation/robot_1/status',
            'publish_rate_hz': 30.0,
        }],
        respawn=True,
        respawn_delay=1.0,
    )

    formation_mux_robot_2 = Node(
        package='omokai_formation_control', executable='formation_cmd_status_mux',
        name='formation_cmd_status_mux_robot_2', output='screen',
        parameters=[{
            'robot_id': 'robot_2',
            'nav2_input_topic': '/omokai_tb3_rgbd1/cmd_vel_nav2_raw',
            'formation_input_topic': '/omokai/robot_2/formation/cmd_vel_raw',
            'output_topic': '/omokai_tb3_rgbd1/cmd_vel_nav',
            'owner_topic': '/omokai/fleet/formation/robot_2/owner',
            'router_status_topic': '/omokai/navigation/robot_2/router_status',
            'canonical_status_topic': '/omokai/navigation/robot_2/status',
            'publish_rate_hz': 30.0,
        }], respawn=True, respawn_delay=1.0,
    )
    formation_mux_robot_3 = Node(
        package='omokai_formation_control', executable='formation_cmd_status_mux',
        name='formation_cmd_status_mux_robot_3', output='screen',
        parameters=[{
            'robot_id': 'robot_3',
            'nav2_input_topic': '/omokai_tb3_rgbd2/cmd_vel_nav2_raw',
            'formation_input_topic': '/omokai/robot_3/formation/cmd_vel_raw',
            'output_topic': '/omokai_tb3_rgbd2/cmd_vel_nav',
            'owner_topic': '/omokai/fleet/formation/robot_3/owner',
            'router_status_topic': '/omokai/navigation/robot_3/router_status',
            'canonical_status_topic': '/omokai/navigation/robot_3/status',
            'publish_rate_hz': 30.0,
        }], respawn=True, respawn_delay=1.0,
    )

    multi_robot_nav2_goal_router = Node(
        package='omokai_navigation',
        executable='multi_robot_nav2_goal_router',
        name='multi_robot_nav2_goal_router',
        output='screen',
        emulate_tty=True,
        remappings=[
            ('/omokai/navigation/robot_1/status', '/omokai/navigation/robot_1/router_status'),
            ('/omokai/navigation/robot_2/status', '/omokai/navigation/robot_2/router_status'),
            ('/omokai/navigation/robot_3/status', '/omokai/navigation/robot_3/router_status'),
        ],
        parameters=[
            {
                'use_sim_time': True,

                'robot_ids': [
                    'robot_1',
                    'robot_2',
                    'robot_3',
                ],

                'navigate_actions': [
                    '/robot_1/navigate_to_pose',
                    '/omokai_tb3_rgbd1/navigate_to_pose',
                    '/omokai_tb3_rgbd2/navigate_to_pose',
                ],

                'default_robot': 'robot_1',
                'feedback_forward_rate_hz': 5.0,

                # CPU_PHASE3_ACTIVE_ONLY_LAUNCH_PARAMS
                # Keep false for maximum CPU reduction. Set true only when
                # front-action distance/ETA feedback is specifically needed.
                'receive_backend_feedback': False,

                # SAFE_RELEASE_V4_HYBRID_RESTORE
                # Restore the previous physical readiness handoff while
                # keeping the removed synchronized cohort disabled.
                'physical_recovery_enabled': True,
                'synchronized_recovery_enabled': False,

                # V3_3_3_SHELF_ESCAPE_TRIAL_RESTORE
                'auto_shelf_escape_enabled': True,
                'auto_shelf_escape_max_attempts': 1,
                'auto_shelf_escape_timeout_wall_sec': 30.0,
                'auto_shelf_escape_clear_timeout_wall_sec': 2.0,

                # APPROVED_C5_C6_IMMEDIATE_DEAD_FRONT_OWNERSHIP
                'blocked_motion_trigger_enabled': True,
                'blocked_motion_front_clearance_m': 0.18,
                'blocked_motion_confirmation_wall_sec': 0.25,
                'blocked_motion_front_sector_half_angle_deg': 12.0,
                'blocked_motion_min_valid_front_beams': 3,
                'dead_front_rearm_clearance_m': 0.35,

                # Preserve the healthy current scan/map alignment after the
                # bounded reverse.  Use no-spin GT alignment only as fallback.
                'post_escape_alignment_enabled': False,
                'post_escape_preserve_existing_alignment_wait_wall_sec': 2.0,
            },
        ],
        respawn=True,
        respawn_delay=2.0,
    )

    # MULTI_ROBOT_ROUTE_MANAGER_PHASE1_V1_NODE
    #
    # One central allocator owns the fleet-wide waypoint table.
    # All goals go through multi_robot_nav2_goal_router.
    #
    # Initial deterministic offsets across 12 points:
    #   robot_1 -> P1
    #   robot_2 -> P5
    #   robot_3 -> P9
    #
    # A single lock makes waypoint selection + reservation atomic.
    multi_robot_route_manager = Node(
        package='omokai_navigation',
        executable='multi_robot_route_manager',
        name='multi_robot_route_manager',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'use_sim_time': True,
                'route_file': bookstore_route_yaml,
                'frame_id': 'map',
                'mode_override': 'loop',
                'robot_ids': [
                    'robot_1',
                    'robot_2',
                    'robot_3',
                ],
                'router_action_name':
                    '/omokai/navigation/navigate_to_pose',
                'auto_start': False,
                'inter_waypoint_delay_sec': 0.40,
                'router_retry_delay_sec': 0.50,
                'max_waypoint_retries': 1,
                'minimum_active_waypoint_separation_m':
                    1.25,
                'status_publish_hz': 2.0,
                'random_seed': 0,
            },
        ],
    )

    # PHYSICAL_STABILITY_SUPERVISOR_NODE_V1
    physical_stability_supervisor = Node(
        package='omokai_navigation',
        executable='multi_robot_physical_stability_supervisor',
        name='multi_robot_physical_stability_supervisor',
        output='screen',
        emulate_tty=True,
        parameters=[
            {
                'use_sim_time': True,

                # Small and momentary tilt does not trigger recovery.
                'warning_tilt_deg': 8.0,
                'unstable_tilt_deg': 14.0,
                'toppled_tilt_deg': 30.0,

                'unstable_confirmation_sec': 0.25,
                'toppled_confirmation_sec': 0.10,

                'recovered_tilt_deg': 5.0,
                'recovered_confirmation_sec': 1.00,
                'startup_confirmation_sec': 0.50,

                'safe_pose_lookback_sec': 1.00,
                'minimum_reset_separation_m': 0.55,

                'reset_lift_m': 0.06,
                'minimum_reset_z_m': 0.08,
                'reset_pose_pulses': 3,
                'reset_pulse_period_sec': 0.15,
                'maximum_reset_attempts': 3,

                'localization_timeout_sec': 35.0,
                'maximum_localization_attempts': 2,

                'recover_toppled_while_idle': True,

                # AUTO_TILT_RECOVERY_V2
                'recover_unstable_while_idle': True,
                'resume_guard_tilt_deg': 12.0,

                'set_pose_service':
                    '/world/default/set_pose',
            },
        ],
        respawn=True,
        respawn_delay=2.0,
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_multirobot_nav2',
        output='screen',
        parameters=[
            {'use_sim_time': True},
        ],
        # OMOKAI_RVIZ_STALE_TF_DROP_FIX_V1
        # Live displays keep only the newest sample in the RViz config.
        # The node-specific WARN level hides only RViz's unavoidable
        # one-frame INFO notice while a TF chain is being reinitialized.
        arguments=[
            '-d',
            rviz_config,
            '--ros-args',
            '--log-level',
            'rviz2_multirobot_nav2:=warn',
        ],
        # Visualization only. Multi-robot goal selection is
        # handled by the agent navigation manager.
        respawn=True,
        respawn_delay=2.0,
    )

    # ============================================================
    # EVENT-DRIVEN FAST STARTUP
    #
    # Independent ROS nodes start immediately and safely wait for their
    # inputs. The original robot is verified before either clone spawns.
    # RViz starts only after all Nav2 action servers are ready. No
    # complete-runtime background polling process is launched.
    # ============================================================

    spawn_robot_3_after_robot_2 = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot_2,
            on_exit=[
                spawn_robot_3,
            ],
        )
    )

    start_robot_readiness_after_robot_3 = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot_3,
            on_exit=[
                wait_for_all_three_robots,
            ],
        )
    )

    start_world_dependents_after_gazebo = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_gazebo_ready,
            on_exit=[
                map_server,
                ground_truth_pose_publisher,
                human_nav2['actor_odom'],
                wait_for_original_robot_ready,

                # Give map_server only a short service-creation head start.
                # wait_for_map_ready repairs configure/activate if needed.
                TimerAction(
                    period=0.75,
                    actions=[
                        map_lifecycle_manager,
                    ],
                ),

                TimerAction(
                    period=1.00,
                    actions=[
                        wait_for_map_ready,
                    ],
                ),
            ],
        )
    )

    # Spawn clone 1 only after the original robot is physically present.
    # This prevents the clones from appearing before the robot owned by the
    # included single-robot launch.
    spawn_robot_2_after_original = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_original_robot_ready,
            on_exit=[
                spawn_robot_2,
            ],
        )
    )

    start_amcl_after_prerequisites = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_all_three_robots,
            on_exit=[
                robot_1_amcl,
                robot_2_amcl,
                robot_3_amcl,

                TimerAction(
                    period=0.10,
                    actions=[
                        wait_for_amcl_services,
                    ],
                ),
            ],
        )
    )

    start_robot_1_amcl_manager_after_services = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_amcl_services,
            on_exit=[
                robot_1_localization_lifecycle_manager,
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_1_amcl_active_gate,
                    ],
                ),
            ],
        )
    )

    start_robot_2_amcl_manager_after_robot_1 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_1_amcl_active_gate,
            on_exit=[
                robot_2_localization_lifecycle_manager,
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_2_amcl_active_gate,
                    ],
                ),
            ],
        )
    )

    start_robot_3_amcl_manager_after_robot_2 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_2_amcl_active_gate,
            on_exit=[
                robot_3_localization_lifecycle_manager,
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_3_amcl_active_gate,
                    ],
                ),
            ],
        )
    )

    start_initial_pose_after_robot_3_amcl = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_3_amcl_active_gate,
            on_exit=[
                initial_pose_bootstrap,
            ],
        )
    )

    # Start localization ownership before Nav2. This keeps the expensive
    # startup GT + LaserScan alignment out of the fully loaded MPPI runtime and
    # guarantees that all three robots are accepted before navigation starts.
    start_localization_owners_after_amcl_seed = RegisterEventHandler(
        OnProcessExit(
            target_action=initial_pose_bootstrap,
            on_exit=[
                robot_1_localization_supervisor,
                robot_2_localization_supervisor,
                robot_3_localization_supervisor,
                physical_stability_supervisor,

                TimerAction(
                    period=0.75,
                    actions=[
                        initial_gt_alignment_bootstrap,
                    ],
                ),
            ],
        )
    )

    # V3_3_1_LOCALIZATION_BOOTSTRAP_SUCCESS_GATE
    #
    # OnProcessExit fires for both successful and failed child processes.
    # Continue into Nav2 only after an exit code of zero. Any bootstrap
    # exception shuts down the launch instead of falsely releasing downstream
    # navigation startup.
    def localization_bootstrap_exit_actions(event, _context):
        if event.returncode != 0:
            return [
                # V3_3_2_JAZZY_COMPATIBLE_FATAL_SHUTDOWN
                #
                # Use the Shutdown event directly. Launch reports this reason
                # and downstream Nav2 remains blocked.
                EmitEvent(
                    event=Shutdown(
                        reason=(
                            '[LOCALIZATION BOOTSTRAP FATAL] '
                            'three_robot_localization_bootstrap exited with '
                            f'code {event.returncode}; refusing to start '
                            'Nav2 without all robots ready.'
                        )
                    )
                ),
            ]

        return [
            *stagger_nodes(robot_1_nav2['servers']),
            TimerAction(
                period=0.10,
                actions=[
                    robot_1_nav2_services_ready,
                ],
            ),
        ]

    start_robot_1_nav2_servers_after_localization = RegisterEventHandler(
        OnProcessExit(
            target_action=initial_gt_alignment_bootstrap,
            on_exit=localization_bootstrap_exit_actions,
        )
    )

    start_robot_1_nav2_manager_after_services = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_1_nav2_services_ready,
            on_exit=[
                robot_1_nav2['lifecycle_manager'],
                TimerAction(
                    period=0.75,
                    actions=[
                        robot_1_nav2_ready,
                    ],
                ),
            ],
        )
    )

    start_robot_2_nav2_servers_after_robot_1 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_1_nav2_ready,
            on_exit=[
                *stagger_nodes(robot_2_nav2['servers']),
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_2_nav2_services_ready,
                    ],
                ),
            ],
        )
    )

    start_robot_2_nav2_manager_after_services = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_2_nav2_services_ready,
            on_exit=[
                robot_2_nav2['lifecycle_manager'],
                TimerAction(
                    period=0.75,
                    actions=[
                        robot_2_nav2_ready,
                    ],
                ),
            ],
        )
    )

    start_robot_3_nav2_servers_after_robot_2 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_2_nav2_ready,
            on_exit=[
                *stagger_nodes(robot_3_nav2['servers']),
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_3_nav2_services_ready,
                    ],
                ),
            ],
        )
    )

    start_robot_3_nav2_manager_after_services = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_3_nav2_services_ready,
            on_exit=[
                robot_3_nav2['lifecycle_manager'],
                TimerAction(
                    period=0.75,
                    actions=[
                        robot_3_nav2_ready,
                    ],
                ),
            ],
        )
    )

    start_human_nav2_servers_after_robot_3 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_3_nav2_ready,
            on_exit=[
                *stagger_nodes(
                    human_nav2['servers'],
                    step_sec=0.30,
                ),
                TimerAction(
                    period=0.10,
                    actions=[
                        human_nav2_services_ready,
                    ],
                ),
            ],
        )
    )

    start_human_nav2_manager_after_services = RegisterEventHandler(
        OnProcessExit(
            target_action=human_nav2_services_ready,
            on_exit=[
                human_nav2['lifecycle_manager'],
                TimerAction(
                    period=0.75,
                    actions=[
                        human_nav2_ready,
                    ],
                ),
            ],
        )
    )

    start_runtime_nodes_after_human_nav2 = RegisterEventHandler(
        OnProcessExit(
            target_action=human_nav2_ready,
            on_exit=[
                robot_2_entry_pace_proxy,
                robot_3_entry_pace_proxy,
                recovery_cmd_vel_gate_robot_1,
                recovery_cmd_vel_gate_robot_2,
                recovery_cmd_vel_gate_robot_3,

                # Stage-1 V3 isolated R1 formation server.
                robot_1_formation_controller_server,
                TimerAction(
                    period=0.75,
                    actions=[
                        robot_1_formation_lifecycle_manager,
                    ],
                ),
                formation_mux_robot_1,
                formation_mux_robot_2,
                formation_mux_robot_3,
                formation_follower_robot_1,
                formation_follower_robot_2,
                formation_follower_robot_3,
                shelf_escape_robot_1,
                shelf_escape_robot_2,
                shelf_escape_robot_3,
                multi_robot_nav2_goal_router,
                human_nav2['goal_bridge'],

                TimerAction(
                    period=0.25,
                    actions=[
                        wait_for_nav2_actions,
                    ],
                ),
            ],
        )
    )

    # V3_3_ROUTE_RUNTIME_START
    #
    # The action-ready process already proves that every required Nav2 action
    # server exists. Start the route manager directly. Do not start any
    # background ros2 CLI topic/node/action polling process.
    start_route_manager_after_nav2_actions = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2_actions,
            on_exit=[
                multi_robot_route_manager,
            ],
        )
    )

    # RVIZ_VISUALIZATION_START_V3_3
    #
    # Do not load RViz during AMCL seeding, trusted GT + LaserScan alignment,
    # or serial Nav2 lifecycle activation. Open it only after every required
    # Nav2 action server is available and the one-shot action gate has exited.
    start_rviz_after_nav2_actions = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2_actions,
            on_exit=[
                TimerAction(
                    period=1.50,
                    actions=[
                        rviz,
                    ],
                ),
            ],
        )
    )


    # FLEET_FOUNDATION_START_AFTER_GT_BOOTSTRAP_V6_10_1
    start_fleet_after_initial_gt_alignment = RegisterEventHandler(
        OnProcessExit(
            target_action=initial_gt_alignment_bootstrap,
            on_exit=[
                TimerAction(
                    period=0.75,
                    actions=[
                        fleet_foundation,
                    ],
                ),
            ],
        )
    )

    return LaunchDescription([
        predictive_formation_entry_manager,
        robot_1_entry_pace_proxy,
        start_fleet_after_initial_gt_alignment,
        # These must be processed before the included launch creates
        # the Gazebo server process.
        set_motion_lock_plugin_path,
        set_clone_resource_path,

        single_robot_bookstore_base,

        # These nodes are safe to start before Gazebo publishes data.
        extra_robot_bridge,
        robot_2_state_publisher,
        robot_3_state_publisher,
        robot_2_joint_state_publisher,
        robot_3_joint_state_publisher,
        robot_2_odom_tf,
        robot_3_odom_tf,

        # Register every event handler before starting its target process.
        spawn_robot_2_after_original,
        spawn_robot_3_after_robot_2,
        start_robot_readiness_after_robot_3,
        start_world_dependents_after_gazebo,
        start_amcl_after_prerequisites,
        start_robot_1_amcl_manager_after_services,
        start_robot_2_amcl_manager_after_robot_1,
        start_robot_3_amcl_manager_after_robot_2,
        start_initial_pose_after_robot_3_amcl,
        start_localization_owners_after_amcl_seed,
        start_robot_1_nav2_servers_after_localization,
        start_robot_1_nav2_manager_after_services,
        start_robot_2_nav2_servers_after_robot_1,
        start_robot_2_nav2_manager_after_services,
        start_robot_3_nav2_servers_after_robot_2,
        start_robot_3_nav2_manager_after_services,
        start_human_nav2_servers_after_robot_3,
        start_human_nav2_manager_after_services,
        start_runtime_nodes_after_human_nav2,
        start_route_manager_after_nav2_actions,
        start_rviz_after_nav2_actions,

        TimerAction(
            period=0.50,
            actions=[
                wait_for_gazebo_ready,
            ],
        ),
    ])
