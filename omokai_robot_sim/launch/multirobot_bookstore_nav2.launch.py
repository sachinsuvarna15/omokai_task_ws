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
    SetEnvironmentVariable,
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

    required_files = [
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

            wait "${p_map}"
            wait "${p_scan_2}"
            wait "${p_odom_2}"
            wait "${p_tf_2}"
            wait "${p_scan_3}"
            wait "${p_odom_3}"
            wait "${p_tf_3}"

            echo "[OK] Shared map, original robot and both clones are ready."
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

    # Wait until all AMCL lifecycle services exist before starting their
    # managers. This replaces the old 4-13 second stagger with a readiness
    # check that normally completes in well under a second.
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

    initial_pose_bootstrap = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set -e

            wait_active() {
                local node="$1"
                echo "[WAIT] ${node} active"

                until timeout 3s ros2 lifecycle get "${node}" 2>/dev/null \
                    | grep -q "active \[3\]"; do
                    sleep 0.20
                done

                echo "[OK] ${node} active"
            }

            wait_initialpose_subscriber() {
                local topic="$1"
                echo "[WAIT] subscriber on ${topic}"

                until timeout 2s ros2 topic info "${topic}" 2>/dev/null \
                    | grep -Eq "Subscription count: [1-9]"; do
                    sleep 0.20
                done

                echo "[OK] subscriber on ${topic}"
            }

            publish_pose() {
                local topic="$1"
                local x="$2"
                local y="$3"
                local qz="$4"
                local qw="$5"

                local msg="{header: {frame_id: map}, pose: {pose: {position: {x: ${x}, y: ${y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: ${qz}, w: ${qw}}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}"

                echo "[INIT] ${topic}: x=${x}, y=${y}"

                # RELIABLE_INITIALPOSE_BURST_V1
                # Allow the DDS connection to finish settling.
                sleep 0.50

                local attempt

                for attempt in 1 2 3; do
                    echo "[INIT] ${topic}: publication ${attempt}/3"

                    ros2 topic pub --once "${topic}" \
                        geometry_msgs/msg/PoseWithCovarianceStamped \
                        "${msg}" > /dev/null

                    sleep 0.35
                done
            }

            wait_active /robot_1/amcl &
            p_active_1=$!

            wait_active /omokai_tb3_rgbd1/amcl &
            p_active_2=$!

            wait_active /omokai_tb3_rgbd2/amcl &
            p_active_3=$!

            wait "${p_active_1}"
            wait "${p_active_2}"
            wait "${p_active_3}"

            wait_initialpose_subscriber /robot_1/initialpose &
            p_sub_1=$!

            wait_initialpose_subscriber \
                /omokai_tb3_rgbd1/initialpose &
            p_sub_2=$!

            wait_initialpose_subscriber \
                /omokai_tb3_rgbd2/initialpose &
            p_sub_3=$!

            wait "${p_sub_1}"
            wait "${p_sub_2}"
            wait "${p_sub_3}"

            publish_pose \
                /robot_1/initialpose \
                -2.464 \
                6.774 \
                -0.725664721743 \
                0.688048480572 &
            p_pose_1=$!

            publish_pose \
                /omokai_tb3_rgbd1/initialpose \
                -1.6569501876831055 \
                6.801538944244385 \
                -0.706825181105 \
                0.707388269167 &
            p_pose_2=$!

            publish_pose \
                /omokai_tb3_rgbd2/initialpose \
                -3.2569501876831055 \
                6.801538944244385 \
                -0.706825181105 \
                0.707388269167 &
            p_pose_3=$!

            wait "${p_pose_1}"
            wait "${p_pose_2}"
            wait "${p_pose_3}"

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

                until timeout 2s ros2 run tf2_ros tf2_echo \
                    "${parent}" "${child}" 2>/dev/null \
                    | grep -q "Translation:"; do
                    sleep 0.20
                done

                echo "[OK] TF ${parent} -> ${child}"
            }

            wait_tf map odom &
            p_tf_1=$!

            wait_tf map omokai_tb3_rgbd1/odom &
            p_tf_2=$!

            wait_tf map omokai_tb3_rgbd2/odom &
            p_tf_3=$!

            wait "${p_tf_1}"
            wait "${p_tf_2}"
            wait "${p_tf_3}"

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

    human_nav2 = make_human_nav2_stack(
        params_file=human_nav2_params,
        behavior_tree_file=human_bt_xml,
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
            'max_input_rate_hz': 5,
            'publish_rate_hz': 5.0,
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

    # PARALLEL_ONE_SHOT_GT_BOOTSTRAP
    # Start all three initial GT alignments together and exit promptly. This
    # process never waits/retries for 150 seconds and therefore cannot keep
    # serially retriggering recovery after normal navigation has begun.
    initial_gt_alignment_bootstrap = ExecuteProcess(
        cmd=[
            'bash',
            '-lc',
            r'''
            set +e

            wait_service() {
                local service="$1"
                local deadline=$((SECONDS + 45))
                while (( SECONDS < deadline )); do
                    if timeout 3s ros2 service type "${service}" 2>/dev/null \
                        | grep -qx 'std_srvs/srv/Trigger'; then
                        return 0
                    fi
                    sleep 1
                done
                return 1
            }

            # BOOTSTRAP_FRESH_ODOM_SCAN_V1
            # A localization service being available does not mean its
            # subscriptions have already received fresh odometry and scan
            # samples. Require three newly received volatile samples before
            # triggering the no-spin GT alignment.
            wait_fresh_stream() {
                local topic="$1"
                local label="$2"
                local deadline=$((SECONDS + 30))
                local consecutive=0

                echo "[BOOTSTRAP WAIT] ${label}: ${topic}"

                while (( SECONDS < deadline )); do
                    if timeout 4s ros2 topic echo \
                        "${topic}" --once >/dev/null 2>&1; then
                        consecutive=$((consecutive + 1))

                        if (( consecutive >= 3 )); then
                            echo "[BOOTSTRAP OK] ${label}: 3 fresh samples received"
                            return 0
                        fi
                    else
                        consecutive=0
                    fi

                    sleep 0.20
                done

                echo "[BOOTSTRAP ERROR] ${label} did not become fresh: ${topic}"
                return 1
            }

            wait_localization_ready() {
                local ready_topic="$1"
                local deadline=$((SECONDS + 35))

                while (( SECONDS < deadline )); do
                    if timeout 3s ros2 topic echo \
                        "${ready_topic}" --once \
                        --qos-durability transient_local 2>/dev/null \
                        | grep -q 'data: true'; then
                        return 0
                    fi

                    sleep 0.50
                done

                return 1
            }

            trigger_robot() {
                local robot="$1"
                local service="/omokai/${robot}/localization/set_2d_pose_from_gt"
                local ready_topic="/omokai/${robot}/localization/ready"
                local odom_topic=""
                local scan_topic=""

                case "${robot}" in
                    robot_1)
                        odom_topic="/odom"
                        scan_topic="/scan"
                        ;;
                    robot_2)
                        odom_topic="/omokai_tb3_rgbd1/odom"
                        scan_topic="/omokai_tb3_rgbd1/scan"
                        ;;
                    robot_3)
                        odom_topic="/omokai_tb3_rgbd2/odom"
                        scan_topic="/omokai_tb3_rgbd2/scan"
                        ;;
                    *)
                        echo "[BOOTSTRAP ERROR] Unknown robot: ${robot}"
                        return 1
                        ;;
                esac

                if timeout 2s ros2 topic echo "${ready_topic}" --once \
                    --qos-durability transient_local 2>/dev/null \
                    | grep -q 'data: true'; then
                    echo "[BOOTSTRAP] ${robot} already READY; skipping."
                    return 0
                fi

                if ! wait_service "${service}"; then
                    echo "[BOOTSTRAP ERROR] service unavailable for ${robot}"
                    return 1
                fi

                if ! wait_fresh_stream "${odom_topic}" "${robot} odom"; then
                    return 1
                fi

                if ! wait_fresh_stream "${scan_topic}" "${robot} scan"; then
                    return 1
                fi

                # Give TF one short interval to include the timestamps of the
                # fresh scan samples before localization validation starts.
                sleep 0.75

                local attempt

                for attempt in 1 2; do
                    echo "[BOOTSTRAP ALIGN] ${robot}: direct no-spin GT alignment attempt ${attempt}/2"

                    timeout 12s ros2 service call \
                        "${service}" std_srvs/srv/Trigger "{}" || true

                    if wait_localization_ready "${ready_topic}"; then
                        echo "[BOOTSTRAP READY] ${robot}"
                        return 0
                    fi

                    echo "[BOOTSTRAP RETRY] ${robot} did not become localization-ready"

                    if (( attempt < 2 )); then
                        wait_fresh_stream "${odom_topic}" "${robot} odom retry" \
                            || return 1
                        wait_fresh_stream "${scan_topic}" "${robot} scan retry" \
                            || return 1
                        sleep 0.75
                    fi
                done

                echo "[BOOTSTRAP ERROR] ${robot} localization failed after 2 attempts"
                return 1
            }

            echo "[BOOTSTRAP] Triggering robot_1, robot_2 and robot_3 in parallel."
            trigger_robot robot_1 & pid1=$!
            trigger_robot robot_2 & pid2=$!
            trigger_robot robot_3 & pid3=$!

            wait "${pid1}" || true
            wait "${pid2}" || true
            wait "${pid3}" || true
            echo "[DONE] Parallel one-shot GT bootstrap requests finished."
            ''',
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
    recovery_cmd_vel_gate_robot_1 = Node(
        package='omokai_navigation',
        executable='recovery_cmd_vel_gate',
        name='recovery_cmd_vel_gate_robot_1',
        output='screen',
        parameters=[{
            'input_topic': '/robot_1/cmd_vel_collision_checked',
            'output_topic': '/cmd_vel',
            'localization_state_topic':
                '/omokai/robot_1/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
            'navigation_status_topic':
                '/omokai/navigation/robot_1/status',
            'physical_stability_ready_topic':
                '/omokai/robot_1/physical_stability/ready',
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
                '/omokai_tb3_rgbd1/cmd_vel_collision_checked',
            'output_topic': '/omokai_tb3_rgbd1/cmd_vel',
            'localization_state_topic':
                '/omokai/robot_2/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
            'navigation_status_topic':
                '/omokai/navigation/robot_2/status',
            'physical_stability_ready_topic':
                '/omokai/robot_2/physical_stability/ready',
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
                '/omokai_tb3_rgbd2/cmd_vel_collision_checked',
            'output_topic': '/omokai_tb3_rgbd2/cmd_vel',
            'localization_state_topic':
                '/omokai/robot_3/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
            'navigation_status_topic':
                '/omokai/navigation/robot_3/status',
            'physical_stability_ready_topic':
                '/omokai/robot_3/physical_stability/ready',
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

    # SAFE_SHELF_ESCAPE_ALL_ROBOTS
    # Explicit bounded reverse recovery for a robot already trapped inside
    # the normal Collision Monitor approach polygon. The final velocity gate
    # permits this override only while localization is accepted and navigation
    # is in a terminal state.
    shelf_escape_robot_1 = Node(
        package='omokai_navigation',
        executable='safe_shelf_escape',
        name='safe_shelf_escape_robot_1',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'localization_state_topic':
                '/omokai/robot_1/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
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
            'max_reverse_distance_m': 0.20,
            # AUTOMATIC_SAFE_SHELF_ESCAPE_LAUNCH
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
            'scan_topic': '/omokai_tb3_rgbd1/scan',
            'odom_topic': '/omokai_tb3_rgbd1/odom',
            'localization_state_topic':
                '/omokai/robot_2/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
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
            'max_reverse_distance_m': 0.20,
            # AUTOMATIC_SAFE_SHELF_ESCAPE_LAUNCH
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
            'scan_topic': '/omokai_tb3_rgbd2/scan',
            'odom_topic': '/omokai_tb3_rgbd2/odom',
            'localization_state_topic':
                '/omokai/robot_3/localization/state',
            # PHYSICAL_STABILITY_READY_TOPICS_V1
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
            'max_reverse_distance_m': 0.20,
            # AUTOMATIC_SAFE_SHELF_ESCAPE_LAUNCH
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

    multi_robot_nav2_goal_router = Node(
        package='omokai_navigation',
        executable='multi_robot_nav2_goal_router',
        name='multi_robot_nav2_goal_router',
        output='screen',
        emulate_tty=True,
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

                'auto_shelf_escape_enabled': True,
                'auto_shelf_escape_max_attempts': 3,
                'auto_shelf_escape_timeout_wall_sec': 30.0,
                'auto_shelf_escape_clear_timeout_wall_sec': 2.0,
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
        arguments=[
            '-d',
            rviz_config,
        ],
        # Visualization only. Multi-robot goal selection is
        # handled by the agent navigation manager.
    )

    # ============================================================
    # EVENT-DRIVEN FAST STARTUP
    #
    # Independent ROS nodes start immediately and safely wait for their
    # inputs. The original robot is verified before either clone spawns.
    # RViz starts only after all Nav2 action servers are ready. Fixed
    # startup delays are replaced by process/topic/service/TF gates.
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

    start_amcl_managers_after_services = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_amcl_services,
            on_exit=[
                robot_1_localization_lifecycle_manager,
                robot_2_localization_lifecycle_manager,
                robot_3_localization_lifecycle_manager,

                # This process waits for all three AMCL nodes to become
                # active, so it is safe to start immediately with managers.
                TimerAction(
                    period=0.10,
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

    # Start complete Nav2 stacks one at a time. This is event-driven rather
    # than delay-driven: the next stack starts immediately when the previous
    # stack has reached ACTIVE and both costmap publishers exist.
    #
    # This avoids simultaneous lifecycle configure calls competing under
    # Gazebo/MPPI load, which previously left robot 3 stuck while configuring
    # smoother_server.
    start_robot_1_nav2_after_localization = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_localization_ready,
            on_exit=[
                *robot_1_nav2,
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_1_nav2_ready,
                    ],
                ),
            ],
        )
    )

    start_robot_2_nav2_after_robot_1 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_1_nav2_ready,
            on_exit=[
                *robot_2_nav2,
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_2_nav2_ready,
                    ],
                ),
            ],
        )
    )

    start_robot_3_nav2_after_robot_2 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_2_nav2_ready,
            on_exit=[
                *robot_3_nav2,
                TimerAction(
                    period=0.10,
                    actions=[
                        robot_3_nav2_ready,
                    ],
                ),
            ],
        )
    )

    start_human_nav2_after_robot_3 = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_3_nav2_ready,
            on_exit=[
                *human_nav2['servers'],
                human_nav2['lifecycle_manager'],
                TimerAction(
                    period=0.10,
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
                recovery_cmd_vel_gate_robot_1,
                recovery_cmd_vel_gate_robot_2,
                recovery_cmd_vel_gate_robot_3,
                shelf_escape_robot_1,
                shelf_escape_robot_2,
                shelf_escape_robot_3,
                multi_robot_nav2_goal_router,
                human_nav2['goal_bridge'],

                TimerAction(
                    period=0.10,
                    actions=[
                        wait_for_nav2_actions,
                    ],
                ),
            ],
        )
    )

    start_supervisors_after_nav2 = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2_actions,
            on_exit=[
                robot_1_localization_supervisor,
                robot_2_localization_supervisor,
                robot_3_localization_supervisor,

                # PHYSICAL_STABILITY_SUPERVISOR_START_V1
                physical_stability_supervisor,

                # MULTI_ROBOT_ROUTE_MANAGER_PHASE1_V1_START
                # wait_for_nav2_actions guarantees that the shared front
                # router action is available before this manager starts.
                multi_robot_route_manager,

                # The bootstrap itself waits for supervisor services and
                # triggers all three robots in parallel.
                TimerAction(
                    period=0.25,
                    actions=[
                        initial_gt_alignment_bootstrap,
                    ],
                ),
            ],
        )
    )

    # Open RViz only after lifecycle ACTIVE checks, costmap publisher checks,
    # and action-server checks have all passed.
    start_rviz_after_nav2_ready = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2_actions,
            on_exit=[
                rviz,
            ],
        )
    )


    return LaunchDescription([
        # This must be processed before the included launch creates
        # the Gazebo server process.
        set_motion_lock_plugin_path,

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
        start_amcl_managers_after_services,
        start_localization_check_after_initial_pose,
        start_robot_1_nav2_after_localization,
        start_robot_2_nav2_after_robot_1,
        start_robot_3_nav2_after_robot_2,
        start_human_nav2_after_robot_3,
        start_runtime_nodes_after_human_nav2,
        start_supervisors_after_nav2,
        start_rviz_after_nav2_ready,

        TimerAction(
            period=0.50,
            actions=[
                wait_for_gazebo_ready,
            ],
        ),
    ])
