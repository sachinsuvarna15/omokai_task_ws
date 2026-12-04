# OMOKAI STRICT GITHUB F2 TRIAL
#
# NORMAL SOURCE IS NOT MODIFIED.
#
# Permanently disabled in this TRIAL launch:
#   2x formation_follower
#   2x formation_cmd_status_mux
#   1x multi_robot_nav2_goal_router
#
# column_formation_coordinator is started normally,
# then terminated once after startup because it does not respawn.
#

from launch.conditions import IfCondition
import os
import re
import shutil
from pathlib import Path
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def find_working_single_robot_bookstore_launch(launch_dir: str) -> str:
    preferred_names = ['single_robot_bookstore.launch.py']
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
            text = path.read_text(encoding='utf-8', errors='ignore')
        except OSError:
            continue
        required_markers = ['bookstore_bridge.launch.py', 'spawn_bookstore_objects.launch.py', 'spawn_omokai_tb3_rgbd']
        if all((marker in text for marker in required_markers)):
            matches.append(str(path))
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        raise RuntimeError('More than one launch file looks like the working single-robot Bookstore launch. Matches:\n  - ' + '\n  - '.join(matches) + '\nRename the intended base launch to "single_robot_bookstore.launch.py" so this launch can select it unambiguously.')
    raise RuntimeError(f'Could not find the working single-robot Bookstore launch in: {launch_dir}\nExpected a file containing:\n  bookstore_bridge.launch.py\n  spawn_bookstore_objects.launch.py\n  spawn_omokai_tb3_rgbd\nOr rename that working launch to:\n  single_robot_bookstore.launch.py')

def _prefix_topic_value(topic: str, robot_name: str) -> str:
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

def _prefix_frame_value(frame: str, robot_name: str) -> str:
    frame = (frame or '').strip()
    if not frame:
        return frame
    if frame.startswith(f'{robot_name}/'):
        return frame
    return f'{robot_name}/{frame.lstrip('/')}'

def _replace_tag_values_preserving_text(sdf_text: str, tag_name: str, transform) -> tuple[str, int]:
    pattern = re.compile(f'(<{tag_name}\\b[^>]*>)(.*?)(</{tag_name}>)', re.DOTALL)
    count = 0

    def replace_match(match):
        nonlocal count
        original_value = match.group(2)
        stripped_value = original_value.strip()
        if not stripped_value:
            return match.group(0)
        transformed = transform(stripped_value)
        leading_len = len(original_value) - len(original_value.lstrip())
        trailing_len = len(original_value) - len(original_value.rstrip())
        leading = original_value[:leading_len]
        trailing = original_value[len(original_value) - trailing_len:] if trailing_len > 0 else ''
        count += 1
        return match.group(1) + leading + transformed + trailing + match.group(3)
    return (pattern.sub(replace_match, sdf_text), count)

def _patch_diff_drive_plugin_preserving_text(sdf_text: str, robot_name: str) -> str:
    plugin_pattern = re.compile('<plugin\\b[^>]*>.*?</plugin>', re.DOTALL | re.IGNORECASE)
    for match in plugin_pattern.finditer(sdf_text):
        plugin_block = match.group(0)
        lower_block = plugin_block.lower()
        is_diff_drive = any((marker in lower_block for marker in ('diffdrive', 'diff_drive', 'diff-drive')))
        if not is_diff_drive:
            continue
        topic_pattern = re.compile('(<topic\\b[^>]*>)(.*?)(</topic>)', re.DOTALL | re.IGNORECASE)
        if topic_pattern.search(plugin_block):
            plugin_block = topic_pattern.sub(lambda m: m.group(1) + f'{robot_name}/cmd_vel' + m.group(3), plugin_block, count=1)
        else:
            plugin_block = plugin_block.replace('</plugin>', f'  <topic>{robot_name}/cmd_vel</topic>\n</plugin>', 1)
        odom_pattern = re.compile('(<odom_topic\\b[^>]*>)(.*?)(</odom_topic>)', re.DOTALL | re.IGNORECASE)
        if odom_pattern.search(plugin_block):
            plugin_block = odom_pattern.sub(lambda m: m.group(1) + f'{robot_name}/odom' + m.group(3), plugin_block, count=1)
        else:
            plugin_block = plugin_block.replace('</plugin>', f'  <odom_topic>{robot_name}/odom</odom_topic>\n</plugin>', 1)
        return sdf_text[:match.start()] + plugin_block + sdf_text[match.end():]
    raise RuntimeError('Could not find the Gazebo DiffDrive plugin in the original robot SDF.')

def _disable_camera_sensors_for_mapping(sdf_text: str) -> str:
    """Disable RGB / RGB-D camera sensors in mapping-only robot clones."""
    sensor_pattern = re.compile('<sensor\\b[^>]*\\btype\\s*=\\s*["\\\'](?:camera|depth_camera|rgbd_camera|wideanglecamera)["\\\'][^>]*>.*?</sensor>', re.DOTALL | re.IGNORECASE)

    def patch_sensor(match):
        block = match.group(0)
        always_on_pattern = re.compile('<always_on\\b[^>]*>.*?</always_on>', re.DOTALL | re.IGNORECASE)
        update_rate_pattern = re.compile('<update_rate\\b[^>]*>.*?</update_rate>', re.DOTALL | re.IGNORECASE)
        if always_on_pattern.search(block):
            block = always_on_pattern.sub('<always_on>false</always_on>', block, count=1)
        else:
            block = block.replace('>', '>\n      <always_on>false</always_on>', 1)
        if update_rate_pattern.search(block):
            block = update_rate_pattern.sub('<update_rate>0.0</update_rate>', block, count=1)
        else:
            block = block.replace('>', '>\n      <update_rate>0.0</update_rate>', 1)
        return block
    return sensor_pattern.sub(patch_sensor, sdf_text)

def create_exact_robot_model_clone(source_model_dir: str, clone_root_dir: str, robot_name: str) -> str:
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
        raise RuntimeError(f'Working main robot model directory not found: {source_model_dir}')
    if target_dir.exists():
        shutil.rmtree(target_dir)

    def link_or_copy(source: str, destination: str):
        try:
            os.link(source, destination)
            return destination
        except OSError:
            return shutil.copy2(source, destination)
    shutil.copytree(source_dir, target_dir, symlinks=True, copy_function=link_or_copy)
    source_sdf = source_dir / 'model.sdf'
    target_sdf = target_dir / 'model.sdf'
    if not source_sdf.is_file():
        raise RuntimeError(f'Original model.sdf not found: {source_sdf}')
    sdf_text = source_sdf.read_text(encoding='utf-8')
    sdf_text = _disable_camera_sensors_for_mapping(sdf_text)
    model_pattern = re.compile('(<model\\b[^>]*\\bname\\s*=\\s*["\\\'])([^"\\\']+)(["\\\'])', re.IGNORECASE)
    sdf_text, model_name_changes = model_pattern.subn(lambda m: m.group(1) + robot_name + m.group(3), sdf_text, count=1)
    if model_name_changes != 1:
        raise RuntimeError(f'Could not uniquely replace model name for {robot_name}.')
    topic_tags = ('topic', 'odom_topic', 'odometry_topic', 'command_topic', 'cmd_vel_topic', 'camera_info_topic', 'image_topic', 'depth_topic', 'point_cloud_topic', 'joint_state_topic', 'tf_topic')
    frame_tags = ('gz_frame_id', 'frame_id', 'child_frame_id', 'odom_frame', 'odometry_frame', 'base_frame', 'robot_base_frame')
    topic_change_count = 0
    frame_change_count = 0
    for tag_name in topic_tags:
        sdf_text, count = _replace_tag_values_preserving_text(sdf_text=sdf_text, tag_name=tag_name, transform=lambda value, rn=robot_name: _prefix_topic_value(value, rn))
        topic_change_count += count
    for tag_name in frame_tags:
        sdf_text, count = _replace_tag_values_preserving_text(sdf_text=sdf_text, tag_name=tag_name, transform=lambda value, rn=robot_name: _prefix_frame_value(value, rn))
        frame_change_count += count
    sdf_text = _patch_diff_drive_plugin_preserving_text(sdf_text=sdf_text, robot_name=robot_name)
    source_model_uri = 'model://omokai_tb3_rgbd/'
    clone_file_uri = f'file://{target_dir.as_posix()}/'
    model_uri_replacements = sdf_text.count(source_model_uri)
    sdf_text = sdf_text.replace(source_model_uri, clone_file_uri)
    if model_uri_replacements < 1:
        raise RuntimeError(f'No visual mesh URI using {source_model_uri} was found while building {robot_name}. Refusing to spawn a clone whose visual assets cannot be verified.')
    visual_count = len(re.findall('<visual\\b', sdf_text, re.IGNORECASE))
    if visual_count < 3:
        raise RuntimeError(f'Clone {robot_name} contains only {visual_count} visual blocks; the robot would be physically present but not fully visible.')
    clone_file_uris = re.findall('<uri>\\s*file://(.*?)\\s*</uri>', sdf_text, re.IGNORECASE | re.DOTALL)
    missing_clone_assets = [uri.strip() for uri in clone_file_uris if '/meshes/' in uri and (not Path(uri.strip()).is_file())]
    if missing_clone_assets:
        raise RuntimeError(f'Clone {robot_name} has missing visual mesh files:\n  - ' + '\n  - '.join(missing_clone_assets))
    if topic_change_count < 2:
        raise RuntimeError(f'Only {topic_change_count} topic fields were found for {robot_name}.')
    if frame_change_count < 1:
        raise RuntimeError(f'No frame metadata was found for {robot_name}.')
    if target_sdf.exists():
        target_sdf.unlink()
    target_sdf.write_text(sdf_text, encoding='utf-8')
    target_config = target_dir / 'model.config'
    if target_config.is_file():
        config_text = target_config.read_text(encoding='utf-8', errors='ignore')
        config_text, config_name_changes = re.subn('(<name>).*?(</name>)', lambda match: match.group(1) + robot_name + match.group(2), config_text, count=1, flags=re.DOTALL)
        if config_name_changes == 1:
            target_config.unlink()
            target_config.write_text(config_text, encoding='utf-8')
    return str(target_sdf)

def make_amcl_stack(namespace: str, params_file: str):
    """
    Create one AMCL node and one localization lifecycle manager.

    The two launch actions are returned separately so that AMCL can
    start before its manager. Both processes are respawn-enabled.
    """
    amcl = Node(package='nav2_amcl', executable='amcl', namespace=namespace, name='amcl', output='screen', parameters=[params_file], remappings=[('/tf', '/tf'), ('/tf_static', '/tf_static'), ('map', '/map')], respawn=True, respawn_delay=2.0)
    localization_lifecycle_manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', namespace=namespace, name='lifecycle_manager_localization', output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 20.0, 'attempt_respawn_reconnection': True, 'bond_respawn_max_duration': 30.0, 'node_names': ['amcl']}], respawn=True, respawn_delay=2.0)
    return (amcl, localization_lifecycle_manager)

def make_nav2_stack(namespace: str, params_file: str, use_formation_mux: bool=False):
    """Create one complete namespaced Nav2 stack; V7.1 only isolates R2/R3 command ownership outside Nav2."""
    tf_remappings = [('/tf', '/tf'), ('/tf_static', '/tf_static')]
    common = {'namespace': namespace, 'output': 'screen', 'parameters': [params_file]}
    nav2_raw_command_topic = 'cmd_vel_nav2_raw' if use_formation_mux else 'cmd_vel_nav'
    controller_server = Node(package='nav2_controller', executable='controller_server', name='controller_server', remappings=tf_remappings + [('cmd_vel', nav2_raw_command_topic)], **common)
    smoother_server = Node(package='nav2_smoother', executable='smoother_server', name='smoother_server', remappings=tf_remappings, **common)
    planner_server = Node(package='nav2_planner', executable='planner_server', name='planner_server', remappings=tf_remappings, **common)
    behavior_server = Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', remappings=tf_remappings + [('cmd_vel', nav2_raw_command_topic)], **common)
    bt_navigator = Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', remappings=tf_remappings, **common)
    waypoint_follower = Node(package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower', remappings=tf_remappings, **common)
    velocity_smoother = Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother', remappings=tf_remappings + [('cmd_vel', 'cmd_vel_nav')], **common)
    collision_monitor = Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor', remappings=tf_remappings, **common)
    lifecycle_manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', namespace=namespace, name='lifecycle_manager_navigation', output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 20.0, 'node_names': ['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor']}])
    servers = [controller_server, smoother_server, planner_server, behavior_server, bt_navigator, waypoint_follower, velocity_smoother, collision_monitor]
    return {'servers': servers, 'lifecycle_manager': lifecycle_manager, 'node_names': ['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor']}

def stagger_nodes(nodes, step_sec: float=0.35):
    """Start one process at a time to avoid a DDS/service creation burst."""
    actions = []
    for index, node in enumerate(nodes):
        if index == 0:
            actions.append(node)
        else:
            actions.append(TimerAction(period=index * step_sec, actions=[node]))
    return actions

def make_nav2_service_gate(namespace: str, node_names: list[str], settle_sec: float=1.5):
    """
    Wait for every lifecycle service before starting LifecycleManager.

    The lifecycle manager is deliberately not launched together with its managed
    nodes. Under the three-robot Gazebo/MPPI load, a get_state request could race
    service creation and abort the entire stack.
    """
    namespace = namespace.strip('/')
    expected_services = '\n'.join((service for node_name in node_names for service in (f'/{namespace}/{node_name}/get_state', f'/{namespace}/{node_name}/change_state')))
    script = f"""\n        set -e\n\n        EXPECTED='\n{expected_services}\n        '\n\n        echo "[WAIT] /{namespace} Nav2 lifecycle services"\n\n        warning_deadline=$((SECONDS + 90))\n\n        while true; do\n            AVAILABLE="$(\n                timeout 8s ros2 service list 2>/dev/null || true\n            )"\n\n            READY=true\n\n            for SERVICE in ${{EXPECTED}}; do\n                if ! grep -Fxq "${{SERVICE}}" <<< "${{AVAILABLE}}"; then\n                    READY=false\n                    break\n                fi\n            done\n\n            if ${{READY}}; then\n                echo "[OK] /{namespace} all lifecycle services exist"\n                sleep {settle_sec:.2f}\n                echo "[OK] /{namespace} lifecycle services settled"\n                exit 0\n            fi\n\n            if (( SECONDS >= warning_deadline )); then\n                echo "[WARN] /{namespace} still waiting for lifecycle services"\n                warning_deadline=$((SECONDS + 90))\n            fi\n\n            sleep 0.25\n        done\n    """
    return ExecuteProcess(cmd=['bash', '-lc', script], output='screen')

def make_nav2_ready_gate(namespace: str, node_names: list[str]):
    """
    Wait until one complete Nav2 stack is genuinely ACTIVE.

    Readiness checks are deliberately sequential and low-load.
    The next stack still starts only after the current stack is
    active and both costmap publishers exist.
    """
    namespace = namespace.strip('/')
    lifecycle_nodes = '\n'.join((f'/{namespace}/{node_name}' for node_name in node_names))
    costmap_topics = '\n'.join([f'/{namespace}/global_costmap/costmap', f'/{namespace}/local_costmap/costmap'])
    script = f"""\n        set -e\n\n        NODES='\n{lifecycle_nodes}\n        '\n\n        COSTMAP_TOPICS='\n{costmap_topics}\n        '\n\n        echo "[WAIT] /{namespace} Nav2 lifecycle nodes ACTIVE"\n\n        wait_lifecycle_node() {{\n            local node="$1"\n            local state=""\n\n            echo "[WAIT] ${{node}} active"\n\n            while true; do\n                state="$(\n                    timeout 6s                     ros2 lifecycle get "${{node}}"                     2>/dev/null                     || true\n                )"\n\n                if grep -Fq 'active [3]' <<< "${{state}}"; then\n                    echo "[OK] ${{node}} active"\n                    return 0\n                fi\n\n                sleep 0.25\n            done\n        }}\n\n        # Check one node at a time. A confirmed node is never\n        # queried again during this startup gate.\n        for NODE in ${{NODES}}; do\n            wait_lifecycle_node "${{NODE}}"\n        done\n\n        echo "[WAIT] /{namespace} costmap publishers"\n\n        for TOPIC in ${{COSTMAP_TOPICS}}; do\n            echo "[WAIT] publisher on ${{TOPIC}}"\n\n            while true; do\n                INFO="$(\n                    timeout 6s                     ros2 topic info "${{TOPIC}}"                     2>/dev/null                     || true\n                )"\n\n                if grep -Eq                     'Publisher count: [1-9]'                     <<< "${{INFO}}"; then\n\n                    echo "[OK] publisher on ${{TOPIC}}"\n                    break\n                fi\n\n                sleep 0.25\n            done\n        done\n\n        echo "[OK] /{namespace} Nav2 ACTIVE; global and local costmaps publish."\n    """
    return ExecuteProcess(cmd=['bash', '-lc', script], output='screen')

def make_human_nav2_stack(params_file: str, behavior_tree_file: str):
    """Create the same human Nav2 pipeline used by the single-robot launch."""
    namespace = 'human_nav2'
    actor_odom = Node(package='omokai_navigation', executable='human_actor_odom_publisher', name='human_actor_odom_publisher', output='screen', parameters=[{'use_sim_time': True}])
    planner_server = Node(package='nav2_planner', executable='planner_server', namespace=namespace, name='planner_server', output='screen', parameters=[params_file])
    smoother_server = Node(package='nav2_smoother', executable='smoother_server', namespace=namespace, name='smoother_server', output='screen', parameters=[params_file])
    controller_server = Node(package='nav2_controller', executable='controller_server', namespace=namespace, name='controller_server', output='screen', parameters=[params_file], remappings=[('cmd_vel', 'cmd_vel_nav')])
    bt_navigator = Node(package='nav2_bt_navigator', executable='bt_navigator', namespace=namespace, name='bt_navigator', output='screen', parameters=[params_file, {'default_nav_to_pose_bt_xml': behavior_tree_file}])
    velocity_smoother = Node(package='nav2_velocity_smoother', executable='velocity_smoother', namespace=namespace, name='velocity_smoother', output='screen', parameters=[params_file], remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', '/human_actor/cmd_vel')])
    lifecycle_manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', namespace=namespace, name='lifecycle_manager_navigation', output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 20.0, 'node_names': ['planner_server', 'smoother_server', 'controller_server', 'bt_navigator', 'velocity_smoother']}])
    goal_bridge = Node(package='omokai_navigation', executable='human_nav2_goal_bridge', name='human_nav2_goal_bridge', output='screen', emulate_tty=True, parameters=[{'use_sim_time': True}], respawn=True, respawn_delay=2.0)
    return {'actor_odom': actor_odom, 'servers': [planner_server, smoother_server, controller_server, bt_navigator, velocity_smoother], 'lifecycle_manager': lifecycle_manager, 'goal_bridge': goal_bridge}

def make_localization_supervisor(robot_id: str, namespace: str, scan_topic: str, odom_topic: str, base_frame: str, ground_truth_topic: str):
    """Create one isolated GT-fallback and scan-alignment supervisor."""
    nav_prefix = f'/{namespace}'
    localization_prefix = f'/omokai/{robot_id}/localization'
    return Node(package='omokai_navigation', executable='robot_localization_recovery_supervisor', namespace=namespace, name='localization_recovery_supervisor', output='screen', emulate_tty=True, parameters=[{'use_sim_time': True, 'check_rate_hz': 5.0, 'healthy_scan_score_rate_hz': 2.0, 'recovery_scan_score_rate_hz': 5.0, 'diagnostic_publish_rate_hz': 0.5, 'healthy_particle_process_rate_hz': 1.0, 'recovery_particle_process_rate_hz': 5.0, 'scan_monitor_active_only': True, 'active_scan_max_beams': 36, 'idle_control_work_rate_hz': 1.0, 'idle_particle_processing_enabled': False, 'settle_delay_sec': 1.0, 'stable_checks_required': 5, 'post_stop_settle_delay_sec': 1.5, 'stop_linear_velocity_max': 0.03, 'stop_angular_velocity_max': 0.03, 'stop_checks_required': 3, 'stop_timeout_sec': 5.0, 'max_spin_goal_attempts': 5, 'spin_retry_delay_sec': 1.0, 'max_global_recovery_attempts': 1, 'global_reinit_settle_delay_sec': 1.0, 'global_retry_delay_sec': 1.0, 'auto_global_after_manual_failure': False, 'auto_health_monitor_enabled': False, 'auto_health_bad_checks_required': 5, 'auto_health_failure_duration_sec': 20.0, 'auto_health_cooldown_sec': 10.0, 'auto_health_scan_match_ratio_min': 0.7, 'auto_health_scan_mean_obstacle_distance_max': 0.15, 'auto_health_scan_only_amcl_position_std_min': 0.2, 'auto_health_scan_only_amcl_yaw_std_min': 0.15, 'auto_health_scan_only_particle_position_spread_min': 0.4, 'auto_health_scan_only_particle_yaw_spread_min': 0.4, 'auto_health_scan_only_max_angular_speed': 0.2, 'auto_health_gt_position_error_max': 0.8, 'auto_health_gt_yaw_error_max': 0.2, 'auto_health_gt_position_recovery_max': 0.4, 'auto_health_gt_yaw_recovery_max': 0.1, 'auto_health_use_ground_truth_when_available': True, 'auto_health_log_interval_sec': 2.0, 'navigation_scan_guard_enabled': True, 'navigation_scan_guard_match_ratio_min': 0.55, 'navigation_scan_guard_mean_distance_max': 0.2, 'navigation_scan_guard_grace_sec': 10.0, 'navigation_scan_guard_bad_checks_required': 1, 'navigation_scan_guard_max_angular_speed': 100.0, 'navigation_scan_guard_log_interval_sec': 1.0, 'mission_active_false_grace_sec': 3.0, 'cancel_navigation_before_recovery': True, 'resume_navigation_after_recovery': False, 'navigate_to_pose_action_name': f'{nav_prefix}/navigate_to_pose', 'navigation_plan_topic': f'{nav_prefix}/plan', 'navigation_smoothed_plan_topic': f'{nav_prefix}/plan_smoothed', 'navigation_goal_pose_topic': f'{nav_prefix}/goal_pose', 'navigation_goal_capture_timeout_sec': 2.0, 'navigation_cancel_timeout_sec': 5.0, 'navigation_resume_max_attempts': 3, 'navigation_resume_retry_delay_sec': 1.0, 'abort_recovery_enabled': False, 'abort_health_bad_checks_required': 3, 'abort_health_good_checks_required': 3, 'abort_health_check_timeout_sec': 4.0, 'enable_gt_fallback': True, 'gt_fallback_wait_timeout_sec': 10.0, 'gt_fallback_settle_delay_sec': 0.2, 'gt_fallback_alignment_timeout_sec': 20.0, 'gt_fallback_alignment_checks_required': 1, 'gt_fallback_scan_match_ratio_min': 0.85, 'gt_fallback_scan_mean_obstacle_distance_max': 0.1, 'gt_fallback_local_refinement_enabled': True, 'gt_fallback_refinement_base_frame': base_frame, 'gt_fallback_refinement_trigger_bad_scans': 1, 'gt_fallback_refinement_max_attempts': 2, 'gt_fallback_refinement_max_beams': 48, 'gt_fallback_refinement_coarse_xy_radius': 3.0, 'gt_fallback_refinement_coarse_xy_step': 0.5, 'gt_fallback_refinement_coarse_yaw_radius_deg': 90.0, 'gt_fallback_refinement_coarse_yaw_step_deg': 15.0, 'gt_fallback_refinement_fine_xy_radius': 0.6, 'gt_fallback_refinement_fine_xy_step': 0.1, 'gt_fallback_refinement_fine_yaw_radius_deg': 15.0, 'gt_fallback_refinement_fine_yaw_step_deg': 3.0, 'gt_fallback_refinement_prior_weight': 0.03, 'gt_fallback_refinement_min_match_improvement': 0.03, 'gt_fallback_refinement_min_distance_improvement': 0.01, 'gt_fallback_refinement_settle_delay_sec': 0.2, 'gt_fallback_refinement_expansion_per_attempt': 1.0, 'gt_fallback_republish_interval_sec': 1.0, 'gt_fallback_alignment_max_reseed_cycles': 3, 'map_from_world_x': 0.0, 'map_from_world_y': 0.0, 'map_from_world_yaw': 0.0, 'final_scan_match_ratio_min': 0.9, 'final_scan_mean_obstacle_distance_max': 0.07, 'max_scan_beams': 72, 'scan_processing_delay_sec': 0.05, 'require_particle_cloud': True, 'require_ground_truth': True, 'require_scan_alignment': True, 'require_odom_for_stop': True}], remappings=[('/tf', '/tf'), ('/tf_static', '/tf_static'), ('/map', '/map'), ('/scan', scan_topic), ('/odom', odom_topic), ('/initialpose', f'{nav_prefix}/initialpose'), ('/amcl_pose', f'{nav_prefix}/amcl_pose'), ('/particle_cloud', f'{nav_prefix}/particle_cloud'), ('/spin', f'{nav_prefix}/spin'), ('/reinitialize_global_localization', f'{nav_prefix}/reinitialize_global_localization'), ('/omokai/robot_ground_truth_pose', ground_truth_topic), ('/omokai/start_global_localization_recovery', f'{localization_prefix}/start_global_recovery'), ('/omokai/set_2d_pose_from_gt', f'{localization_prefix}/set_2d_pose_from_gt'), ('/omokai/localization_state', f'{localization_prefix}/state'), ('/omokai/localization_ready', f'{localization_prefix}/ready'), ('/omokai/particle_position_spread', f'{localization_prefix}/particle_position_spread'), ('/omokai/particle_yaw_spread', f'{localization_prefix}/particle_yaw_spread'), ('/omokai/particle_effective_ratio', f'{localization_prefix}/particle_effective_ratio'), ('/omokai/recovery_amcl_position_std', f'{localization_prefix}/amcl_position_std'), ('/omokai/recovery_amcl_yaw_std', f'{localization_prefix}/amcl_yaw_std'), ('/omokai/recovery_gt_position_error', f'{localization_prefix}/gt_position_error'), ('/omokai/recovery_gt_yaw_error', f'{localization_prefix}/gt_yaw_error'), ('/omokai/scan_match_ratio', f'{localization_prefix}/scan_match_ratio'), ('/omokai/scan_mean_obstacle_distance', f'{localization_prefix}/scan_mean_obstacle_distance'), ('/omokai/route/active', f'/omokai/{robot_id}/route/active'), ('/omokai/follow/active', f'/omokai/{robot_id}/follow/active'), ('/omokai/docking/active', f'/omokai/{robot_id}/docking/active')], respawn=True, respawn_delay=2.0)

def generate_launch_description():
    home = os.path.expanduser('~')
    motion_lock_plugin_lib_dir = os.path.join(home, 'omokai_ws', 'install', 'omokai_gazebo_motion_lock', 'lib')
    if not os.path.isfile(os.path.join(motion_lock_plugin_lib_dir, 'libomokai_gazebo_motion_lock_system.so')):
        raise RuntimeError('Omokai Gazebo Motion Lock library is missing: ' + motion_lock_plugin_lib_dir)
    existing_plugin_path = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    if existing_plugin_path:
        motion_lock_plugin_search_path = motion_lock_plugin_lib_dir + os.pathsep + existing_plugin_path
    else:
        motion_lock_plugin_search_path = motion_lock_plugin_lib_dir
    set_motion_lock_plugin_path = SetEnvironmentVariable(name='GZ_SIM_SYSTEM_PLUGIN_PATH', value=motion_lock_plugin_search_path)
    bookstore_route_yaml = os.path.join(home, 'omokai_ws', 'src', 'omokai_navigation', 'config', 'bookstore_route.yaml')
    launch_dir = os.path.join(home, 'omokai_ws', 'src', 'omokai_robot_sim', 'launch')
    single_robot_bookstore_launch = find_working_single_robot_bookstore_launch(launch_dir)
    omokai_description_models = os.path.join(home, 'omokai_ws', 'src', 'omokai_description', 'models')
    omokai_tb3_model = os.path.join(omokai_description_models, 'omokai_tb3_rgbd')
    burger_urdf = os.path.join(omokai_tb3_model, 'urdf', 'omokai_tb3_burger.urdf')
    map_yaml = os.path.join(home, 'omokai_ws', 'src', 'omokai_navigation', 'maps', 'aws_bookstore_map.yaml')
    nav_config_dir = os.path.join(home, 'omokai_ws', 'src', 'omokai_navigation', 'config')
    robot_1_params = os.path.join(nav_config_dir, 'multirobot_nav2_robot1.yaml')
    robot_2_params = os.path.join(nav_config_dir, 'multirobot_nav2_robot2.yaml')
    robot_3_params = os.path.join(nav_config_dir, 'multirobot_nav2_robot3.yaml')
    human_nav2_params = os.path.join(nav_config_dir, 'human_nav2_params.yaml')
    human_bt_xml = os.path.join(home, 'omokai_ws', 'src', 'omokai_navigation', 'behavior_trees', 'human_nav2_smooth_replanning.xml')
    rviz_config = os.path.join(home, 'omokai_ws', 'src', 'omokai_robot_sim', 'rviz', 'multirobot_bookstore_nav2.rviz')
    fleet_foundation_launch = os.path.join(home, 'omokai_ws', 'src', 'omokai_fleet_manager', 'launch', 'fleet_foundation.launch.py')
    required_files = [fleet_foundation_launch, single_robot_bookstore_launch, burger_urdf, map_yaml, robot_1_params, robot_2_params, robot_3_params, human_nav2_params, human_bt_xml, rviz_config]
    missing = [path for path in required_files if not os.path.isfile(path)]
    if missing:
        raise RuntimeError('Required multi-robot Nav2 files are missing:\n  - ' + '\n  - '.join(missing))
    robot_2_pose = {'x': -1.6569501876831054, 'y': 6.801538944244385, 'z': 0.04, 'yaw': -1.57}
    robot_3_pose = {'x': -3.2569501876831053, 'y': 6.801538944244385, 'z': 0.04, 'yaw': -1.57}
    cloned_model_root = os.path.join('/tmp', 'omokai_exact_robot_clones_nav2')
    robot_2_sdf = create_exact_robot_model_clone(source_model_dir=omokai_tb3_model, clone_root_dir=cloned_model_root, robot_name='omokai_tb3_rgbd1')
    robot_3_sdf = create_exact_robot_model_clone(source_model_dir=omokai_tb3_model, clone_root_dir=cloned_model_root, robot_name='omokai_tb3_rgbd2')
    existing_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    deterministic_resource_paths = [cloned_model_root, omokai_description_models]
    if existing_resource_path:
        deterministic_resource_paths.append(existing_resource_path)
    set_clone_resource_path = SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=os.pathsep.join(deterministic_resource_paths))
    with open(burger_urdf, 'r', encoding='utf-8') as infp:
        robot_description_xml = infp.read()
    robot_description_xml = robot_description_xml.replace('${namespace}', '')
    robot_description_xml = robot_description_xml.replace('package://turtlebot3_description', 'file://' + omokai_tb3_model)
    robot_description = {'robot_description': robot_description_xml}
    single_robot_bookstore_base = IncludeLaunchDescription(PythonLaunchDescriptionSource(single_robot_bookstore_launch))
    extra_bridge_arguments = ['/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose']
    for robot_id in ['robot_1', 'robot_2', 'robot_3']:
        extra_bridge_arguments.extend([f'/omokai/navigation/{robot_id}/status@std_msgs/msg/String]gz.msgs.StringMsg', f'/omokai/{robot_id}/physical_stability/state@std_msgs/msg/String]gz.msgs.StringMsg', f'/omokai/{robot_id}/gazebo_motion_lock/active@std_msgs/msg/Bool[gz.msgs.Boolean'])
    for robot_name in ['omokai_tb3_rgbd1', 'omokai_tb3_rgbd2']:
        extra_bridge_arguments.extend([f'/{robot_name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist', f'/{robot_name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry', f'/{robot_name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'])
    extra_robot_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='extra_multirobot_nav2_bridge', output='screen', arguments=extra_bridge_arguments)
    robot_2_state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='omokai_tb3_rgbd1', name='robot_state_publisher', output='screen', parameters=[robot_description, {'use_sim_time': True, 'frame_prefix': 'omokai_tb3_rgbd1/'}])
    robot_3_state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='omokai_tb3_rgbd2', name='robot_state_publisher', output='screen', parameters=[robot_description, {'use_sim_time': True, 'frame_prefix': 'omokai_tb3_rgbd2/'}])
    robot_2_joint_state_publisher = Node(package='joint_state_publisher', executable='joint_state_publisher', namespace='omokai_tb3_rgbd1', name='joint_state_publisher', output='screen', parameters=[robot_description, {'use_sim_time': True, 'rate': 30.0}])
    robot_3_joint_state_publisher = Node(package='joint_state_publisher', executable='joint_state_publisher', namespace='omokai_tb3_rgbd2', name='joint_state_publisher', output='screen', parameters=[robot_description, {'use_sim_time': True, 'rate': 30.0}])
    robot_2_odom_tf = Node(package='omokai_navigation', executable='odom_tf_broadcaster', name='odom_tf_broadcaster_omokai_tb3_rgbd1', output='screen', parameters=[{'use_sim_time': True}, {'odom_topic': '/omokai_tb3_rgbd1/odom'}, {'odom_frame': 'omokai_tb3_rgbd1/odom'}, {'base_frame': 'omokai_tb3_rgbd1/base_footprint'}])
    robot_3_odom_tf = Node(package='omokai_navigation', executable='odom_tf_broadcaster', name='odom_tf_broadcaster_omokai_tb3_rgbd2', output='screen', parameters=[{'use_sim_time': True}, {'odom_topic': '/omokai_tb3_rgbd2/odom'}, {'odom_frame': 'omokai_tb3_rgbd2/odom'}, {'base_frame': 'omokai_tb3_rgbd2/base_footprint'}])
    spawn_robot_2 = Node(package='ros_gz_sim', executable='create', name='spawn_omokai_tb3_rgbd1_nav2', arguments=['-world', 'default', '-file', robot_2_sdf, '-name', 'omokai_tb3_rgbd1', '-x', str(robot_2_pose['x']), '-y', str(robot_2_pose['y']), '-z', str(robot_2_pose['z']), '-Y', str(robot_2_pose['yaw'])], output='screen')
    spawn_robot_3 = Node(package='ros_gz_sim', executable='create', name='spawn_omokai_tb3_rgbd2_nav2', arguments=['-world', 'default', '-file', robot_3_sdf, '-name', 'omokai_tb3_rgbd2', '-x', str(robot_3_pose['x']), '-y', str(robot_3_pose['y']), '-z', str(robot_3_pose['z']), '-Y', str(robot_3_pose['yaw'])], output='screen')
    wait_for_gazebo_ready = ExecuteProcess(cmd=['bash', '-lc', '\n            set -e\n\n            echo "[WAIT] Gazebo simulation clock"\n\n            until timeout 2s ros2 topic echo /clock --once \\\n                --qos-reliability best_effort \\\n                > /dev/null 2>&1; do\n                sleep 0.25\n            done\n\n            echo "[OK] Gazebo world is running."\n            '], output='screen')
    wait_for_original_robot_ready = ExecuteProcess(cmd=['bash', '-lc', '\n            set -e\n\n            wait_topic() {\n                local topic="$1"\n                echo "[WAIT] original robot ${topic}"\n\n                until timeout 2s ros2 topic echo "${topic}" --once \\\n                    --qos-reliability best_effort \\\n                    > /dev/null 2>&1; do\n                    sleep 0.25\n                done\n\n                echo "[OK] original robot ${topic}"\n            }\n\n            wait_tf() {\n                echo "[WAIT] original robot TF odom -> base_footprint"\n\n                until timeout 2s ros2 run tf2_ros tf2_echo \\\n                    odom base_footprint 2>/dev/null \\\n                    | grep -q "Translation:"; do\n                    sleep 0.25\n                done\n\n                echo "[OK] original robot TF odom -> base_footprint"\n            }\n\n            wait_topic /scan &\n            p_scan=$!\n\n            wait_topic /odom &\n            p_odom=$!\n\n            wait_tf &\n            p_tf=$!\n\n            wait "${p_scan}"\n            wait "${p_odom}"\n            wait "${p_tf}"\n\n            echo "[OK] Original robot is physically spawned and publishing."\n            '], output='screen')
    wait_for_all_three_robots = ExecuteProcess(cmd=['bash', '-lc', '\n            set -e\n\n            wait_topic() {\n                local topic="$1"\n                echo "[WAIT] ${topic}"\n\n                until timeout 2s ros2 topic echo "${topic}" --once \\\n                    --qos-reliability best_effort \\\n                    > /dev/null 2>&1; do\n                    sleep 0.25\n                done\n\n                echo "[OK] ${topic}"\n            }\n\n            wait_map() {\n                echo "[WAIT] transient-local /map"\n\n                until timeout 3s ros2 topic echo /map --once \\\n                    --qos-durability transient_local \\\n                    --qos-reliability reliable \\\n                    > /dev/null 2>&1; do\n                    sleep 0.25\n                done\n\n                echo "[OK] /map"\n            }\n\n            wait_tf() {\n                local parent="$1"\n                local child="$2"\n                echo "[WAIT] TF ${parent} -> ${child}"\n\n                until timeout 2s ros2 run tf2_ros tf2_echo \\\n                    "${parent}" "${child}" 2>/dev/null \\\n                    | grep -q "Translation:"; do\n                    sleep 0.25\n                done\n\n                echo "[OK] TF ${parent} -> ${child}"\n            }\n\n            wait_map &\n            p_map=$!\n\n            wait_topic /omokai_tb3_rgbd1/scan &\n            p_scan_2=$!\n\n            wait_topic /omokai_tb3_rgbd1/odom &\n            p_odom_2=$!\n\n            wait_tf \\\n                omokai_tb3_rgbd1/odom \\\n                omokai_tb3_rgbd1/base_footprint &\n            p_tf_2=$!\n\n            wait_topic /omokai_tb3_rgbd2/scan &\n            p_scan_3=$!\n\n            wait_topic /omokai_tb3_rgbd2/odom &\n            p_odom_3=$!\n\n            wait_tf \\\n                omokai_tb3_rgbd2/odom \\\n                omokai_tb3_rgbd2/base_footprint &\n            p_tf_3=$!\n\n            # Model-level GT proves the clone entity exists in Gazebo.\n            wait_topic /omokai/robot_2/ground_truth_pose &\n            p_gt_2=$!\n\n            wait_topic /omokai/robot_3/ground_truth_pose &\n            p_gt_3=$!\n\n            wait "${p_map}"\n            wait "${p_scan_2}"\n            wait "${p_odom_2}"\n            wait "${p_tf_2}"\n            wait "${p_scan_3}"\n            wait "${p_odom_3}"\n            wait "${p_tf_3}"\n            wait "${p_gt_2}"\n            wait "${p_gt_3}"\n\n            echo "[OK] Shared map and all three Gazebo robot entities are ready."\n            '], output='screen')
    map_server = Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen', parameters=[{'use_sim_time': True, 'yaml_filename': map_yaml, 'topic_name': 'map', 'frame_id': 'map'}], respawn=True, respawn_delay=2.0)
    map_lifecycle_manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map_server', output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 20.0, 'attempt_respawn_reconnection': True, 'bond_respawn_max_duration': 30.0, 'node_names': ['map_server']}], respawn=True, respawn_delay=2.0)
    wait_for_map_ready = ExecuteProcess(cmd=['bash', '-lc', '\n            set +e\n\n            echo "[WAIT] map_server lifecycle services"\n\n            until ros2 service list 2>/dev/null \\\n                | grep -qx \'/map_server/get_state\'; do\n                sleep 1\n            done\n\n            until ros2 service list 2>/dev/null \\\n                | grep -qx \'/map_server/change_state\'; do\n                sleep 1\n            done\n\n            echo "[OK] map_server lifecycle services are available."\n\n            while true; do\n                STATE="$(\n                    timeout 3s ros2 lifecycle get /map_server \\\n                        2>/dev/null\n                )"\n\n                if echo "${STATE}" | grep -Fq \'active [3]\'; then\n                    echo "[WAIT] transient-local /map sample"\n\n                    if timeout 4s ros2 topic echo /map --once \\\n                        --qos-durability transient_local \\\n                        --qos-reliability reliable \\\n                        > /dev/null 2>&1; then\n                        echo "[OK] map_server is active and /map is available."\n                        exit 0\n                    fi\n\n                    echo "[RETRY] map_server is active, but /map was not received."\n\n                elif echo "${STATE}" | grep -q \'unconfigured \\[1\\]\'; then\n                    echo "[RECOVER] Configuring map_server."\n                    timeout 12s ros2 lifecycle set \\\n                        /map_server configure || true\n\n                elif echo "${STATE}" | grep -q \'inactive \\[2\\]\'; then\n                    echo "[RECOVER] Activating map_server."\n                    timeout 12s ros2 lifecycle set \\\n                        /map_server activate || true\n\n                else\n                    echo "[WAIT] map_server state: ${STATE:-unavailable}"\n                fi\n\n                sleep 0.25\n            done\n            '], output='screen')
    robot_1_amcl, robot_1_localization_lifecycle_manager = make_amcl_stack(namespace='robot_1', params_file=robot_1_params)
    robot_2_amcl, robot_2_localization_lifecycle_manager = make_amcl_stack(namespace='omokai_tb3_rgbd1', params_file=robot_2_params)
    robot_3_amcl, robot_3_localization_lifecycle_manager = make_amcl_stack(namespace='omokai_tb3_rgbd2', params_file=robot_3_params)

    def make_amcl_active_gate(node_name: str):
        return ExecuteProcess(cmd=['bash', '-lc', f'\n                set -e\n\n                NODE="{node_name}"\n\n                echo "[WAIT] ${{NODE}} active"\n\n                until timeout 3s ros2 lifecycle get "${{NODE}}" 2>/dev/null                     | grep -q "active \\[3\\]"; do\n                    sleep 0.20\n                done\n\n                echo "[OK] ${{NODE}} active"\n                '], output='screen')
    robot_1_amcl_active_gate = make_amcl_active_gate('/robot_1/amcl')
    robot_2_amcl_active_gate = make_amcl_active_gate('/omokai_tb3_rgbd1/amcl')
    robot_3_amcl_active_gate = make_amcl_active_gate('/omokai_tb3_rgbd2/amcl')
    wait_for_amcl_services = ExecuteProcess(cmd=['bash', '-lc', '\n            set -e\n\n            SERVICES="\n            /robot_1/amcl/get_state\n            /omokai_tb3_rgbd1/amcl/get_state\n            /omokai_tb3_rgbd2/amcl/get_state\n            "\n\n            echo "[WAIT] AMCL lifecycle services"\n\n            while true; do\n                AVAILABLE="$(\n                    timeout 2s ros2 service list 2>/dev/null || true\n                )"\n                READY=true\n\n                for SERVICE in ${SERVICES}; do\n                    if ! grep -qx "${SERVICE}" <<< "${AVAILABLE}"; then\n                        READY=false\n                        break\n                    fi\n                done\n\n                if ${READY}; then\n                    break\n                fi\n\n                sleep 0.20\n            done\n\n            echo "[OK] All AMCL lifecycle services are available."\n            '], output='screen')
    initial_pose_bootstrap = ExecuteProcess(cmd=['bash', '-lc', '\n            set +e\n\n            wait_active() {\n                local node="$1"\n\n                echo "[AMCL SEED WAIT] ${node} active"\n\n                while true; do\n                    if timeout 4s ros2 lifecycle get "${node}" 2>/dev/null \\\n                        | grep -q "active \\[3\\]"; then\n                        echo "[AMCL SEED OK] ${node} active"\n                        return 0\n                    fi\n\n                    sleep 0.50\n                done\n            }\n\n            wait_initialpose_subscriber() {\n                local topic="$1"\n\n                echo "[AMCL SEED WAIT] subscriber on ${topic}"\n\n                while true; do\n                    if timeout 4s ros2 topic info "${topic}" 2>/dev/null \\\n                        | grep -Eq "Subscription count: [1-9]"; then\n                        echo "[AMCL SEED OK] subscriber on ${topic}"\n                        return 0\n                    fi\n\n                    sleep 0.50\n                done\n            }\n\n            wait_topic_sample() {\n                local topic="$1"\n                local label="$2"\n                local deadline=$((SECONDS + 35))\n\n                while (( SECONDS < deadline )); do\n                    if timeout 5s ros2 topic echo "${topic}" --once \\\n                        >/dev/null 2>&1; then\n                        echo "[AMCL SEED OK] ${label}: ${topic}"\n                        return 0\n                    fi\n\n                    sleep 0.50\n                done\n\n                return 1\n            }\n\n            wait_tf() {\n                local parent="$1"\n                local child="$2"\n                local deadline=$((SECONDS + 35))\n\n                while (( SECONDS < deadline )); do\n                    if timeout 4s ros2 run tf2_ros tf2_echo \\\n                        "${parent}" "${child}" 2>/dev/null \\\n                        | grep -q "Translation:"; then\n                        echo "[AMCL SEED OK] TF ${parent} -> ${child}"\n                        return 0\n                    fi\n\n                    sleep 0.50\n                done\n\n                return 1\n            }\n\n            publish_pose_burst() {\n                local topic="$1"\n                local x="$2"\n                local y="$3"\n                local qz="$4"\n                local qw="$5"\n\n                local msg="{header: {frame_id: map}, pose: {pose: {position: {x: ${x}, y: ${y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: ${qz}, w: ${qw}}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}"\n\n                echo "[AMCL SEED] ${topic}: x=${x}, y=${y}"\n\n                sleep 0.75\n\n                for publication in 1 2 3; do\n                    echo "[AMCL SEED] ${topic}: publication ${publication}/3"\n\n                    timeout 8s ros2 topic pub --once "${topic}" \\\n                        geometry_msgs/msg/PoseWithCovarianceStamped \\\n                        "${msg}" >/dev/null 2>&1 || true\n\n                    sleep 0.60\n                done\n            }\n\n            seed_robot() {\n                local robot="$1"\n                local amcl_node="$2"\n                local initialpose_topic="$3"\n                local amcl_pose_topic="$4"\n                local odom_frame="$5"\n                local x="$6"\n                local y="$7"\n                local qz="$8"\n                local qw="$9"\n                local cycle=0\n\n                wait_active "${amcl_node}"\n                wait_initialpose_subscriber "${initialpose_topic}"\n\n                while true; do\n                    cycle=$((cycle + 1))\n\n                    echo "============================================================"\n                    echo "[AMCL SEED] ${robot}: cycle ${cycle}"\n                    echo "============================================================"\n\n                    publish_pose_burst \\\n                        "${initialpose_topic}" \\\n                        "${x}" "${y}" "${qz}" "${qw}"\n\n                    if wait_topic_sample \\\n                        "${amcl_pose_topic}" \\\n                        "${robot} fresh amcl_pose" \\\n                        && wait_tf map "${odom_frame}"; then\n\n                        echo "[AMCL SEED READY] ${robot}"\n                        return 0\n                    fi\n\n                    echo "[AMCL SEED RETRY] ${robot} did not produce both"\n                    echo "  fresh amcl_pose and map->odom TF."\n\n                    sleep 1.50\n                done\n            }\n\n            echo "[AMCL SEED] Seeding all three robots in deterministic order."\n\n            seed_robot \\\n                robot_1 \\\n                /robot_1/amcl \\\n                /robot_1/initialpose \\\n                /robot_1/amcl_pose \\\n                odom \\\n                -2.464 \\\n                6.774 \\\n                -0.725664721743 \\\n                0.688048480572\n\n            seed_robot \\\n                robot_2 \\\n                /omokai_tb3_rgbd1/amcl \\\n                /omokai_tb3_rgbd1/initialpose \\\n                /omokai_tb3_rgbd1/amcl_pose \\\n                omokai_tb3_rgbd1/odom \\\n                -1.6569501876831055 \\\n                6.801538944244385 \\\n                -0.706825181105 \\\n                0.707388269167\n\n            seed_robot \\\n                robot_3 \\\n                /omokai_tb3_rgbd2/amcl \\\n                /omokai_tb3_rgbd2/initialpose \\\n                /omokai_tb3_rgbd2/amcl_pose \\\n                omokai_tb3_rgbd2/odom \\\n                -3.2569501876831055 \\\n                6.801538944244385 \\\n                -0.706825181105 \\\n                0.707388269167\n\n            echo "============================================================"\n            echo "[AMCL SEED COMPLETE] all three AMCL poses and TFs are ready"\n            echo "============================================================"\n            '], output='screen')
    robot_1_nav2 = make_nav2_stack(namespace='robot_1', params_file=robot_1_params)
    robot_2_nav2 = make_nav2_stack(namespace='omokai_tb3_rgbd1', params_file=robot_2_params, use_formation_mux=True)
    robot_3_nav2 = make_nav2_stack(namespace='omokai_tb3_rgbd2', params_file=robot_3_params, use_formation_mux=True)
    human_nav2 = make_human_nav2_stack(params_file=human_nav2_params, behavior_tree_file=human_bt_xml)
    robot_1_nav2_services_ready = make_nav2_service_gate(namespace='robot_1', node_names=robot_1_nav2['node_names'])
    robot_2_nav2_services_ready = make_nav2_service_gate(namespace='omokai_tb3_rgbd1', node_names=robot_2_nav2['node_names'])
    robot_3_nav2_services_ready = make_nav2_service_gate(namespace='omokai_tb3_rgbd2', node_names=robot_3_nav2['node_names'])
    human_nav2_services_ready = make_nav2_service_gate(namespace='human_nav2', node_names=['planner_server', 'smoother_server', 'controller_server', 'bt_navigator', 'velocity_smoother'])
    ground_truth_pose_publisher = Node(package='omokai_navigation', executable='multi_robot_ground_truth_pose_publisher', name='multi_robot_ground_truth_pose_publisher', output='screen', emulate_tty=True, parameters=[{'use_sim_time': True, 'pose_info_topic': '/world/default/pose/info', 'model_names': ['omokai_tb3_rgbd', 'omokai_tb3_rgbd1', 'omokai_tb3_rgbd2'], 'output_topics': ['/omokai/robot_1/ground_truth_pose', '/omokai/robot_2/ground_truth_pose', '/omokai/robot_3/ground_truth_pose'], 'max_input_rate_hz': 10, 'publish_rate_hz': 10.0}], respawn=True, respawn_delay=2.0)
    robot_1_localization_supervisor = make_localization_supervisor(robot_id='robot_1', namespace='robot_1', scan_topic='/scan', odom_topic='/odom', base_frame='base_footprint', ground_truth_topic='/omokai/robot_1/ground_truth_pose')
    robot_2_localization_supervisor = make_localization_supervisor(robot_id='robot_2', namespace='omokai_tb3_rgbd1', scan_topic='/omokai_tb3_rgbd1/scan', odom_topic='/omokai_tb3_rgbd1/odom', base_frame='omokai_tb3_rgbd1/base_footprint', ground_truth_topic='/omokai/robot_2/ground_truth_pose')
    robot_3_localization_supervisor = make_localization_supervisor(robot_id='robot_3', namespace='omokai_tb3_rgbd2', scan_topic='/omokai_tb3_rgbd2/scan', odom_topic='/omokai_tb3_rgbd2/odom', base_frame='omokai_tb3_rgbd2/base_footprint', ground_truth_topic='/omokai/robot_3/ground_truth_pose')
    fleet_foundation = IncludeLaunchDescription(PythonLaunchDescriptionSource(fleet_foundation_launch))
    initial_gt_alignment_bootstrap = ExecuteProcess(cmd=['python3', '-u', '-c', "\nimport time\nfrom dataclasses import dataclass\nfrom typing import Dict\n\nimport rclpy\n\nfrom geometry_msgs.msg import Pose\nfrom nav_msgs.msg import Odometry\nfrom rclpy.node import Node\nfrom rclpy.qos import (\n    DurabilityPolicy,\n    HistoryPolicy,\n    QoSProfile,\n    ReliabilityPolicy,\n)\nfrom sensor_msgs.msg import LaserScan\nfrom std_msgs.msg import Bool\nfrom std_srvs.srv import Trigger\n\n\n@dataclass(frozen=True)\nclass RobotConfig:\n    robot_id: str\n    odom_topic: str\n    scan_topic: str\n    ground_truth_topic: str\n    ready_topic: str\n    trigger_service: str\n\n\nROBOTS = (\n    RobotConfig(\n        robot_id='robot_1',\n        odom_topic='/odom',\n        scan_topic='/scan',\n        ground_truth_topic='/omokai/robot_1/ground_truth_pose',\n        ready_topic='/omokai/robot_1/localization/ready',\n        trigger_service='/omokai/robot_1/localization/set_2d_pose_from_gt',\n    ),\n    RobotConfig(\n        robot_id='robot_2',\n        odom_topic='/omokai_tb3_rgbd1/odom',\n        scan_topic='/omokai_tb3_rgbd1/scan',\n        ground_truth_topic='/omokai/robot_2/ground_truth_pose',\n        ready_topic='/omokai/robot_2/localization/ready',\n        trigger_service='/omokai/robot_2/localization/set_2d_pose_from_gt',\n    ),\n    RobotConfig(\n        robot_id='robot_3',\n        odom_topic='/omokai_tb3_rgbd2/odom',\n        scan_topic='/omokai_tb3_rgbd2/scan',\n        ground_truth_topic='/omokai/robot_3/ground_truth_pose',\n        ready_topic='/omokai/robot_3/localization/ready',\n        trigger_service='/omokai/robot_3/localization/set_2d_pose_from_gt',\n    ),\n)\n\n\nclass ThreeRobotLocalizationBootstrap(Node):\n    def __init__(self):\n        super().__init__('three_robot_localization_bootstrap')\n\n        retained_qos = QoSProfile(\n            history=HistoryPolicy.KEEP_LAST,\n            depth=1,\n            reliability=ReliabilityPolicy.RELIABLE,\n            durability=DurabilityPolicy.TRANSIENT_LOCAL,\n        )\n\n        sensor_qos = QoSProfile(\n            history=HistoryPolicy.KEEP_LAST,\n            depth=1,\n            reliability=ReliabilityPolicy.BEST_EFFORT,\n            durability=DurabilityPolicy.VOLATILE,\n        )\n\n        reliable_volatile_qos = QoSProfile(\n            history=HistoryPolicy.KEEP_LAST,\n            depth=1,\n            reliability=ReliabilityPolicy.RELIABLE,\n            durability=DurabilityPolicy.VOLATILE,\n        )\n\n        self.ready: Dict[str, bool] = {\n            config.robot_id: False\n            for config in ROBOTS\n        }\n\n        self.sample_generation: Dict[str, Dict[str, int]] = {\n            config.robot_id: {\n                'ground_truth': 0,\n                'odom': 0,\n                'scan': 0,\n            }\n            for config in ROBOTS\n        }\n\n        # V3_3_1_RCLPY_RESERVED_PROPERTY_FIX\n        #\n        # rclpy.node.Node exposes read-only `clients` and `subscriptions`\n        # properties. Use private ownership containers with distinct names.\n        self.trigger_clients = {}\n        self.input_subscriptions = []\n\n        for config in ROBOTS:\n            self.input_subscriptions.append(\n                self.create_subscription(\n                    Bool,\n                    config.ready_topic,\n                    lambda msg, rid=config.robot_id:\n                    self.ready_callback(rid, msg),\n                    retained_qos,\n                )\n            )\n\n            self.input_subscriptions.append(\n                self.create_subscription(\n                    Pose,\n                    config.ground_truth_topic,\n                    lambda _msg, rid=config.robot_id:\n                    self.sample_callback(rid, 'ground_truth'),\n                    reliable_volatile_qos,\n                )\n            )\n\n            self.input_subscriptions.append(\n                self.create_subscription(\n                    Odometry,\n                    config.odom_topic,\n                    lambda _msg, rid=config.robot_id:\n                    self.sample_callback(rid, 'odom'),\n                    sensor_qos,\n                )\n            )\n\n            self.input_subscriptions.append(\n                self.create_subscription(\n                    LaserScan,\n                    config.scan_topic,\n                    lambda _msg, rid=config.robot_id:\n                    self.sample_callback(rid, 'scan'),\n                    sensor_qos,\n                )\n            )\n\n            self.trigger_clients[config.robot_id] = self.create_client(\n                Trigger,\n                config.trigger_service,\n            )\n\n    def ready_callback(self, robot_id: str, msg: Bool):\n        value = bool(msg.data)\n        previous = self.ready[robot_id]\n        self.ready[robot_id] = value\n\n        if value != previous:\n            print(\n                f'[LOCALIZATION READY CALLBACK] '\n                f'{robot_id}={str(value).lower()}',\n                flush=True,\n            )\n\n    def sample_callback(self, robot_id: str, stream: str):\n        self.sample_generation[robot_id][stream] += 1\n\n    def spin_until(self, predicate, label: str, timeout_sec=None):\n        start = time.monotonic()\n        next_log = start\n\n        while rclpy.ok():\n            rclpy.spin_once(self, timeout_sec=0.10)\n\n            if predicate():\n                print(f'[OK] {label}', flush=True)\n                return True\n\n            now = time.monotonic()\n\n            if timeout_sec is not None and now - start >= timeout_sec:\n                print(f'[TIMEOUT] {label}', flush=True)\n                return False\n\n            if now >= next_log:\n                print(f'[WAIT] {label}', flush=True)\n                next_log = now + 5.0\n\n        return False\n\n    def wait_for_service(self, config: RobotConfig):\n        client = self.trigger_clients[config.robot_id]\n\n        return self.spin_until(\n            lambda: client.wait_for_service(timeout_sec=0.0),\n            f'{config.robot_id} Trigger service '\n            f'{config.trigger_service}',\n            timeout_sec=None,\n        )\n\n    def wait_for_new_inputs(self, config: RobotConfig):\n        robot_id = config.robot_id\n        baseline = dict(self.sample_generation[robot_id])\n\n        return self.spin_until(\n            lambda: all(\n                self.sample_generation[robot_id][stream]\n                > baseline[stream]\n                for stream in ('ground_truth', 'odom', 'scan')\n            ),\n            f'{robot_id} fresh ground-truth, odom and scan samples',\n            timeout_sec=None,\n        )\n\n    def trigger(self, config: RobotConfig):\n        client = self.trigger_clients[config.robot_id]\n        future = client.call_async(Trigger.Request())\n\n        completed = self.spin_until(\n            future.done,\n            f'{config.robot_id} localization Trigger response',\n            timeout_sec=20.0,\n        )\n\n        if not completed:\n            return False\n\n        try:\n            response = future.result()\n        except Exception as exc:\n            print(\n                f'[LOCALIZATION SERVICE ERROR] '\n                f'{config.robot_id}: {exc}',\n                flush=True,\n            )\n            return False\n\n        print(\n            f'[LOCALIZATION SERVICE RESPONSE] '\n            f'{config.robot_id} | '\n            f'success={response.success} | '\n            f'message={response.message}',\n            flush=True,\n        )\n\n        return bool(response.success)\n\n    def wait_ready(self, config: RobotConfig):\n        return self.spin_until(\n            lambda: self.ready[config.robot_id],\n            f'{config.robot_id} retained localization ready=true',\n            timeout_sec=90.0,\n        )\n\n    def attempt_robot(self, config: RobotConfig):\n        robot_id = config.robot_id\n\n        if self.ready[robot_id]:\n            print(\n                f'[LOCALIZATION SKIP] {robot_id} already READY',\n                flush=True,\n            )\n            return True\n\n        self.wait_for_service(config)\n        self.wait_for_new_inputs(config)\n\n        print(\n            f'[LOCALIZATION TRIGGER] {robot_id}: '\n            f'trusted GT no-spin alignment',\n            flush=True,\n        )\n\n        if not self.trigger(config):\n            print(\n                f'[LOCALIZATION RETRY NEEDED] '\n                f'{robot_id}: Trigger did not start',\n                flush=True,\n            )\n            return False\n\n        if self.wait_ready(config):\n            print(\n                f'[LOCALIZATION READY] {robot_id}',\n                flush=True,\n            )\n            return True\n\n        print(\n            f'[LOCALIZATION RETRY NEEDED] '\n            f'{robot_id}: ready=true was not observed',\n            flush=True,\n        )\n        return False\n\n\ndef main():\n    rclpy.init()\n    node = ThreeRobotLocalizationBootstrap()\n\n    print(\n        '============================================================',\n        flush=True,\n    )\n    print(\n        '[LOCALIZATION BOOTSTRAP] '\n        'persistent all-three round-robin barrier',\n        flush=True,\n    )\n    print(\n        '============================================================',\n        flush=True,\n    )\n\n    round_number = 0\n\n    try:\n        while rclpy.ok():\n            round_number += 1\n\n            print(\n                '============================================================',\n                flush=True,\n            )\n            print(\n                f'[LOCALIZATION ROUND] {round_number}',\n                flush=True,\n            )\n            print(\n                '============================================================',\n                flush=True,\n            )\n\n            for config in ROBOTS:\n                node.attempt_robot(config)\n\n            print('[LOCALIZATION STATUS]', flush=True)\n\n            for config in ROBOTS:\n                print(\n                    f'  {config.robot_id}='\n                    f'{str(node.ready[config.robot_id]).lower()}',\n                    flush=True,\n                )\n\n            if all(node.ready.values()):\n                print(\n                    '============================================================',\n                    flush=True,\n                )\n                print(\n                    '[ALL ROBOTS LOCALIZATION READY]',\n                    flush=True,\n                )\n                print(\n                    'robot_1=true | robot_2=true | robot_3=true',\n                    flush=True,\n                )\n                print(\n                    '============================================================',\n                    flush=True,\n                )\n                break\n\n            time.sleep(1.0)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nmain()\n"], output='screen')
    wait_for_nav2_actions = ExecuteProcess(cmd=['bash', '-lc', '\n            set -e\n\n            ACTIONS="\n            /robot_1/navigate_to_pose\n            /omokai_tb3_rgbd1/navigate_to_pose\n            /omokai_tb3_rgbd2/navigate_to_pose\n            /robot_1/compute_path_to_pose\n            /omokai_tb3_rgbd1/compute_path_to_pose\n            /omokai_tb3_rgbd2/compute_path_to_pose\n            /human_nav2/navigate_to_pose\n            "\n\n            echo "[WAIT] Nav2 actions"\n\n            while true; do\n                AVAILABLE="$(\n                    timeout 3s ros2 action list 2>/dev/null || true\n                )"\n                READY=true\n\n                for ACTION in ${ACTIONS}; do\n                    if ! grep -qx "${ACTION}" <<< "${AVAILABLE}"; then\n                        READY=false\n                        break\n                    fi\n                done\n\n                if ${READY}; then\n                    break\n                fi\n\n                sleep 0.25\n            done\n\n            for ACTION in ${ACTIONS}; do\n                echo "[OK] ${ACTION}"\n            done\n\n            echo "[OK] Three-robot static-map Nav2 is ready."\n            '], output='screen')
    robot_1_nav2_ready = make_nav2_ready_gate(namespace='robot_1', node_names=['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor'])
    robot_2_nav2_ready = make_nav2_ready_gate(namespace='omokai_tb3_rgbd1', node_names=['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor'])
    robot_3_nav2_ready = make_nav2_ready_gate(namespace='omokai_tb3_rgbd2', node_names=['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor'])
    human_nav2_ready = make_nav2_ready_gate(namespace='human_nav2', node_names=['planner_server', 'smoother_server', 'controller_server', 'bt_navigator', 'velocity_smoother'])
    recovery_cmd_vel_gate_robot_1 = Node(package='omokai_navigation', executable='recovery_cmd_vel_gate', name='recovery_cmd_vel_gate_robot_1', output='screen', parameters=[{'input_topic': '/robot_1/cmd_vel_collision_checked', 'output_topic': '/cmd_vel', 'localization_state_topic': '/omokai/robot_1/localization/state', 'navigation_status_topic': '/omokai/navigation/robot_1/status', 'physical_stability_ready_topic': '/omokai/robot_1/physical_stability/ready', 'override_input_topic': '/omokai/robot_1/shelf_escape/cmd_vel', 'override_active_topic': '/omokai/robot_1/shelf_escape/active', 'override_input_timeout_sec': 0.2, 'publish_rate_hz': 20.0, 'input_timeout_sec': 0.35}], respawn=True, respawn_delay=1.0)
    recovery_cmd_vel_gate_robot_2 = Node(package='omokai_navigation', executable='recovery_cmd_vel_gate', name='recovery_cmd_vel_gate_robot_2', output='screen', parameters=[{'input_topic': '/omokai_tb3_rgbd1/cmd_vel_collision_checked', 'output_topic': '/omokai_tb3_rgbd1/cmd_vel', 'localization_state_topic': '/omokai/robot_2/localization/state', 'navigation_status_topic': '/omokai/navigation/robot_2/status', 'physical_stability_ready_topic': '/omokai/robot_2/physical_stability/ready', 'override_input_topic': '/omokai/robot_2/shelf_escape/cmd_vel', 'override_active_topic': '/omokai/robot_2/shelf_escape/active', 'override_input_timeout_sec': 0.2, 'publish_rate_hz': 20.0, 'input_timeout_sec': 0.35}], respawn=True, respawn_delay=1.0)
    recovery_cmd_vel_gate_robot_3 = Node(package='omokai_navigation', executable='recovery_cmd_vel_gate', name='recovery_cmd_vel_gate_robot_3', output='screen', parameters=[{'input_topic': '/omokai_tb3_rgbd2/cmd_vel_collision_checked', 'output_topic': '/omokai_tb3_rgbd2/cmd_vel', 'localization_state_topic': '/omokai/robot_3/localization/state', 'navigation_status_topic': '/omokai/navigation/robot_3/status', 'physical_stability_ready_topic': '/omokai/robot_3/physical_stability/ready', 'override_input_topic': '/omokai/robot_3/shelf_escape/cmd_vel', 'override_active_topic': '/omokai/robot_3/shelf_escape/active', 'override_input_timeout_sec': 0.2, 'publish_rate_hz': 20.0, 'input_timeout_sec': 0.35}], respawn=True, respawn_delay=1.0)
    shelf_escape_robot_1 = Node(package='omokai_navigation', executable='safe_shelf_escape', name='safe_shelf_escape_robot_1', output='screen', parameters=[{'use_sim_time': True, 'robot_id': 'robot_1', 'ground_truth_topic': '/omokai/robot_1/ground_truth_pose', 'scan_topic': '/scan', 'odom_topic': '/odom', 'localization_state_topic': '/omokai/robot_1/localization/state', 'navigation_status_topic': '/omokai/navigation/robot_1/status', 'physical_stability_ready_topic': '/omokai/robot_1/physical_stability/ready', 'command_topic': '/omokai/robot_1/shelf_escape/cmd_vel', 'active_topic': '/omokai/robot_1/shelf_escape/active', 'status_topic': '/omokai/robot_1/shelf_escape/status', 'start_service': '/omokai/robot_1/shelf_escape/start', 'reverse_speed_mps': -0.05, 'max_reverse_distance_m': 0.12, 'max_total_reverse_distance_m': 0.3, 'front_release_clearance_m': 0.35, 'dead_front_confirmation_freshness_wall_sec': 5.0, 'dead_front_sector_half_angle_deg': 12.0, 'dead_front_maximum_clearance_m': 0.18, 'dead_front_minimum_valid_beams': 3, 'automatic_mode_enabled': True, 'front_sector_half_angle_deg': 70.0, 'rear_sector_half_angle_deg': 60.0, 'maximum_front_clearance_for_escape_m': 0.45, 'minimum_valid_front_beams': 8, 'required_start_clearance_m': 0.38, 'stop_clearance_m': 0.25, 'minimum_valid_rear_beams': 8, 'input_freshness_wall_sec': 0.75, 'timeout_wall_sec': 25.0, 'command_rate_hz': 20.0}], respawn=True, respawn_delay=1.0)
    shelf_escape_robot_2 = Node(package='omokai_navigation', executable='safe_shelf_escape', name='safe_shelf_escape_robot_2', output='screen', parameters=[{'use_sim_time': True, 'robot_id': 'robot_2', 'ground_truth_topic': '/omokai/robot_2/ground_truth_pose', 'scan_topic': '/omokai_tb3_rgbd1/scan', 'odom_topic': '/omokai_tb3_rgbd1/odom', 'localization_state_topic': '/omokai/robot_2/localization/state', 'navigation_status_topic': '/omokai/navigation/robot_2/status', 'physical_stability_ready_topic': '/omokai/robot_2/physical_stability/ready', 'command_topic': '/omokai/robot_2/shelf_escape/cmd_vel', 'active_topic': '/omokai/robot_2/shelf_escape/active', 'status_topic': '/omokai/robot_2/shelf_escape/status', 'start_service': '/omokai/robot_2/shelf_escape/start', 'reverse_speed_mps': -0.05, 'max_reverse_distance_m': 0.12, 'max_total_reverse_distance_m': 0.3, 'front_release_clearance_m': 0.35, 'dead_front_confirmation_freshness_wall_sec': 5.0, 'dead_front_sector_half_angle_deg': 12.0, 'dead_front_maximum_clearance_m': 0.18, 'dead_front_minimum_valid_beams': 3, 'automatic_mode_enabled': True, 'front_sector_half_angle_deg': 70.0, 'rear_sector_half_angle_deg': 60.0, 'maximum_front_clearance_for_escape_m': 0.45, 'minimum_valid_front_beams': 8, 'required_start_clearance_m': 0.38, 'stop_clearance_m': 0.25, 'minimum_valid_rear_beams': 8, 'input_freshness_wall_sec': 0.75, 'timeout_wall_sec': 25.0, 'command_rate_hz': 20.0}], respawn=True, respawn_delay=1.0)
    shelf_escape_robot_3 = Node(package='omokai_navigation', executable='safe_shelf_escape', name='safe_shelf_escape_robot_3', output='screen', parameters=[{'use_sim_time': True, 'robot_id': 'robot_3', 'ground_truth_topic': '/omokai/robot_3/ground_truth_pose', 'scan_topic': '/omokai_tb3_rgbd2/scan', 'odom_topic': '/omokai_tb3_rgbd2/odom', 'localization_state_topic': '/omokai/robot_3/localization/state', 'navigation_status_topic': '/omokai/navigation/robot_3/status', 'physical_stability_ready_topic': '/omokai/robot_3/physical_stability/ready', 'command_topic': '/omokai/robot_3/shelf_escape/cmd_vel', 'active_topic': '/omokai/robot_3/shelf_escape/active', 'status_topic': '/omokai/robot_3/shelf_escape/status', 'start_service': '/omokai/robot_3/shelf_escape/start', 'reverse_speed_mps': -0.05, 'max_reverse_distance_m': 0.12, 'max_total_reverse_distance_m': 0.3, 'front_release_clearance_m': 0.35, 'dead_front_confirmation_freshness_wall_sec': 5.0, 'dead_front_sector_half_angle_deg': 12.0, 'dead_front_maximum_clearance_m': 0.18, 'dead_front_minimum_valid_beams': 3, 'automatic_mode_enabled': True, 'front_sector_half_angle_deg': 70.0, 'rear_sector_half_angle_deg': 60.0, 'maximum_front_clearance_for_escape_m': 0.45, 'minimum_valid_front_beams': 8, 'required_start_clearance_m': 0.38, 'stop_clearance_m': 0.25, 'minimum_valid_rear_beams': 8, 'input_freshness_wall_sec': 0.75, 'timeout_wall_sec': 25.0, 'command_rate_hz': 20.0}], respawn=True, respawn_delay=1.0)
    formation_follower_robot_2 = Node(package='omokai_formation_control', executable='formation_follower', name='formation_follower_robot_2', output='screen', parameters=[{'robot_id': 'robot_2', 'target_topic': '/omokai/fleet/formation/robot_2/target', 'owner_topic': '/omokai/fleet/formation/robot_2/owner', 'pose_topic': '/omokai_tb3_rgbd1/amcl_pose', 'odom_topic': '/omokai_tb3_rgbd1/odom', 'predecessor_odom_topic': '/odom', 'command_topic': '/omokai/robot_2/formation/cmd_vel_raw', 'control_hz': 30.0}], respawn=True, respawn_delay=1.0, condition=IfCondition('false'))
    formation_follower_robot_3 = Node(package='omokai_formation_control', executable='formation_follower', name='formation_follower_robot_3', output='screen', parameters=[{'robot_id': 'robot_3', 'target_topic': '/omokai/fleet/formation/robot_3/target', 'owner_topic': '/omokai/fleet/formation/robot_3/owner', 'pose_topic': '/omokai_tb3_rgbd2/amcl_pose', 'odom_topic': '/omokai_tb3_rgbd2/odom', 'predecessor_odom_topic': '/odom', 'command_topic': '/omokai/robot_3/formation/cmd_vel_raw', 'control_hz': 30.0}], respawn=True, respawn_delay=1.0, condition=IfCondition('false'))
    formation_mux_robot_2 = Node(package='omokai_formation_control', executable='formation_cmd_status_mux', name='formation_cmd_status_mux_robot_2', output='screen', parameters=[{'robot_id': 'robot_2', 'nav2_input_topic': '/omokai_tb3_rgbd1/cmd_vel_nav2_raw', 'formation_input_topic': '/omokai/robot_2/formation/cmd_vel_raw', 'output_topic': '/omokai_tb3_rgbd1/cmd_vel_nav', 'owner_topic': '/omokai/fleet/formation/robot_2/owner', 'router_status_topic': '/omokai/navigation/robot_2/router_status', 'canonical_status_topic': '/omokai/navigation/robot_2/status', 'publish_rate_hz': 30.0}], respawn=True, respawn_delay=1.0, condition=IfCondition('false'))
    formation_mux_robot_3 = Node(package='omokai_formation_control', executable='formation_cmd_status_mux', name='formation_cmd_status_mux_robot_3', output='screen', parameters=[{'robot_id': 'robot_3', 'nav2_input_topic': '/omokai_tb3_rgbd2/cmd_vel_nav2_raw', 'formation_input_topic': '/omokai/robot_3/formation/cmd_vel_raw', 'output_topic': '/omokai_tb3_rgbd2/cmd_vel_nav', 'owner_topic': '/omokai/fleet/formation/robot_3/owner', 'router_status_topic': '/omokai/navigation/robot_3/router_status', 'canonical_status_topic': '/omokai/navigation/robot_3/status', 'publish_rate_hz': 30.0}], respawn=True, respawn_delay=1.0, condition=IfCondition('false'))
    multi_robot_nav2_goal_router = Node(package='omokai_navigation', executable='multi_robot_nav2_goal_router', name='multi_robot_nav2_goal_router', output='screen', emulate_tty=True, remappings=[('/omokai/navigation/robot_2/status', '/omokai/navigation/robot_2/router_status'), ('/omokai/navigation/robot_3/status', '/omokai/navigation/robot_3/router_status')], parameters=[{'use_sim_time': True, 'robot_ids': ['robot_1', 'robot_2', 'robot_3'], 'navigate_actions': ['/robot_1/navigate_to_pose', '/omokai_tb3_rgbd1/navigate_to_pose', '/omokai_tb3_rgbd2/navigate_to_pose'], 'default_robot': 'robot_1', 'feedback_forward_rate_hz': 5.0, 'receive_backend_feedback': False, 'physical_recovery_enabled': True, 'synchronized_recovery_enabled': False, 'auto_shelf_escape_enabled': True, 'auto_shelf_escape_max_attempts': 1, 'auto_shelf_escape_timeout_wall_sec': 30.0, 'auto_shelf_escape_clear_timeout_wall_sec': 2.0, 'blocked_motion_trigger_enabled': True, 'blocked_motion_front_clearance_m': 0.18, 'blocked_motion_confirmation_wall_sec': 0.25, 'blocked_motion_front_sector_half_angle_deg': 12.0, 'blocked_motion_min_valid_front_beams': 3, 'dead_front_rearm_clearance_m': 0.35, 'post_escape_alignment_enabled': False, 'post_escape_preserve_existing_alignment_wait_wall_sec': 2.0}], respawn=True, respawn_delay=2.0, condition=IfCondition('false'))
    multi_robot_route_manager = Node(package='omokai_navigation', executable='multi_robot_route_manager', name='multi_robot_route_manager', output='screen', emulate_tty=True, parameters=[{'use_sim_time': True, 'route_file': bookstore_route_yaml, 'frame_id': 'map', 'mode_override': 'loop', 'robot_ids': ['robot_1', 'robot_2', 'robot_3'], 'router_action_name': '/omokai/navigation/navigate_to_pose', 'auto_start': False, 'inter_waypoint_delay_sec': 0.4, 'router_retry_delay_sec': 0.5, 'max_waypoint_retries': 1, 'minimum_active_waypoint_separation_m': 1.25, 'status_publish_hz': 2.0, 'random_seed': 0}])
    physical_stability_supervisor = Node(package='omokai_navigation', executable='multi_robot_physical_stability_supervisor', name='multi_robot_physical_stability_supervisor', output='screen', emulate_tty=True, parameters=[{'use_sim_time': True, 'warning_tilt_deg': 8.0, 'unstable_tilt_deg': 14.0, 'toppled_tilt_deg': 30.0, 'unstable_confirmation_sec': 0.25, 'toppled_confirmation_sec': 0.1, 'recovered_tilt_deg': 5.0, 'recovered_confirmation_sec': 1.0, 'startup_confirmation_sec': 0.5, 'safe_pose_lookback_sec': 1.0, 'minimum_reset_separation_m': 0.55, 'reset_lift_m': 0.06, 'minimum_reset_z_m': 0.08, 'reset_pose_pulses': 3, 'reset_pulse_period_sec': 0.15, 'maximum_reset_attempts': 3, 'localization_timeout_sec': 35.0, 'maximum_localization_attempts': 2, 'recover_toppled_while_idle': True, 'recover_unstable_while_idle': True, 'resume_guard_tilt_deg': 12.0, 'set_pose_service': '/world/default/set_pose'}], respawn=True, respawn_delay=2.0)
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2_multirobot_nav2', output='screen', parameters=[{'use_sim_time': True}], arguments=['-d', rviz_config, '--ros-args', '--log-level', 'rviz2_multirobot_nav2:=warn'], respawn=True, respawn_delay=2.0)
    spawn_robot_3_after_robot_2 = RegisterEventHandler(OnProcessExit(target_action=spawn_robot_2, on_exit=[spawn_robot_3]))
    start_robot_readiness_after_robot_3 = RegisterEventHandler(OnProcessExit(target_action=spawn_robot_3, on_exit=[wait_for_all_three_robots]))
    start_world_dependents_after_gazebo = RegisterEventHandler(OnProcessExit(target_action=wait_for_gazebo_ready, on_exit=[map_server, ground_truth_pose_publisher, human_nav2['actor_odom'], wait_for_original_robot_ready, TimerAction(period=0.75, actions=[map_lifecycle_manager]), TimerAction(period=1.0, actions=[wait_for_map_ready])]))
    spawn_robot_2_after_original = RegisterEventHandler(OnProcessExit(target_action=wait_for_original_robot_ready, on_exit=[spawn_robot_2]))
    start_amcl_after_prerequisites = RegisterEventHandler(OnProcessExit(target_action=wait_for_all_three_robots, on_exit=[robot_1_amcl, robot_2_amcl, robot_3_amcl, TimerAction(period=0.1, actions=[wait_for_amcl_services])]))
    start_robot_1_amcl_manager_after_services = RegisterEventHandler(OnProcessExit(target_action=wait_for_amcl_services, on_exit=[robot_1_localization_lifecycle_manager, TimerAction(period=0.1, actions=[robot_1_amcl_active_gate])]))
    start_robot_2_amcl_manager_after_robot_1 = RegisterEventHandler(OnProcessExit(target_action=robot_1_amcl_active_gate, on_exit=[robot_2_localization_lifecycle_manager, TimerAction(period=0.1, actions=[robot_2_amcl_active_gate])]))
    start_robot_3_amcl_manager_after_robot_2 = RegisterEventHandler(OnProcessExit(target_action=robot_2_amcl_active_gate, on_exit=[robot_3_localization_lifecycle_manager, TimerAction(period=0.1, actions=[robot_3_amcl_active_gate])]))
    start_initial_pose_after_robot_3_amcl = RegisterEventHandler(OnProcessExit(target_action=robot_3_amcl_active_gate, on_exit=[initial_pose_bootstrap]))
    start_localization_owners_after_amcl_seed = RegisterEventHandler(OnProcessExit(target_action=initial_pose_bootstrap, on_exit=[robot_1_localization_supervisor, robot_2_localization_supervisor, robot_3_localization_supervisor, physical_stability_supervisor, TimerAction(period=0.75, actions=[initial_gt_alignment_bootstrap])]))

    def localization_bootstrap_exit_actions(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason=f'[LOCALIZATION BOOTSTRAP FATAL] three_robot_localization_bootstrap exited with code {event.returncode}; refusing to start Nav2 without all robots ready.'))]
        return [*stagger_nodes(robot_1_nav2['servers']), TimerAction(period=0.1, actions=[robot_1_nav2_services_ready])]
    start_robot_1_nav2_servers_after_localization = RegisterEventHandler(OnProcessExit(target_action=initial_gt_alignment_bootstrap, on_exit=localization_bootstrap_exit_actions))
    start_robot_1_nav2_manager_after_services = RegisterEventHandler(OnProcessExit(target_action=robot_1_nav2_services_ready, on_exit=[robot_1_nav2['lifecycle_manager'], TimerAction(period=0.75, actions=[robot_1_nav2_ready])]))
    start_robot_2_nav2_servers_after_robot_1 = RegisterEventHandler(OnProcessExit(target_action=robot_1_nav2_ready, on_exit=[*stagger_nodes(robot_2_nav2['servers']), TimerAction(period=0.1, actions=[robot_2_nav2_services_ready])]))
    start_robot_2_nav2_manager_after_services = RegisterEventHandler(OnProcessExit(target_action=robot_2_nav2_services_ready, on_exit=[robot_2_nav2['lifecycle_manager'], TimerAction(period=0.75, actions=[robot_2_nav2_ready])]))
    start_robot_3_nav2_servers_after_robot_2 = RegisterEventHandler(OnProcessExit(target_action=robot_2_nav2_ready, on_exit=[*stagger_nodes(robot_3_nav2['servers']), TimerAction(period=0.1, actions=[robot_3_nav2_services_ready])]))
    start_robot_3_nav2_manager_after_services = RegisterEventHandler(OnProcessExit(target_action=robot_3_nav2_services_ready, on_exit=[robot_3_nav2['lifecycle_manager'], TimerAction(period=0.75, actions=[robot_3_nav2_ready])]))
    start_human_nav2_servers_after_robot_3 = RegisterEventHandler(OnProcessExit(target_action=robot_3_nav2_ready, on_exit=[*stagger_nodes(human_nav2['servers'], step_sec=0.3), TimerAction(period=0.1, actions=[human_nav2_services_ready])]))
    start_human_nav2_manager_after_services = RegisterEventHandler(OnProcessExit(target_action=human_nav2_services_ready, on_exit=[human_nav2['lifecycle_manager'], TimerAction(period=0.75, actions=[human_nav2_ready])]))
    start_runtime_nodes_after_human_nav2 = RegisterEventHandler(OnProcessExit(target_action=human_nav2_ready, on_exit=[recovery_cmd_vel_gate_robot_1, recovery_cmd_vel_gate_robot_2, recovery_cmd_vel_gate_robot_3, formation_mux_robot_2, formation_mux_robot_3, formation_follower_robot_2, formation_follower_robot_3, shelf_escape_robot_1, shelf_escape_robot_2, shelf_escape_robot_3, multi_robot_nav2_goal_router, human_nav2['goal_bridge'], TimerAction(period=0.25, actions=[wait_for_nav2_actions])]))
    start_route_manager_after_nav2_actions = RegisterEventHandler(OnProcessExit(target_action=wait_for_nav2_actions, on_exit=[multi_robot_route_manager]))
    start_rviz_after_nav2_actions = RegisterEventHandler(OnProcessExit(target_action=wait_for_nav2_actions, on_exit=[TimerAction(period=1.5, actions=[rviz])]))
    start_fleet_after_initial_gt_alignment = RegisterEventHandler(OnProcessExit(target_action=initial_gt_alignment_bootstrap, on_exit=[TimerAction(period=0.75, actions=[fleet_foundation])]))
    return LaunchDescription([start_fleet_after_initial_gt_alignment, set_motion_lock_plugin_path, set_clone_resource_path, single_robot_bookstore_base, extra_robot_bridge, robot_2_state_publisher, robot_3_state_publisher, robot_2_joint_state_publisher, robot_3_joint_state_publisher, robot_2_odom_tf, robot_3_odom_tf, spawn_robot_2_after_original, spawn_robot_3_after_robot_2, start_robot_readiness_after_robot_3, start_world_dependents_after_gazebo, start_amcl_after_prerequisites, start_robot_1_amcl_manager_after_services, start_robot_2_amcl_manager_after_robot_1, start_robot_3_amcl_manager_after_robot_2, start_initial_pose_after_robot_3_amcl, start_localization_owners_after_amcl_seed, start_robot_1_nav2_servers_after_localization, start_robot_1_nav2_manager_after_services, start_robot_2_nav2_servers_after_robot_1, start_robot_2_nav2_manager_after_services, start_robot_3_nav2_servers_after_robot_2, start_robot_3_nav2_manager_after_services, start_human_nav2_servers_after_robot_3, start_human_nav2_manager_after_services, start_runtime_nodes_after_human_nav2, start_route_manager_after_nav2_actions, start_rviz_after_nav2_actions, TimerAction(period=0.5, actions=[wait_for_gazebo_ready])])
