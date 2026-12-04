#!/usr/bin/env python3

import json
import math
import threading
import time
from typing import Any, Dict, Optional, Set, Tuple

import yaml

import rclpy

# OMOKAI_PRECISION_DOCK_GOAL_CHECKER_V1
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from omokai_interfaces.action import DockAgent
from omokai_interfaces.srv import (
    AcquireNavigationOwnership,
    ReleaseNavigationOwnership,
)


class AgentDockingManager(Node):
    """Generic home-pose docking with arbiter, recovery, and live TF telemetry."""

    STATE_PREPARING = 'PREPARING'
    STATE_PREEMPTING = 'PREEMPTING_ACTIVE_MISSION'
    STATE_WAITING_LOCALIZATION = 'WAITING_LOCALIZATION'
    STATE_WAITING_NAV_SERVER = 'WAITING_FOR_NAVIGATION'
    STATE_SENDING_GOAL = 'SENDING_NAVIGATION_GOAL'
    STATE_NAVIGATING = 'NAVIGATING_TO_HOME'
    STATE_WAITING_RECOVERY = 'WAITING_LOCALIZATION_RECOVERY'
    STATE_WAITING_SUPERVISOR_RESUME = 'WAITING_SUPERVISOR_RESUMED_GOAL'
    STATE_SETTLING = 'SETTLING_AT_DOCK'
    STATE_CORRECTING = 'CORRECTING_DOCK_POSE'
    STATE_VERIFYING = 'VERIFYING_DOCK'
    STATE_DOCKED = 'DOCKED'
    STATE_FAILED = 'FAILED'
    STATE_CANCELED = 'CANCELED'

    ACTIVE_STATUSES = {
        GoalStatus.STATUS_ACCEPTED,
        GoalStatus.STATUS_EXECUTING,
        GoalStatus.STATUS_CANCELING,
    }

    STATUS_NAMES = {
        GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
        GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
        GoalStatus.STATUS_EXECUTING: 'EXECUTING',
        GoalStatus.STATUS_CANCELING: 'CANCELING',
        GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
        GoalStatus.STATUS_CANCELED: 'CANCELED',
        GoalStatus.STATUS_ABORTED: 'ABORTED',
    }

    def __init__(self):
        super().__init__('agent_docking_manager')
        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        default_config = (
            get_package_share_directory('omokai_navigation')
            + '/config/agent_docks.yaml'
        )

        self.declare_parameter('config_file', default_config)
        self.declare_parameter('navigation_server_timeout', 10.0)
        self.declare_parameter('verification_tf_timeout', 2.0)
        self.declare_parameter('abort_decision_wait_sec', 4.5)
        self.declare_parameter('cancel_decision_wait_sec', 1.0)
        self.declare_parameter('supervisor_resume_wait_sec', 10.0)
        self.declare_parameter('poll_hz', 10.0)
        self.declare_parameter('precision_max_attempts', 3)
        self.declare_parameter('settle_time_sec', 0.75)
        self.declare_parameter('correction_retry_delay_sec', 0.50)
        # Docking observability / timing diagnostics.
        self.declare_parameter('telemetry_log_interval_sec', 1.0)
        self.declare_parameter('telemetry_publish_hz', 5.0)
        self.declare_parameter('telemetry_tf_timeout_sec', 0.03)
        self.declare_parameter('near_goal_distance_m', 0.50)

        # Navigation arbiter integration.
        self.declare_parameter('arbiter_enabled', True)
        self.declare_parameter(
            'arbiter_acquire_service',
            '/omokai/navigation_arbiter/acquire',
        )
        self.declare_parameter(
            'arbiter_release_service',
            '/omokai/navigation_arbiter/release',
        )
        self.declare_parameter('arbiter_requester', 'agent_docking_manager')
        self.declare_parameter('arbiter_service_timeout_sec', 3.0)

        self.config_file = str(self.get_parameter('config_file').value)
        self.navigation_server_timeout = max(
            0.1, float(self.get_parameter('navigation_server_timeout').value)
        )
        self.verification_tf_timeout = max(
            0.1, float(self.get_parameter('verification_tf_timeout').value)
        )
        self.abort_decision_wait_sec = max(
            0.0, float(self.get_parameter('abort_decision_wait_sec').value)
        )
        self.cancel_decision_wait_sec = max(
            0.0, float(self.get_parameter('cancel_decision_wait_sec').value)
        )
        self.supervisor_resume_wait_sec = max(
            0.0, float(self.get_parameter('supervisor_resume_wait_sec').value)
        )
        self.precision_max_attempts = max(
            1, int(self.get_parameter('precision_max_attempts').value)
        )
        self.settle_time_sec = max(
            0.0, float(self.get_parameter('settle_time_sec').value)
        )
        self.correction_retry_delay_sec = max(
            0.0, float(self.get_parameter('correction_retry_delay_sec').value)
        )
        self.telemetry_log_interval_sec = max(
            0.1,
            float(self.get_parameter('telemetry_log_interval_sec').value),
        )
        telemetry_publish_hz = max(
            0.2,
            float(self.get_parameter('telemetry_publish_hz').value),
        )
        self.telemetry_publish_period = 1.0 / telemetry_publish_hz
        self.telemetry_tf_timeout_sec = max(
            0.0,
            float(self.get_parameter('telemetry_tf_timeout_sec').value),
        )
        self.near_goal_distance_m = max(
            0.05,
            float(self.get_parameter('near_goal_distance_m').value),
        )
        self.arbiter_enabled = bool(
            self.get_parameter('arbiter_enabled').value
        )
        self.arbiter_acquire_service = str(
            self.get_parameter('arbiter_acquire_service').value
        )
        self.arbiter_release_service = str(
            self.get_parameter('arbiter_release_service').value
        )
        self.arbiter_requester = str(
            self.get_parameter('arbiter_requester').value
        ).strip()
        self.arbiter_service_timeout_sec = max(
            0.1,
            float(self.get_parameter('arbiter_service_timeout_sec').value),
        )
        poll_hz = max(1.0, float(self.get_parameter('poll_hz').value))
        self.poll_period = 1.0 / poll_hz

        self.agents = self.load_config(self.config_file)

        retained_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        action_status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self, spin_thread=False
        )

        # Per-agent live docking telemetry. This is independent of Nav2's
        # distance_remaining field, which may be zero or unavailable for the
        # human actor. We compute direct TF position/yaw error to the dock.
        self.docking_telemetry_pub = self.create_publisher(
            String,
            '/omokai/docking/telemetry',
            retained_qos,
        )
        self.docking_telemetry_pubs: Dict[str, Any] = {
            agent_id: self.create_publisher(
                String,
                f'/omokai/agents/{agent_id}/docking_telemetry',
                retained_qos,
            )
            for agent_id in self.agents
        }

        self.last_telemetry_publish_monotonic: Dict[str, float] = {}
        self.last_telemetry_log_monotonic: Dict[str, float] = {}
        self.last_pose_sample_by_agent: Dict[str, Dict[str, float]] = {}

        self.active_agents: Set[str] = set()
        self.localization_ready = False
        self.localization_ready_received = False

        # Current robot recovery supervisor watches /navigate_to_pose.
        self.robot_nav_action_name = '/navigate_to_pose'
        self.robot_nav_status_topic = '/navigate_to_pose/_action/status'

        self.robot_nav_statuses: Dict[str, int] = {}
        self.robot_goal_first_seen_seq: Dict[str, int] = {}
        self.robot_status_sequence = 0

        self.nav_clients: Dict[str, ActionClient] = {}
        self.cancel_all_clients: Dict[str, Any] = {}

        # Per-agent DOCKING ownership held through the navigation arbiter.
        self.docking_ownership_held: Set[str] = set()

        self.arbiter_acquire_client = self.create_client(
            AcquireNavigationOwnership,
            self.arbiter_acquire_service,
            callback_group=self.callback_group,
        )
        self.arbiter_release_client = self.create_client(
            ReleaseNavigationOwnership,
            self.arbiter_release_service,
            callback_group=self.callback_group,
        )

        for config in self.agents.values():
            action_name = str(config['navigation']['action_name'])
            if action_name in self.nav_clients:
                continue

            self.nav_clients[action_name] = ActionClient(
                self,
                NavigateToPose,
                action_name,
                callback_group=self.callback_group,
            )
            self.cancel_all_clients[action_name] = self.create_client(
                CancelGoal,
                action_name.rstrip('/') + '/_action/cancel_goal',
                callback_group=self.callback_group,
            )

        self.controller_parameter_clients: Dict[
            str,
            AsyncParameterClient,
        ] = {}
        self.controller_nodes_by_agent: Dict[str, str] = {}

        for agent_id, config in self.agents.items():
            navigation = config['navigation']
            action_name = str(navigation['action_name']).rstrip('/')
            controller_node = str(
                navigation.get(
                    'controller_server_node',
                    (
                        action_name.removesuffix(
                            '/navigate_to_pose'
                        )
                        + '/controller_server'
                    ),
                )
            )

            self.controller_nodes_by_agent[agent_id] = controller_node
            self.controller_parameter_clients[agent_id] = (
                AsyncParameterClient(
                    self,
                    controller_node,
                    callback_group=self.callback_group,
                )
            )

        # --------------------------------------------------------------
        # Optional per-agent mission preemption.
        #
        # Example for human_1:
        #
        #   mission_preemption:
        #     enabled: true
        #     route_active_topic: /omokai/human_route/active
        #     route_stop_service: /omokai/human_route/stop
        #     preempt_navigation: true
        #     timeout_sec: 8.0
        #     navigation_cancel_timeout_sec: 5.0
        #     settle_time_sec: 0.25
        #
        # This lets DOCK take priority over an active route and over any
        # existing direct NavigateToPose goal for the same agent.
        # --------------------------------------------------------------

        self.route_active_by_agent: Dict[str, bool] = {}
        self.route_active_received_by_agent: Dict[str, bool] = {}
        self.route_stop_clients: Dict[str, Any] = {}
        self.route_active_subscriptions = []

        self.preemption_nav_statuses: Dict[str, Dict[str, int]] = {}
        self.preemption_nav_status_received: Dict[str, bool] = {}
        self.preemption_nav_status_subscriptions = []

        for agent_id, config in self.agents.items():
            preemption = config.get('mission_preemption', {}) or {}
            if not bool(preemption.get('enabled', False)):
                continue

            route_active_topic = str(
                preemption.get('route_active_topic', '')
            ).strip()
            route_stop_service = str(
                preemption.get('route_stop_service', '')
            ).strip()
            action_name = str(config['navigation']['action_name'])

            self.route_active_by_agent[agent_id] = False
            self.route_active_received_by_agent[agent_id] = False

            if route_active_topic:
                subscription = self.create_subscription(
                    Bool,
                    route_active_topic,
                    lambda msg, current_agent_id=agent_id:
                        self.route_active_callback(current_agent_id, msg),
                    retained_qos,
                    callback_group=self.callback_group,
                )
                self.route_active_subscriptions.append(subscription)

            if route_stop_service:
                self.route_stop_clients[agent_id] = self.create_client(
                    Trigger,
                    route_stop_service,
                    callback_group=self.callback_group,
                )

            if action_name not in self.preemption_nav_statuses:
                self.preemption_nav_statuses[action_name] = {}
                self.preemption_nav_status_received[action_name] = False

                status_topic = (
                    action_name.rstrip('/')
                    + '/_action/status'
                )

                subscription = self.create_subscription(
                    GoalStatusArray,
                    status_topic,
                    lambda msg, current_action_name=action_name:
                        self.preemption_navigation_status_callback(
                            current_action_name,
                            msg,
                        ),
                    action_status_qos,
                    callback_group=self.callback_group,
                )
                self.preemption_nav_status_subscriptions.append(
                    subscription
                )

        self.localization_ready_sub = self.create_subscription(
            Bool,
            '/omokai/localization_ready',
            self.localization_ready_callback,
            retained_qos,
            callback_group=self.callback_group,
        )

        self.robot_nav_status_sub = self.create_subscription(
            GoalStatusArray,
            self.robot_nav_status_topic,
            self.robot_navigation_status_callback,
            action_status_qos,
            callback_group=self.callback_group,
        )

        self.docking_active_pub = self.create_publisher(
            Bool,
            '/omokai/docking/active',
            retained_qos,
        )

        self.dock_action_server = ActionServer(
            self,
            DockAgent,
            '/omokai/dock_agent',
            execute_callback=self.execute_dock_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        self.publish_docking_active()

        self.get_logger().info('==========================================')
        self.get_logger().info('Agent Docking Manager started')
        self.get_logger().info(f'Loaded agents: {list(self.agents.keys())}')
        self.get_logger().info('Robot recovery integration: ENABLED')
        self.get_logger().info('  readiness: /omokai/localization_ready')
        self.get_logger().info('  nav status: /navigate_to_pose/_action/status')
        self.get_logger().info('  mission signal: /omokai/docking/active')

        preemptible_agents = [
            agent_id
            for agent_id, config in self.agents.items()
            if bool(
                (config.get('mission_preemption', {}) or {}).get(
                    'enabled',
                    False,
                )
            )
        ]
        self.get_logger().info(
            f'DOCK mission preemption enabled for: {preemptible_agents}'
        )
        self.get_logger().info(
            f'Navigation arbiter: enabled={self.arbiter_enabled}, '
            f'requester={self.arbiter_requester}'
        )
        self.get_logger().info(
            'Live dock telemetry: TF-derived distance, yaw error, '
            'estimated speed, elapsed time, and navigation phase'
        )
        self.get_logger().info('==========================================')

    # ------------------------------------------------------------------
    # Configuration
    # ------------------------------------------------------------------

    def load_config(self, path: str) -> Dict[str, Dict[str, Any]]:
        try:
            with open(path, 'r', encoding='utf-8') as file:
                data = yaml.safe_load(file)
        except FileNotFoundError as exc:
            raise RuntimeError(f'Docking config not found: {path}') from exc
        except yaml.YAMLError as exc:
            raise RuntimeError(f'Invalid docking YAML: {exc}') from exc

        agents = (data or {}).get('agents')
        if not isinstance(agents, dict) or not agents:
            raise RuntimeError('agent_docks.yaml must contain a non-empty agents dictionary.')

        for agent_id, config in agents.items():
            dock = config.get('dock', {})
            nav = config.get('navigation', {})
            pose = dock.get('pose', {})

            if not nav.get('action_name'):
                raise RuntimeError(f'{agent_id}: missing navigation.action_name')
            if not nav.get('robot_base_frame'):
                raise RuntimeError(f'{agent_id}: missing navigation.robot_base_frame')
            for key in ('x', 'y', 'yaw'):
                if key not in pose:
                    raise RuntimeError(f'{agent_id}: missing dock.pose.{key}')

            preemption = config.get('mission_preemption', {}) or {}
            if bool(preemption.get('enabled', False)):
                has_route_interface = bool(
                    str(preemption.get('route_active_topic', '')).strip()
                    or str(preemption.get('route_stop_service', '')).strip()
                )
                preempt_navigation = bool(
                    preemption.get('preempt_navigation', True)
                )

                if not has_route_interface and not preempt_navigation:
                    raise RuntimeError(
                        f'{agent_id}: mission_preemption is enabled but '
                        'no route interface is configured and '
                        'preempt_navigation is false.'
                    )

        return agents

    @staticmethod
    def uses_robot_localization_recovery(config: Dict[str, Any]) -> bool:
        nav = config.get('navigation', {})
        return bool(nav.get('requires_localization_ready', False))

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------

    def localization_ready_callback(self, msg: Bool):
        with self.lock:
            previous = self.localization_ready
            self.localization_ready = bool(msg.data)
            self.localization_ready_received = True

        if previous != self.localization_ready:
            self.get_logger().info(
                f'Localization readiness changed: '
                f'{previous} -> {self.localization_ready}'
            )

    def robot_navigation_status_callback(self, msg: GoalStatusArray):
        statuses: Dict[str, int] = {}

        with self.lock:
            for entry in msg.status_list:
                goal_id = self.goal_id_to_hex(entry.goal_info.goal_id)
                statuses[goal_id] = int(entry.status)

                if goal_id not in self.robot_goal_first_seen_seq:
                    self.robot_status_sequence += 1
                    self.robot_goal_first_seen_seq[goal_id] = (
                        self.robot_status_sequence
                    )

            self.robot_nav_statuses = statuses

    def route_active_callback(self, agent_id: str, msg: Bool):
        with self.lock:
            previous = self.route_active_by_agent.get(agent_id, False)
            current = bool(msg.data)
            self.route_active_by_agent[agent_id] = current
            self.route_active_received_by_agent[agent_id] = True

        if previous != current:
            self.get_logger().info(
                f'Route activity for {agent_id}: '
                f'{previous} -> {current}'
            )

    def preemption_navigation_status_callback(
        self,
        action_name: str,
        msg: GoalStatusArray,
    ):
        statuses: Dict[str, int] = {}

        for entry in msg.status_list:
            goal_id = self.goal_id_to_hex(entry.goal_info.goal_id)
            statuses[goal_id] = int(entry.status)

        with self.lock:
            self.preemption_nav_statuses[action_name] = statuses
            self.preemption_nav_status_received[action_name] = True

    # ------------------------------------------------------------------
    # Navigation ownership / arbiter integration
    # ------------------------------------------------------------------

    def acquire_docking_ownership(
        self,
        outer_goal_handle,
        agent_id: str,
    ) -> Tuple[str, str]:
        if not self.arbiter_enabled:
            with self.lock:
                self.docking_ownership_held.add(agent_id)
            return (
                'GRANTED',
                f'Arbiter disabled; DOCKING ownership assumed for {agent_id}.',
            )

        if outer_goal_handle.is_cancel_requested:
            return (
                'CANCELED',
                f'Docking canceled before ownership acquisition for {agent_id}.',
            )

        if (
            not self.arbiter_acquire_client.service_is_ready()
            and not self.arbiter_acquire_client.wait_for_service(
                timeout_sec=self.arbiter_service_timeout_sec
            )
        ):
            return (
                'FAILED',
                'Navigation arbiter acquire service is unavailable: '
                f'{self.arbiter_acquire_service}',
            )

        request = AcquireNavigationOwnership.Request()
        request.agent_id = agent_id
        request.requester = self.arbiter_requester
        request.requested_owner = 'DOCKING'
        request.allow_preempt = True

        self.publish_feedback(
            outer_goal_handle,
            self.STATE_PREEMPTING,
            -1.0,
        )

        self.get_logger().warning(
            f'Requesting DOCKING ownership for {agent_id}. '
            'DOCKING may preempt ROUTE, DIRECT_NAV, FOLLOW, or STAYING.'
        )

        future = self.arbiter_acquire_client.call_async(request)

        wait_outcome = self.wait_future_with_cancel(
            future,
            outer_goal_handle,
            self.arbiter_service_timeout_sec,
        )

        if wait_outcome == 'CANCELED':
            return (
                'CANCELED',
                f'Docking canceled while acquiring ownership for {agent_id}.',
            )

        if wait_outcome != 'DONE':
            return (
                'FAILED',
                f'Timed out acquiring DOCKING ownership for {agent_id}.',
            )

        try:
            response = future.result()
        except Exception as exc:
            return (
                'FAILED',
                f'DOCKING ownership request failed for {agent_id}: {exc}',
            )

        if not response.granted:
            return (
                'FAILED',
                f'DOCKING ownership denied for {agent_id}: '
                f'{response.message}',
            )

        with self.lock:
            self.docking_ownership_held.add(agent_id)

        self.get_logger().warning(
            f'DOCKING ownership GRANTED for {agent_id}: '
            f'{response.message}'
        )

        return 'GRANTED', str(response.message)

    def release_docking_ownership(self, agent_id: str):
        with self.lock:
            held = agent_id in self.docking_ownership_held

        if not held:
            return

        if not self.arbiter_enabled:
            with self.lock:
                self.docking_ownership_held.discard(agent_id)
            return

        if (
            not self.arbiter_release_client.service_is_ready()
            and not self.arbiter_release_client.wait_for_service(
                timeout_sec=self.arbiter_service_timeout_sec
            )
        ):
            self.get_logger().error(
                f'Could not release DOCKING ownership for {agent_id}: '
                f'arbiter release service unavailable '
                f'({self.arbiter_release_service}).'
            )
            return

        request = ReleaseNavigationOwnership.Request()
        request.agent_id = agent_id
        request.requester = self.arbiter_requester

        future = self.arbiter_release_client.call_async(request)

        if not self.wait_future(
            future,
            self.arbiter_service_timeout_sec,
        ):
            self.get_logger().error(
                f'Timed out releasing DOCKING ownership for {agent_id}.'
            )
            return

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'DOCKING ownership release failed for {agent_id}: {exc}'
            )
            return

        if response.released:
            with self.lock:
                self.docking_ownership_held.discard(agent_id)

            self.get_logger().info(
                f'DOCKING ownership released for {agent_id}: '
                f'{response.message}'
            )
            return

        if (
            str(response.current_owner).strip().upper() != 'DOCKING'
            or str(response.current_requester).strip()
            != self.arbiter_requester
        ):
            with self.lock:
                self.docking_ownership_held.discard(agent_id)

        self.get_logger().warning(
            f'DOCKING ownership release was not applied for {agent_id}: '
            f'{response.message}'
        )

    def wait_parameter_future(
        self,
        future,
        timeout_sec: float,
    ) -> bool:
        deadline = time.monotonic() + max(
            0.1,
            float(timeout_sec),
        )

        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                return False
            time.sleep(self.poll_period)

        return bool(future.done())

    def configure_docking_goal_checker(
        self,
        agent_id: str,
        docking_mode: bool,
    ) -> Tuple[bool, str]:
        config = self.agents[agent_id]
        navigation = config['navigation']
        goal_checker = (
            navigation.get('docking_goal_checker', {}) or {}
        )

        if not bool(goal_checker.get('enabled', True)):
            return True, (
                f'Dynamic docking goal checker disabled for {agent_id}.'
            )

        plugin = str(
            goal_checker.get(
                'plugin_name',
                'general_goal_checker',
            )
        ).strip()

        if docking_mode:
            xy_tolerance = float(
                goal_checker.get(
                    'docking_xy_goal_tolerance',
                    0.05,
                )
            )
            yaw_tolerance = float(
                goal_checker.get(
                    'docking_yaw_goal_tolerance',
                    0.05,
                )
            )
            stateful = bool(
                goal_checker.get(
                    'docking_stateful',
                    False,
                )
            )
            mode_name = 'precision docking'
        else:
            xy_tolerance = float(
                goal_checker.get(
                    'normal_xy_goal_tolerance',
                    0.25,
                )
            )
            yaw_tolerance = float(
                goal_checker.get(
                    'normal_yaw_goal_tolerance',
                    0.18,
                )
            )
            stateful = bool(
                goal_checker.get(
                    'normal_stateful',
                    True,
                )
            )
            mode_name = 'normal navigation'

        client = self.controller_parameter_clients.get(
            agent_id
        )
        controller_node = self.controller_nodes_by_agent.get(
            agent_id,
            'unknown controller',
        )

        if client is None:
            return False, (
                f'No controller parameter client for {agent_id}.'
            )

        service_timeout = max(
            0.5,
            float(
                goal_checker.get(
                    'parameter_service_timeout_sec',
                    5.0,
                )
            ),
        )

        if not client.wait_for_services(
            timeout_sec=service_timeout
        ):
            return False, (
                f'Parameter services unavailable for '
                f'{controller_node}.'
            )

        parameters = [
            Parameter(
                f'{plugin}.xy_goal_tolerance',
                Parameter.Type.DOUBLE,
                xy_tolerance,
            ),
            Parameter(
                f'{plugin}.yaw_goal_tolerance',
                Parameter.Type.DOUBLE,
                yaw_tolerance,
            ),
            Parameter(
                f'{plugin}.stateful',
                Parameter.Type.BOOL,
                stateful,
            ),
        ]

        try:
            future = client.set_parameters(parameters)
        except Exception as exc:
            return False, (
                f'Could not request {mode_name} parameters from '
                f'{controller_node}: {exc}'
            )

        if not self.wait_parameter_future(
            future,
            service_timeout,
        ):
            return False, (
                f'Timed out applying {mode_name} parameters to '
                f'{controller_node}.'
            )

        try:
            response = future.result()
            results = list(response.results)
        except Exception as exc:
            return False, (
                f'Parameter response failed for '
                f'{controller_node}: {exc}'
            )

        failures = [
            result.reason or 'parameter rejected'
            for result in results
            if not result.successful
        ]

        if failures:
            return False, (
                f'{controller_node} rejected {mode_name} settings: '
                + '; '.join(failures)
            )

        self.get_logger().warning(
            f'{agent_id}: {mode_name} goal checker applied on '
            f'{controller_node}: xy={xy_tolerance:.3f}m, '
            f'yaw={yaw_tolerance:.3f}rad, stateful={stateful}'
        )

        return True, (
            f'{mode_name} goal checker configured for {agent_id}.'
        )

    # ------------------------------------------------------------------
    # DockAgent action callbacks
    # ------------------------------------------------------------------

    def goal_callback(self, request: DockAgent.Goal) -> GoalResponse:
        agent_id = request.agent_id.strip()

        if not agent_id or agent_id not in self.agents:
            self.get_logger().warning(
                f'Rejecting unknown docking agent: {agent_id!r}'
            )
            return GoalResponse.REJECT

        with self.lock:
            if agent_id in self.active_agents:
                self.get_logger().warning(
                    f'Rejecting duplicate docking goal for {agent_id}'
                )
                return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().warning(
            f'DockAgent cancel requested for '
            f'{goal_handle.request.agent_id.strip()}'
        )
        return CancelResponse.ACCEPT

    def execute_dock_callback(self, goal_handle) -> DockAgent.Result:
        agent_id = goal_handle.request.agent_id.strip()
        ownership_acquired = False
        goal_checker_tightened = False

        with self.lock:
            if agent_id in self.active_agents:
                return self.abort_result(
                    goal_handle,
                    f'Agent "{agent_id}" is already docking.',
                )
            self.active_agents.add(agent_id)

        self.publish_docking_active()

        try:
            ownership_outcome, ownership_message = (
                self.acquire_docking_ownership(
                    outer_goal_handle=goal_handle,
                    agent_id=agent_id,
                )
            )

            if ownership_outcome == 'CANCELED':
                return self.canceled_result(
                    goal_handle,
                    ownership_message,
                )

            if ownership_outcome != 'GRANTED':
                return self.abort_result(
                    goal_handle,
                    ownership_message,
                )

            ownership_acquired = True

            configured, configure_message = (
                self.configure_docking_goal_checker(
                    agent_id=agent_id,
                    docking_mode=True,
                )
            )

            if not configured:
                return self.abort_result(
                    goal_handle,
                    configure_message,
                )

            goal_checker_tightened = True
            return self.perform_docking(goal_handle, agent_id)

        except Exception as exc:
            self.get_logger().error(
                f'Unhandled docking error for {agent_id}: {exc}'
            )
            return self.abort_result(
                goal_handle,
                f'Docking failed due to internal error: {exc}',
            )

        finally:
            if goal_checker_tightened:
                restored, restore_message = (
                    self.configure_docking_goal_checker(
                        agent_id=agent_id,
                        docking_mode=False,
                    )
                )
                if not restored:
                    self.get_logger().error(
                        f'Could not restore normal Nav2 goal-checker '
                        f'settings for {agent_id}: {restore_message}'
                    )

            if ownership_acquired:
                self.release_docking_ownership(agent_id)

            with self.lock:
                self.active_agents.discard(agent_id)

            self.publish_docking_active()

    def perform_docking(self, goal_handle, agent_id: str) -> DockAgent.Result:
        docking_started_monotonic = time.monotonic()

        config = self.agents[agent_id]
        dock = config['dock']
        nav = config['navigation']
        pose = dock['pose']

        action_name = str(nav['action_name'])
        frame_id = str(dock.get('frame_id', 'map'))
        base_frame = str(nav['robot_base_frame'])
        recovery_enabled = self.uses_robot_localization_recovery(config)

        target_x = float(pose['x'])
        target_y = float(pose['y'])
        target_yaw = float(pose['yaw'])
        position_tolerance = float(dock.get('position_tolerance', 0.35))
        yaw_tolerance = float(dock.get('yaw_tolerance', 0.20))

        self.publish_feedback(goal_handle, self.STATE_PREPARING, -1.0)

        self.get_logger().info('==========================================')
        self.get_logger().info(f'DOCKING STARTED: {agent_id}')
        self.get_logger().info(f'Action: {action_name}')
        self.get_logger().info(
            f'Home target: x={target_x:.3f}, y={target_y:.3f}, '
            f'yaw={target_yaw:.3f}'
        )
        self.get_logger().info(f'Recovery integration: {recovery_enabled}')
        self.get_logger().info('==========================================')

        preempt_outcome, preempt_message = (
            self.preempt_conflicting_mission(
                outer_goal_handle=goal_handle,
                agent_id=agent_id,
                action_name=action_name,
                config=config,
            )
        )

        if preempt_outcome == 'CANCELED':
            return self.canceled_result(
                goal_handle,
                preempt_message,
            )

        if preempt_outcome != 'READY':
            return self.abort_result(
                goal_handle,
                preempt_message,
            )

        if recovery_enabled:
            wait_result = self.wait_until_localization_ready(
                goal_handle,
                self.STATE_WAITING_LOCALIZATION,
            )
            if wait_result == 'CANCELED':
                return self.canceled_result(
                    goal_handle,
                    f'Docking canceled while waiting for localization for {agent_id}.',
                )

        nav_client = self.nav_clients[action_name]
        self.publish_feedback(goal_handle, self.STATE_WAITING_NAV_SERVER, -1.0)

        if not nav_client.wait_for_server(
            timeout_sec=self.navigation_server_timeout
        ):
            return self.abort_result(
                goal_handle,
                f'NavigateToPose server unavailable: {action_name}',
            )

        precision_max_attempts = max(
            1,
            int(dock.get('precision_max_attempts', self.precision_max_attempts)),
        )
        settle_time_sec = max(
            0.0,
            float(dock.get('settle_time_sec', self.settle_time_sec)),
        )
        correction_retry_delay_sec = max(
            0.0,
            float(
                dock.get(
                    'correction_retry_delay_sec',
                    self.correction_retry_delay_sec,
                )
            ),
        )

        final_verify_message = ''

        for attempt in range(1, precision_max_attempts + 1):
            if goal_handle.is_cancel_requested:
                self.cancel_all_navigation_goals(action_name)
                return self.canceled_result(
                    goal_handle,
                    f'Docking canceled for {agent_id}.',
                )

            if attempt == 1:
                self.get_logger().info(
                    f'Docking navigation attempt {attempt}/{precision_max_attempts} '
                    f'for {agent_id}'
                )
            else:
                self.publish_feedback(
                    goal_handle,
                    self.STATE_CORRECTING,
                    -1.0,
                )
                self.get_logger().warning(
                    f'Precision correction attempt {attempt}/{precision_max_attempts} '
                    f'for {agent_id}. Resending the exact home pose.'
                )

                if correction_retry_delay_sec > 0.0:
                    deadline = time.monotonic() + correction_retry_delay_sec
                    while rclpy.ok() and time.monotonic() < deadline:
                        if goal_handle.is_cancel_requested:
                            self.cancel_all_navigation_goals(action_name)
                            return self.canceled_result(
                                goal_handle,
                                f'Docking canceled for {agent_id}.',
                            )
                        time.sleep(self.poll_period)

            nav_goal = self.build_nav_goal(
                frame_id,
                target_x,
                target_y,
                target_yaw,
            )

            outcome, message = self.navigate_with_recovery(
                outer_goal_handle=goal_handle,
                agent_id=agent_id,
                action_name=action_name,
                nav_goal=nav_goal,
                recovery_enabled=recovery_enabled,
                frame_id=frame_id,
                base_frame=base_frame,
                target_x=target_x,
                target_y=target_y,
                target_yaw=target_yaw,
                position_tolerance=position_tolerance,
                yaw_tolerance=yaw_tolerance,
            )

            if outcome == 'CANCELED':
                return self.canceled_result(goal_handle, message)
            if outcome != 'SUCCEEDED':
                return self.abort_result(goal_handle, message)

            # Give TF / actor pose / Gazebo state a short time to settle before
            # final verification. This avoids verifying a transient pose sample.
            self.publish_feedback(goal_handle, self.STATE_SETTLING, 0.0)
            settle_deadline = time.monotonic() + settle_time_sec

            while rclpy.ok() and time.monotonic() < settle_deadline:
                if goal_handle.is_cancel_requested:
                    self.cancel_all_navigation_goals(action_name)
                    return self.canceled_result(
                        goal_handle,
                        f'Docking canceled while settling at home for {agent_id}.',
                    )

                if recovery_enabled and not self.get_localization_ready():
                    self.get_logger().warning(
                        f'Localization became unready while {agent_id} was settling '
                        f'at the dock. Waiting for the same LaserScan alignment '
                        f'recovery before verification.'
                    )
                    wait_result = self.wait_until_localization_ready(
                        goal_handle,
                        self.STATE_WAITING_RECOVERY,
                    )
                    if wait_result == 'CANCELED':
                        self.cancel_all_navigation_goals(action_name)
                        return self.canceled_result(
                            goal_handle,
                            f'Docking canceled during final localization recovery '
                            f'for {agent_id}.',
                        )
                    # Restart settling after localization becomes ready again.
                    settle_deadline = time.monotonic() + settle_time_sec

                time.sleep(self.poll_period)

            self.publish_feedback(goal_handle, self.STATE_VERIFYING, 0.0)

            verified, verify_message = self.verify_dock_pose(
                agent_id=agent_id,
                frame_id=frame_id,
                base_frame=base_frame,
                target_x=target_x,
                target_y=target_y,
                target_yaw=target_yaw,
                position_tolerance=position_tolerance,
                yaw_tolerance=yaw_tolerance,
            )

            final_verify_message = verify_message

            if verified:
                break

            if attempt >= precision_max_attempts:
                return self.abort_result(
                    goal_handle,
                    (
                        f'Docking precision failed after {precision_max_attempts} '
                        f'attempt(s). {verify_message}'
                    ),
                )

            self.get_logger().warning(
                f'Dock pose is outside tolerance after attempt '
                f'{attempt}/{precision_max_attempts}: {verify_message}'
            )
            self.get_logger().warning(
                'A new corrective NavigateToPose goal will be sent to the exact '
                'same home x/y/yaw target.'
            )

        self.publish_feedback(goal_handle, self.STATE_DOCKED, 0.0)

        docking_elapsed = time.monotonic() - docking_started_monotonic

        result = DockAgent.Result()
        result.success = True
        result.message = (
            f'Agent "{agent_id}" successfully docked. '
            f'Docking elapsed={docking_elapsed:.2f}s. '
            f'{final_verify_message}'
        )
        goal_handle.succeed()
        self.get_logger().info(result.message)
        return result

    # ------------------------------------------------------------------
    # DOCK-priority mission preemption
    # ------------------------------------------------------------------

    def preempt_conflicting_mission(
        self,
        outer_goal_handle,
        agent_id: str,
        action_name: str,
        config: Dict[str, Any],
    ) -> Tuple[str, str]:
        preemption = config.get('mission_preemption', {}) or {}

        if not bool(preemption.get('enabled', False)):
            return (
                'READY',
                f'No mission preemption configured for {agent_id}.',
            )

        timeout_sec = max(
            0.1,
            float(preemption.get('timeout_sec', 8.0)),
        )
        navigation_cancel_timeout_sec = max(
            0.1,
            float(
                preemption.get(
                    'navigation_cancel_timeout_sec',
                    5.0,
                )
            ),
        )
        settle_time_sec = max(
            0.0,
            float(preemption.get('settle_time_sec', 0.25)),
        )
        preempt_navigation = bool(
            preemption.get('preempt_navigation', True)
        )

        route_active_topic = str(
            preemption.get('route_active_topic', '')
        ).strip()
        route_stop_service = str(
            preemption.get('route_stop_service', '')
        ).strip()

        self.publish_feedback(
            outer_goal_handle,
            self.STATE_PREEMPTING,
            -1.0,
        )

        self.get_logger().warning(
            f'DOCK priority acquired for {agent_id}. '
            'Preempting conflicting route/direct navigation before '
            'sending the docking goal.'
        )

        if outer_goal_handle.is_cancel_requested:
            return (
                'CANCELED',
                f'Docking canceled before mission preemption for {agent_id}.',
            )

        # --------------------------------------------------------------
        # 1. Stop the route manager first.
        #
        # The Human Route Manager does not report route_active=false until
        # its owned NavigateToPose goal has actually been canceled and the
        # route has reached IDLE. Waiting for that signal prevents route and
        # docking from fighting over /human_nav2/navigate_to_pose.
        # --------------------------------------------------------------

        if route_stop_service:
            stop_client = self.route_stop_clients.get(agent_id)

            route_active, route_active_received = (
                self.get_route_active_state(agent_id)
            )

            should_call_stop = route_active or not route_active_received

            if should_call_stop:
                if stop_client is None:
                    return (
                        'FAILED',
                        f'DOCK preemption failed for {agent_id}: no client '
                        f'was created for route stop service '
                        f'{route_stop_service}.',
                    )

                service_wait_sec = min(2.0, timeout_sec)

                if not stop_client.wait_for_service(
                    timeout_sec=service_wait_sec
                ):
                    route_active, route_active_received = (
                        self.get_route_active_state(agent_id)
                    )

                    if route_active or not route_active_received:
                        return (
                            'FAILED',
                            f'DOCK preemption failed for {agent_id}: '
                            f'route stop service unavailable: '
                            f'{route_stop_service}',
                        )
                else:
                    self.get_logger().warning(
                        f'Requesting route stop for {agent_id}: '
                        f'{route_stop_service}'
                    )

                    stop_future = stop_client.call_async(
                        Trigger.Request()
                    )

                    wait_outcome = self.wait_future_with_cancel(
                        stop_future,
                        outer_goal_handle,
                        timeout_sec,
                    )

                    if wait_outcome == 'CANCELED':
                        return (
                            'CANCELED',
                            f'Docking canceled while stopping route for '
                            f'{agent_id}.',
                        )

                    if wait_outcome != 'DONE':
                        return (
                            'FAILED',
                            f'DOCK preemption timed out while calling '
                            f'{route_stop_service} for {agent_id}.',
                        )

                    try:
                        stop_response = stop_future.result()
                    except Exception as exc:
                        return (
                            'FAILED',
                            f'DOCK preemption route-stop service failed for '
                            f'{agent_id}: {exc}',
                        )

                    if stop_response.success:
                        self.get_logger().info(
                            f'Route stop accepted for {agent_id}: '
                            f'{stop_response.message}'
                        )
                    else:
                        # A false response is harmless when the route became
                        # inactive between our retained topic sample and the
                        # service call.
                        route_active, _ = self.get_route_active_state(
                            agent_id
                        )

                        if route_active:
                            return (
                                'FAILED',
                                f'Route stop was rejected for {agent_id}: '
                                f'{stop_response.message}',
                            )

                        self.get_logger().info(
                            f'Route already inactive for {agent_id}: '
                            f'{stop_response.message}'
                        )

        if route_active_topic:
            wait_outcome = self.wait_until_route_inactive(
                outer_goal_handle=outer_goal_handle,
                agent_id=agent_id,
                timeout_sec=timeout_sec,
            )

            if wait_outcome == 'CANCELED':
                return (
                    'CANCELED',
                    f'Docking canceled while waiting for {agent_id} route '
                    'to become inactive.',
                )

            if wait_outcome != 'INACTIVE':
                return (
                    'FAILED',
                    f'DOCK preemption timed out: {agent_id} route remained '
                    f'active on {route_active_topic}.',
                )

        # --------------------------------------------------------------
        # 2. Cancel every existing NavigateToPose goal for this agent.
        #
        # This also preempts a direct RViz/API goal that did not come from
        # the route manager. The docking goal is sent only after this step.
        # --------------------------------------------------------------

        if preempt_navigation:
            had_active_goal = self.has_active_navigation_goal(
                action_name
            )

            if had_active_goal:
                self.get_logger().warning(
                    f'Canceling active navigation on {action_name} before '
                    f'docking {agent_id}.'
                )

            cancel_request_sent = self.cancel_all_navigation_goals(
                action_name
            )

            if not cancel_request_sent and had_active_goal:
                return (
                    'FAILED',
                    f'DOCK preemption could not access the cancel service '
                    f'for {action_name} while an active goal existed.',
                )

            status_received = self.has_preemption_status_received(
                action_name
            )

            if status_received:
                wait_outcome = (
                    self.wait_until_no_active_navigation_goals(
                        outer_goal_handle=outer_goal_handle,
                        action_name=action_name,
                        timeout_sec=navigation_cancel_timeout_sec,
                    )
                )

                if wait_outcome == 'CANCELED':
                    return (
                        'CANCELED',
                        f'Docking canceled while clearing navigation goals '
                        f'for {agent_id}.',
                    )

                if wait_outcome != 'CLEAR':
                    return (
                        'FAILED',
                        f'DOCK preemption timed out waiting for '
                        f'{action_name} to become idle for {agent_id}.',
                    )

        if settle_time_sec > 0.0:
            deadline = time.monotonic() + settle_time_sec

            while rclpy.ok() and time.monotonic() < deadline:
                if outer_goal_handle.is_cancel_requested:
                    return (
                        'CANCELED',
                        f'Docking canceled during preemption settle time '
                        f'for {agent_id}.',
                    )

                self.publish_feedback(
                    outer_goal_handle,
                    self.STATE_PREEMPTING,
                    -1.0,
                )
                time.sleep(self.poll_period)

        self.get_logger().info(
            f'DOCK preemption complete for {agent_id}. '
            'Docking now owns the agent navigation action.'
        )

        return (
            'READY',
            f'Conflicting mission/navigation preempted for {agent_id}.',
        )

    def wait_future_with_cancel(
        self,
        future,
        outer_goal_handle,
        timeout_sec: float,
    ) -> str:
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok() and not future.done():
            if outer_goal_handle.is_cancel_requested:
                return 'CANCELED'

            if time.monotonic() >= deadline:
                return 'TIMEOUT'

            time.sleep(self.poll_period)

        if future.done():
            return 'DONE'

        return 'TIMEOUT'

    def get_route_active_state(
        self,
        agent_id: str,
    ) -> Tuple[bool, bool]:
        with self.lock:
            return (
                bool(self.route_active_by_agent.get(agent_id, False)),
                bool(
                    self.route_active_received_by_agent.get(
                        agent_id,
                        False,
                    )
                ),
            )

    def wait_until_route_inactive(
        self,
        outer_goal_handle,
        agent_id: str,
        timeout_sec: float,
    ) -> str:
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok() and time.monotonic() < deadline:
            if outer_goal_handle.is_cancel_requested:
                return 'CANCELED'

            route_active, route_active_received = (
                self.get_route_active_state(agent_id)
            )

            if route_active_received and not route_active:
                return 'INACTIVE'

            self.publish_feedback(
                outer_goal_handle,
                self.STATE_PREEMPTING,
                -1.0,
            )

            time.sleep(self.poll_period)

        return 'TIMEOUT'

    def has_preemption_status_received(
        self,
        action_name: str,
    ) -> bool:
        with self.lock:
            return bool(
                self.preemption_nav_status_received.get(
                    action_name,
                    False,
                )
            )

    def has_active_navigation_goal(
        self,
        action_name: str,
    ) -> bool:
        with self.lock:
            statuses = dict(
                self.preemption_nav_statuses.get(
                    action_name,
                    {},
                )
            )

        return any(
            status in self.ACTIVE_STATUSES
            for status in statuses.values()
        )

    def wait_until_no_active_navigation_goals(
        self,
        outer_goal_handle,
        action_name: str,
        timeout_sec: float,
    ) -> str:
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok() and time.monotonic() < deadline:
            if outer_goal_handle.is_cancel_requested:
                return 'CANCELED'

            if not self.has_active_navigation_goal(action_name):
                return 'CLEAR'

            self.publish_feedback(
                outer_goal_handle,
                self.STATE_PREEMPTING,
                -1.0,
            )

            time.sleep(self.poll_period)

        return 'TIMEOUT'

    # ------------------------------------------------------------------
    # NavigateToPose + recovery supervisor coordination
    # ------------------------------------------------------------------

    def navigate_with_recovery(
        self,
        outer_goal_handle,
        agent_id: str,
        action_name: str,
        nav_goal: NavigateToPose.Goal,
        recovery_enabled: bool,
        frame_id: str,
        base_frame: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
        position_tolerance: float,
        yaw_tolerance: float,
    ) -> Tuple[str, str]:
        ignored_goal_ids: Set[str] = set()

        while rclpy.ok():
            recovery_start_seq = self.get_robot_status_sequence()

            owned = self.send_and_monitor_owned_goal(
                outer_goal_handle=outer_goal_handle,
                agent_id=agent_id,
                action_name=action_name,
                nav_goal=nav_goal,
                recovery_enabled=recovery_enabled,
                frame_id=frame_id,
                base_frame=base_frame,
                target_x=target_x,
                target_y=target_y,
                target_yaw=target_yaw,
                position_tolerance=position_tolerance,
                yaw_tolerance=yaw_tolerance,
            )

            owned_goal_id = owned.get('goal_id')
            if owned_goal_id:
                ignored_goal_ids.add(owned_goal_id)

            if owned['outcome'] == 'SUCCEEDED':
                return 'SUCCEEDED', owned['message']

            if owned['outcome'] == 'CANCELED_BY_USER':
                return 'CANCELED', owned['message']

            if not recovery_enabled:
                return 'FAILED', owned['message']

            should_recover = bool(owned.get('recovery_triggered', False))
            terminal_status = owned.get('terminal_status')

            if not should_recover and terminal_status in {
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }:
                should_recover, canceled_by_user = (
                    self.classify_terminal_for_recovery(
                        outer_goal_handle,
                        terminal_status,
                    )
                )
                if canceled_by_user:
                    return 'CANCELED', f'Docking canceled for {agent_id}.'

            if not should_recover:
                return 'FAILED', owned['message']

            self.publish_feedback(
                outer_goal_handle,
                self.STATE_WAITING_RECOVERY,
                -1.0,
            )
            self.get_logger().warning(
                f'Docking for {agent_id} is paused for the same localization / '
                f'LaserScan alignment recovery used by route navigation. '
                f'/omokai/docking/active remains true.'
            )

            wait_result = self.wait_until_localization_ready(
                outer_goal_handle,
                self.STATE_WAITING_RECOVERY,
            )
            if wait_result == 'CANCELED':
                self.cancel_all_navigation_goals(action_name)
                return 'CANCELED', f'Docking canceled during recovery for {agent_id}.'

            self.publish_feedback(
                outer_goal_handle,
                self.STATE_WAITING_SUPERVISOR_RESUME,
                -1.0,
            )
            self.get_logger().info(
                f'Localization is READY. Waiting up to '
                f'{self.supervisor_resume_wait_sec:.1f}s for the recovery '
                f'supervisor to resume the saved docking goal.'
            )

            resumed_goal_id = self.wait_for_supervisor_resumed_goal(
                outer_goal_handle=outer_goal_handle,
                recovery_start_seq=recovery_start_seq,
                ignored_goal_ids=ignored_goal_ids,
            )

            if resumed_goal_id == '__CANCELED_BY_USER__':
                self.cancel_all_navigation_goals(action_name)
                return 'CANCELED', f'Docking canceled for {agent_id}.'

            if not resumed_goal_id:
                self.get_logger().warning(
                    'No supervisor-resumed NavigateToPose goal was detected. '
                    'Resending the preserved docking target from the docking manager.'
                )
                continue

            ignored_goal_ids.add(resumed_goal_id)
            self.get_logger().info(
                f'Detected supervisor-resumed docking goal: {resumed_goal_id}'
            )

            resumed = self.monitor_supervisor_resumed_goal(
                outer_goal_handle=outer_goal_handle,
                agent_id=agent_id,
                action_name=action_name,
                goal_id=resumed_goal_id,
                frame_id=frame_id,
                base_frame=base_frame,
                target_x=target_x,
                target_y=target_y,
                target_yaw=target_yaw,
                position_tolerance=position_tolerance,
                yaw_tolerance=yaw_tolerance,
            )

            if resumed['outcome'] == 'SUCCEEDED':
                return 'SUCCEEDED', resumed['message']

            if resumed['outcome'] == 'CANCELED_BY_USER':
                return 'CANCELED', resumed['message']

            if resumed.get('recovery_triggered', False):
                continue

            terminal_status = resumed.get('terminal_status')
            if terminal_status in {
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }:
                should_recover, canceled_by_user = (
                    self.classify_terminal_for_recovery(
                        outer_goal_handle,
                        terminal_status,
                    )
                )
                if canceled_by_user:
                    return 'CANCELED', f'Docking canceled for {agent_id}.'
                if should_recover:
                    continue

            return 'FAILED', resumed['message']

        return 'FAILED', 'ROS shutdown during docking.'

    def send_and_monitor_owned_goal(
        self,
        outer_goal_handle,
        agent_id: str,
        action_name: str,
        nav_goal: NavigateToPose.Goal,
        recovery_enabled: bool,
        frame_id: str,
        base_frame: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
        position_tolerance: float,
        yaw_tolerance: float,
    ) -> Dict[str, Any]:
        nav_client = self.nav_clients[action_name]
        distance = {'value': -1.0}
        navigation_started_monotonic = time.monotonic()

        # Reset per-attempt speed estimation so a previous route/dock sample
        # cannot contaminate the first velocity estimate.
        self.last_pose_sample_by_agent.pop(agent_id, None)

        def feedback_callback(msg):
            try:
                distance['value'] = float(msg.feedback.distance_remaining)
            except (AttributeError, TypeError, ValueError):
                distance['value'] = -1.0

        self.publish_feedback(outer_goal_handle, self.STATE_SENDING_GOAL, -1.0)
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
        send_future = nav_client.send_goal_async(
            nav_goal,
            feedback_callback=feedback_callback,
        )

        while rclpy.ok() and not send_future.done():
            if outer_goal_handle.is_cancel_requested:
                return {
                    'outcome': 'CANCELED_BY_USER',
                    'message': f'Docking canceled while sending goal for {agent_id}.',
                }
            time.sleep(self.poll_period)

        if not rclpy.ok():
            return {'outcome': 'FAILED', 'message': 'ROS shutdown while sending goal.'}

        nav_goal_handle = send_future.result()
        if nav_goal_handle is None or not nav_goal_handle.accepted:
            return {
                'outcome': 'FAILED',
                'message': f'NavigateToPose goal rejected for {agent_id}.',
            }

        goal_id = self.goal_id_to_hex(nav_goal_handle.goal_id)
        self.get_logger().info(
            f'NavigateToPose goal accepted for {agent_id}: {goal_id}'
        )

        result_future = nav_goal_handle.get_result_async()
        self.publish_feedback(outer_goal_handle, self.STATE_NAVIGATING, -1.0)

        while rclpy.ok() and not result_future.done():
            if outer_goal_handle.is_cancel_requested:
                cancel_future = nav_goal_handle.cancel_goal_async()
                self.wait_future(cancel_future, 3.0)
                return {
                    'outcome': 'CANCELED_BY_USER',
                    'goal_id': goal_id,
                    'message': f'Docking canceled for {agent_id}.',
                }

            if recovery_enabled and not self.get_localization_ready():
                # Do not issue another cancel. The recovery supervisor owns the
                # save/cancel/alignment/resume cycle.
                return {
                    'outcome': 'RECOVERY',
                    'goal_id': goal_id,
                    'recovery_triggered': True,
                    'message': 'Localization became unready during docking.',
                }

            live_distance = self.publish_navigation_telemetry(
                outer_goal_handle=outer_goal_handle,
                agent_id=agent_id,
                state=self.STATE_NAVIGATING,
                frame_id=frame_id,
                base_frame=base_frame,
                target_x=target_x,
                target_y=target_y,
                target_yaw=target_yaw,
                position_tolerance=position_tolerance,
                yaw_tolerance=yaw_tolerance,
                nav2_distance_remaining=distance['value'],
                navigation_started_monotonic=navigation_started_monotonic,
            )

            self.publish_feedback(
                outer_goal_handle,
                self.STATE_NAVIGATING,
                live_distance,
            )
            time.sleep(self.poll_period)

        if not rclpy.ok():
            return {
                'outcome': 'FAILED',
                'goal_id': goal_id,
                'message': 'ROS shutdown while waiting for navigation result.',
            }

        response = result_future.result()
        status = int(response.status)
        name = self.STATUS_NAMES.get(status, str(status))

        navigation_elapsed = (
            time.monotonic() - navigation_started_monotonic
        )
        terminal_snapshot = self.get_pose_error_snapshot(
            frame_id=frame_id,
            base_frame=base_frame,
            target_x=target_x,
            target_y=target_y,
            target_yaw=target_yaw,
        )

        if terminal_snapshot is not None:
            self.get_logger().info(
                f'DOCK TIMING {agent_id}: navigation_elapsed='
                f'{navigation_elapsed:.2f}s, '
                f'position_error={terminal_snapshot["position_error"]:.3f}m, '
                f'yaw_error={terminal_snapshot["yaw_error"]:.3f}rad, '
                f'nav2_status={name}'
            )
        else:
            self.get_logger().info(
                f'DOCK TIMING {agent_id}: navigation_elapsed='
                f'{navigation_elapsed:.2f}s, nav2_status={name}, '
                'TF pose snapshot unavailable'
            )

        if status == GoalStatus.STATUS_SUCCEEDED:
            return {
                'outcome': 'SUCCEEDED',
                'goal_id': goal_id,
                'terminal_status': status,
                'message': f'NavigateToPose succeeded for {agent_id}.',
            }

        return {
            'outcome': 'FAILED',
            'goal_id': goal_id,
            'terminal_status': status,
            'message': (
                f'NavigateToPose finished with status={name} '
                f'while docking {agent_id}.'
            ),
        }

    def classify_terminal_for_recovery(
        self,
        outer_goal_handle,
        terminal_status: int,
    ) -> Tuple[bool, bool]:
        if not self.get_localization_ready():
            return True, False

        if terminal_status == GoalStatus.STATUS_ABORTED:
            wait_sec = self.abort_decision_wait_sec
        else:
            wait_sec = self.cancel_decision_wait_sec

        status_name = self.STATUS_NAMES.get(terminal_status, str(terminal_status))
        self.get_logger().warning(
            f'{status_name} received during robot docking. Waiting up to '
            f'{wait_sec:.1f}s for /omokai/localization_ready=false.'
        )

        deadline = time.monotonic() + wait_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if outer_goal_handle.is_cancel_requested:
                return False, True
            if not self.get_localization_ready():
                return True, False
            time.sleep(self.poll_period)

        return False, False

    def wait_for_supervisor_resumed_goal(
        self,
        outer_goal_handle,
        recovery_start_seq: int,
        ignored_goal_ids: Set[str],
    ) -> Optional[str]:
        deadline = time.monotonic() + self.supervisor_resume_wait_sec

        while rclpy.ok() and time.monotonic() < deadline:
            if outer_goal_handle.is_cancel_requested:
                return '__CANCELED_BY_USER__'

            with self.lock:
                statuses = dict(self.robot_nav_statuses)
                first_seen = dict(self.robot_goal_first_seen_seq)

            candidates = []
            for goal_id, status in statuses.items():
                if goal_id in ignored_goal_ids:
                    continue
                if first_seen.get(goal_id, 0) <= recovery_start_seq:
                    continue
                if status not in self.ACTIVE_STATUSES:
                    continue
                candidates.append((first_seen.get(goal_id, 0), goal_id))

            if candidates:
                candidates.sort()
                return candidates[-1][1]

            time.sleep(self.poll_period)

        return None

    def monitor_supervisor_resumed_goal(
        self,
        outer_goal_handle,
        agent_id: str,
        action_name: str,
        goal_id: str,
        frame_id: str,
        base_frame: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
        position_tolerance: float,
        yaw_tolerance: float,
    ) -> Dict[str, Any]:
        navigation_started_monotonic = time.monotonic()
        self.last_pose_sample_by_agent.pop(agent_id, None)

        initial_distance = self.publish_navigation_telemetry(
            outer_goal_handle=outer_goal_handle,
            agent_id=agent_id,
            state=self.STATE_NAVIGATING,
            frame_id=frame_id,
            base_frame=base_frame,
            target_x=target_x,
            target_y=target_y,
            target_yaw=target_yaw,
            position_tolerance=position_tolerance,
            yaw_tolerance=yaw_tolerance,
            nav2_distance_remaining=-1.0,
            navigation_started_monotonic=navigation_started_monotonic,
        )
        self.publish_feedback(
            outer_goal_handle,
            self.STATE_NAVIGATING,
            initial_distance,
        )

        while rclpy.ok():
            if outer_goal_handle.is_cancel_requested:
                self.cancel_all_navigation_goals(action_name)
                return {
                    'outcome': 'CANCELED_BY_USER',
                    'message': f'Docking canceled for {agent_id}.',
                }

            if not self.get_localization_ready():
                return {
                    'outcome': 'RECOVERY',
                    'recovery_triggered': True,
                    'message': 'Localization became unready again during docking.',
                }

            status = self.get_robot_goal_status(goal_id)

            if status == GoalStatus.STATUS_SUCCEEDED:
                return {
                    'outcome': 'SUCCEEDED',
                    'terminal_status': status,
                    'message': (
                        f'Supervisor-resumed NavigateToPose succeeded for {agent_id}.'
                    ),
                }

            if status in {
                GoalStatus.STATUS_CANCELED,
                GoalStatus.STATUS_ABORTED,
            }:
                name = self.STATUS_NAMES.get(status, str(status))
                return {
                    'outcome': 'FAILED',
                    'terminal_status': status,
                    'message': (
                        f'Supervisor-resumed NavigateToPose ended with '
                        f'status={name} while docking {agent_id}.'
                    ),
                }

            live_distance = self.publish_navigation_telemetry(
                outer_goal_handle=outer_goal_handle,
                agent_id=agent_id,
                state=self.STATE_NAVIGATING,
                frame_id=frame_id,
                base_frame=base_frame,
                target_x=target_x,
                target_y=target_y,
                target_yaw=target_yaw,
                position_tolerance=position_tolerance,
                yaw_tolerance=yaw_tolerance,
                nav2_distance_remaining=-1.0,
                navigation_started_monotonic=navigation_started_monotonic,
            )
            self.publish_feedback(
                outer_goal_handle,
                self.STATE_NAVIGATING,
                live_distance,
            )
            time.sleep(self.poll_period)

        return {'outcome': 'FAILED', 'message': 'ROS shutdown during resumed goal.'}

    # ------------------------------------------------------------------
    # Localization / action status helpers
    # ------------------------------------------------------------------

    def wait_until_localization_ready(self, goal_handle, state: str) -> str:
        self.publish_feedback(goal_handle, state, -1.0)

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return 'CANCELED'
            if self.get_localization_ready():
                return 'READY'
            self.publish_feedback(goal_handle, state, -1.0)
            time.sleep(self.poll_period)

        return 'CANCELED'

    def get_localization_ready(self) -> bool:
        with self.lock:
            return bool(self.localization_ready)

    def get_robot_status_sequence(self) -> int:
        with self.lock:
            return int(self.robot_status_sequence)

    def get_robot_goal_status(self, goal_id: str) -> int:
        with self.lock:
            return int(
                self.robot_nav_statuses.get(goal_id, GoalStatus.STATUS_UNKNOWN)
            )

    # ------------------------------------------------------------------
    # Goal / TF helpers
    # ------------------------------------------------------------------

    def build_nav_goal(
        self,
        frame_id: str,
        x: float,
        y: float,
        yaw: float,
    ) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def get_pose_error_snapshot(
        self,
        frame_id: str,
        base_frame: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
    ) -> Optional[Dict[str, float]]:
        """
        Return the current TF-derived pose error to the configured dock.

        This is deliberately independent of Nav2 action feedback so it remains
        useful when a custom controller/action reports distance_remaining=0.0.
        """
        try:
            transform = self.tf_buffer.lookup_transform(
                frame_id,
                base_frame,
                Time(),
                timeout=Duration(
                    seconds=self.telemetry_tf_timeout_sec
                ),
            )
        except TransformException:
            return None

        x = float(transform.transform.translation.x)
        y = float(transform.transform.translation.y)
        q = transform.transform.rotation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        position_error = math.hypot(
            x - target_x,
            y - target_y,
        )
        yaw_error = abs(
            self.normalize_angle(yaw - target_yaw)
        )

        return {
            'x': x,
            'y': y,
            'yaw': yaw,
            'position_error': position_error,
            'yaw_error': yaw_error,
        }

    def classify_docking_phase(
        self,
        snapshot: Optional[Dict[str, float]],
        position_tolerance: float,
        yaw_tolerance: float,
    ) -> str:
        if snapshot is None:
            return 'TF_UNAVAILABLE'

        position_error = float(snapshot['position_error'])
        yaw_error = float(snapshot['yaw_error'])

        if position_error > self.near_goal_distance_m:
            return 'TRAVELING'

        if position_error > position_tolerance:
            return 'FINAL_POSITION_APPROACH'

        if yaw_error > yaw_tolerance:
            return 'FINAL_YAW_ALIGNMENT'

        return 'WITHIN_DOCK_TOLERANCE'

    def publish_navigation_telemetry(
        self,
        outer_goal_handle,
        agent_id: str,
        state: str,
        frame_id: str,
        base_frame: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
        position_tolerance: float,
        yaw_tolerance: float,
        nav2_distance_remaining: float,
        navigation_started_monotonic: float,
    ) -> float:
        """
        Publish real TF-derived distance/yaw/speed/timing telemetry.

        Returns the best distance value to use in DockAgent feedback.
        TF position error is preferred whenever available; otherwise the
        NavigateToPose feedback value is used.
        """
        del outer_goal_handle

        now_monotonic = time.monotonic()
        elapsed = max(
            0.0,
            now_monotonic - navigation_started_monotonic,
        )

        snapshot = self.get_pose_error_snapshot(
            frame_id=frame_id,
            base_frame=base_frame,
            target_x=target_x,
            target_y=target_y,
            target_yaw=target_yaw,
        )

        phase = self.classify_docking_phase(
            snapshot=snapshot,
            position_tolerance=position_tolerance,
            yaw_tolerance=yaw_tolerance,
        )

        estimated_speed_mps = -1.0

        if snapshot is not None:
            previous = self.last_pose_sample_by_agent.get(agent_id)

            if previous is not None:
                dt = now_monotonic - float(previous['time'])

                if dt > 1.0e-3:
                    estimated_speed_mps = math.hypot(
                        float(snapshot['x']) - float(previous['x']),
                        float(snapshot['y']) - float(previous['y']),
                    ) / dt

            self.last_pose_sample_by_agent[agent_id] = {
                'time': now_monotonic,
                'x': float(snapshot['x']),
                'y': float(snapshot['y']),
            }

        nav2_distance = float(nav2_distance_remaining)
        tf_distance = (
            float(snapshot['position_error'])
            if snapshot is not None
            else -1.0
        )

        best_distance = (
            tf_distance
            if tf_distance >= 0.0
            else nav2_distance
        )

        payload = {
            'agent_id': agent_id,
            'state': state,
            'phase': phase,
            'elapsed_sec': elapsed,

            'frame_id': frame_id,
            'base_frame': base_frame,

            'target_x': target_x,
            'target_y': target_y,
            'target_yaw': target_yaw,

            'tf_distance_remaining_m': tf_distance,
            'nav2_distance_remaining_m': nav2_distance,
            'feedback_distance_remaining_m': best_distance,

            'estimated_linear_speed_mps': estimated_speed_mps,

            'position_tolerance_m': position_tolerance,
            'yaw_tolerance_rad': yaw_tolerance,
        }

        if snapshot is not None:
            payload.update(
                {
                    'actual_x': float(snapshot['x']),
                    'actual_y': float(snapshot['y']),
                    'actual_yaw': float(snapshot['yaw']),
                    'position_error_m': float(
                        snapshot['position_error']
                    ),
                    'yaw_error_rad': float(
                        snapshot['yaw_error']
                    ),
                }
            )

        last_publish = self.last_telemetry_publish_monotonic.get(
            agent_id,
            0.0,
        )

        if (
            now_monotonic - last_publish
            >= self.telemetry_publish_period
        ):
            msg = String()
            msg.data = json.dumps(payload, sort_keys=True)

            self.docking_telemetry_pub.publish(msg)
            self.docking_telemetry_pubs[agent_id].publish(msg)

            self.last_telemetry_publish_monotonic[agent_id] = (
                now_monotonic
            )

        last_log = self.last_telemetry_log_monotonic.get(
            agent_id,
            0.0,
        )

        if (
            now_monotonic - last_log
            >= self.telemetry_log_interval_sec
        ):
            if snapshot is not None:
                speed_text = (
                    f'{estimated_speed_mps:.3f}m/s'
                    if estimated_speed_mps >= 0.0
                    else 'n/a'
                )
                self.get_logger().info(
                    f'DOCK TELEMETRY {agent_id}: '
                    f'phase={phase}, elapsed={elapsed:.1f}s, '
                    f'distance={tf_distance:.3f}m, '
                    f'yaw_error={snapshot["yaw_error"]:.3f}rad, '
                    f'speed={speed_text}, '
                    f'nav2_distance={nav2_distance:.3f}m'
                )
            else:
                self.get_logger().warning(
                    f'DOCK TELEMETRY {agent_id}: '
                    f'phase=TF_UNAVAILABLE, elapsed={elapsed:.1f}s, '
                    f'nav2_distance={nav2_distance:.3f}m'
                )

            self.last_telemetry_log_monotonic[agent_id] = (
                now_monotonic
            )

        return best_distance

    def verify_dock_pose(
        self,
        agent_id: str,
        frame_id: str,
        base_frame: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
        position_tolerance: float,
        yaw_tolerance: float,
    ) -> Tuple[bool, str]:
        try:
            transform = self.tf_buffer.lookup_transform(
                frame_id,
                base_frame,
                Time(),
                timeout=Duration(seconds=self.verification_tf_timeout),
            )
        except TransformException as exc:
            return False, (
                f'Unable to verify dock pose for {agent_id}: '
                f'{frame_id}->{base_frame} unavailable: {exc}'
            )

        x = transform.transform.translation.x
        y = transform.transform.translation.y
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        position_error = math.hypot(x - target_x, y - target_y)
        yaw_error = abs(self.normalize_angle(yaw - target_yaw))

        message = (
            f'Final pose error for {agent_id}: '
            f'position={position_error:.3f}m, yaw={yaw_error:.3f}rad; '
            f'actual=({x:.3f}, {y:.3f}, {yaw:.3f}), '
            f'target=({target_x:.3f}, {target_y:.3f}, {target_yaw:.3f})'
        )

        if position_error > position_tolerance:
            return False, (
                f'Dock verification failed. {message}. '
                f'Position tolerance={position_tolerance:.3f}m'
            )

        if yaw_error > yaw_tolerance:
            return False, (
                f'Dock verification failed. {message}. '
                f'Yaw tolerance={yaw_tolerance:.3f}rad'
            )

        return True, message

    # ------------------------------------------------------------------
    # Cancellation / result helpers
    # ------------------------------------------------------------------

    def cancel_all_navigation_goals(self, action_name: str) -> bool:
        client = self.cancel_all_clients.get(action_name)

        if client is None:
            self.get_logger().warning(
                f'No cancel-all client exists for {action_name}.'
            )
            return False

        if not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warning(
                f'Cancel service unavailable for {action_name}.'
            )
            return False

        request = CancelGoal.Request()
        future = client.call_async(request)

        if not self.wait_future(future, 3.0):
            self.get_logger().warning(
                f'Timed out canceling navigation goals for {action_name}.'
            )
            return False

        try:
            response = future.result()
            canceling_count = len(response.goals_canceling)
            self.get_logger().info(
                f'Cancel-all response for {action_name}: '
                f'goals_canceling={canceling_count}'
            )
        except Exception as exc:
            self.get_logger().warning(
                f'Cancel-all response failed for {action_name}: {exc}'
            )
            return False

        return True

    def wait_future(self, future, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                return False
            time.sleep(self.poll_period)
        return future.done()

    def abort_result(self, goal_handle, message: str) -> DockAgent.Result:
        result = DockAgent.Result()
        result.success = False
        result.message = message
        self.get_logger().error(message)
        if goal_handle.is_active:
            goal_handle.abort()
        return result

    def canceled_result(self, goal_handle, message: str) -> DockAgent.Result:
        result = DockAgent.Result()
        result.success = False
        result.message = message
        self.get_logger().warning(message)
        if goal_handle.is_active:
            goal_handle.canceled()
        return result

    def publish_feedback(
        self,
        goal_handle,
        state: str,
        distance_remaining: float,
    ):
        feedback = DockAgent.Feedback()
        feedback.state = state
        feedback.distance_remaining = float(distance_remaining)
        goal_handle.publish_feedback(feedback)

    def publish_docking_active(self):
        with self.lock:
            active = bool(self.active_agents)
        msg = Bool()
        msg.data = active
        self.docking_active_pub.publish(msg)

    @staticmethod
    def goal_id_to_hex(goal_id) -> str:
        try:
            return ''.join(f'{int(value):02x}' for value in goal_id.uuid)
        except Exception:
            return 'unknown'

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node = AgentDockingManager()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
