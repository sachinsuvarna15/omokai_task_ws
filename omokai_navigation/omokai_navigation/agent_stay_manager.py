#!/usr/bin/env python3

import json
import math
import threading
import time
from typing import Any, Dict, Optional, Set, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time as TimeMsg
from rclpy.action import (
    ActionClient,
    ActionServer,
    CancelResponse,
    GoalResponse,
)
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from nav2_msgs.action import NavigateToPose

from omokai_interfaces.action import StayAgent
from omokai_interfaces.srv import (
    AcquireNavigationOwnership,
    ReleaseNavigationOwnership,
)


class AgentStayManager(Node):
    """
    Generic per-agent STAY manager.

    Priority model:
        DOCKING     = 100
        STAYING     = 80
        FOLLOW      = 70
        DIRECT_NAV  = 60
        ROUTE       = 50
        NONE        = 0

    Behavior:
      1. Acquire STAYING ownership from the navigation arbiter.
      2. Preempt lower-priority route/direct navigation.
      3. Navigate the selected agent to the requested pose.
      4. After Nav2 succeeds, keep STAYING ownership indefinitely.
      5. While STAYING is held, the auto-dock manager is suppressed.
      6. DOCKING may preempt STAYING because DOCKING has higher priority.
      7. Explicit action cancellation also exits STAY mode.

    The manager supports robot_1 and human_1 concurrently.
    """

    STATE_PREPARING = 'PREPARING'
    STATE_ACQUIRING = 'ACQUIRING_STAY_OWNERSHIP'
    STATE_PREEMPTING = 'PREEMPTING_ACTIVE_MISSION'
    STATE_WAITING_NAV = 'WAITING_FOR_NAVIGATION'
    STATE_NAVIGATING = 'NAVIGATING_TO_STAY_POSE'
    STATE_HOLDING = 'HOLDING_STAY_POSE'
    STATE_PREEMPTED = 'PREEMPTED'
    STATE_CANCELED = 'CANCELED'
    STATE_FAILED = 'FAILED'

    OWNER_STAYING = 'STAYING'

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
        super().__init__('agent_stay_manager')

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        # Do not redeclare use_sim_time.

        self.declare_parameter('config_file', '')
        self.declare_parameter(
            'arbiter_acquire_service',
            '/omokai/navigation_arbiter/acquire',
        )
        self.declare_parameter(
            'arbiter_release_service',
            '/omokai/navigation_arbiter/release',
        )
        self.declare_parameter(
            'arbiter_requester',
            'agent_stay_manager',
        )
        self.declare_parameter(
            'stay_action_name',
            '/omokai/stay_agent',
        )
        self.declare_parameter('navigation_server_timeout_sec', 10.0)
        self.declare_parameter('arbiter_timeout_sec', 3.0)
        self.declare_parameter('poll_hz', 10.0)
        self.declare_parameter('telemetry_publish_hz', 5.0)
        self.declare_parameter('telemetry_tf_timeout_sec', 0.03)

        config_file = str(
            self.get_parameter('config_file').value
        ).strip()

        if not config_file:
            raise RuntimeError(
                'Parameter "config_file" must point to agent_stays.yaml.'
            )

        self.arbiter_acquire_service = str(
            self.get_parameter('arbiter_acquire_service').value
        ).strip()
        self.arbiter_release_service = str(
            self.get_parameter('arbiter_release_service').value
        ).strip()
        self.arbiter_requester = str(
            self.get_parameter('arbiter_requester').value
        ).strip()
        self.stay_action_name = str(
            self.get_parameter('stay_action_name').value
        ).strip()

        self.navigation_server_timeout_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'navigation_server_timeout_sec'
                ).value
            ),
        )
        self.arbiter_timeout_sec = max(
            0.1,
            float(
                self.get_parameter('arbiter_timeout_sec').value
            ),
        )
        self.poll_hz = max(
            1.0,
            float(self.get_parameter('poll_hz').value),
        )
        self.poll_period = 1.0 / self.poll_hz

        telemetry_publish_hz = max(
            0.2,
            float(
                self.get_parameter('telemetry_publish_hz').value
            ),
        )
        self.telemetry_publish_period = 1.0 / telemetry_publish_hz

        self.telemetry_tf_timeout_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'telemetry_tf_timeout_sec'
                ).value
            ),
        )

        self.agents = self.load_config(config_file)

        retained_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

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

        self.nav_clients: Dict[str, ActionClient] = {}
        self.cancel_all_clients: Dict[str, Any] = {}

        for config in self.agents.values():
            action_name = config['navigation']['action_name']

            if action_name not in self.nav_clients:
                self.nav_clients[action_name] = ActionClient(
                    self,
                    NavigateToPose,
                    action_name,
                    callback_group=self.callback_group,
                )

                self.cancel_all_clients[action_name] = (
                    self.create_client(
                        CancelGoal,
                        f'{action_name}/_action/cancel_goal',
                        callback_group=self.callback_group,
                    )
                )

        self.route_active_by_agent: Dict[str, bool] = {}
        self.route_active_received: Dict[str, bool] = {}
        self.route_stop_clients: Dict[str, Any] = {}

        self.route_subscriptions = []

        for agent_id, config in self.agents.items():
            route_cfg = config.get('route_preemption', {})
            active_topic = str(
                route_cfg.get('route_active_topic', '')
            ).strip()
            stop_service = str(
                route_cfg.get('route_stop_service', '')
            ).strip()

            self.route_active_by_agent[agent_id] = False
            self.route_active_received[agent_id] = False

            if active_topic:
                subscription = self.create_subscription(
                    Bool,
                    active_topic,
                    lambda msg, current_agent_id=agent_id:
                        self.route_active_callback(
                            current_agent_id,
                            msg,
                        ),
                    retained_qos,
                )
                self.route_subscriptions.append(subscription)

            if stop_service:
                self.route_stop_clients[agent_id] = (
                    self.create_client(
                        Trigger,
                        stop_service,
                        callback_group=self.callback_group,
                    )
                )

        self.owner_by_agent: Dict[str, str] = {
            agent_id: 'UNKNOWN'
            for agent_id in self.agents
        }
        self.owner_requester_by_agent: Dict[str, str] = {
            agent_id: ''
            for agent_id in self.agents
        }
        self.owner_priority_by_agent: Dict[str, int] = {
            agent_id: -1
            for agent_id in self.agents
        }

        self.owner_subscriptions = []

        for agent_id in self.agents:
            subscription = self.create_subscription(
                String,
                f'/omokai/agents/{agent_id}/navigation_owner',
                lambda msg, current_agent_id=agent_id:
                    self.owner_callback(
                        current_agent_id,
                        msg,
                    ),
                retained_qos,
            )
            self.owner_subscriptions.append(subscription)

        self.active_agents: Set[str] = set()
        self.ownership_held: Set[str] = set()
        self.inner_nav_goal_handles: Dict[str, Any] = {}

        self.status_by_agent: Dict[str, Dict[str, Any]] = {
            agent_id: {
                'agent_id': agent_id,
                'state': 'IDLE',
                'active': False,
                'holding': False,
                'last_event': 'startup',
                'target_frame_id': '',
                'target_x': 0.0,
                'target_y': 0.0,
                'target_yaw': 0.0,
                'distance_remaining_m': -1.0,
                'yaw_error_rad': -1.0,
                'current_owner': 'UNKNOWN',
                'current_requester': '',
                'current_priority': -1,
            }
            for agent_id in self.agents
        }

        self.last_telemetry_publish_monotonic: Dict[str, float] = {}

        self.aggregate_status_pub = self.create_publisher(
            String,
            '/omokai/stay/status',
            retained_qos,
        )
        self.agent_status_pubs = {
            agent_id: self.create_publisher(
                String,
                f'/omokai/agents/{agent_id}/stay_status',
                retained_qos,
            )
            for agent_id in self.agents
        }

        self.action_server = ActionServer(
            self,
            StayAgent,
            self.stay_action_name,
            execute_callback=self.execute_stay_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        self.get_logger().info('==========================================')
        self.get_logger().info('Generic Agent Stay Manager started')
        self.get_logger().info(
            f'Agents: {list(self.agents.keys())}'
        )
        self.get_logger().info(
            f'Stay action: {self.stay_action_name}'
        )
        self.get_logger().info(
            'STAYING priority=80; DOCKING priority=100.'
        )
        self.get_logger().info(
            'STAYING suppresses auto-dock and is held indefinitely.'
        )
        self.get_logger().info('==========================================')

        self.publish_all_status()

    # ------------------------------------------------------------------
    # Configuration
    # ------------------------------------------------------------------

    def load_config(self, config_file: str) -> Dict[str, Dict[str, Any]]:
        with open(config_file, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle)

        if not isinstance(data, dict):
            raise RuntimeError(
                f'Invalid STAY config: {config_file}'
            )

        agents = data.get('agents')

        if not isinstance(agents, dict) or not agents:
            raise RuntimeError(
                f'STAY config contains no agents: {config_file}'
            )

        required = {
            'navigation': ['action_name', 'base_frame'],
            'stay': [
                'default_frame_id',
                'position_tolerance',
                'yaw_tolerance',
                'preemption_timeout_sec',
                'navigation_cancel_timeout_sec',
            ],
        }

        for agent_id, config in agents.items():
            if not isinstance(config, dict):
                raise RuntimeError(
                    f'Invalid STAY config for {agent_id}.'
                )

            for section, keys in required.items():
                section_cfg = config.get(section)

                if not isinstance(section_cfg, dict):
                    raise RuntimeError(
                        f'Missing section "{section}" for {agent_id}.'
                    )

                for key in keys:
                    if key not in section_cfg:
                        raise RuntimeError(
                            f'Missing {section}.{key} for {agent_id}.'
                        )

        return agents

    # ------------------------------------------------------------------
    # Action callbacks
    # ------------------------------------------------------------------

    def goal_callback(self, goal_request):
        agent_id = str(goal_request.agent_id).strip()

        if agent_id not in self.agents:
            self.get_logger().warning(
                f'Rejecting STAY goal for unknown agent: {agent_id!r}'
            )
            return GoalResponse.REJECT

        with self.lock:
            if agent_id in self.active_agents:
                self.get_logger().warning(
                    f'Rejecting STAY goal because {agent_id} '
                    'already has an active STAY mission.'
                )
                return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        agent_id = str(
            goal_handle.request.agent_id
        ).strip()

        self.get_logger().warning(
            f'Explicit STAY cancellation requested for {agent_id}.'
        )

        return CancelResponse.ACCEPT

    def execute_stay_callback(self, goal_handle):
        agent_id = str(goal_handle.request.agent_id).strip()
        config = self.agents[agent_id]

        frame_id = str(
            goal_handle.request.frame_id
        ).strip()

        if not frame_id:
            frame_id = str(
                config['stay']['default_frame_id']
            ).strip()

        target_x = float(goal_handle.request.x)
        target_y = float(goal_handle.request.y)
        target_yaw = float(goal_handle.request.yaw)

        with self.lock:
            self.active_agents.add(agent_id)

        self.update_status(
            agent_id=agent_id,
            state=self.STATE_PREPARING,
            active=True,
            holding=False,
            event='stay_goal_accepted',
            frame_id=frame_id,
            target_x=target_x,
            target_y=target_y,
            target_yaw=target_yaw,
        )

        try:
            if goal_handle.is_cancel_requested:
                return self.cancel_result(
                    goal_handle,
                    agent_id,
                    'STAY canceled before ownership acquisition.',
                )

            self.publish_feedback(
                goal_handle,
                self.STATE_ACQUIRING,
                -1.0,
            )

            ownership_outcome, ownership_message = (
                self.acquire_staying_ownership(
                    outer_goal_handle=goal_handle,
                    agent_id=agent_id,
                )
            )

            if ownership_outcome == 'CANCELED':
                return self.cancel_result(
                    goal_handle,
                    agent_id,
                    ownership_message,
                )

            if ownership_outcome != 'GRANTED':
                return self.abort_result(
                    goal_handle,
                    agent_id,
                    ownership_message,
                )

            self.update_status(
                agent_id=agent_id,
                state=self.STATE_PREEMPTING,
                active=True,
                holding=False,
                event='staying_ownership_granted_preempting_old_mission',
            )

            preempt_outcome, preempt_message = (
                self.preempt_lower_priority_navigation(
                    outer_goal_handle=goal_handle,
                    agent_id=agent_id,
                    config=config,
                )
            )

            if preempt_outcome == 'CANCELED':
                return self.cancel_result(
                    goal_handle,
                    agent_id,
                    preempt_message,
                )

            if preempt_outcome != 'READY':
                return self.abort_result(
                    goal_handle,
                    agent_id,
                    preempt_message,
                )

            if not self.still_owns_staying(agent_id):
                return self.preempted_result(
                    goal_handle,
                    agent_id,
                    self.owner_by_agent.get(
                        agent_id,
                        'UNKNOWN',
                    ),
                )

            navigation_outcome, navigation_message = (
                self.navigate_to_stay_pose(
                    outer_goal_handle=goal_handle,
                    agent_id=agent_id,
                    config=config,
                    frame_id=frame_id,
                    target_x=target_x,
                    target_y=target_y,
                    target_yaw=target_yaw,
                )
            )

            if navigation_outcome == 'CANCELED':
                return self.cancel_result(
                    goal_handle,
                    agent_id,
                    navigation_message,
                )

            if navigation_outcome == 'PREEMPTED':
                return self.preempted_result(
                    goal_handle,
                    agent_id,
                    self.owner_by_agent.get(
                        agent_id,
                        'UNKNOWN',
                    ),
                )

            if navigation_outcome != 'SUCCEEDED':
                return self.abort_result(
                    goal_handle,
                    agent_id,
                    navigation_message,
                )

            # Do not release STAYING here. HOLDING is intentionally
            # indefinite until DOCKING or explicit action cancellation.
            self.update_status(
                agent_id=agent_id,
                state=self.STATE_HOLDING,
                active=True,
                holding=True,
                event='stay_pose_reached_holding_indefinitely',
            )

            self.get_logger().warning(
                f'{agent_id} reached STAY pose and is now HOLDING. '
                'STAYING ownership remains active. Auto-dock is suppressed.'
            )

            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    return self.cancel_result(
                        goal_handle,
                        agent_id,
                        'Explicit STAY cancellation received while holding.',
                    )

                if not self.still_owns_staying(agent_id):
                    new_owner = self.owner_by_agent.get(
                        agent_id,
                        'UNKNOWN',
                    )

                    return self.preempted_result(
                        goal_handle,
                        agent_id,
                        new_owner,
                    )

                distance = self.get_tf_distance(
                    config=config,
                    frame_id=frame_id,
                    target_x=target_x,
                    target_y=target_y,
                )

                self.update_live_distance(
                    agent_id=agent_id,
                    config=config,
                    frame_id=frame_id,
                    target_x=target_x,
                    target_y=target_y,
                    target_yaw=target_yaw,
                )

                self.publish_feedback(
                    goal_handle,
                    self.STATE_HOLDING,
                    distance,
                )

                time.sleep(self.poll_period)

            return self.abort_result(
                goal_handle,
                agent_id,
                'ROS shutdown interrupted STAY mission.',
            )

        except Exception as exc:
            self.get_logger().exception(
                f'Unhandled STAY error for {agent_id}: {exc}'
            )

            return self.abort_result(
                goal_handle,
                agent_id,
                f'STAY failed due to internal error: {exc}',
            )

        finally:
            self.cancel_inner_navigation_if_active(agent_id)

            # Release only when this manager still owns STAYING.
            # If DOCKING already preempted STAYING, this returns false and
            # we deliberately leave the higher-priority owner untouched.
            self.release_staying_ownership(agent_id)

            with self.lock:
                self.active_agents.discard(agent_id)
                self.inner_nav_goal_handles.pop(agent_id, None)

            self.publish_all_status()

    # ------------------------------------------------------------------
    # Arbiter ownership
    # ------------------------------------------------------------------

    def acquire_staying_ownership(
        self,
        outer_goal_handle,
        agent_id: str,
    ) -> Tuple[str, str]:
        if (
            not self.arbiter_acquire_client.service_is_ready()
            and not self.arbiter_acquire_client.wait_for_service(
                timeout_sec=self.arbiter_timeout_sec
            )
        ):
            return (
                'FAILED',
                'Navigation arbiter acquire service unavailable.',
            )

        request = AcquireNavigationOwnership.Request()
        request.agent_id = agent_id
        request.requester = self.arbiter_requester
        request.requested_owner = self.OWNER_STAYING
        request.allow_preempt = True

        future = self.arbiter_acquire_client.call_async(request)

        outcome = self.wait_future_with_cancel(
            future,
            outer_goal_handle,
            self.arbiter_timeout_sec,
        )

        if outcome == 'CANCELED':
            return (
                'CANCELED',
                f'STAY canceled while acquiring ownership for {agent_id}.',
            )

        if outcome != 'DONE':
            return (
                'FAILED',
                f'Timed out acquiring STAYING ownership for {agent_id}.',
            )

        try:
            response = future.result()
        except Exception as exc:
            return (
                'FAILED',
                f'STAYING ownership request failed: {exc}',
            )

        if not response.granted:
            return (
                'FAILED',
                f'STAYING ownership denied for {agent_id}: '
                f'{response.message}',
            )

        with self.lock:
            self.ownership_held.add(agent_id)

        self.get_logger().warning(
            f'STAYING ownership GRANTED for {agent_id}: '
            f'{response.message}'
        )

        return 'GRANTED', str(response.message)

    def release_staying_ownership(self, agent_id: str):
        with self.lock:
            locally_held = agent_id in self.ownership_held

        if not locally_held:
            return

        if not self.still_owns_staying(agent_id):
            with self.lock:
                self.ownership_held.discard(agent_id)
            return

        if (
            not self.arbiter_release_client.service_is_ready()
            and not self.arbiter_release_client.wait_for_service(
                timeout_sec=self.arbiter_timeout_sec
            )
        ):
            self.get_logger().error(
                f'Could not release STAYING ownership for {agent_id}: '
                'arbiter release service unavailable.'
            )
            return

        request = ReleaseNavigationOwnership.Request()
        request.agent_id = agent_id
        request.requester = self.arbiter_requester

        future = self.arbiter_release_client.call_async(request)

        if not self.wait_future(
            future,
            self.arbiter_timeout_sec,
        ):
            self.get_logger().error(
                f'Timed out releasing STAYING ownership for {agent_id}.'
            )
            return

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'STAYING release exception for {agent_id}: {exc}'
            )
            return

        if response.released:
            with self.lock:
                self.ownership_held.discard(agent_id)

            self.get_logger().info(
                f'STAYING ownership released for {agent_id}: '
                f'{response.message}'
            )
        else:
            self.get_logger().warning(
                f'STAYING release not applied for {agent_id}: '
                f'{response.message}'
            )

    def still_owns_staying(self, agent_id: str) -> bool:
        return (
            self.owner_by_agent.get(agent_id) == self.OWNER_STAYING
            and self.owner_requester_by_agent.get(agent_id)
            == self.arbiter_requester
        )

    # ------------------------------------------------------------------
    # Existing mission / navigation preemption
    # ------------------------------------------------------------------

    def preempt_lower_priority_navigation(
        self,
        outer_goal_handle,
        agent_id: str,
        config: Dict[str, Any],
    ) -> Tuple[str, str]:
        self.publish_feedback(
            outer_goal_handle,
            self.STATE_PREEMPTING,
            -1.0,
        )

        route_cfg = config.get('route_preemption', {})
        route_active = bool(
            self.route_active_by_agent.get(agent_id, False)
        )

        if route_active:
            stop_client = self.route_stop_clients.get(agent_id)

            if stop_client is None:
                return (
                    'FAILED',
                    f'Route active for {agent_id}, but no stop client exists.',
                )

            if (
                not stop_client.service_is_ready()
                and not stop_client.wait_for_service(
                    timeout_sec=1.0
                )
            ):
                return (
                    'FAILED',
                    f'Route stop service unavailable for {agent_id}.',
                )

            request = Trigger.Request()
            future = stop_client.call_async(request)

            timeout_sec = float(
                config['stay']['preemption_timeout_sec']
            )

            outcome = self.wait_future_with_cancel(
                future,
                outer_goal_handle,
                timeout_sec,
            )

            if outcome == 'CANCELED':
                return (
                    'CANCELED',
                    f'STAY canceled while stopping route for {agent_id}.',
                )

            if outcome != 'DONE':
                return (
                    'FAILED',
                    f'Timed out calling route stop for {agent_id}.',
                )

            response = future.result()

            if not response.success:
                return (
                    'FAILED',
                    f'Route stop rejected for {agent_id}: '
                    f'{response.message}',
                )

            wait_outcome = self.wait_for_route_inactive(
                outer_goal_handle=outer_goal_handle,
                agent_id=agent_id,
                timeout_sec=timeout_sec,
            )

            if wait_outcome == 'CANCELED':
                return (
                    'CANCELED',
                    f'STAY canceled while waiting for route stop '
                    f'on {agent_id}.',
                )

            if wait_outcome != 'INACTIVE':
                return (
                    'FAILED',
                    f'Route did not become inactive for {agent_id}.',
                )

        # Cancel any remaining direct or route NavigateToPose goal.
        action_name = config['navigation']['action_name']
        cancel_timeout = float(
            config['stay']['navigation_cancel_timeout_sec']
        )

        cancel_ok = self.cancel_all_navigation_goals(
            action_name=action_name,
            timeout_sec=cancel_timeout,
        )

        if not cancel_ok:
            return (
                'FAILED',
                f'Failed to cancel old navigation goals for {agent_id}.',
            )

        # Give action status a brief moment to settle.
        time.sleep(0.20)

        return (
            'READY',
            f'Lower-priority navigation preempted for {agent_id}.',
        )

    def wait_for_route_inactive(
        self,
        outer_goal_handle,
        agent_id: str,
        timeout_sec: float,
    ) -> str:
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok():
            if outer_goal_handle.is_cancel_requested:
                return 'CANCELED'

            if not self.route_active_by_agent.get(
                agent_id,
                False,
            ):
                return 'INACTIVE'

            if time.monotonic() >= deadline:
                return 'TIMEOUT'

            time.sleep(self.poll_period)

        return 'TIMEOUT'

    def cancel_all_navigation_goals(
        self,
        action_name: str,
        timeout_sec: float,
    ) -> bool:
        client = self.cancel_all_clients[action_name]

        if (
            not client.service_is_ready()
            and not client.wait_for_service(
                timeout_sec=timeout_sec
            )
        ):
            self.get_logger().warning(
                f'Cancel-all service unavailable for {action_name}.'
            )
            return False

        request = CancelGoal.Request()
        request.goal_info.goal_id.uuid = [0] * 16
        request.goal_info.stamp = TimeMsg(sec=0, nanosec=0)

        future = client.call_async(request)

        if not self.wait_future(future, timeout_sec):
            self.get_logger().warning(
                f'Cancel-all timed out for {action_name}.'
            )
            return False

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().warning(
                f'Cancel-all exception for {action_name}: {exc}'
            )
            return False

        self.get_logger().info(
            f'Cancel-all response for {action_name}: '
            f'goals_canceling={len(response.goals_canceling)}'
        )

        return True

    # ------------------------------------------------------------------
    # Navigate to requested STAY pose
    # ------------------------------------------------------------------

    def navigate_to_stay_pose(
        self,
        outer_goal_handle,
        agent_id: str,
        config: Dict[str, Any],
        frame_id: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
    ) -> Tuple[str, str]:
        action_name = config['navigation']['action_name']
        nav_client = self.nav_clients[action_name]

        self.update_status(
            agent_id=agent_id,
            state=self.STATE_WAITING_NAV,
            active=True,
            holding=False,
            event='waiting_for_navigation_action_server',
        )

        if not nav_client.wait_for_server(
            timeout_sec=self.navigation_server_timeout_sec
        ):
            return (
                'FAILED',
                f'NavigateToPose action unavailable: {action_name}',
            )

        if outer_goal_handle.is_cancel_requested:
            return (
                'CANCELED',
                f'STAY canceled before navigation for {agent_id}.',
            )

        if not self.still_owns_staying(agent_id):
            return (
                'PREEMPTED',
                f'STAYING ownership lost before navigation for {agent_id}.',
            )

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose.header.frame_id = frame_id
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()

        nav_goal.pose.pose.position.x = target_x
        nav_goal.pose.pose.position.y = target_y
        nav_goal.pose.pose.position.z = 0.0

        half_yaw = target_yaw * 0.5
        nav_goal.pose.pose.orientation.z = math.sin(half_yaw)
        nav_goal.pose.pose.orientation.w = math.cos(half_yaw)

        self.update_status(
            agent_id=agent_id,
            state=self.STATE_NAVIGATING,
            active=True,
            holding=False,
            event='sending_stay_navigation_goal',
        )

        feedback_distance = {'value': -1.0}

        def nav_feedback_callback(msg):
            try:
                value = float(msg.feedback.distance_remaining)
            except Exception:
                return

            feedback_distance['value'] = value

        send_future = nav_client.send_goal_async(
            nav_goal,
            feedback_callback=nav_feedback_callback,
        )

        outcome = self.wait_future_with_cancel(
            send_future,
            outer_goal_handle,
            self.navigation_server_timeout_sec,
        )

        if outcome == 'CANCELED':
            return (
                'CANCELED',
                f'STAY canceled while sending Nav2 goal for {agent_id}.',
            )

        if outcome != 'DONE':
            return (
                'FAILED',
                f'Timed out sending Nav2 STAY goal for {agent_id}.',
            )

        nav_goal_handle = send_future.result()

        if not nav_goal_handle.accepted:
            return (
                'FAILED',
                f'NavigateToPose rejected STAY goal for {agent_id}.',
            )

        with self.lock:
            self.inner_nav_goal_handles[agent_id] = nav_goal_handle

        result_future = nav_goal_handle.get_result_async()

        while rclpy.ok():
            if outer_goal_handle.is_cancel_requested:
                self.cancel_inner_navigation_if_active(agent_id)
                return (
                    'CANCELED',
                    f'STAY canceled during navigation for {agent_id}.',
                )

            if not self.still_owns_staying(agent_id):
                self.cancel_inner_navigation_if_active(agent_id)
                return (
                    'PREEMPTED',
                    f'STAYING ownership preempted during navigation '
                    f'for {agent_id}.',
                )

            if result_future.done():
                break

            distance = self.update_live_distance(
                agent_id=agent_id,
                config=config,
                frame_id=frame_id,
                target_x=target_x,
                target_y=target_y,
                target_yaw=target_yaw,
            )

            if distance < 0.0:
                distance = feedback_distance['value']

            self.publish_feedback(
                outer_goal_handle,
                self.STATE_NAVIGATING,
                distance,
            )

            time.sleep(self.poll_period)

        with self.lock:
            self.inner_nav_goal_handles.pop(agent_id, None)

        try:
            response = result_future.result()
        except Exception as exc:
            return (
                'FAILED',
                f'NavigateToPose result exception for {agent_id}: {exc}',
            )

        status = int(response.status)
        name = self.STATUS_NAMES.get(status, str(status))

        if status == GoalStatus.STATUS_SUCCEEDED:
            return (
                'SUCCEEDED',
                f'{agent_id} reached requested STAY pose.',
            )

        if status == GoalStatus.STATUS_CANCELED:
            if not self.still_owns_staying(agent_id):
                return (
                    'PREEMPTED',
                    f'{agent_id} STAY navigation preempted by '
                    f'{self.owner_by_agent.get(agent_id, "UNKNOWN")}.',
                )

            return (
                'CANCELED',
                f'NavigateToPose canceled for {agent_id}.',
            )

        return (
            'FAILED',
            f'NavigateToPose finished with status={name} '
            f'for STAY mission on {agent_id}.',
        )

    def cancel_inner_navigation_if_active(self, agent_id: str):
        with self.lock:
            goal_handle = self.inner_nav_goal_handles.get(agent_id)

        if goal_handle is None:
            return

        try:
            future = goal_handle.cancel_goal_async()
            self.wait_future(future, 2.0)
        except Exception as exc:
            self.get_logger().warning(
                f'Could not cancel inner STAY Nav2 goal '
                f'for {agent_id}: {exc}'
            )

    # ------------------------------------------------------------------
    # Ownership / route callbacks
    # ------------------------------------------------------------------

    def owner_callback(self, agent_id: str, msg: String):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(
                f'Could not parse owner status for {agent_id}: {exc}'
            )
            return

        if str(payload.get('agent_id', '')).strip() not in {
            '',
            agent_id,
        }:
            return

        owner = str(
            payload.get('owner', 'UNKNOWN')
        ).strip().upper()
        requester = str(
            payload.get('requester', '')
        ).strip()
        priority = int(payload.get('priority', -1))

        with self.lock:
            self.owner_by_agent[agent_id] = owner
            self.owner_requester_by_agent[agent_id] = requester
            self.owner_priority_by_agent[agent_id] = priority

            if (
                owner != self.OWNER_STAYING
                or requester != self.arbiter_requester
            ):
                self.ownership_held.discard(agent_id)

        status = self.status_by_agent[agent_id]
        status['current_owner'] = owner
        status['current_requester'] = requester
        status['current_priority'] = priority

        self.publish_agent_status(agent_id)

    def route_active_callback(self, agent_id: str, msg: Bool):
        self.route_active_by_agent[agent_id] = bool(msg.data)
        self.route_active_received[agent_id] = True

    # ------------------------------------------------------------------
    # TF telemetry
    # ------------------------------------------------------------------

    def get_pose_snapshot(
        self,
        config: Dict[str, Any],
        frame_id: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
    ) -> Optional[Dict[str, float]]:
        base_frame = str(
            config['navigation']['base_frame']
        ).strip()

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

        distance = math.hypot(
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
            'distance': distance,
            'yaw_error': yaw_error,
        }

    def get_tf_distance(
        self,
        config: Dict[str, Any],
        frame_id: str,
        target_x: float,
        target_y: float,
    ) -> float:
        base_frame = str(
            config['navigation']['base_frame']
        ).strip()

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
            return -1.0

        x = float(transform.transform.translation.x)
        y = float(transform.transform.translation.y)

        return math.hypot(
            x - target_x,
            y - target_y,
        )

    def update_live_distance(
        self,
        agent_id: str,
        config: Dict[str, Any],
        frame_id: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
    ) -> float:
        snapshot = self.get_pose_snapshot(
            config=config,
            frame_id=frame_id,
            target_x=target_x,
            target_y=target_y,
            target_yaw=target_yaw,
        )

        if snapshot is None:
            return -1.0

        status = self.status_by_agent[agent_id]
        status['distance_remaining_m'] = float(
            snapshot['distance']
        )
        status['yaw_error_rad'] = float(
            snapshot['yaw_error']
        )

        now = time.monotonic()
        last_publish = self.last_telemetry_publish_monotonic.get(
            agent_id,
            0.0,
        )

        if now - last_publish >= self.telemetry_publish_period:
            self.publish_agent_status(agent_id)
            self.last_telemetry_publish_monotonic[agent_id] = now

        return float(snapshot['distance'])

    # ------------------------------------------------------------------
    # Status / feedback
    # ------------------------------------------------------------------

    def update_status(
        self,
        agent_id: str,
        state: str,
        active: bool,
        holding: bool,
        event: str,
        frame_id: Optional[str] = None,
        target_x: Optional[float] = None,
        target_y: Optional[float] = None,
        target_yaw: Optional[float] = None,
    ):
        status = self.status_by_agent[agent_id]
        status['state'] = state
        status['active'] = bool(active)
        status['holding'] = bool(holding)
        status['last_event'] = str(event)

        if frame_id is not None:
            status['target_frame_id'] = str(frame_id)

        if target_x is not None:
            status['target_x'] = float(target_x)

        if target_y is not None:
            status['target_y'] = float(target_y)

        if target_yaw is not None:
            status['target_yaw'] = float(target_yaw)

        self.publish_agent_status(agent_id)

    def publish_feedback(
        self,
        goal_handle,
        state: str,
        distance_remaining: float,
    ):
        feedback = StayAgent.Feedback()
        feedback.state = str(state)
        feedback.distance_remaining = float(distance_remaining)
        goal_handle.publish_feedback(feedback)

    def publish_agent_status(self, agent_id: str):
        msg = String()
        msg.data = json.dumps(
            self.status_by_agent[agent_id],
            sort_keys=True,
        )

        self.agent_status_pubs[agent_id].publish(msg)
        self.publish_aggregate_status()

    def publish_aggregate_status(self):
        msg = String()
        msg.data = json.dumps(
            {
                'agents': self.status_by_agent,
            },
            sort_keys=True,
        )
        self.aggregate_status_pub.publish(msg)

    def publish_all_status(self):
        for agent_id in self.agents:
            self.publish_agent_status(agent_id)

    # ------------------------------------------------------------------
    # Result helpers
    # ------------------------------------------------------------------

    def cancel_result(
        self,
        goal_handle,
        agent_id: str,
        message: str,
    ) -> StayAgent.Result:
        self.update_status(
            agent_id=agent_id,
            state=self.STATE_CANCELED,
            active=False,
            holding=False,
            event='stay_canceled',
        )

        result = StayAgent.Result()
        result.success = False
        result.message = message

        if goal_handle.is_active:
            goal_handle.canceled()

        self.get_logger().warning(message)
        return result

    def preempted_result(
        self,
        goal_handle,
        agent_id: str,
        new_owner: str,
    ) -> StayAgent.Result:
        message = (
            f'STAY for "{agent_id}" preempted by navigation owner '
            f'"{new_owner}".'
        )

        self.update_status(
            agent_id=agent_id,
            state=self.STATE_PREEMPTED,
            active=False,
            holding=False,
            event=f'stay_preempted_by_{new_owner.lower()}',
        )

        result = StayAgent.Result()
        result.success = False
        result.message = message

        if goal_handle.is_active:
            goal_handle.canceled()

        self.get_logger().warning(message)
        return result

    def abort_result(
        self,
        goal_handle,
        agent_id: str,
        message: str,
    ) -> StayAgent.Result:
        self.update_status(
            agent_id=agent_id,
            state=self.STATE_FAILED,
            active=False,
            holding=False,
            event='stay_failed',
        )

        result = StayAgent.Result()
        result.success = False
        result.message = message

        if goal_handle.is_active:
            goal_handle.abort()

        self.get_logger().error(message)
        return result

    # ------------------------------------------------------------------
    # Wait helpers
    # ------------------------------------------------------------------

    def wait_future(
        self,
        future,
        timeout_sec: float,
    ) -> bool:
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok():
            if future.done():
                return True

            if time.monotonic() >= deadline:
                return False

            time.sleep(self.poll_period)

        return False

    def wait_future_with_cancel(
        self,
        future,
        outer_goal_handle,
        timeout_sec: float,
    ) -> str:
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok():
            if future.done():
                return 'DONE'

            if outer_goal_handle.is_cancel_requested:
                return 'CANCELED'

            if time.monotonic() >= deadline:
                return 'TIMEOUT'

            time.sleep(self.poll_period)

        return 'TIMEOUT'

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(
            math.sin(angle),
            math.cos(angle),
        )


def main(args=None):
    rclpy.init(args=args)

    node = AgentStayManager()

    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

