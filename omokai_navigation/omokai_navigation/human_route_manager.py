#!/usr/bin/env python3

import json
import math
import os
import random
from dataclasses import dataclass
from typing import Dict, List, Optional, Set

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger

from omokai_interfaces.srv import (
    AcquireNavigationOwnership,
    ReleaseNavigationOwnership,
)
import yaml


@dataclass
class RouteWaypoint:
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float


class HumanRouteManager(Node):
    """
    Automatic waypoint-route manager for human_1.

    It intentionally reads the SAME route YAML format as robot_route_manager:

        mode: random | sequential | loop
        poses:
          - pose:
              position: {x: ..., y: ..., z: ...}
              orientation: {x: ..., y: ..., z: ..., w: ...}

    Human navigation action:
        /human_nav2/navigate_to_pose

    Services:
        /omokai/human_route/start
        /omokai/human_route/pause
        /omokai/human_route/resume
        /omokai/human_route/stop

    Status topics:
        /omokai/human_route/status
        /omokai/human_route/active
        /omokai/human_route/current_waypoint

    Important design choice:
        The human actor does NOT use the robot AMCL / LaserScan localization
        recovery supervisor, so this node has no dependency on
        /omokai/localization_ready and no robot recovery states.
    """

    STATE_IDLE = 'IDLE'
    STATE_WAITING_NAV_SERVER = 'WAITING_NAV_SERVER'
    STATE_WAITING_NEXT_WAYPOINT = 'WAITING_NEXT_WAYPOINT'
    STATE_RUNNING = 'RUNNING'
    STATE_PAUSING = 'PAUSING'
    STATE_PAUSED = 'PAUSED'
    STATE_STOPPING = 'STOPPING'
    STATE_COMPLETED = 'COMPLETED'
    STATE_FAILED = 'FAILED'

    VALID_MODES = {'random', 'sequential', 'loop'}
    VALID_FAILURE_POLICIES = {
        'retry_then_skip',
        'retry_then_stop',
        'skip_immediately',
    }

    ACTIVE_ACTION_STATUSES = {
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
        super().__init__('human_route_manager')

        # --------------------------------------------------------------
        # Parameters
        # --------------------------------------------------------------
        # Do not redeclare use_sim_time here. ROS 2 already provides it and
        # the launch file can override it with {'use_sim_time': True}.
        self.declare_parameter('route_file', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('mode_override', '')
        self.declare_parameter('auto_start', False)

        self.declare_parameter(
            'navigate_to_pose_action_name',
            '/human_nav2/navigate_to_pose',
        )
        self.declare_parameter(
            'navigate_to_pose_status_topic',
            '/human_nav2/navigate_to_pose/_action/status',
        )

        self.declare_parameter('max_waypoint_retries', 2)
        self.declare_parameter('failure_policy', 'retry_then_skip')
        self.declare_parameter('inter_waypoint_delay_sec', 0.5)
        self.declare_parameter('random_seed', 0)
        self.declare_parameter('avoid_immediate_random_repeat', True)
        self.declare_parameter('status_publish_hz', 1.0)
        self.declare_parameter('external_preemption_pause', True)
        self.declare_parameter('nav_server_wait_log_interval_sec', 5.0)

        # --------------------------------------------------------------
        # Navigation arbiter integration
        # --------------------------------------------------------------
        self.declare_parameter('arbiter_enabled', True)
        self.declare_parameter(
            'arbiter_acquire_service',
            '/omokai/navigation_arbiter/acquire',
        )
        self.declare_parameter(
            'arbiter_release_service',
            '/omokai/navigation_arbiter/release',
        )
        self.declare_parameter(
            'arbiter_owner_topic',
            '/omokai/agents/human_1/navigation_owner',
        )
        self.declare_parameter('arbiter_agent_id', 'human_1')
        self.declare_parameter('arbiter_requester', 'human_route_manager')
        self.declare_parameter('arbiter_service_wait_sec', 0.5)

        self.route_file = os.path.expanduser(
            str(self.get_parameter('route_file').value)
        )
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.mode_override = str(
            self.get_parameter('mode_override').value
        ).strip().lower()
        self.auto_start = bool(self.get_parameter('auto_start').value)

        self.navigate_to_pose_action_name = str(
            self.get_parameter('navigate_to_pose_action_name').value
        )
        self.navigate_to_pose_status_topic = str(
            self.get_parameter('navigate_to_pose_status_topic').value
        )

        self.max_waypoint_retries = max(
            0,
            int(self.get_parameter('max_waypoint_retries').value),
        )
        self.failure_policy = str(
            self.get_parameter('failure_policy').value
        ).strip().lower()
        self.inter_waypoint_delay_sec = max(
            0.0,
            float(self.get_parameter('inter_waypoint_delay_sec').value),
        )
        self.random_seed = int(self.get_parameter('random_seed').value)
        self.avoid_immediate_random_repeat = bool(
            self.get_parameter('avoid_immediate_random_repeat').value
        )
        self.status_publish_hz = max(
            0.2,
            float(self.get_parameter('status_publish_hz').value),
        )
        self.external_preemption_pause = bool(
            self.get_parameter('external_preemption_pause').value
        )
        self.nav_server_wait_log_interval_sec = max(
            1.0,
            float(
                self.get_parameter('nav_server_wait_log_interval_sec').value
            ),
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
        self.arbiter_owner_topic = str(
            self.get_parameter('arbiter_owner_topic').value
        )
        self.arbiter_agent_id = str(
            self.get_parameter('arbiter_agent_id').value
        ).strip()
        self.arbiter_requester = str(
            self.get_parameter('arbiter_requester').value
        ).strip()
        self.arbiter_service_wait_sec = max(
            0.0,
            float(self.get_parameter('arbiter_service_wait_sec').value),
        )

        if self.failure_policy not in self.VALID_FAILURE_POLICIES:
            raise ValueError(
                f'Invalid failure_policy={self.failure_policy!r}. '
                f'Allowed: {sorted(self.VALID_FAILURE_POLICIES)}'
            )

        self.rng = random.Random()
        if self.random_seed != 0:
            self.rng.seed(self.random_seed)

        # --------------------------------------------------------------
        # Load the SAME route YAML used by robot_route_manager.
        # --------------------------------------------------------------
        self.yaml_mode = 'sequential'
        self.mode = 'sequential'
        self.waypoints: List[RouteWaypoint] = []
        self.load_route_file()

        # --------------------------------------------------------------
        # QoS
        # --------------------------------------------------------------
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

        # --------------------------------------------------------------
        # ROS interfaces
        # --------------------------------------------------------------
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            self.navigate_to_pose_action_name,
        )

        self.nav_status_sub = self.create_subscription(
            GoalStatusArray,
            self.navigate_to_pose_status_topic,
            self.navigation_status_callback,
            action_status_qos,
        )

        self.start_srv = self.create_service(
            Trigger,
            '/omokai/human_route/start',
            self.start_route_callback,
        )
        self.pause_srv = self.create_service(
            Trigger,
            '/omokai/human_route/pause',
            self.pause_route_callback,
        )
        self.resume_srv = self.create_service(
            Trigger,
            '/omokai/human_route/resume',
            self.resume_route_callback,
        )
        self.stop_srv = self.create_service(
            Trigger,
            '/omokai/human_route/stop',
            self.stop_route_callback,
        )

        self.status_pub = self.create_publisher(
            String,
            '/omokai/human_route/status',
            retained_qos,
        )
        self.active_pub = self.create_publisher(
            Bool,
            '/omokai/human_route/active',
            retained_qos,
        )
        self.current_waypoint_pub = self.create_publisher(
            Int32,
            '/omokai/human_route/current_waypoint',
            retained_qos,
        )

        # --------------------------------------------------------------
        # Navigation arbiter interfaces
        # --------------------------------------------------------------
        self.arbiter_acquire_client = self.create_client(
            AcquireNavigationOwnership,
            self.arbiter_acquire_service,
        )
        self.arbiter_release_client = self.create_client(
            ReleaseNavigationOwnership,
            self.arbiter_release_service,
        )
        self.arbiter_owner_sub = self.create_subscription(
            String,
            self.arbiter_owner_topic,
            self.arbiter_owner_callback,
            retained_qos,
        )

        # --------------------------------------------------------------
        # Runtime state
        # --------------------------------------------------------------
        self.state = self.STATE_IDLE
        self.route_active = False

        # Arbiter ownership runtime.
        self.ownership_held = False
        self.ownership_acquire_pending = False
        self.ownership_release_pending = False
        self.pending_start_source: Optional[str] = None

        self.current_arbiter_owner = 'NONE'
        self.current_arbiter_requester = ''
        self.current_arbiter_priority = 0

        self.current_waypoint_index: Optional[int] = None
        self.current_retry_count = 0
        self.completed_waypoints = 0

        self.goal_send_in_flight = False
        self.current_goal_handle = None
        self.current_goal_id_hex: Optional[str] = None
        self.current_distance_remaining: Optional[float] = None

        self.any_active_goal_ids: Set[str] = set()
        self.latest_status_by_goal_id: Dict[str, int] = {}

        self.pause_requested = False
        self.stop_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False

        self.cancel_request_in_flight = False

        self.next_goal_due_sec: Optional[float] = None
        self.last_nav_server_wait_log_sec = -1.0
        self.last_event = 'human_route_manager_started'

        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.status_timer = self.create_timer(
            1.0 / self.status_publish_hz,
            self.publish_status,
        )

        self.get_logger().info('==========================================')
        self.get_logger().info('Human Route Manager started')
        self.get_logger().info(
            f'Loaded {len(self.waypoints)} route poses from: {self.route_file}'
        )
        self.get_logger().info(
            f'YAML mode={self.yaml_mode} | active mode={self.mode}'
        )
        self.get_logger().info(
            f'Navigation action: {self.navigate_to_pose_action_name}'
        )
        self.get_logger().info(
            'Using the same route YAML format as robot_route_manager.'
        )
        self.get_logger().info(
            'No robot AMCL / LaserScan localization recovery is used for human_1.'
        )
        self.get_logger().info(
            'Services: /omokai/human_route/start | pause | resume | stop'
        )
        self.get_logger().info(
            f'Navigation arbiter: enabled={self.arbiter_enabled}, '
            f'agent={self.arbiter_agent_id}, requester={self.arbiter_requester}'
        )
        self.get_logger().info('==========================================')

        self.publish_status()

        if self.auto_start:
            accepted, message = self.request_route_ownership('auto_start')
            if not accepted:
                self.get_logger().error(
                    f'Human route auto-start could not request ownership: '
                    f'{message}'
                )

    # ------------------------------------------------------------------
    # Basic helpers
    # ------------------------------------------------------------------

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def goal_id_to_hex(goal_id) -> str:
        try:
            return ''.join(f'{int(value):02x}' for value in goal_id.uuid)
        except Exception:
            return 'unknown'

    @staticmethod
    def quaternion_norm(
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ) -> float:
        return math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)

    def set_state(self, new_state: str, event: str):
        changed = self.state != new_state
        self.state = new_state
        self.last_event = event
        if changed:
            self.get_logger().info(
                f'HUMAN ROUTE STATE -> {new_state} | {event}'
            )
        self.publish_status()

    # ------------------------------------------------------------------
    # YAML loading
    # ------------------------------------------------------------------

    def load_route_file(self):
        if not self.route_file:
            raise ValueError('Parameter route_file is empty.')

        if not os.path.isfile(self.route_file):
            raise FileNotFoundError(
                f'Route file does not exist: {self.route_file}'
            )

        with open(self.route_file, 'r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream)

        if not isinstance(data, dict):
            raise ValueError('Route YAML root must be a mapping/dictionary.')

        yaml_mode = str(data.get('mode', 'sequential')).strip().lower()
        if yaml_mode not in self.VALID_MODES:
            raise ValueError(
                f'Unsupported YAML mode={yaml_mode!r}. '
                f'Allowed: {sorted(self.VALID_MODES)}'
            )

        mode = self.mode_override or yaml_mode
        if mode not in self.VALID_MODES:
            raise ValueError(
                f'Unsupported mode_override={self.mode_override!r}. '
                f'Allowed: {sorted(self.VALID_MODES)}'
            )

        raw_poses = data.get('poses')
        if not isinstance(raw_poses, list) or not raw_poses:
            raise ValueError('Route YAML must contain a non-empty poses list.')

        loaded: List[RouteWaypoint] = []

        for index, item in enumerate(raw_poses):
            if not isinstance(item, dict):
                raise ValueError(f'poses[{index}] must be a mapping.')

            pose = item.get('pose', item)
            if not isinstance(pose, dict):
                raise ValueError(f'poses[{index}].pose must be a mapping.')

            position = pose.get('position', {})
            orientation = pose.get('orientation', {})

            try:
                x = float(position['x'])
                y = float(position['y'])
                z = float(position.get('z', 0.0))

                qx = float(orientation.get('x', 0.0))
                qy = float(orientation.get('y', 0.0))
                qz = float(orientation['z'])
                qw = float(orientation['w'])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(
                    f'Invalid pose at poses[{index}]: {exc}'
                ) from exc

            qnorm = self.quaternion_norm(qx, qy, qz, qw)
            if qnorm < 1e-9:
                raise ValueError(
                    f'Quaternion at poses[{index}] has zero norm.'
                )

            qx /= qnorm
            qy /= qnorm
            qz /= qnorm
            qw /= qnorm

            loaded.append(
                RouteWaypoint(
                    x=x,
                    y=y,
                    z=z,
                    qx=qx,
                    qy=qy,
                    qz=qz,
                    qw=qw,
                )
            )

        self.yaml_mode = yaml_mode
        self.mode = mode
        self.waypoints = loaded

    def build_pose_stamped(self, index: int) -> PoseStamped:
        waypoint = self.waypoints[index]

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self.frame_id

        pose.pose.position.x = waypoint.x
        pose.pose.position.y = waypoint.y
        pose.pose.position.z = waypoint.z

        pose.pose.orientation.x = waypoint.qx
        pose.pose.orientation.y = waypoint.qy
        pose.pose.orientation.z = waypoint.qz
        pose.pose.orientation.w = waypoint.qw

        return pose

    # ------------------------------------------------------------------
    # Waypoint selection
    # ------------------------------------------------------------------

    def initialize_first_waypoint(self):
        self.current_retry_count = 0
        self.completed_waypoints = 0

        if self.mode == 'random':
            self.current_waypoint_index = self.choose_random_waypoint()
        else:
            self.current_waypoint_index = 0

    def choose_random_waypoint(self) -> int:
        count = len(self.waypoints)
        if count == 1:
            return 0

        candidates = list(range(count))

        if (
            self.avoid_immediate_random_repeat
            and self.current_waypoint_index is not None
            and self.current_waypoint_index in candidates
        ):
            candidates.remove(self.current_waypoint_index)

        return self.rng.choice(candidates)

    # ------------------------------------------------------------------
    # Navigation ownership / arbiter integration
    # ------------------------------------------------------------------

    def request_route_ownership(self, source: str):
        if self.route_active:
            return False, (
                f'Human route is already active in state {self.state}.'
            )

        if self.ownership_acquire_pending:
            return False, 'Human route ownership request is already pending.'

        if not self.arbiter_enabled:
            self.ownership_held = True
            self.current_arbiter_owner = 'ROUTE'
            self.current_arbiter_requester = self.arbiter_requester
            self.current_arbiter_priority = 50
            self.begin_route_after_ownership(source)
            return True, 'Arbiter disabled; route started directly.'

        if (
            not self.arbiter_acquire_client.service_is_ready()
            and not self.arbiter_acquire_client.wait_for_service(
                timeout_sec=self.arbiter_service_wait_sec
            )
        ):
            return False, (
                'Navigation arbiter acquire service is unavailable: '
                f'{self.arbiter_acquire_service}'
            )

        request = AcquireNavigationOwnership.Request()
        request.agent_id = self.arbiter_agent_id
        request.requester = self.arbiter_requester
        request.requested_owner = 'ROUTE'
        request.allow_preempt = False

        self.ownership_acquire_pending = True
        self.pending_start_source = str(source)
        self.last_event = f'waiting_for_route_ownership_{source}'

        future = self.arbiter_acquire_client.call_async(request)
        future.add_done_callback(self.route_ownership_acquire_done)

        self.get_logger().info(
            f'Requested ROUTE ownership for {self.arbiter_agent_id} '
            f'as {self.arbiter_requester}.'
        )

        return True, (
            'ROUTE ownership request submitted. The human route will start '
            'only after the arbiter grants ownership.'
        )

    def route_ownership_acquire_done(self, future):
        self.ownership_acquire_pending = False
        source = self.pending_start_source
        self.pending_start_source = None

        try:
            response = future.result()
        except Exception as exc:
            self.ownership_held = False
            self.last_event = 'route_ownership_request_exception'
            self.get_logger().error(
                f'Human route ownership request failed: {exc}'
            )
            self.publish_status()
            return

        self.current_arbiter_owner = str(response.current_owner)
        self.current_arbiter_requester = str(response.current_requester)
        self.current_arbiter_priority = int(response.current_priority)

        if not response.granted:
            self.ownership_held = False
            self.last_event = 'route_ownership_denied'
            self.get_logger().warning(
                f'Human ROUTE ownership denied: {response.message}'
            )
            self.publish_status()
            return

        self.ownership_held = True
        self.get_logger().info(
            f'Human ROUTE ownership granted: {response.message}'
        )

        if source is None:
            self.get_logger().warning(
                'Human route start was canceled while ownership acquisition '
                'was pending. Releasing the granted ROUTE ownership.'
            )
            self.release_route_ownership(
                'pending_start_canceled_before_ownership_grant'
            )
            return

        self.begin_route_after_ownership(source)

    def begin_route_after_ownership(self, source: str):
        if self.route_active:
            return

        if self.arbiter_enabled and not self.ownership_held:
            self.get_logger().error(
                'Refusing to start human route without ROUTE ownership.'
            )
            return

        self.reset_runtime_for_new_route()
        self.initialize_first_waypoint()
        self.route_active = True
        self.schedule_current_waypoint(source)

        self.get_logger().info(
            f'Human route started after ownership grant. '
            f'mode={self.mode}, waypoints={len(self.waypoints)}'
        )

    def release_route_ownership(self, reason: str):
        if not self.arbiter_enabled:
            self.ownership_held = False
            self.current_arbiter_owner = 'NONE'
            self.current_arbiter_requester = ''
            self.current_arbiter_priority = 0
            return

        if self.ownership_release_pending:
            return

        if not self.ownership_held:
            return

        if (
            not self.arbiter_release_client.service_is_ready()
            and not self.arbiter_release_client.wait_for_service(
                timeout_sec=self.arbiter_service_wait_sec
            )
        ):
            self.get_logger().error(
                'Could not release human ROUTE ownership because the arbiter '
                f'release service is unavailable: '
                f'{self.arbiter_release_service}'
            )
            return

        request = ReleaseNavigationOwnership.Request()
        request.agent_id = self.arbiter_agent_id
        request.requester = self.arbiter_requester

        self.ownership_release_pending = True
        self.ownership_held = False

        future = self.arbiter_release_client.call_async(request)
        future.add_done_callback(
            lambda done_future, release_reason=str(reason):
                self.route_ownership_release_done(
                    done_future,
                    release_reason,
                )
        )

    def route_ownership_release_done(self, future, reason: str):
        self.ownership_release_pending = False

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'Human ROUTE ownership release failed after {reason}: {exc}'
            )
            self.publish_status()
            return

        self.current_arbiter_owner = str(response.current_owner)
        self.current_arbiter_requester = str(response.current_requester)
        self.current_arbiter_priority = int(response.current_priority)

        if response.released:
            self.get_logger().info(
                f'Human ROUTE ownership released after {reason}: '
                f'{response.message}'
            )
        else:
            self.get_logger().warning(
                f'Human ROUTE ownership release not applied after {reason}: '
                f'{response.message}'
            )

        self.publish_status()

    def arbiter_owner_callback(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(
                f'Could not parse human navigation-owner status: {exc}'
            )
            return

        if str(payload.get('agent_id', '')) != self.arbiter_agent_id:
            return

        previous_owner = self.current_arbiter_owner
        previous_requester = self.current_arbiter_requester

        owner = str(payload.get('owner', 'NONE')).strip().upper()
        requester = str(payload.get('requester', '')).strip()
        priority = int(payload.get('priority', 0))

        self.current_arbiter_owner = owner
        self.current_arbiter_requester = requester
        self.current_arbiter_priority = priority

        owns_route = (
            owner == 'ROUTE'
            and requester == self.arbiter_requester
        )

        if owns_route:
            self.ownership_held = True
            return

        lost_ownership = self.ownership_held
        self.ownership_held = False

        if (
            lost_ownership
            and (
                previous_owner != owner
                or previous_requester != requester
            )
        ):
            self.get_logger().warning(
                f'Human route lost navigation ownership: '
                f'ROUTE/{self.arbiter_requester} -> '
                f'{owner}/{requester or "<none>"}'
            )

        if (
            not self.route_active
            or self.stop_requested
            or self.state == self.STATE_STOPPING
        ):
            return

        self.external_preemption_detected = True
        self.stop_requested = True
        self.pause_requested = False
        self.pause_reason = f'arbiter_preempted_by_{owner.lower()}'

        self.set_state(
            self.STATE_STOPPING,
            f'arbiter_preempted_route_by_{owner.lower()}',
        )

        self.get_logger().warning(
            f'Arbiter preemption detected for human_1. '
            f'New owner={owner}, requester={requester or "<none>"}. '
            'Stopping the human route and canceling its owned goal.'
        )

        if self.current_goal_handle is not None:
            self.request_owned_goal_cancel()
        elif self.goal_send_in_flight:
            self.get_logger().info(
                'Arbiter preemption arrived while a human route goal send '
                'was in flight. The route will stop when the goal response '
                'arrives.'
            )
        else:
            self.finalize_stop(
                f'arbiter_preempted_without_active_goal_{owner.lower()}'
            )

    # ------------------------------------------------------------------
    # Status publication
    # ------------------------------------------------------------------

    def publish_status(self):
        payload = {
            'agent_id': 'human_1',
            'state': self.state,
            'active': bool(self.route_active),
            'ownership_held': bool(self.ownership_held),
            'ownership_acquire_pending': bool(
                self.ownership_acquire_pending
            ),
            'ownership_release_pending': bool(
                self.ownership_release_pending
            ),
            'arbiter_owner': self.current_arbiter_owner,
            'arbiter_requester': self.current_arbiter_requester,
            'arbiter_priority': int(self.current_arbiter_priority),
            'mode': self.mode,
            'yaml_mode': self.yaml_mode,
            'route_file': self.route_file,
            'frame_id': self.frame_id,
            'navigate_to_pose_action_name': self.navigate_to_pose_action_name,
            'current_waypoint_index': (
                int(self.current_waypoint_index)
                if self.current_waypoint_index is not None
                else -1
            ),
            'current_waypoint_number': (
                int(self.current_waypoint_index + 1)
                if self.current_waypoint_index is not None
                else 0
            ),
            'total_waypoints': len(self.waypoints),
            'retry_count': int(self.current_retry_count),
            'max_waypoint_retries': int(self.max_waypoint_retries),
            'completed_waypoints': int(self.completed_waypoints),
            'distance_remaining': self.current_distance_remaining,
            'owned_goal_id': self.current_goal_id_hex,
            'pause_reason': self.pause_reason,
            'external_preemption_detected': bool(
                self.external_preemption_detected
            ),
            'last_event': self.last_event,
        }

        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self.status_pub.publish(msg)

        active_msg = Bool()
        active_msg.data = bool(self.route_active)
        self.active_pub.publish(active_msg)

        index_msg = Int32()
        index_msg.data = (
            int(self.current_waypoint_index)
            if self.current_waypoint_index is not None
            else -1
        )
        self.current_waypoint_pub.publish(index_msg)

    # ------------------------------------------------------------------
    # Action status / external preemption detection
    # ------------------------------------------------------------------

    def navigation_status_callback(self, msg: GoalStatusArray):
        active_goal_ids: Set[str] = set()
        status_by_id: Dict[str, int] = {}

        for status_entry in msg.status_list:
            goal_id_hex = self.goal_id_to_hex(
                status_entry.goal_info.goal_id
            )
            status = int(status_entry.status)
            status_by_id[goal_id_hex] = status

            if status in self.ACTIVE_ACTION_STATUSES:
                active_goal_ids.add(goal_id_hex)

        self.any_active_goal_ids = active_goal_ids
        self.latest_status_by_goal_id.update(status_by_id)

        if not self.external_preemption_pause:
            return

        if (
            not self.route_active
            or self.state != self.STATE_RUNNING
            or self.current_goal_id_hex is None
            or self.pause_requested
            or self.stop_requested
            or self.external_preemption_detected
        ):
            return

        foreign_active_goals = [
            goal_id
            for goal_id in active_goal_ids
            if goal_id != self.current_goal_id_hex
        ]

        if not foreign_active_goals:
            return

        self.external_preemption_detected = True
        self.pause_reason = 'external_human_nav_goal_detected'

        self.get_logger().warn(
            'A newer external /human_nav2/navigate_to_pose goal was detected '
            'while the human route was active. The route will pause instead of '
            'fighting the external goal.'
        )

        self.set_state(
            self.STATE_PAUSING,
            'external_human_navigation_preempted_route',
        )

        # Do not cancel-all here; that could cancel the newer external goal.
        # The action server will normally preempt the route-owned goal itself.

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------

    def start_route_callback(self, _request, response):
        if self.route_active:
            response.success = False
            response.message = (
                f'Human route is already active in state {self.state}.'
            )
            return response

        if self.ownership_acquire_pending:
            response.success = False
            response.message = (
                'Human route ownership request is already pending.'
            )
            return response

        accepted, message = self.request_route_ownership('start_service')

        response.success = bool(accepted)
        response.message = str(message)
        return response

    def pause_route_callback(self, _request, response):
        if not self.route_active:
            response.success = False
            response.message = 'Human route is not active.'
            return response

        if self.state == self.STATE_PAUSED:
            response.success = True
            response.message = 'Human route is already paused.'
            return response

        self.pause_requested = True
        self.stop_requested = False
        self.pause_reason = 'user_requested_pause'
        self.external_preemption_detected = False

        self.set_state(self.STATE_PAUSING, 'pause_service_requested')

        if self.current_goal_handle is not None:
            self.request_owned_goal_cancel()
        elif self.goal_send_in_flight:
            self.get_logger().info(
                'Pause requested while route goal send is in flight. '
                'The route will pause as soon as the goal response arrives.'
            )
        else:
            self.finalize_pause('paused_without_active_goal')

        response.success = True
        response.message = 'Human route pause requested.'
        return response

    def resume_route_callback(self, _request, response):
        if not self.route_active or self.state != self.STATE_PAUSED:
            response.success = False
            response.message = (
                f'Human route is not paused. Current state: {self.state}.'
            )
            return response

        if self.arbiter_enabled and not self.ownership_held:
            response.success = False
            response.message = (
                'Human route cannot resume because ROUTE ownership is not held.'
            )
            return response

        self.pause_requested = False
        self.stop_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False

        if self.current_waypoint_index is None:
            self.initialize_first_waypoint()

        self.schedule_current_waypoint('resume_service')

        response.success = True
        response.message = (
            'Human route resumed from the preserved current waypoint.'
        )
        return response

    def stop_route_callback(self, _request, response):
        if self.ownership_acquire_pending and not self.route_active:
            self.pending_start_source = None
            response.success = True
            response.message = (
                'Pending human route start canceled. Any ownership granted '
                'after this point will be released immediately.'
            )
            return response

        if not self.route_active:
            response.success = False
            response.message = 'Human route is not active.'
            return response

        self.stop_requested = True
        self.pause_requested = False
        self.external_preemption_detected = False

        self.set_state(self.STATE_STOPPING, 'stop_service_requested')

        if self.current_goal_handle is not None:
            self.request_owned_goal_cancel()
        elif self.goal_send_in_flight:
            self.get_logger().info(
                'Stop requested while route goal send is in flight. '
                'The route will stop as soon as the goal response arrives.'
            )
        else:
            self.finalize_stop('stopped_without_active_goal')

        response.success = True
        response.message = 'Human route stop requested.'
        return response

    # ------------------------------------------------------------------
    # Navigation goal send / feedback / result
    # ------------------------------------------------------------------

    def send_current_waypoint(self):
        if not self.route_active:
            return

        if self.arbiter_enabled and not self.ownership_held:
            self.get_logger().warning(
                'Human route goal send blocked because ROUTE ownership '
                'is not held.'
            )
            self.finalize_stop('route_goal_blocked_missing_ownership')
            return

        if self.current_waypoint_index is None:
            self.fail_route('Cannot send waypoint because index is None.')
            return

        if self.pause_requested:
            self.finalize_pause('pause_requested_before_goal_send')
            return

        if self.stop_requested:
            self.finalize_stop('stop_requested_before_goal_send')
            return

        if self.goal_send_in_flight or self.current_goal_handle is not None:
            return

        if not self.nav_client.server_is_ready():
            self.set_state(
                self.STATE_WAITING_NAV_SERVER,
                'human_nav2_action_server_not_ready',
            )
            return

        index = self.current_waypoint_index
        waypoint = self.waypoints[index]

        goal = NavigateToPose.Goal()
        goal.pose = self.build_pose_stamped(index)

        self.goal_send_in_flight = True
        self.current_distance_remaining = None

        self.get_logger().info(
            f'Sending HUMAN route waypoint {index + 1}/{len(self.waypoints)}: '
            f'x={waypoint.x:.4f}, y={waypoint.y:.4f}, '
            f'mode={self.mode}, '
            f'retry={self.current_retry_count}/{self.max_waypoint_retries}'
        )

        self.set_state(
            self.STATE_RUNNING,
            f'sending_waypoint_{index + 1}',
        )

        future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=self.navigation_feedback_callback,
        )
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self.goal_send_in_flight = False

        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'Human route goal send failed with exception: {exc}'
            )
            self.handle_waypoint_failure('goal_send_exception')
            return

        if not goal_handle.accepted:
            self.get_logger().warn(
                'Human route NavigateToPose goal was rejected.'
            )
            self.handle_waypoint_failure('goal_rejected')
            return

        self.current_goal_handle = goal_handle
        self.current_goal_id_hex = self.goal_id_to_hex(goal_handle.goal_id)

        self.get_logger().info(
            'Human route NavigateToPose goal accepted. '
            f'goal_id={self.current_goal_id_hex}'
        )

        if self.stop_requested:
            self.request_owned_goal_cancel()
            return

        if self.pause_requested:
            self.request_owned_goal_cancel()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.navigation_result_callback)

    def navigation_feedback_callback(self, feedback_msg):
        try:
            self.current_distance_remaining = float(
                feedback_msg.feedback.distance_remaining
            )
        except Exception:
            self.current_distance_remaining = None

    def navigation_result_callback(self, future):
        owned_goal_id = self.current_goal_id_hex

        try:
            wrapped_result = future.result()
            status = int(wrapped_result.status)
        except Exception as exc:
            self.get_logger().error(
                f'Human route navigation result failed: {exc}'
            )
            self.clear_owned_goal_runtime()

            if self.stop_requested:
                self.finalize_stop('stop_after_result_exception')
            elif self.pause_requested or self.external_preemption_detected:
                self.finalize_pause('pause_after_result_exception')
            else:
                self.handle_waypoint_failure('result_exception')
            return

        status_name = self.STATUS_NAMES.get(status, str(status))

        self.get_logger().info(
            f'Human route goal finished: goal_id={owned_goal_id}, '
            f'status={status_name}'
        )

        self.clear_owned_goal_runtime()

        if self.stop_requested:
            self.finalize_stop('owned_goal_finished_after_stop_request')
            return

        if self.pause_requested or self.external_preemption_detected:
            self.finalize_pause(
                'owned_goal_finished_after_pause_or_external_preemption'
            )
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.handle_waypoint_success('navigate_to_pose_succeeded')
            return

        if status == GoalStatus.STATUS_CANCELED:
            # An unexpected cancel while another external goal is active should
            # not cause the route manager to fight that newer command.
            if self.any_active_goal_ids:
                self.external_preemption_detected = True
                self.pause_reason = 'unexpected_cancel_with_external_goal_active'
                self.finalize_pause(
                    'route_goal_canceled_while_external_goal_active'
                )
                return

            self.handle_waypoint_failure('navigate_to_pose_canceled')
            return

        if status == GoalStatus.STATUS_ABORTED:
            self.handle_waypoint_failure('navigate_to_pose_aborted')
            return

        self.handle_waypoint_failure(
            f'navigate_to_pose_terminal_status_{status_name.lower()}'
        )

    # ------------------------------------------------------------------
    # Owned-goal cancellation
    # ------------------------------------------------------------------

    def request_owned_goal_cancel(self):
        if self.cancel_request_in_flight:
            return

        if self.current_goal_handle is None:
            if self.stop_requested:
                self.finalize_stop('no_owned_goal_to_cancel')
            elif self.pause_requested or self.external_preemption_detected:
                self.finalize_pause('no_owned_goal_to_cancel')
            return

        self.cancel_request_in_flight = True

        try:
            future = self.current_goal_handle.cancel_goal_async()
            future.add_done_callback(self.cancel_done_callback)
        except Exception as exc:
            self.cancel_request_in_flight = False
            self.get_logger().error(
                f'Failed to request human route goal cancellation: {exc}'
            )

            if self.stop_requested:
                self.finalize_stop('cancel_request_exception')
            elif self.pause_requested or self.external_preemption_detected:
                self.finalize_pause('cancel_request_exception')

    def cancel_done_callback(self, future):
        self.cancel_request_in_flight = False

        try:
            response = future.result()
            count = len(response.goals_canceling)
            self.get_logger().info(
                f'Human route cancellation response: goals_canceling={count}'
            )
        except Exception as exc:
            self.get_logger().warn(
                f'Human route cancellation response failed: {exc}'
            )

        self.clear_owned_goal_runtime()

        if self.stop_requested:
            self.finalize_stop('owned_goal_cancel_completed')
        elif self.pause_requested or self.external_preemption_detected:
            self.finalize_pause('owned_goal_cancel_completed')

    # ------------------------------------------------------------------
    # Waypoint progression / failure policy
    # ------------------------------------------------------------------

    def handle_waypoint_success(self, source: str):
        if self.current_waypoint_index is None:
            self.fail_route('Waypoint succeeded but current index is None.')
            return

        finished_index = self.current_waypoint_index
        self.completed_waypoints += 1
        self.current_retry_count = 0

        self.get_logger().info(
            f'Human route waypoint {finished_index + 1}/'
            f'{len(self.waypoints)} SUCCEEDED.'
        )

        if self.mode == 'random':
            self.current_waypoint_index = self.choose_random_waypoint()
            self.schedule_current_waypoint(
                f'{source}_choose_next_random_waypoint'
            )
            return

        if self.mode == 'sequential':
            if finished_index >= len(self.waypoints) - 1:
                self.complete_route('sequential_route_complete')
                return

            self.current_waypoint_index = finished_index + 1
            self.schedule_current_waypoint(
                f'{source}_advance_sequential_waypoint'
            )
            return

        # loop mode
        self.current_waypoint_index = (
            finished_index + 1
        ) % len(self.waypoints)
        self.schedule_current_waypoint(f'{source}_advance_loop_waypoint')

    def handle_waypoint_failure(self, reason: str):
        if not self.route_active:
            return

        if self.current_waypoint_index is None:
            self.fail_route(
                f'Waypoint failure with no current index: {reason}'
            )
            return

        waypoint_number = self.current_waypoint_index + 1

        if self.failure_policy == 'skip_immediately':
            self.get_logger().warn(
                f'Human route waypoint {waypoint_number} failed: {reason}. '
                'Skipping immediately.'
            )
            self.skip_current_waypoint(reason)
            return

        if self.current_retry_count < self.max_waypoint_retries:
            self.current_retry_count += 1
            self.get_logger().warn(
                f'Human route waypoint {waypoint_number} failed: {reason}. '
                f'Retrying {self.current_retry_count}/'
                f'{self.max_waypoint_retries}.'
            )
            self.schedule_current_waypoint(
                f'retry_after_{reason}',
                delay_sec=self.inter_waypoint_delay_sec,
            )
            return

        if self.failure_policy == 'retry_then_skip':
            self.get_logger().warn(
                f'Human route waypoint {waypoint_number} exhausted '
                f'{self.max_waypoint_retries} retries. Skipping it and '
                'continuing.'
            )
            self.skip_current_waypoint(reason)
            return

        self.fail_route(
            f'Waypoint {waypoint_number} exhausted retries: {reason}'
        )

    def skip_current_waypoint(self, reason: str):
        if self.current_waypoint_index is None:
            self.fail_route('Cannot skip waypoint because index is None.')
            return

        skipped_index = self.current_waypoint_index
        self.current_retry_count = 0

        if self.mode == 'random':
            self.current_waypoint_index = self.choose_random_waypoint()
            self.schedule_current_waypoint(
                f'skipped_random_waypoint_{skipped_index + 1}_{reason}'
            )
            return

        if self.mode == 'sequential':
            if skipped_index >= len(self.waypoints) - 1:
                self.complete_route(
                    'sequential_route_finished_after_final_waypoint_skip'
                )
                return

            self.current_waypoint_index = skipped_index + 1
            self.schedule_current_waypoint(
                f'skipped_waypoint_{skipped_index + 1}_{reason}'
            )
            return

        # loop mode
        self.current_waypoint_index = (
            skipped_index + 1
        ) % len(self.waypoints)
        self.schedule_current_waypoint(
            f'skipped_loop_waypoint_{skipped_index + 1}_{reason}'
        )

    # ------------------------------------------------------------------
    # Route state helpers
    # ------------------------------------------------------------------

    def schedule_current_waypoint(
        self,
        event: str,
        delay_sec: Optional[float] = None,
    ):
        if not self.route_active:
            return

        if self.current_waypoint_index is None:
            self.fail_route('Cannot schedule waypoint because index is None.')
            return

        if self.pause_requested:
            self.finalize_pause('pause_requested_before_schedule')
            return

        if self.stop_requested:
            self.finalize_stop('stop_requested_before_schedule')
            return

        delay = (
            self.inter_waypoint_delay_sec
            if delay_sec is None
            else max(0.0, float(delay_sec))
        )

        self.next_goal_due_sec = self.now_sec() + delay
        self.set_state(self.STATE_WAITING_NEXT_WAYPOINT, event)

    def clear_owned_goal_runtime(self):
        self.current_goal_handle = None
        self.current_goal_id_hex = None
        self.current_distance_remaining = None
        self.goal_send_in_flight = False

    def finalize_pause(self, reason: str):
        if not self.route_active:
            return

        self.pause_requested = False
        self.stop_requested = False
        self.next_goal_due_sec = None
        self.clear_owned_goal_runtime()

        self.set_state(self.STATE_PAUSED, reason)
        self.get_logger().info(
            'Human route is PAUSED. The current waypoint index is preserved.'
        )

    def finalize_stop(self, reason: str):
        self.route_active = False
        self.pause_requested = False
        self.stop_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False
        self.next_goal_due_sec = None
        self.current_waypoint_index = None
        self.current_retry_count = 0
        self.clear_owned_goal_runtime()

        self.set_state(self.STATE_IDLE, reason)
        self.release_route_ownership(f'route_stop:{reason}')
        self.get_logger().info('Human route stopped and reset to IDLE.')

    def complete_route(self, reason: str):
        self.route_active = False
        self.next_goal_due_sec = None
        self.clear_owned_goal_runtime()
        self.set_state(self.STATE_COMPLETED, reason)
        self.release_route_ownership(f'route_complete:{reason}')
        self.get_logger().info(
            f'Human route completed successfully. '
            f'completed_waypoints={self.completed_waypoints}'
        )

    def fail_route(self, reason: str):
        self.route_active = False
        self.next_goal_due_sec = None
        self.clear_owned_goal_runtime()
        self.set_state(self.STATE_FAILED, reason)
        self.release_route_ownership(f'route_failed:{reason}')
        self.get_logger().error(f'Human route FAILED: {reason}')

    def reset_runtime_for_new_route(self):
        self.pause_requested = False
        self.stop_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False

        self.cancel_request_in_flight = False
        self.next_goal_due_sec = None
        self.current_retry_count = 0
        self.completed_waypoints = 0

        self.clear_owned_goal_runtime()

    # ------------------------------------------------------------------
    # Main control loop
    # ------------------------------------------------------------------

    def control_loop(self):
        if not self.route_active:
            return

        if self.state == self.STATE_PAUSED:
            return

        if self.state in {
            self.STATE_PAUSING,
            self.STATE_STOPPING,
        }:
            return

        if self.state == self.STATE_WAITING_NEXT_WAYPOINT:
            if self.next_goal_due_sec is not None:
                if self.now_sec() < self.next_goal_due_sec:
                    return

            self.next_goal_due_sec = None

            if not self.nav_client.server_is_ready():
                self.set_state(
                    self.STATE_WAITING_NAV_SERVER,
                    'waiting_for_human_nav2_action_server',
                )
                return

            self.send_current_waypoint()
            return

        if self.state == self.STATE_WAITING_NAV_SERVER:
            if self.nav_client.server_is_ready():
                self.send_current_waypoint()
                return

            now = self.now_sec()
            if (
                self.last_nav_server_wait_log_sec < 0.0
                or now - self.last_nav_server_wait_log_sec
                >= self.nav_server_wait_log_interval_sec
            ):
                self.last_nav_server_wait_log_sec = now
                self.get_logger().warn(
                    'Waiting for human NavigateToPose action server: '
                    f'{self.navigate_to_pose_action_name}'
                )
            return


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = HumanRouteManager()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(
                f'Human Route Manager fatal error: {exc}'
            )
        else:
            print(f'Human Route Manager fatal error: {exc}')
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

