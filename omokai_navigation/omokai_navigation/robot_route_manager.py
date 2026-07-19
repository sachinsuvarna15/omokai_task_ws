#!/usr/bin/env python3

import copy
import json
import math
import os
import random
from dataclasses import dataclass
from typing import Dict, List, Optional, Set

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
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


class RobotRouteManager(Node):
    """
    Navigate through AWS Bookstore route YAML poses one NavigateToPose goal at a time.

    Supported YAML modes:
        random      - choose random waypoints forever, avoiding immediate repeats
        sequential  - P1 -> P2 -> ... -> PN -> stop
        loop        - P1 -> P2 -> ... -> PN -> P1 -> repeat

    Recovery-supervisor integration:
        - waits for /omokai/localization_ready before sending route goals
        - does not advance a waypoint when localization recovery cancels navigation
        - waits for the localization supervisor to resume the interrupted goal
        - if the supervisor does not resume within a grace period, resends the
          current waypoint itself
        - waits for abort-aware localization diagnosis before treating ABORTED as
          a normal waypoint failure

    Services:
        /omokai/route/start   std_srvs/srv/Trigger
        /omokai/route/pause   std_srvs/srv/Trigger
        /omokai/route/resume  std_srvs/srv/Trigger
        /omokai/route/stop    std_srvs/srv/Trigger

    Status topics:
        /omokai/route/status            std_msgs/msg/String (JSON)
        /omokai/route/active            std_msgs/msg/Bool
        /omokai/route/current_waypoint  std_msgs/msg/Int32 (-1 when none)
    """

    STATE_IDLE = 'IDLE'
    STATE_WAITING_LOCALIZATION = 'WAITING_LOCALIZATION'
    STATE_WAITING_NAV_SERVER = 'WAITING_NAV_SERVER'
    STATE_RUNNING = 'RUNNING'
    STATE_PAUSING = 'PAUSING'
    STATE_PAUSED = 'PAUSED'
    STATE_STOPPING = 'STOPPING'
    STATE_WAITING_RECOVERY = 'WAITING_LOCALIZATION_RECOVERY'
    STATE_WAITING_SUPERVISOR_RESUME = 'WAITING_SUPERVISOR_RESUMED_GOAL'
    STATE_WAITING_ABORT_DECISION = 'WAITING_ABORT_LOCALIZATION_DECISION'
    STATE_WAITING_CANCEL_DECISION = 'WAITING_CANCEL_RECOVERY_DECISION'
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

    TERMINAL_ACTION_STATUSES = {
        GoalStatus.STATUS_SUCCEEDED,
        GoalStatus.STATUS_CANCELED,
        GoalStatus.STATUS_ABORTED,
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
        super().__init__('robot_route_manager')

        # --------------------------------------------------------------
        # Parameters
        # --------------------------------------------------------------
        self.declare_parameter('route_file', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('mode_override', '')
        self.declare_parameter('auto_start', False)

        self.declare_parameter('navigate_to_pose_action_name', '/navigate_to_pose')
        self.declare_parameter('localization_ready_topic', '/omokai/localization_ready')
        self.declare_parameter(
            'navigate_to_pose_status_topic',
            '/navigate_to_pose/_action/status',
        )

        self.declare_parameter('max_waypoint_retries', 2)
        self.declare_parameter('failure_policy', 'retry_then_skip')
        self.declare_parameter('inter_waypoint_delay_sec', 0.5)
        self.declare_parameter('random_seed', 0)
        self.declare_parameter('avoid_immediate_random_repeat', True)

        # The localization supervisor's abort classifier uses a 4.0 s timeout in
        # the current launch. Waiting 4.5 s gives it time to decide whether an
        # ABORTED goal was caused by localization before this node retries/skips.
        self.declare_parameter('abort_decision_wait_sec', 4.5)

        # Small grace period for a CANCELED result so /localization_ready=false
        # can arrive before we classify it as a normal cancellation.
        self.declare_parameter('cancel_decision_wait_sec', 1.0)

        # After localization becomes READY again, the supervisor normally resends
        # its saved NavigateToPose target. If no active resumed goal appears in
        # this time, the route manager resends the current waypoint itself.
        self.declare_parameter('supervisor_resume_wait_sec', 5.0)

        self.declare_parameter('status_publish_hz', 1.0)

        # OMOKAI_NAV_ARBITER_INTEGRATION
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
            '/omokai/agents/robot_1/navigation_owner',
        )
        self.declare_parameter('arbiter_agent_id', 'robot_1')
        self.declare_parameter(
            'arbiter_requester',
            'robot_route_manager',
        )
        self.declare_parameter('arbiter_service_wait_sec', 0.5)

        self.route_file = os.path.expanduser(
            str(self.get_parameter('route_file').value)
        )
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.mode_override = str(self.get_parameter('mode_override').value).strip().lower()
        self.auto_start = bool(self.get_parameter('auto_start').value)

        self.navigate_to_pose_action_name = str(
            self.get_parameter('navigate_to_pose_action_name').value
        )
        self.localization_ready_topic = str(
            self.get_parameter('localization_ready_topic').value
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
        self.abort_decision_wait_sec = max(
            0.0,
            float(self.get_parameter('abort_decision_wait_sec').value),
        )
        self.cancel_decision_wait_sec = max(
            0.0,
            float(self.get_parameter('cancel_decision_wait_sec').value),
        )
        self.supervisor_resume_wait_sec = max(
            0.0,
            float(self.get_parameter('supervisor_resume_wait_sec').value),
        )
        self.status_publish_hz = max(
            0.2,
            float(self.get_parameter('status_publish_hz').value),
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
        # Load AWS Bookstore route YAML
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

        cancel_service_name = (
            self.navigate_to_pose_action_name.rstrip('/')
            + '/_action/cancel_goal'
        )
        self.cancel_all_client = self.create_client(
            CancelGoal,
            cancel_service_name,
        )

        self.localization_ready_sub = self.create_subscription(
            Bool,
            self.localization_ready_topic,
            self.localization_ready_callback,
            retained_qos,
        )

        self.nav_status_sub = self.create_subscription(
            GoalStatusArray,
            self.navigate_to_pose_status_topic,
            self.navigation_status_callback,
            action_status_qos,
        )

        self.start_srv = self.create_service(
            Trigger,
            '/omokai/route/start',
            self.start_route_callback,
        )
        self.pause_srv = self.create_service(
            Trigger,
            '/omokai/route/pause',
            self.pause_route_callback,
        )
        self.resume_srv = self.create_service(
            Trigger,
            '/omokai/route/resume',
            self.resume_route_callback,
        )
        self.stop_srv = self.create_service(
            Trigger,
            '/omokai/route/stop',
            self.stop_route_callback,
        )

        self.status_pub = self.create_publisher(
            String,
            '/omokai/route/status',
            retained_qos,
        )
        self.active_pub = self.create_publisher(
            Bool,
            '/omokai/route/active',
            retained_qos,
        )
        self.current_waypoint_pub = self.create_publisher(
            Int32,
            '/omokai/route/current_waypoint',
            retained_qos,
        )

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

        self.ownership_held = False
        self.ownership_acquire_pending = False
        self.ownership_release_pending = False
        self.pending_start_source: Optional[str] = None

        self.current_arbiter_owner = 'NONE'
        self.current_arbiter_requester = ''
        self.current_arbiter_priority = 0

        self.localization_ready = False
        self.localization_ready_received = False

        self.current_waypoint_index: Optional[int] = None
        self.previous_random_waypoint_index: Optional[int] = None
        self.current_retry_count = 0
        self.completed_waypoints = 0

        self.goal_send_in_flight = False
        self.current_goal_handle = None
        self.current_goal_id_hex: Optional[str] = None
        self.current_goal_result_future = None
        self.current_distance_remaining: Optional[float] = None

        self.any_active_goal_ids: Set[str] = set()
        self.latest_status_by_goal_id: Dict[str, int] = {}
        self.handled_terminal_goal_ids: Set[str] = set()

        # Recovery coordination.
        self.interrupted_goal_id_hex: Optional[str] = None
        self.supervisor_resume_goal_id_hex: Optional[str] = None
        self.supervisor_resume_wait_start_sec: Optional[float] = None

        # Delayed terminal classification, needed so the localization supervisor
        # gets first chance to classify ABORTED / recovery-related CANCELED goals.
        self.pending_terminal_status: Optional[int] = None
        self.pending_terminal_source: Optional[str] = None
        self.pending_terminal_goal_id_hex: Optional[str] = None
        self.pending_terminal_decision_due_sec: Optional[float] = None

        # Pause / stop / preemption.
        self.pause_requested = False
        self.stop_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False

        self.cancel_request_in_flight = False
        self.cancel_request_future = None

        self.next_goal_due_sec: Optional[float] = None
        self.last_event = 'route_manager_started'

        # Control at 10 Hz so state transitions remain responsive without being
        # computationally significant.
        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.status_timer = self.create_timer(
            1.0 / self.status_publish_hz,
            self.publish_status,
        )

        self.get_logger().info('Robot Route Manager Started')
        self.get_logger().info(
            f'Loaded {len(self.waypoints)} AWS Bookstore route poses from: '
            f'{self.route_file}'
        )
        self.get_logger().info(
            f'YAML mode={self.yaml_mode} | active mode={self.mode}'
        )
        self.get_logger().info(
            f'Failure policy={self.failure_policy}, '
            f'max retries per waypoint={self.max_waypoint_retries}'
        )
        self.get_logger().info(
            'Recovery integration: waits for /omokai/localization_ready, '
            'preserves the current waypoint across localization recovery, and '
            'detects the supervisor-resumed NavigateToPose goal.'
        )
        self.get_logger().info(
            'Route services: /omokai/route/start | /pause | /resume | /stop'
        )
        self.get_logger().info(
            f'Navigation arbiter: enabled={self.arbiter_enabled}, '
            f'agent={self.arbiter_agent_id}, '
            f'requester={self.arbiter_requester}'
        )

        self.publish_status()

        if self.auto_start:
            accepted, message = self.request_route_ownership('auto_start')
            if not accepted:
                self.get_logger().error(
                    f'Robot route auto-start could not request ownership: '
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
    def quaternion_norm(qx: float, qy: float, qz: float, qw: float) -> float:
        return math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)

    def set_state(self, new_state: str, event: str):
        changed = self.state != new_state
        self.state = new_state
        self.last_event = event
        if changed:
            self.get_logger().info(f'ROUTE STATE -> {new_state} | {event}')
        self.publish_status()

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

            # Normalize defensively without changing the represented orientation.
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

    def initialize_first_waypoint(self):
        self.current_retry_count = 0
        self.completed_waypoints = 0
        self.previous_random_waypoint_index = None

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
                f'Robot route is already active in state={self.state}.'
            )

        if self.ownership_acquire_pending:
            return False, 'Robot route ownership request is already pending.'

        if not self.arbiter_enabled:
            self.ownership_held = True
            self.current_arbiter_owner = 'ROUTE'
            self.current_arbiter_requester = self.arbiter_requester
            self.current_arbiter_priority = 50
            self.begin_route_after_ownership(source)
            return True, 'Arbiter disabled; robot route started directly.'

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
            'ROUTE ownership request submitted. The robot route will start '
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
                f'Robot route ownership request failed: {exc}'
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
                f'Robot ROUTE ownership denied: {response.message}'
            )
            self.publish_status()
            return

        self.ownership_held = True
        self.get_logger().info(
            f'Robot ROUTE ownership granted: {response.message}'
        )

        if source is None:
            self.get_logger().warning(
                'Robot route start was canceled while ownership acquisition '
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
                'Refusing to start robot route without ROUTE ownership.'
            )
            return

        self.reset_runtime_for_new_route()
        self.route_active = True
        self.initialize_first_waypoint()

        if self.localization_ready:
            self.schedule_current_waypoint(source)
        else:
            self.set_state(
                self.STATE_WAITING_LOCALIZATION,
                f'{source}_waiting_for_localization',
            )

        self.get_logger().info(
            f'Robot route started after ownership grant. '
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
                'Could not release robot ROUTE ownership because the arbiter '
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
                f'Robot ROUTE ownership release failed after {reason}: {exc}'
            )
            self.publish_status()
            return

        self.current_arbiter_owner = str(response.current_owner)
        self.current_arbiter_requester = str(response.current_requester)
        self.current_arbiter_priority = int(response.current_priority)

        if response.released:
            self.get_logger().info(
                f'Robot ROUTE ownership released after {reason}: '
                f'{response.message}'
            )
        else:
            self.get_logger().warning(
                f'Robot ROUTE ownership release not applied after {reason}: '
                f'{response.message}'
            )

        self.publish_status()

    def arbiter_owner_callback(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(
                f'Could not parse robot navigation-owner status: {exc}'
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
                f'Robot route lost navigation ownership: '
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
            f'Arbiter preemption detected for robot_1. '
            f'New owner={owner}, requester={requester or "<none>"}. '
            'Stopping the robot route and canceling its owned goal.'
        )

        if self.route_owned_navigation_is_active():
            self.request_route_navigation_cancel()
        elif self.goal_send_in_flight:
            self.get_logger().info(
                'Arbiter preemption arrived while a robot route goal send '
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
            'agent_id': 'robot_1',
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
            'localization_ready': bool(self.localization_ready),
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
            'supervisor_resumed_goal_id': self.supervisor_resume_goal_id_hex,
            'pause_reason': self.pause_reason,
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
    # Localization / action status callbacks
    # ------------------------------------------------------------------

    def localization_ready_callback(self, msg: Bool):
        previous = self.localization_ready
        self.localization_ready = bool(msg.data)
        self.localization_ready_received = True

        if previous != self.localization_ready:
            self.get_logger().info(
                f'Localization readiness changed: {previous} -> '
                f'{self.localization_ready}'
            )

        if not self.route_active:
            self.publish_status()
            return

        if not self.localization_ready:
            if self.state in {
                self.STATE_RUNNING,
                self.STATE_WAITING_ABORT_DECISION,
                self.STATE_WAITING_CANCEL_DECISION,
                self.STATE_WAITING_NAV_SERVER,
                self.STATE_WAITING_SUPERVISOR_RESUME,
            }:
                self.enter_waiting_for_recovery(
                    'localization_ready_became_false'
                )
            return

        # Localization became healthy again.
        if self.state == self.STATE_WAITING_LOCALIZATION:
            self.schedule_current_waypoint('localization_became_ready')
            return

        if self.state == self.STATE_WAITING_RECOVERY:
            if self.pause_requested:
                self.finalize_pause('recovery_finished_while_pause_requested')
                return
            if self.stop_requested:
                self.finalize_stop('recovery_finished_while_stop_requested')
                return

            self.supervisor_resume_goal_id_hex = None
            self.supervisor_resume_wait_start_sec = self.now_sec()
            self.set_state(
                self.STATE_WAITING_SUPERVISOR_RESUME,
                'localization_recovered_waiting_for_supervisor_goal_resume',
            )
            self.get_logger().info(
                'Localization is READY again. Waiting for the recovery supervisor '
                'to resend the interrupted NavigateToPose goal.'
            )

    def navigation_status_callback(self, msg: GoalStatusArray):
        active_goal_ids: Set[str] = set()
        status_by_id: Dict[str, int] = {}

        for status_entry in msg.status_list:
            goal_id_hex = self.goal_id_to_hex(status_entry.goal_info.goal_id)
            status = int(status_entry.status)
            status_by_id[goal_id_hex] = status
            if status in self.ACTIVE_ACTION_STATUSES:
                active_goal_ids.add(goal_id_hex)

        self.any_active_goal_ids = active_goal_ids
        self.latest_status_by_goal_id.update(status_by_id)

        # ----------------------------------------------------------
        # Detect supervisor-resumed goal after localization recovery.
        # ----------------------------------------------------------
        if (
            self.route_active
            and self.state == self.STATE_WAITING_SUPERVISOR_RESUME
            and self.localization_ready
        ):
            candidate_ids = [
                goal_id
                for goal_id in active_goal_ids
                if goal_id != self.interrupted_goal_id_hex
            ]

            if candidate_ids and self.supervisor_resume_goal_id_hex is None:
                self.supervisor_resume_goal_id_hex = candidate_ids[-1]
                self.set_state(
                    self.STATE_RUNNING,
                    'supervisor_resumed_interrupted_route_waypoint',
                )
                self.get_logger().info(
                    'Detected supervisor-resumed NavigateToPose goal for the '
                    f'current route waypoint. goal_id='
                    f'{self.supervisor_resume_goal_id_hex}'
                )

        # ----------------------------------------------------------
        # Track terminal result of supervisor-owned resumed goal.
        # ----------------------------------------------------------
        if self.supervisor_resume_goal_id_hex is not None:
            resumed_status = status_by_id.get(self.supervisor_resume_goal_id_hex)
            if (
                resumed_status in self.TERMINAL_ACTION_STATUSES
                and self.supervisor_resume_goal_id_hex
                not in self.handled_terminal_goal_ids
            ):
                goal_id = self.supervisor_resume_goal_id_hex
                self.handled_terminal_goal_ids.add(goal_id)
                self.supervisor_resume_goal_id_hex = None
                self.handle_terminal_navigation_status(
                    status=resumed_status,
                    source='supervisor_resume',
                    goal_id_hex=goal_id,
                )

        # ----------------------------------------------------------
        # Detect a newer external navigation goal that preempts a route
        # waypoint while localization is healthy. The route pauses instead
        # of fighting the newer user/mission goal.
        # ----------------------------------------------------------
        if (
            self.route_active
            and self.state == self.STATE_RUNNING
            and self.localization_ready
            and self.current_goal_id_hex is not None
            and not self.pause_requested
            and not self.stop_requested
        ):
            other_active_ids = [
                goal_id
                for goal_id in active_goal_ids
                if goal_id != self.current_goal_id_hex
            ]

            if other_active_ids and not self.external_preemption_detected:
                self.external_preemption_detected = True
                self.pause_reason = 'newer_external_navigation_goal'
                self.get_logger().warn(
                    'A newer external NavigateToPose goal became active while '
                    'the route was running. Pausing the route so it does not '
                    'fight the newer user/mission command.'
                )

        # Finish asynchronous pause/stop when no route-owned or supervisor-resumed
        # navigation goal remains active.
        if self.state == self.STATE_PAUSING:
            if not self.route_owned_navigation_is_active():
                self.finalize_pause('navigation_cancel_completed')

        if self.state == self.STATE_STOPPING:
            if not self.route_owned_navigation_is_active():
                self.finalize_stop('navigation_cancel_completed')

    # ------------------------------------------------------------------
    # Route service callbacks
    # ------------------------------------------------------------------

    def start_route_callback(self, request, response):
        del request

        if self.route_active:
            response.success = False
            response.message = (
                f'Route is already active in state={self.state}. '
                'Use /omokai/route/stop before starting again.'
            )
            return response

        if self.ownership_acquire_pending:
            response.success = False
            response.message = (
                'Robot route ownership request is already pending.'
            )
            return response

        accepted, message = self.request_route_ownership(
            'route_start_requested'
        )

        response.success = bool(accepted)
        response.message = str(message)
        return response

    def pause_route_callback(self, request, response):
        del request

        if not self.route_active:
            response.success = False
            response.message = 'No active route to pause.'
            return response

        if self.state == self.STATE_PAUSED:
            response.success = True
            response.message = 'Route is already paused.'
            return response

        self.pause_requested = True
        self.pause_reason = 'user_pause_request'

        if self.route_owned_navigation_is_active():
            self.set_state(self.STATE_PAUSING, 'pause_requested_canceling_route_goal')
            self.request_route_navigation_cancel()
        else:
            self.finalize_pause('pause_requested_no_active_route_goal')

        response.success = True
        response.message = (
            'Route pause requested. Current waypoint is preserved for resume.'
        )
        return response

    def resume_route_callback(self, request, response):
        del request

        if not self.route_active:
            response.success = False
            response.message = 'No active paused route to resume.'
            return response

        if self.state != self.STATE_PAUSED:
            response.success = False
            response.message = f'Route is not paused; current state={self.state}.'
            return response

        if self.arbiter_enabled and not self.ownership_held:
            response.success = False
            response.message = (
                'Robot route cannot resume because ROUTE ownership is not held.'
            )
            return response

        self.pause_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False

        if not self.localization_ready:
            self.set_state(
                self.STATE_WAITING_LOCALIZATION,
                'resume_requested_waiting_for_localization',
            )
            response.success = True
            response.message = (
                'Route resume accepted. Waiting for localization to become READY.'
            )
            return response

        self.schedule_current_waypoint('route_resume_requested')
        response.success = True
        response.message = 'Route resume accepted. Resending current waypoint.'
        return response

    def stop_route_callback(self, request, response):
        del request

        if self.ownership_acquire_pending and not self.route_active:
            self.pending_start_source = None
            response.success = True
            response.message = (
                'Pending robot route start canceled. Any ownership granted '
                'after this point will be released immediately.'
            )
            return response

        if not self.route_active and self.state == self.STATE_IDLE:
            response.success = True
            response.message = 'Route is already stopped.'
            return response

        self.stop_requested = True
        self.pause_requested = False

        if self.route_owned_navigation_is_active():
            self.set_state(self.STATE_STOPPING, 'stop_requested_canceling_route_goal')
            self.request_route_navigation_cancel()
        else:
            self.finalize_stop('stop_requested_no_active_route_goal')

        response.success = True
        response.message = 'Route stop requested.'
        return response

    # ------------------------------------------------------------------
    # Goal sending / result handling
    # ------------------------------------------------------------------

    def schedule_current_waypoint(self, reason: str):
        if not self.route_active:
            return
        if self.current_waypoint_index is None:
            self.fail_route('No current waypoint index is available.')
            return
        if self.pause_requested or self.stop_requested:
            return
        if not self.localization_ready:
            self.set_state(
                self.STATE_WAITING_LOCALIZATION,
                f'{reason}_but_localization_not_ready',
            )
            return

        self.next_goal_due_sec = self.now_sec() + self.inter_waypoint_delay_sec
        self.set_state(self.STATE_WAITING_NAV_SERVER, reason)

    def send_current_waypoint(self):
        if not self.route_active:
            return

        if self.arbiter_enabled and not self.ownership_held:
            self.get_logger().warning(
                'Robot route goal send blocked because ROUTE ownership '
                'is not held.'
            )
            self.finalize_stop('route_goal_blocked_missing_ownership')
            return

        if self.goal_send_in_flight:
            return
        if self.current_goal_handle is not None:
            return
        if self.current_waypoint_index is None:
            self.fail_route('Cannot send goal without a current waypoint.')
            return
        if not self.localization_ready:
            self.set_state(
                self.STATE_WAITING_LOCALIZATION,
                'goal_send_blocked_localization_not_ready',
            )
            return
        if self.pause_requested or self.stop_requested:
            return

        if not self.nav_client.server_is_ready():
            self.set_state(
                self.STATE_WAITING_NAV_SERVER,
                'waiting_for_navigate_to_pose_action_server',
            )
            return

        index = self.current_waypoint_index
        pose = self.build_pose_stamped(index)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose
        goal_msg.behavior_tree = ''

        self.goal_send_in_flight = True
        self.current_distance_remaining = None
        self.external_preemption_detected = False
        self.interrupted_goal_id_hex = None
        self.supervisor_resume_goal_id_hex = None

        self.get_logger().info(
            'Sending route waypoint '
            f'{index + 1}/{len(self.waypoints)}: '
            f'x={pose.pose.position.x:.4f}, '
            f'y={pose.pose.position.y:.4f}, '
            f'mode={self.mode}, retry={self.current_retry_count}/'
            f'{self.max_waypoint_retries}'
        )

        future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.navigation_feedback_callback,
        )
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self.goal_send_in_flight = False

        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Failed to send route waypoint goal: {exc}')
            self.handle_normal_waypoint_failure('goal_send_exception')
            return

        if not goal_handle.accepted:
            self.get_logger().warn('Route waypoint NavigateToPose goal was rejected.')

            # A newer user/mission goal may already own NavigateToPose. In that
            # case pause the route instead of repeatedly fighting the newer goal.
            if self.localization_ready and self.any_active_goal_ids:
                self.pause_reason = 'navigate_to_pose_busy_with_external_goal'
                self.external_preemption_detected = True
                self.set_state(
                    self.STATE_PAUSED,
                    'route_goal_rejected_while_external_navigation_active',
                )
                self.get_logger().warn(
                    'NavigateToPose is already active for another goal. The route '
                    'has been paused and will not retry until /omokai/route/resume '
                    'is called.'
                )
                return

            self.handle_normal_waypoint_failure('goal_rejected')
            return

        self.current_goal_handle = goal_handle
        self.current_goal_id_hex = self.goal_id_to_hex(goal_handle.goal_id)
        self.current_goal_result_future = goal_handle.get_result_async()
        self.current_goal_result_future.add_done_callback(self.goal_result_callback)

        self.set_state(
            self.STATE_RUNNING,
            f'waypoint_goal_accepted_{self.current_goal_id_hex}',
        )

    def navigation_feedback_callback(self, feedback_msg):
        try:
            self.current_distance_remaining = float(
                feedback_msg.feedback.distance_remaining
            )
        except Exception:
            self.current_distance_remaining = None

    def goal_result_callback(self, future):
        goal_id_hex = self.current_goal_id_hex

        try:
            wrapped_result = future.result()
            status = int(wrapped_result.status)
        except Exception as exc:
            self.get_logger().error(f'Could not read route waypoint result: {exc}')
            status = GoalStatus.STATUS_ABORTED

        if goal_id_hex is not None:
            self.handled_terminal_goal_ids.add(goal_id_hex)

        self.current_goal_handle = None
        self.current_goal_result_future = None
        self.current_goal_id_hex = None
        self.current_distance_remaining = None

        if self.stop_requested:
            self.finalize_stop('owned_goal_finished_after_stop_request')
            return

        if self.pause_requested:
            self.finalize_pause('owned_goal_finished_after_pause_request')
            return

        if self.external_preemption_detected:
            self.pause_reason = 'newer_external_navigation_goal'
            self.set_state(
                self.STATE_PAUSED,
                'route_paused_for_newer_external_navigation_goal',
            )
            self.get_logger().warn(
                'Route is paused because a newer external NavigateToPose goal '
                'took priority. Call /omokai/route/resume to continue from the '
                'same waypoint later.'
            )
            return

        self.handle_terminal_navigation_status(
            status=status,
            source='route_owned_goal',
            goal_id_hex=goal_id_hex or 'unknown',
        )

    def handle_terminal_navigation_status(
        self,
        status: int,
        source: str,
        goal_id_hex: str,
    ):
        status_name = self.STATUS_NAMES.get(status, str(status))
        self.get_logger().info(
            f'NavigateToPose terminal result: status={status_name}, '
            f'source={source}, goal_id={goal_id_hex}'
        )

        if not self.route_active:
            return

        if self.stop_requested:
            self.finalize_stop('terminal_result_after_stop_request')
            return

        if self.pause_requested:
            self.finalize_pause('terminal_result_after_pause_request')
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.handle_waypoint_success(source)
            return

        if status == GoalStatus.STATUS_CANCELED:
            if not self.localization_ready:
                self.enter_waiting_for_recovery(
                    f'{source}_canceled_while_localization_not_ready'
                )
                return

            self.schedule_terminal_decision(
                status=status,
                source=source,
                goal_id_hex=goal_id_hex,
                wait_sec=self.cancel_decision_wait_sec,
                state=self.STATE_WAITING_CANCEL_DECISION,
            )
            return

        if status == GoalStatus.STATUS_ABORTED:
            if not self.localization_ready:
                self.enter_waiting_for_recovery(
                    f'{source}_aborted_while_localization_not_ready'
                )
                return

            # Give the supervisor's abort-aware classifier first chance to decide
            # whether this abort was caused by localization failure.
            self.schedule_terminal_decision(
                status=status,
                source=source,
                goal_id_hex=goal_id_hex,
                wait_sec=self.abort_decision_wait_sec,
                state=self.STATE_WAITING_ABORT_DECISION,
            )
            return

        self.handle_normal_waypoint_failure(f'unexpected_status_{status_name}')

    def schedule_terminal_decision(
        self,
        status: int,
        source: str,
        goal_id_hex: str,
        wait_sec: float,
        state: str,
    ):
        self.pending_terminal_status = int(status)
        self.pending_terminal_source = str(source)
        self.pending_terminal_goal_id_hex = str(goal_id_hex)
        self.pending_terminal_decision_due_sec = self.now_sec() + wait_sec
        self.set_state(
            state,
            f'waiting_{wait_sec:.2f}s_for_localization_supervisor_decision',
        )

    def clear_pending_terminal_decision(self):
        self.pending_terminal_status = None
        self.pending_terminal_source = None
        self.pending_terminal_goal_id_hex = None
        self.pending_terminal_decision_due_sec = None

    # ------------------------------------------------------------------
    # Recovery coordination
    # ------------------------------------------------------------------

    def enter_waiting_for_recovery(self, reason: str):
        if not self.route_active:
            return

        if self.current_goal_id_hex is not None:
            self.interrupted_goal_id_hex = self.current_goal_id_hex

        self.clear_pending_terminal_decision()
        self.current_goal_handle = None
        self.current_goal_result_future = None
        self.current_goal_id_hex = None
        self.current_distance_remaining = None
        self.goal_send_in_flight = False
        self.supervisor_resume_goal_id_hex = None
        self.supervisor_resume_wait_start_sec = None

        self.set_state(self.STATE_WAITING_RECOVERY, reason)
        self.get_logger().warn(
            'Route progression paused for localization recovery. The current '
            'waypoint index is preserved and will not be advanced.'
        )

    def process_pending_terminal_decision(self):
        if self.pending_terminal_status is None:
            return

        if not self.localization_ready:
            source = self.pending_terminal_source or 'unknown'
            status_name = self.STATUS_NAMES.get(
                self.pending_terminal_status,
                str(self.pending_terminal_status),
            )
            self.enter_waiting_for_recovery(
                f'{source}_{status_name.lower()}_classified_as_localization_recovery'
            )
            return

        if self.pending_terminal_decision_due_sec is None:
            return

        if self.now_sec() < self.pending_terminal_decision_due_sec:
            return

        status = self.pending_terminal_status
        source = self.pending_terminal_source or 'unknown'
        self.clear_pending_terminal_decision()

        status_name = self.STATUS_NAMES.get(status, str(status))
        self.get_logger().warn(
            f'{status_name} was not followed by localization_ready=false within '
            'the supervisor-decision window. Treating it as a normal navigation '
            'failure for the current route waypoint.'
        )
        self.handle_normal_waypoint_failure(
            f'{source}_{status_name.lower()}_localization_healthy'
        )

    def process_waiting_for_supervisor_resume(self):
        if self.state != self.STATE_WAITING_SUPERVISOR_RESUME:
            return
        if not self.route_active:
            return
        if not self.localization_ready:
            self.enter_waiting_for_recovery(
                'localization_became_unready_again_before_resume'
            )
            return
        if self.supervisor_resume_goal_id_hex is not None:
            return
        if self.supervisor_resume_wait_start_sec is None:
            self.supervisor_resume_wait_start_sec = self.now_sec()
            return

        elapsed = self.now_sec() - self.supervisor_resume_wait_start_sec
        if elapsed < self.supervisor_resume_wait_sec:
            return

        self.get_logger().warn(
            'No supervisor-resumed NavigateToPose goal was detected within '
            f'{self.supervisor_resume_wait_sec:.2f} s after localization became '
            'READY. The route manager will resend the preserved current waypoint '
            'itself to avoid stalling.'
        )
        self.supervisor_resume_wait_start_sec = None
        self.interrupted_goal_id_hex = None
        self.schedule_current_waypoint('fallback_resend_after_recovery')

    # ------------------------------------------------------------------
    # Waypoint progression / failure policy
    # ------------------------------------------------------------------

    def handle_waypoint_success(self, source: str):
        if self.current_waypoint_index is None:
            self.fail_route('Waypoint succeeded but current index is None.')
            return

        succeeded_index = self.current_waypoint_index
        self.completed_waypoints += 1
        self.current_retry_count = 0
        self.interrupted_goal_id_hex = None
        self.supervisor_resume_goal_id_hex = None
        self.clear_pending_terminal_decision()

        self.get_logger().info(
            f'ROUTE WAYPOINT REACHED: {succeeded_index + 1}/'
            f'{len(self.waypoints)} | source={source}'
        )

        if self.mode == 'random':
            self.previous_random_waypoint_index = succeeded_index
            self.current_waypoint_index = self.choose_random_waypoint()
            self.schedule_current_waypoint('random_next_waypoint')
            return

        next_index = succeeded_index + 1
        if next_index < len(self.waypoints):
            self.current_waypoint_index = next_index
            self.schedule_current_waypoint('next_sequential_waypoint')
            return

        if self.mode == 'loop':
            self.current_waypoint_index = 0
            self.schedule_current_waypoint('loop_wrap_to_first_waypoint')
            return

        # sequential ends after the final waypoint.
        self.route_active = False
        self.current_waypoint_index = None
        self.set_state(
            self.STATE_COMPLETED,
            'all_sequential_waypoints_completed',
        )
        self.get_logger().info('ROUTE COMPLETED SUCCESSFULLY.')

    def handle_normal_waypoint_failure(self, reason: str):
        if not self.route_active:
            return
        if self.current_waypoint_index is None:
            self.fail_route(f'Waypoint failure without current index: {reason}')
            return

        self.current_retry_count += 1

        if self.failure_policy == 'skip_immediately':
            self.get_logger().warn(
                f'Waypoint {self.current_waypoint_index + 1} failed: {reason}. '
                'Policy=skip_immediately.'
            )
            self.skip_failed_waypoint(reason)
            return

        if self.current_retry_count <= self.max_waypoint_retries:
            self.get_logger().warn(
                f'Waypoint {self.current_waypoint_index + 1} failed: {reason}. '
                f'Retrying {self.current_retry_count}/'
                f'{self.max_waypoint_retries}.'
            )
            self.schedule_current_waypoint('retry_failed_waypoint')
            return

        if self.failure_policy == 'retry_then_stop':
            self.fail_route(
                f'Waypoint {self.current_waypoint_index + 1} exhausted '
                f'{self.max_waypoint_retries} retries: {reason}'
            )
            return

        # retry_then_skip
        self.get_logger().warn(
            f'Waypoint {self.current_waypoint_index + 1} exhausted '
            f'{self.max_waypoint_retries} retries. Skipping it and continuing.'
        )
        self.skip_failed_waypoint(reason)

    def skip_failed_waypoint(self, reason: str):
        if self.current_waypoint_index is None:
            self.fail_route(f'Cannot skip missing waypoint: {reason}')
            return

        failed_index = self.current_waypoint_index
        self.current_retry_count = 0
        self.interrupted_goal_id_hex = None
        self.supervisor_resume_goal_id_hex = None
        self.clear_pending_terminal_decision()

        if self.mode == 'random':
            self.current_waypoint_index = self.choose_random_waypoint()
            self.schedule_current_waypoint('random_after_failed_waypoint_skip')
            return

        next_index = failed_index + 1
        if next_index < len(self.waypoints):
            self.current_waypoint_index = next_index
            self.schedule_current_waypoint('continue_after_failed_waypoint_skip')
            return

        if self.mode == 'loop':
            self.current_waypoint_index = 0
            self.schedule_current_waypoint('loop_after_failed_final_waypoint')
            return

        self.route_active = False
        self.current_waypoint_index = None
        self.set_state(
            self.STATE_COMPLETED,
            'sequential_route_finished_after_skipping_final_failed_waypoint',
        )

    def fail_route(self, reason: str):
        self.route_active = False
        self.clear_pending_terminal_decision()
        self.set_state(self.STATE_FAILED, reason)
        self.get_logger().error(f'ROUTE FAILED: {reason}')

    # ------------------------------------------------------------------
    # Pause / stop / cancellation
    # ------------------------------------------------------------------

    def route_owned_navigation_is_active(self) -> bool:
        if (
            self.current_goal_id_hex is not None
            and self.current_goal_id_hex in self.any_active_goal_ids
        ):
            return True

        if (
            self.supervisor_resume_goal_id_hex is not None
            and self.supervisor_resume_goal_id_hex in self.any_active_goal_ids
        ):
            return True

        if self.current_goal_handle is not None:
            return True

        return False

    def request_route_navigation_cancel(self):
        if self.cancel_request_in_flight:
            return

        # Prefer canceling our own goal through its goal handle.
        if self.current_goal_handle is not None:
            self.cancel_request_in_flight = True
            future = self.current_goal_handle.cancel_goal_async()
            self.cancel_request_future = future
            future.add_done_callback(self.cancel_request_callback)
            return

        # The localization supervisor may own the resumed action goal. In that
        # case this node has no ClientGoalHandle, so cancel the active action goal
        # through the standard ROS 2 action cancel service. An all-zero GoalInfo
        # requests cancellation of all goals on this action server.
        if self.supervisor_resume_goal_id_hex is not None:
            if not self.cancel_all_client.service_is_ready():
                self.get_logger().warn(
                    'Waiting for NavigateToPose cancel service before pausing/stopping '
                    'the supervisor-resumed route goal.'
                )
                return

            self.cancel_request_in_flight = True
            request = CancelGoal.Request()
            future = self.cancel_all_client.call_async(request)
            self.cancel_request_future = future
            future.add_done_callback(self.cancel_request_callback)
            return

        if self.pause_requested:
            self.finalize_pause('no_route_navigation_goal_to_cancel')
        elif self.stop_requested:
            self.finalize_stop('no_route_navigation_goal_to_cancel')

    def cancel_request_callback(self, future):
        self.cancel_request_in_flight = False
        self.cancel_request_future = None

        try:
            response = future.result()
            goals_canceling = getattr(response, 'goals_canceling', [])
            self.get_logger().info(
                f'Route navigation cancel request completed. '
                f'goals_canceling={len(goals_canceling)}'
            )
        except Exception as exc:
            self.get_logger().error(
                f'Route navigation cancel request failed: {exc}'
            )

        # State completion is handled by action result / status callbacks. If no
        # route-owned goal remains active, finish immediately.
        if self.state == self.STATE_PAUSING and not self.route_owned_navigation_is_active():
            self.finalize_pause('cancel_response_no_active_route_goal')
        elif self.state == self.STATE_STOPPING and not self.route_owned_navigation_is_active():
            self.finalize_stop('cancel_response_no_active_route_goal')

    def finalize_pause(self, reason: str):
        self.pause_requested = False
        self.stop_requested = False
        self.goal_send_in_flight = False
        self.current_goal_handle = None
        self.current_goal_result_future = None
        self.current_goal_id_hex = None
        self.current_distance_remaining = None
        self.supervisor_resume_goal_id_hex = None
        self.supervisor_resume_wait_start_sec = None
        self.clear_pending_terminal_decision()
        self.set_state(self.STATE_PAUSED, reason)

    def finalize_stop(self, reason: str):
        self.route_active = False
        self.pause_requested = False
        self.stop_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False

        self.goal_send_in_flight = False
        self.current_goal_handle = None
        self.current_goal_result_future = None
        self.current_goal_id_hex = None
        self.current_distance_remaining = None

        self.interrupted_goal_id_hex = None
        self.supervisor_resume_goal_id_hex = None
        self.supervisor_resume_wait_start_sec = None
        self.current_waypoint_index = None
        self.current_retry_count = 0
        self.next_goal_due_sec = None
        self.clear_pending_terminal_decision()

        self.set_state(self.STATE_IDLE, reason)
        self.release_route_ownership(f'route_stop:{reason}')

    def reset_runtime_for_new_route(self):
        self.pause_requested = False
        self.stop_requested = False
        self.pause_reason = ''
        self.external_preemption_detected = False

        self.goal_send_in_flight = False
        self.current_goal_handle = None
        self.current_goal_result_future = None
        self.current_goal_id_hex = None
        self.current_distance_remaining = None

        self.interrupted_goal_id_hex = None
        self.supervisor_resume_goal_id_hex = None
        self.supervisor_resume_wait_start_sec = None
        self.next_goal_due_sec = None
        self.clear_pending_terminal_decision()

    # ------------------------------------------------------------------
    # Main control loop
    # ------------------------------------------------------------------

    def control_loop(self):
        if not self.route_active:
            return

        if self.state in {
            self.STATE_WAITING_ABORT_DECISION,
            self.STATE_WAITING_CANCEL_DECISION,
        }:
            self.process_pending_terminal_decision()
            return

        if self.state == self.STATE_WAITING_SUPERVISOR_RESUME:
            self.process_waiting_for_supervisor_resume()
            return

        if self.state == self.STATE_PAUSING:
            if not self.cancel_request_in_flight:
                self.request_route_navigation_cancel()
            return

        if self.state == self.STATE_STOPPING:
            if not self.cancel_request_in_flight:
                self.request_route_navigation_cancel()
            return

        if self.state == self.STATE_WAITING_LOCALIZATION:
            if self.localization_ready:
                self.schedule_current_waypoint(
                    'control_loop_localization_ready'
                )
            return

        if self.state == self.STATE_WAITING_RECOVERY:
            return

        if self.state == self.STATE_PAUSED:
            return

        if self.state == self.STATE_WAITING_NAV_SERVER:
            if not self.localization_ready:
                self.set_state(
                    self.STATE_WAITING_LOCALIZATION,
                    'localization_not_ready_before_goal_send',
                )
                return

            if self.next_goal_due_sec is not None:
                if self.now_sec() < self.next_goal_due_sec:
                    return
                self.next_goal_due_sec = None

            self.send_current_waypoint()
            return


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RobotRouteManager()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f'Robot Route Manager fatal error: {exc}')
        else:
            print(f'Robot Route Manager fatal error: {exc}')
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

