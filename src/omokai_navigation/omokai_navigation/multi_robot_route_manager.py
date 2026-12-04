#!/usr/bin/env python3

import json
import math
import os
import random
import threading

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import rclpy
import yaml

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger


ROBOT_ROUTE_PREFIX = '__omokai_selected_robot__:'

WAYPOINT_AVAILABLE = 'AVAILABLE'
WAYPOINT_RESERVED = 'RESERVED'
WAYPOINT_IN_PROGRESS = 'IN_PROGRESS'
WAYPOINT_COMPLETED = 'COMPLETED'
WAYPOINT_SKIPPED = 'SKIPPED'

WAYPOINT_TERMINAL_STATES = {
    WAYPOINT_COMPLETED,
    WAYPOINT_SKIPPED,
}

ROUTER_ACTIVE_STATES = {
    'SENDING',
    'REPLACING',
    'NAVIGATING',
    'RECOVERING',
    'SYNC_WAIT',
    'RESUMING',
    'REPLANNING',
    'ESCAPE_CHECK',
    'ESCAPING',
    'ESCAPE_PLANNING',
    'ESCAPE_ALIGNING',
    'ESCAPE_RETRY',
    'CANCELING',
}


@dataclass
class FleetWaypoint:
    waypoint_id: str
    index: int

    x: float
    y: float
    z: float

    qx: float
    qy: float
    qz: float
    qw: float

    state: str = WAYPOINT_AVAILABLE
    owner: Optional[str] = None
    state_before_reservation: str = WAYPOINT_AVAILABLE

    attempts: int = 0
    completed_round: int = 0
    visit_count: int = 0
    last_completed_by: Optional[str] = None

    skipped_round: int = 0
    skipped_by: Optional[str] = None
    skip_reason: str = ''


@dataclass
class RobotRouteContext:
    robot_id: str
    slot: int

    state: str = 'IDLE'
    active: bool = False

    current_waypoint_id: Optional[str] = None
    avoid_waypoint_once: Optional[str] = None

    goal_generation: int = 0
    goal_send_in_flight: bool = False
    goal_handle: Any = None

    pending_command: str = ''
    cancel_sent: bool = False

    retry_count: int = 0
    completed_waypoints: int = 0
    skipped_waypoints: int = 0
    last_skipped_waypoint_id: Optional[str] = None

    next_search_index: int = 0
    next_send_due: float = 0.0

    distance_remaining: Optional[float] = None

    router_status: str = 'UNKNOWN'
    router_detail: str = ''

    pose_x: Optional[float] = None
    pose_y: Optional[float] = None
    pose_stamp_sec: float = 0.0
    last_reached_waypoint_id: Optional[str] = None

    pause_reason: str = ''
    last_event: str = 'created'


class MultiRobotRouteManager(Node):

    VALID_MODES = {
        'random',
        'sequential',
        'loop',
    }

    def __init__(self) -> None:
        super().__init__('multi_robot_route_manager')

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        self.declare_parameter('route_file', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('mode_override', 'loop')

        self.declare_parameter(
            'robot_ids',
            ['robot_1', 'robot_2', 'robot_3'],
        )

        self.declare_parameter(
            'router_action_name',
            '/omokai/navigation/navigate_to_pose',
        )

        self.declare_parameter('auto_start', False)
        self.declare_parameter('inter_waypoint_delay_sec', 0.40)
        self.declare_parameter('router_retry_delay_sec', 0.50)
        self.declare_parameter('max_waypoint_retries', 1)

        # STAGE3B2_ROLLING_INDEPENDENT_WAYPOINT_POOL_V1
        # A terminal navigation abort globally disables that waypoint for
        # the current route-manager session. Completed waypoints may be
        # reused immediately by another independent robot once they are
        # neither reserved nor physically occupied.
        self.declare_parameter(
            'skip_waypoint_after_final_abort',
            True,
        )
        self.declare_parameter(
            'manual_skip_marks_waypoint_skipped',
            True,
        )

        self.declare_parameter(
            'minimum_active_waypoint_separation_m',
            1.25,
        )

        self.declare_parameter(
            'rolling_waypoint_pool_enabled',
            True,
        )
        self.declare_parameter(
            'waypoint_occupancy_radius_m',
            0.45,
        )
        self.declare_parameter(
            'robot_pose_timeout_sec',
            2.0,
        )

        self.declare_parameter('status_publish_hz', 2.0)
        self.declare_parameter('random_seed', 0)

        self.route_file = os.path.expanduser(
            str(self.get_parameter('route_file').value)
        )

        self.frame_id = str(
            self.get_parameter('frame_id').value
        ).strip() or 'map'

        self.mode_override = str(
            self.get_parameter('mode_override').value
        ).strip().lower()

        self.robot_ids = [
            str(value).strip()
            for value in self.get_parameter('robot_ids').value
            if str(value).strip()
        ]

        self.router_action_name = str(
            self.get_parameter('router_action_name').value
        ).strip()

        self.auto_start = bool(
            self.get_parameter('auto_start').value
        )

        self.inter_waypoint_delay_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'inter_waypoint_delay_sec'
                ).value
            ),
        )

        self.router_retry_delay_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'router_retry_delay_sec'
                ).value
            ),
        )

        self.max_waypoint_retries = max(
            0,
            int(
                self.get_parameter(
                    'max_waypoint_retries'
                ).value
            ),
        )

        self.skip_waypoint_after_final_abort = bool(
            self.get_parameter(
                'skip_waypoint_after_final_abort'
            ).value
        )

        self.manual_skip_marks_waypoint_skipped = bool(
            self.get_parameter(
                'manual_skip_marks_waypoint_skipped'
            ).value
        )

        self.minimum_active_waypoint_separation_m = max(
            0.0,
            float(
                self.get_parameter(
                    'minimum_active_waypoint_separation_m'
                ).value
            ),
        )

        self.rolling_waypoint_pool_enabled = bool(
            self.get_parameter(
                'rolling_waypoint_pool_enabled'
            ).value
        )

        self.waypoint_occupancy_radius_m = max(
            0.0,
            float(
                self.get_parameter(
                    'waypoint_occupancy_radius_m'
                ).value
            ),
        )

        self.robot_pose_timeout_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'robot_pose_timeout_sec'
                ).value
            ),
        )

        self.status_publish_hz = max(
            0.2,
            float(
                self.get_parameter(
                    'status_publish_hz'
                ).value
            ),
        )

        self.random_seed = int(
            self.get_parameter('random_seed').value
        )

        if not self.robot_ids:
            raise RuntimeError(
                'At least one robot ID must be configured.'
            )

        if len(set(self.robot_ids)) != len(self.robot_ids):
            raise RuntimeError(
                'robot_ids contains duplicate robot IDs.'
            )

        self.rng = random.Random()

        if self.random_seed != 0:
            self.rng.seed(self.random_seed)

        self.yaml_mode = 'sequential'
        self.mode = 'sequential'

        self.waypoints: List[FleetWaypoint] = []
        self.waypoint_by_id: Dict[str, FleetWaypoint] = {}

        self.load_route_file()

        if len(self.waypoints) < len(self.robot_ids):
            raise RuntimeError(
                f'The route contains only {len(self.waypoints)} waypoints '
                f'for {len(self.robot_ids)} robots. Unique simultaneous '
                'allocation cannot be guaranteed.'
            )

        self.round_number = 1
        self.invariant_error = ''
        self.last_event = 'manager_started'

        self.contexts: Dict[str, RobotRouteContext] = {}

        waypoint_count = len(self.waypoints)
        robot_count = len(self.robot_ids)

        for slot, robot_id in enumerate(self.robot_ids):
            initial_offset = int(
                slot * waypoint_count / robot_count
            )

            self.contexts[robot_id] = RobotRouteContext(
                robot_id=robot_id,
                slot=slot,
                next_search_index=initial_offset,
            )

        retained_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.router_client = ActionClient(
            self,
            NavigateToPose,
            self.router_action_name,
            callback_group=self.callback_group,
        )

        self.fleet_status_pub = self.create_publisher(
            String,
            '/omokai/routes/status',
            retained_qos,
        )

        self.waypoint_status_pub = self.create_publisher(
            String,
            '/omokai/routes/waypoints',
            retained_qos,
        )

        # RVIZ_ROUTE_PANEL_CONTROL_V1
        self.panel_status_pub = self.create_publisher(
            String,
            '/omokai/routes/panel_status',
            retained_qos,
        )

        self.panel_response_pub = self.create_publisher(
            String,
            '/omokai/routes/panel_response',
            retained_qos,
        )

        self.panel_command_subscription = self.create_subscription(
            String,
            '/omokai/routes/panel_command',
            self.panel_command_callback,
            10,
            callback_group=self.callback_group,
        )

        self.robot_status_pubs = {}
        self.robot_active_pubs = {}
        self.robot_waypoint_pubs = {}

        self.router_status_subscriptions = []
        self.robot_pose_subscriptions = []
        self.route_service_handles = []

        for robot_id in self.robot_ids:
            self.robot_status_pubs[robot_id] = self.create_publisher(
                String,
                f'/omokai/routes/{robot_id}/status',
                retained_qos,
            )

            self.robot_active_pubs[robot_id] = self.create_publisher(
                Bool,
                f'/omokai/routes/{robot_id}/active',
                retained_qos,
            )

            self.robot_waypoint_pubs[robot_id] = self.create_publisher(
                Int32,
                f'/omokai/routes/{robot_id}/current_waypoint',
                retained_qos,
            )

            self.router_status_subscriptions.append(
                self.create_subscription(
                    String,
                    f'/omokai/navigation/{robot_id}/status',
                    lambda message, rid=robot_id:
                    self.router_status_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                )
            )

            self.robot_pose_subscriptions.append(
                self.create_subscription(
                    Pose,
                    f'/omokai/{robot_id}/ground_truth_pose',
                    lambda message, rid=robot_id:
                    self.robot_pose_callback(rid, message),
                    pose_qos,
                    callback_group=self.callback_group,
                )
            )

            self.route_service_handles.extend([
                self.create_service(
                    Trigger,
                    f'/omokai/routes/{robot_id}/start',
                    lambda request, response, rid=robot_id:
                    self.start_robot_callback(
                        rid,
                        request,
                        response,
                    ),
                    callback_group=self.callback_group,
                ),
                self.create_service(
                    Trigger,
                    f'/omokai/routes/{robot_id}/pause',
                    lambda request, response, rid=robot_id:
                    self.pause_robot_callback(
                        rid,
                        request,
                        response,
                    ),
                    callback_group=self.callback_group,
                ),
                self.create_service(
                    Trigger,
                    f'/omokai/routes/{robot_id}/resume',
                    lambda request, response, rid=robot_id:
                    self.resume_robot_callback(
                        rid,
                        request,
                        response,
                    ),
                    callback_group=self.callback_group,
                ),
                self.create_service(
                    Trigger,
                    f'/omokai/routes/{robot_id}/skip',
                    lambda request, response, rid=robot_id:
                    self.skip_robot_callback(
                        rid,
                        request,
                        response,
                    ),
                    callback_group=self.callback_group,
                ),
                self.create_service(
                    Trigger,
                    f'/omokai/routes/{robot_id}/cancel',
                    lambda request, response, rid=robot_id:
                    self.cancel_robot_callback(
                        rid,
                        request,
                        response,
                    ),
                    callback_group=self.callback_group,
                ),
            ])

        self.start_all_srv = self.create_service(
            Trigger,
            '/omokai/routes/start_all',
            self.start_all_callback,
            callback_group=self.callback_group,
        )

        self.pause_all_srv = self.create_service(
            Trigger,
            '/omokai/routes/pause_all',
            self.pause_all_callback,
            callback_group=self.callback_group,
        )

        self.resume_all_srv = self.create_service(
            Trigger,
            '/omokai/routes/resume_all',
            self.resume_all_callback,
            callback_group=self.callback_group,
        )

        self.cancel_all_srv = self.create_service(
            Trigger,
            '/omokai/routes/cancel_all',
            self.cancel_all_callback,
            callback_group=self.callback_group,
        )

        self.control_timer = self.create_timer(
            0.10,
            self.control_loop,
            callback_group=self.callback_group,
        )

        self.status_timer = self.create_timer(
            1.0 / self.status_publish_hz,
            self.publish_status,
            callback_group=self.callback_group,
        )

        self.get_logger().info(
            '=========================================='
        )
        self.get_logger().info(
            'Multi-Robot Route Manager started'
        )
        self.get_logger().info(
            f'Robots: {self.robot_ids}'
        )
        self.get_logger().info(
            f'Loaded {len(self.waypoints)} waypoints from: '
            f'{self.route_file}'
        )
        self.get_logger().info(
            f'YAML mode={self.yaml_mode} | active mode={self.mode}'
        )
        self.get_logger().info(
            f'Router action: {self.router_action_name}'
        )
        self.get_logger().info(
            'Unique waypoint allocation: ENABLED'
        )
        self.get_logger().info(
            'Independent robot route progress: ENABLED'
        )
        self.get_logger().info(
            'Rolling waypoint pool: '
            + (
                'ENABLED'
                if self.rolling_waypoint_pool_enabled
                else 'DISABLED'
            )
        )
        self.get_logger().info(
            'Physical waypoint occupancy exclusion: '
            f'{self.waypoint_occupancy_radius_m:.2f} m'
        )
        self.get_logger().info(
            'Final-abort waypoint skip: '
            + (
                'ENABLED'
                if self.skip_waypoint_after_final_abort
                else 'DISABLED'
            )
        )
        self.get_logger().info(
            'Skipped waypoint is globally unavailable for this route session.'
        )
        self.get_logger().info(
            'Paused routes retain their waypoint reservation.'
        )
        self.get_logger().info(
            'Manual replacement pauses only the affected robot route.'
        )
        self.get_logger().info(
            '=========================================='
        )

        if self.auto_start:
            with self.lock:
                for robot_id in self.robot_ids:
                    self.start_robot_locked(
                        robot_id,
                        ignore_router_busy=True,
                    )

        self.publish_status()

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def quaternion_norm(
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ) -> float:
        return math.sqrt(
            qx * qx
            + qy * qy
            + qz * qz
            + qw * qw
        )

    def load_route_file(self) -> None:
        if not self.route_file:
            raise ValueError(
                'Parameter route_file is empty.'
            )

        if not os.path.isfile(self.route_file):
            raise FileNotFoundError(
                f'Route file does not exist: {self.route_file}'
            )

        with open(
            self.route_file,
            'r',
            encoding='utf-8',
        ) as stream:
            data = yaml.safe_load(stream)

        if not isinstance(data, dict):
            raise ValueError(
                'Route YAML root must be a mapping.'
            )

        yaml_mode = str(
            data.get('mode', 'sequential')
        ).strip().lower()

        mode = self.mode_override or yaml_mode

        if yaml_mode not in self.VALID_MODES:
            raise ValueError(
                f'Unsupported YAML mode: {yaml_mode}'
            )

        if mode not in self.VALID_MODES:
            raise ValueError(
                f'Unsupported active mode: {mode}'
            )

        raw_poses = data.get('poses')

        if not isinstance(raw_poses, list) or not raw_poses:
            raise ValueError(
                'Route YAML must contain a non-empty poses list.'
            )

        loaded: List[FleetWaypoint] = []

        for index, item in enumerate(raw_poses):
            if not isinstance(item, dict):
                raise ValueError(
                    f'poses[{index}] must be a mapping.'
                )

            pose = item.get('pose', item)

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

            norm = self.quaternion_norm(
                qx,
                qy,
                qz,
                qw,
            )

            if norm < 1e-9:
                raise ValueError(
                    f'Waypoint {index + 1} has a zero quaternion.'
                )

            waypoint_id = str(
                item.get('id', f'P{index + 1}')
            ).strip()

            if not waypoint_id:
                waypoint_id = f'P{index + 1}'

            loaded.append(
                FleetWaypoint(
                    waypoint_id=waypoint_id,
                    index=index,
                    x=x,
                    y=y,
                    z=z,
                    qx=qx / norm,
                    qy=qy / norm,
                    qz=qz / norm,
                    qw=qw / norm,
                )
            )

        ids = [
            waypoint.waypoint_id
            for waypoint in loaded
        ]

        if len(ids) != len(set(ids)):
            raise ValueError(
                'Route YAML contains duplicate waypoint IDs.'
            )

        self.yaml_mode = yaml_mode
        self.mode = mode
        self.waypoints = loaded
        self.waypoint_by_id = {
            waypoint.waypoint_id: waypoint
            for waypoint in loaded
        }

    def build_goal(
        self,
        robot_id: str,
        waypoint: FleetWaypoint,
    ) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()

        goal.pose = PoseStamped()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = self.frame_id

        goal.pose.pose.position.x = waypoint.x
        goal.pose.pose.position.y = waypoint.y
        goal.pose.pose.position.z = waypoint.z

        goal.pose.pose.orientation.x = waypoint.qx
        goal.pose.pose.orientation.y = waypoint.qy
        goal.pose.pose.orientation.z = waypoint.qz
        goal.pose.pose.orientation.w = waypoint.qw

        goal.behavior_tree = (
            ROBOT_ROUTE_PREFIX
            + robot_id
        )

        return goal

    def router_busy_locked(
        self,
        robot_id: str,
    ) -> bool:
        return (
            self.contexts[robot_id].router_status
            in ROUTER_ACTIVE_STATES
        )

    def check_unique_invariant_locked(self) -> bool:
        assignments = [
            context.current_waypoint_id
            for context in self.contexts.values()
            if context.current_waypoint_id is not None
        ]

        duplicate_ids = sorted({
            waypoint_id
            for waypoint_id in assignments
            if assignments.count(waypoint_id) > 1
        })

        ownership_errors = []

        for robot_id, context in self.contexts.items():
            waypoint_id = context.current_waypoint_id

            if waypoint_id is None:
                continue

            waypoint = self.waypoint_by_id.get(waypoint_id)

            if waypoint is None:
                ownership_errors.append(
                    f'{robot_id} references missing {waypoint_id}'
                )
                continue

            if waypoint.owner != robot_id:
                ownership_errors.append(
                    f'{waypoint_id}: context={robot_id}, '
                    f'owner={waypoint.owner}'
                )

        if duplicate_ids or ownership_errors:
            detail = (
                f'duplicates={duplicate_ids}, '
                f'ownership_errors={ownership_errors}'
            )

            if detail != self.invariant_error:
                self.invariant_error = detail
                self.get_logger().fatal(
                    'UNIQUE WAYPOINT INVARIANT FAILED: '
                    + detail
                )

            return False

        self.invariant_error = ''
        return True

    def robot_pose_callback(
        self,
        robot_id: str,
        message: Pose,
    ) -> None:
        with self.lock:
            context = self.contexts[robot_id]
            context.pose_x = float(message.position.x)
            context.pose_y = float(message.position.y)
            context.pose_stamp_sec = self.now_sec()

    def candidate_state_is_reusable_locked(
        self,
        waypoint: FleetWaypoint,
    ) -> bool:
        if waypoint.state == WAYPOINT_AVAILABLE:
            return True

        return (
            self.rolling_waypoint_pool_enabled
            and self.mode in {'loop', 'random'}
            and waypoint.state == WAYPOINT_COMPLETED
        )

    def candidate_is_physically_unoccupied_locked(
        self,
        candidate: FleetWaypoint,
    ) -> bool:
        if self.waypoint_occupancy_radius_m <= 0.0:
            return True

        now = self.now_sec()

        for context in self.contexts.values():
            pose_is_fresh = (
                context.pose_x is not None
                and context.pose_y is not None
                and (
                    now - context.pose_stamp_sec
                    <= self.robot_pose_timeout_sec
                )
            )

            if pose_is_fresh:
                distance = math.hypot(
                    candidate.x - float(context.pose_x),
                    candidate.y - float(context.pose_y),
                )

                if distance < self.waypoint_occupancy_radius_m:
                    return False

                continue

            # Fail-safe fallback while a ground-truth sample is stale:
            # keep the last successfully reached waypoint occupied until
            # that robot has accepted a different route goal.
            if (
                context.last_reached_waypoint_id
                == candidate.waypoint_id
            ):
                return False

        return True

    def candidate_is_separated_locked(
        self,
        candidate: FleetWaypoint,
        requesting_robot: str,
    ) -> bool:
        if self.minimum_active_waypoint_separation_m <= 0.0:
            return True

        for robot_id, context in self.contexts.items():
            if robot_id == requesting_robot:
                continue

            other_id = context.current_waypoint_id

            if other_id is None:
                continue

            other = self.waypoint_by_id[other_id]

            distance = math.hypot(
                candidate.x - other.x,
                candidate.y - other.y,
            )

            if (
                distance
                < self.minimum_active_waypoint_separation_m
            ):
                return False

        return True

    def select_candidate_locked(
        self,
        context: RobotRouteContext,
    ) -> Optional[FleetWaypoint]:
        candidates = [
            waypoint
            for waypoint in self.waypoints
            if (
                self.candidate_state_is_reusable_locked(
                    waypoint
                )
                and waypoint.owner is None
                and self.candidate_is_separated_locked(
                    waypoint,
                    context.robot_id,
                )
                and self.candidate_is_physically_unoccupied_locked(
                    waypoint
                )
            )
        ]

        if context.avoid_waypoint_once is not None:
            candidates = [
                waypoint
                for waypoint in candidates
                if (
                    waypoint.waypoint_id
                    != context.avoid_waypoint_once
                )
            ]

        if not candidates:
            return None

        if self.mode == 'random':
            return self.rng.choice(candidates)

        count = len(self.waypoints)

        candidates.sort(
            key=lambda waypoint: (
                waypoint.index
                - context.next_search_index
            ) % count
        )

        return candidates[0]

    def allocate_waypoint_locked(
        self,
        robot_id: str,
        reason: str,
    ) -> bool:
        context = self.contexts[robot_id]

        if not context.active:
            return False

        if context.current_waypoint_id is not None:
            return True

        if self.invariant_error:
            context.state = 'INVARIANT_FAULT'
            context.last_event = self.invariant_error
            return False

        candidate = self.select_candidate_locked(context)

        if candidate is None:
            context.state = 'WAITING_WAYPOINT'
            context.last_event = (
                f'no_unoccupied_reusable_waypoint:{reason}'
            )
            return False

        candidate.state_before_reservation = candidate.state
        candidate.state = WAYPOINT_RESERVED
        candidate.owner = robot_id

        context.current_waypoint_id = (
            candidate.waypoint_id
        )

        context.retry_count = 0
        context.state = 'WAITING_ROUTER'
        context.next_send_due = (
            self.now_sec()
            + self.inter_waypoint_delay_sec
        )

        context.last_event = (
            f'assigned_{candidate.waypoint_id}:{reason}'
        )

        context.next_search_index = (
            candidate.index + 1
        ) % len(self.waypoints)

        if (
            context.avoid_waypoint_once
            != candidate.waypoint_id
        ):
            context.avoid_waypoint_once = None

        self.last_event = (
            f'{candidate.waypoint_id}_reserved_by_{robot_id}'
        )

        self.get_logger().info(
            'WAYPOINT RESERVED | '
            f'robot={robot_id} | '
            f'waypoint={candidate.waypoint_id} | '
            f'position=({candidate.x:.3f}, '
            f'{candidate.y:.3f}) | '
            f'round={self.round_number}'
        )

        return self.check_unique_invariant_locked()

    def release_current_waypoint_locked(
        self,
        context: RobotRouteContext,
        *,
        avoid_once: bool,
    ) -> Optional[str]:
        waypoint_id = context.current_waypoint_id

        if waypoint_id is None:
            return None

        waypoint = self.waypoint_by_id[waypoint_id]

        if waypoint.owner == context.robot_id:
            waypoint.owner = None
            waypoint.state = waypoint.state_before_reservation

        context.current_waypoint_id = None
        context.distance_remaining = None
        context.retry_count = 0

        if avoid_once:
            context.avoid_waypoint_once = waypoint_id

        return waypoint_id

    def skip_current_waypoint_locked(
        self,
        context: RobotRouteContext,
        *,
        reason: str,
    ) -> Optional[str]:
        """Mark the current waypoint skipped for this coverage round.

        The waypoint is not returned to AVAILABLE. This is a fleet-wide
        decision, so no other robot can be assigned the failed location
        during the same round.
        """
        waypoint_id = context.current_waypoint_id

        if waypoint_id is None:
            return None

        waypoint = self.waypoint_by_id[waypoint_id]

        if waypoint.owner != context.robot_id:
            self.invariant_error = (
                f'{waypoint_id} skipped by {context.robot_id}, '
                f'owner={waypoint.owner}'
            )

            self.get_logger().fatal(
                'WAYPOINT OWNERSHIP FAILURE: '
                + self.invariant_error
            )

            return None

        waypoint.owner = None
        waypoint.state = WAYPOINT_SKIPPED
        waypoint.state_before_reservation = WAYPOINT_SKIPPED
        waypoint.skipped_round = self.round_number
        waypoint.skipped_by = context.robot_id
        waypoint.skip_reason = str(reason)

        context.current_waypoint_id = None
        context.distance_remaining = None
        context.retry_count = 0
        context.skipped_waypoints += 1
        context.last_skipped_waypoint_id = waypoint_id

        self.get_logger().warning(
            'WAYPOINT GLOBALLY SKIPPED FOR ROUTE SESSION | '
            f'robot={context.robot_id} | '
            f'waypoint={waypoint_id} | '
            f'round={self.round_number} | '
            f'reason={reason}'
        )

        return waypoint_id

    def complete_current_waypoint_locked(
        self,
        context: RobotRouteContext,
    ) -> Optional[str]:
        waypoint_id = context.current_waypoint_id

        if waypoint_id is None:
            return None

        waypoint = self.waypoint_by_id[waypoint_id]

        if waypoint.owner != context.robot_id:
            self.invariant_error = (
                f'{waypoint_id} completed by '
                f'{context.robot_id}, owner={waypoint.owner}'
            )

            self.get_logger().fatal(
                'WAYPOINT OWNERSHIP FAILURE: '
                + self.invariant_error
            )

            return None

        waypoint.owner = None
        waypoint.state = WAYPOINT_COMPLETED
        waypoint.state_before_reservation = WAYPOINT_COMPLETED
        waypoint.completed_round = self.round_number
        waypoint.visit_count += 1
        waypoint.last_completed_by = context.robot_id
        waypoint.skipped_round = 0
        waypoint.skipped_by = None
        waypoint.skip_reason = ''

        context.last_reached_waypoint_id = waypoint_id
        context.current_waypoint_id = None
        context.retry_count = 0
        context.distance_remaining = None
        context.completed_waypoints += 1

        self.get_logger().info(
            'WAYPOINT COMPLETED | '
            f'robot={context.robot_id} | '
            f'waypoint={waypoint_id} | '
            f'round={self.round_number}'
        )

        return waypoint_id

    def process_round_completion_locked(self) -> None:
        # Loop/random routes use a rolling reusable pool. They never wait
        # for a fleet-wide coverage barrier and never reset global skips.
        if (
            self.rolling_waypoint_pool_enabled
            and self.mode in {'loop', 'random'}
        ):
            return

        if not all(
            waypoint.state in WAYPOINT_TERMINAL_STATES
            for waypoint in self.waypoints
        ):
            return

        skipped_ids = [
            waypoint.waypoint_id
            for waypoint in self.waypoints
            if waypoint.state == WAYPOINT_SKIPPED
        ]

        if self.mode == 'sequential':
            final_state = (
                'COMPLETED_WITH_SKIPS'
                if skipped_ids
                else 'COMPLETED'
            )

            for context in self.contexts.values():
                context.active = False
                context.state = final_state
                context.last_event = (
                    'all_fleet_waypoints_terminal'
                )

            self.last_event = (
                f'coverage_completed_round_{self.round_number}'
            )

            self.get_logger().info(
                'FLEET ROUTE COMPLETED | '
                f'round={self.round_number} | '
                f'skipped={skipped_ids}'
            )

            return

        self.round_number += 1

        for waypoint in self.waypoints:
            waypoint.state = WAYPOINT_AVAILABLE
            waypoint.owner = None
            waypoint.state_before_reservation = WAYPOINT_AVAILABLE
            waypoint.attempts = 0
            waypoint.completed_round = 0
            waypoint.skipped_round = 0
            waypoint.skipped_by = None
            waypoint.skip_reason = ''

        for context in self.contexts.values():
            context.avoid_waypoint_once = None

            if (
                context.active
                and context.state != 'PAUSED'
            ):
                context.state = 'WAITING_WAYPOINT'
                context.last_event = (
                    f'coverage_round_{self.round_number}_started'
                )

        self.last_event = (
            f'coverage_round_{self.round_number}_started'
        )

        self.get_logger().info(
            'NEW FLEET COVERAGE ROUND | '
            f'round={self.round_number}'
        )

    def allocate_waiting_robots_locked(self) -> None:
        for robot_id in self.robot_ids:
            context = self.contexts[robot_id]

            if (
                context.active
                and context.state == 'WAITING_WAYPOINT'
                and not context.pending_command
            ):
                self.allocate_waypoint_locked(
                    robot_id,
                    'waiting_robot_allocation',
                )

    def start_robot_locked(
        self,
        robot_id: str,
        *,
        ignore_router_busy: bool = False,
    ) -> Tuple[bool, str]:
        context = self.contexts[robot_id]

        if self.invariant_error:
            return False, (
                'Cannot start route because the waypoint '
                f'invariant is faulted: {self.invariant_error}'
            )

        if context.active:
            return False, (
                f'{robot_id} route is already active in '
                f'state {context.state}.'
            )

        if (
            not ignore_router_busy
            and self.router_busy_locked(robot_id)
        ):
            return False, (
                f'{robot_id} already has an active manual or '
                'mission navigation goal. Route start was not '
                'allowed to replace it.'
            )

        context.active = True
        context.state = 'WAITING_WAYPOINT'

        context.pending_command = ''
        context.cancel_sent = False
        context.pause_reason = ''

        context.goal_handle = None
        context.goal_send_in_flight = False
        context.distance_remaining = None

        context.retry_count = 0
        context.avoid_waypoint_once = None
        context.last_event = 'route_started'

        allocated = self.allocate_waypoint_locked(
            robot_id,
            'route_start',
        )

        if allocated:
            message = (
                f'{robot_id} route started with unique '
                f'waypoint {context.current_waypoint_id}.'
            )
        else:
            message = (
                f'{robot_id} route started and is waiting '
                'for a unique available waypoint.'
            )

        return True, message

    def finalize_command_locked(
        self,
        context: RobotRouteContext,
        command: str,
        reason: str,
    ) -> None:
        context.pending_command = ''
        context.cancel_sent = False

        context.goal_handle = None
        context.goal_send_in_flight = False
        context.distance_remaining = None

        if command == 'pause':
            waypoint_id = context.current_waypoint_id

            if waypoint_id is not None:
                waypoint = self.waypoint_by_id[waypoint_id]

                if waypoint.owner == context.robot_id:
                    waypoint.state = WAYPOINT_RESERVED

            context.state = 'PAUSED'
            context.pause_reason = reason
            context.last_event = reason
            return

        if command == 'cancel':
            released = self.release_current_waypoint_locked(
                context,
                avoid_once=False,
            )

            context.active = False
            context.state = 'IDLE'
            context.pause_reason = ''
            context.last_event = (
                f'route_canceled:{reason}:released={released}'
            )

            self.allocate_waiting_robots_locked()
            return

        if command == 'skip':
            if self.manual_skip_marks_waypoint_skipped:
                skipped = self.skip_current_waypoint_locked(
                    context,
                    reason=f'manual_skip:{reason}',
                )
            else:
                skipped = self.release_current_waypoint_locked(
                    context,
                    avoid_once=True,
                )

            context.state = 'WAITING_WAYPOINT'
            context.pause_reason = ''
            context.last_event = (
                f'waypoint_skipped:{skipped}:{reason}'
            )

            self.process_round_completion_locked()
            self.allocate_waiting_robots_locked()
            return

    def request_command_locked(
        self,
        robot_id: str,
        command: str,
    ) -> Tuple[bool, str, Any]:
        context = self.contexts[robot_id]

        if not context.active:
            return False, (
                f'{robot_id} has no active route.'
            ), None

        if command == 'pause' and context.state == 'PAUSED':
            return True, (
                f'{robot_id} route is already paused.'
            ), None

        context.pending_command = command
        context.cancel_sent = False

        state_names = {
            'pause': 'PAUSING',
            'cancel': 'CANCELING',
            'skip': 'SKIPPING',
        }

        context.state = state_names[command]
        context.last_event = f'{command}_requested'

        handle = context.goal_handle

        if handle is None and not context.goal_send_in_flight:
            self.finalize_command_locked(
                context,
                command,
                f'{command}_without_active_goal',
            )

            return True, (
                f'{robot_id} {command} completed.'
            ), None

        if handle is not None:
            context.cancel_sent = True

        return True, (
            f'{robot_id} {command} requested.'
        ), handle

    def resume_robot_locked(
        self,
        robot_id: str,
    ) -> Tuple[bool, str]:
        context = self.contexts[robot_id]

        if not context.active:
            return False, (
                f'{robot_id} has no active paused route.'
            )

        if context.state != 'PAUSED':
            return False, (
                f'{robot_id} route is not paused. '
                f'Current state={context.state}.'
            )

        if self.router_busy_locked(robot_id):
            return False, (
                f'{robot_id} still has an active manual or '
                'external navigation goal. Complete or cancel '
                'that goal before resuming the route.'
            )

        context.pause_reason = ''
        context.pending_command = ''
        context.cancel_sent = False

        if context.current_waypoint_id is None:
            context.state = 'WAITING_WAYPOINT'

            self.allocate_waypoint_locked(
                robot_id,
                'route_resume_without_reserved_waypoint',
            )
        else:
            waypoint = self.waypoint_by_id[
                context.current_waypoint_id
            ]

            waypoint.owner = robot_id
            waypoint.state = WAYPOINT_RESERVED

            context.state = 'WAITING_ROUTER'
            context.next_send_due = (
                self.now_sec()
                + self.inter_waypoint_delay_sec
            )

            context.last_event = (
                'route_resumed_preserved_waypoint'
            )

        return True, (
            f'{robot_id} route resumed from '
            f'{context.current_waypoint_id}.'
        )

    def cancel_handle(self, handle: Any) -> None:
        if handle is None:
            return

        try:
            handle.cancel_goal_async()
        except Exception as exc:
            self.get_logger().error(
                f'Could not cancel route action goal: {exc}'
            )

    def publish_panel_response(
        self,
        success: bool,
        detail: str,
    ) -> None:
        message = String()

        message.data = (
            ('OK | ' if success else 'REJECTED | ')
            + str(detail)
        )

        self.panel_response_pub.publish(message)

    def panel_command_callback(
        self,
        message: String,
    ) -> None:
        raw_command = str(message.data).strip()

        parts = [
            part.strip()
            for part in raw_command.split('|')
        ]

        if len(parts) != 2:
            self.publish_panel_response(
                False,
                (
                    'Invalid command format. Expected '
                    'START|TARGET, PAUSE|TARGET, '
                    'RESUME|TARGET or STOP|TARGET.'
                ),
            )
            return

        action = parts[0].upper()
        target_token = parts[1].upper()

        # RVIZ_ROUTE_MODE_RUNTIME_V1
        # MODE is intentionally handled before route-target parsing because
        # the second token is a mode name, not ROBOT_1/ROBOT_2/ROBOT_3/ALL.
        if action == 'MODE':
            requested_mode = target_token.lower()

            if requested_mode not in self.VALID_MODES:
                self.publish_panel_response(
                    False,
                    (
                        f'Unsupported route mode: {parts[1]!r}. '
                        'Valid modes: '
                        + ', '.join(sorted(self.VALID_MODES))
                        + '.'
                    ),
                )
                return

            with self.lock:
                active_robot_ids = [
                    robot_id
                    for robot_id, context in self.contexts.items()
                    if context.active
                ]

                if not active_robot_ids:
                    previous_mode = self.mode
                    self.mode = requested_mode
                    self.last_event = (
                        f'rviz_panel_mode_{requested_mode}'
                    )

            if active_robot_ids:
                self.publish_panel_response(
                    False,
                    (
                        'Route mode cannot be changed while routes '
                        'are active: '
                        + ', '.join(active_robot_ids)
                        + '. Stop all routes first.'
                    ),
                )
                return

            self.publish_panel_response(
                True,
                (
                    f'Route mode changed from {previous_mode} '
                    f'to {requested_mode}.'
                ),
            )

            # Publish immediately so the retained panel_status message updates
            # the RViz "Active mode" label without waiting for the next timer.
            self.publish_status()
            return

        target_aliases = {
            'ALL': 'ALL',
            'MULTI': 'ALL',
            'MULTI_ROBOT': 'ALL',
            'ROBOT_1': 'robot_1',
            'ROBOT_2': 'robot_2',
            'ROBOT_3': 'robot_3',
        }

        target = target_aliases.get(target_token)

        # RVIZ_ROUTE_PANEL_PAUSE_RESUME_V2
        if action not in {
            'START',
            'PAUSE',
            'RESUME',
            'STOP',
        }:
            self.publish_panel_response(
                False,
                f'Unsupported route action: {action!r}.',
            )
            return

        if target is None:
            self.publish_panel_response(
                False,
                f'Unsupported route target: {parts[1]!r}.',
            )
            return

        messages = []
        successful_commands = 0
        cancel_handles = []

        with self.lock:
            selected_robot_ids = (
                list(self.robot_ids)
                if target == 'ALL'
                else [target]
            )

            for robot_id in selected_robot_ids:
                handle = None

                if action == 'START':
                    success, detail = (
                        self.start_robot_locked(robot_id)
                    )

                elif action == 'PAUSE':
                    success, detail, handle = (
                        self.request_command_locked(
                            robot_id,
                            'pause',
                        )
                    )

                elif action == 'RESUME':
                    success, detail = (
                        self.resume_robot_locked(robot_id)
                    )

                else:
                    success, detail, handle = (
                        self.request_command_locked(
                            robot_id,
                            'cancel',
                        )
                    )

                messages.append(detail)

                if success:
                    successful_commands += 1

                if handle is not None:
                    cancel_handles.append(handle)

            self.last_event = (
                f'rviz_panel_{action.lower()}_'
                f'{target.lower()}'
            )

        # Action cancellation must happen outside the state lock.
        for handle in cancel_handles:
            self.cancel_handle(handle)

        accepted = successful_commands > 0

        response_text = ' | '.join(messages)

        self.get_logger().info(
            'RVIZ ROUTE PANEL COMMAND | '
            f'action={action} | target={target} | '
            f'accepted={accepted} | {response_text}'
        )

        self.publish_panel_response(
            accepted,
            response_text,
        )

        self.publish_status()

    def start_robot_callback(
        self,
        robot_id: str,
        _request,
        response,
    ):
        with self.lock:
            success, message = self.start_robot_locked(
                robot_id
            )

        response.success = success
        response.message = message

        self.publish_status()
        return response

    def pause_robot_callback(
        self,
        robot_id: str,
        _request,
        response,
    ):
        with self.lock:
            success, message, handle = (
                self.request_command_locked(
                    robot_id,
                    'pause',
                )
            )

        self.cancel_handle(handle)

        response.success = success
        response.message = message

        self.publish_status()
        return response

    def resume_robot_callback(
        self,
        robot_id: str,
        _request,
        response,
    ):
        with self.lock:
            success, message = (
                self.resume_robot_locked(robot_id)
            )

        response.success = success
        response.message = message

        self.publish_status()
        return response

    def skip_robot_callback(
        self,
        robot_id: str,
        _request,
        response,
    ):
        with self.lock:
            success, message, handle = (
                self.request_command_locked(
                    robot_id,
                    'skip',
                )
            )

        self.cancel_handle(handle)

        response.success = success
        response.message = message

        self.publish_status()
        return response

    def cancel_robot_callback(
        self,
        robot_id: str,
        _request,
        response,
    ):
        with self.lock:
            success, message, handle = (
                self.request_command_locked(
                    robot_id,
                    'cancel',
                )
            )

        self.cancel_handle(handle)

        response.success = success
        response.message = message

        self.publish_status()
        return response

    def start_all_callback(
        self,
        _request,
        response,
    ):
        messages = []
        started = 0

        with self.lock:
            for robot_id in self.robot_ids:
                success, message = self.start_robot_locked(
                    robot_id
                )

                messages.append(message)

                if success:
                    started += 1

        response.success = started > 0
        response.message = ' | '.join(messages)

        self.publish_status()
        return response

    def pause_all_callback(
        self,
        _request,
        response,
    ):
        handles = []
        messages = []
        accepted = 0

        with self.lock:
            for robot_id in self.robot_ids:
                success, message, handle = (
                    self.request_command_locked(
                        robot_id,
                        'pause',
                    )
                )

                messages.append(message)

                if success:
                    accepted += 1

                if handle is not None:
                    handles.append(handle)

        for handle in handles:
            self.cancel_handle(handle)

        response.success = accepted > 0
        response.message = ' | '.join(messages)

        self.publish_status()
        return response

    def resume_all_callback(
        self,
        _request,
        response,
    ):
        messages = []
        resumed = 0

        with self.lock:
            for robot_id in self.robot_ids:
                success, message = (
                    self.resume_robot_locked(robot_id)
                )

                messages.append(message)

                if success:
                    resumed += 1

        response.success = resumed > 0
        response.message = ' | '.join(messages)

        self.publish_status()
        return response

    def cancel_all_callback(
        self,
        _request,
        response,
    ):
        handles = []
        messages = []
        accepted = 0

        with self.lock:
            for robot_id in self.robot_ids:
                success, message, handle = (
                    self.request_command_locked(
                        robot_id,
                        'cancel',
                    )
                )

                messages.append(message)

                if success:
                    accepted += 1

                if handle is not None:
                    handles.append(handle)

        for handle in handles:
            self.cancel_handle(handle)

        response.success = accepted > 0
        response.message = ' | '.join(messages)

        self.publish_status()
        return response

    def router_status_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        text = str(message.data).strip()
        prefix = text.split('|', 1)[0].strip().upper()

        with self.lock:
            context = self.contexts[robot_id]
            context.router_status = prefix or 'UNKNOWN'
            context.router_detail = text

    def send_goal(self, robot_id: str) -> None:
        with self.lock:
            context = self.contexts[robot_id]

            if (
                not context.active
                or context.state != 'WAITING_ROUTER'
                or context.pending_command
                or context.current_waypoint_id is None
                or context.goal_send_in_flight
                or context.goal_handle is not None
                or self.invariant_error
            ):
                return

            if not self.router_client.server_is_ready():
                context.next_send_due = (
                    self.now_sec()
                    + self.router_retry_delay_sec
                )
                context.last_event = (
                    'waiting_for_router_action_server'
                )
                return

            waypoint = self.waypoint_by_id[
                context.current_waypoint_id
            ]

            context.goal_generation += 1
            generation = context.goal_generation

            context.goal_send_in_flight = True
            context.state = 'SENDING'
            context.distance_remaining = None
            context.last_event = (
                f'sending_{waypoint.waypoint_id}'
            )

            goal = self.build_goal(
                robot_id,
                waypoint,
            )

        self.get_logger().info(
            'SENDING ROUTE GOAL | '
            f'robot={robot_id} | '
            f'waypoint={waypoint.waypoint_id} | '
            f'round={self.round_number}'
        )

        future = self.router_client.send_goal_async(
            goal,
            feedback_callback=(
                lambda feedback, rid=robot_id, gen=generation:
                self.feedback_callback(
                    rid,
                    gen,
                    feedback,
                )
            ),
        )

        future.add_done_callback(
            lambda done, rid=robot_id, gen=generation:
            self.goal_response_callback(
                rid,
                gen,
                done,
            )
        )

    def goal_response_callback(
        self,
        robot_id: str,
        generation: int,
        future,
    ) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            with self.lock:
                context = self.contexts[robot_id]

                if generation != context.goal_generation:
                    return

                context.goal_send_in_flight = False

                self.handle_route_failure_locked(
                    context,
                    f'router_goal_send_exception:{exc}',
                )

            self.publish_status()
            return

        if goal_handle is None or not goal_handle.accepted:
            with self.lock:
                context = self.contexts[robot_id]

                if generation != context.goal_generation:
                    return

                context.goal_send_in_flight = False

                if context.pending_command:
                    command = context.pending_command

                    self.finalize_command_locked(
                        context,
                        command,
                        'goal_rejected_after_command_request',
                    )
                else:
                    self.handle_route_failure_locked(
                        context,
                        'router_goal_rejected',
                    )

            self.publish_status()
            return

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(
            lambda done, rid=robot_id, gen=generation:
            self.goal_result_callback(
                rid,
                gen,
                done,
            )
        )

        cancel_now = False

        with self.lock:
            context = self.contexts[robot_id]

            stale = (
                generation != context.goal_generation
                or not context.active
            )

            if stale:
                cancel_now = True
            else:
                context.goal_send_in_flight = False
                context.goal_handle = goal_handle

                waypoint = self.waypoint_by_id[
                    context.current_waypoint_id
                ]

                if context.pending_command:
                    command_states = {
                        'pause': 'PAUSING',
                        'cancel': 'CANCELING',
                        'skip': 'SKIPPING',
                    }

                    context.state = command_states.get(
                        context.pending_command,
                        'CANCELING',
                    )

                    if not context.cancel_sent:
                        context.cancel_sent = True
                        cancel_now = True
                else:
                    waypoint.state = WAYPOINT_IN_PROGRESS

                    if (
                        context.last_reached_waypoint_id
                        != waypoint.waypoint_id
                    ):
                        context.last_reached_waypoint_id = None

                    context.state = 'RUNNING'
                    context.last_event = (
                        f'goal_accepted_{waypoint.waypoint_id}'
                    )

        if cancel_now:
            self.cancel_handle(goal_handle)

        self.publish_status()

    def feedback_callback(
        self,
        robot_id: str,
        generation: int,
        feedback_message,
    ) -> None:
        with self.lock:
            context = self.contexts[robot_id]

            if generation != context.goal_generation:
                return

            try:
                context.distance_remaining = float(
                    feedback_message.feedback.distance_remaining
                )
            except Exception:
                context.distance_remaining = None

    @staticmethod
    def result_error_message(result: Any) -> str:
        return str(
            getattr(result, 'error_msg', '')
        ).strip()

    def result_is_external_replacement(
        self,
        message: str,
    ) -> bool:
        text = message.lower()

        return (
            'replaced by a newer goal' in text
            or 'replaced during escape' in text
            or 'goal was replaced' in text
        )

    def handle_route_failure_locked(
        self,
        context: RobotRouteContext,
        reason: str,
    ) -> None:
        waypoint_id = context.current_waypoint_id

        if waypoint_id is None:
            context.state = 'WAITING_WAYPOINT'
            context.last_event = reason
            return

        waypoint = self.waypoint_by_id[waypoint_id]
        waypoint.state = WAYPOINT_RESERVED
        waypoint.attempts += 1

        context.retry_count += 1

        if context.retry_count <= self.max_waypoint_retries:
            context.state = 'WAITING_ROUTER'
            context.next_send_due = (
                self.now_sec()
                + self.router_retry_delay_sec
            )

            context.last_event = (
                f'retry_{waypoint_id}:'
                f'{context.retry_count}/'
                f'{self.max_waypoint_retries}:'
                f'{reason}'
            )

            self.get_logger().warning(
                'ROUTE WAYPOINT RETRY | '
                f'robot={context.robot_id} | '
                f'waypoint={waypoint_id} | '
                f'attempt={context.retry_count}/'
                f'{self.max_waypoint_retries} | '
                f'reason={reason}'
            )

            return

        failed = self.release_current_waypoint_locked(
            context,
            avoid_once=True,
        )

        context.state = 'WAITING_WAYPOINT'
        context.last_event = (
            f'waypoint_released_after_failure:'
            f'{failed}:{reason}'
        )

        self.get_logger().warning(
            'WAYPOINT RELEASED AFTER ROUTER DISPATCH FAILURE | '
            f'robot={context.robot_id} | '
            f'waypoint={failed} | '
            f'reason={reason}'
        )

        self.allocate_waiting_robots_locked()

    def goal_result_callback(
        self,
        robot_id: str,
        generation: int,
        future,
    ) -> None:
        try:
            wrapped = future.result()
            status = int(wrapped.status)
            result = wrapped.result
            error_message = self.result_error_message(result)
        except Exception as exc:
            status = GoalStatus.STATUS_ABORTED
            error_message = (
                f'route_result_exception:{exc}'
            )

        with self.lock:
            context = self.contexts[robot_id]

            if generation != context.goal_generation:
                return

            context.goal_handle = None
            context.goal_send_in_flight = False
            context.cancel_sent = False
            context.distance_remaining = None

            if context.pending_command:
                command = context.pending_command

                self.finalize_command_locked(
                    context,
                    command,
                    f'{command}_action_terminal',
                )

                self.process_round_completion_locked()
                self.allocate_waiting_robots_locked()

            elif status == GoalStatus.STATUS_SUCCEEDED:
                self.complete_current_waypoint_locked(
                    context
                )

                context.state = 'WAITING_WAYPOINT'
                context.last_event = (
                    'route_waypoint_succeeded'
                )

                self.process_round_completion_locked()
                self.allocate_waiting_robots_locked()

            elif self.result_is_external_replacement(
                error_message
            ):
                waypoint_id = context.current_waypoint_id

                if waypoint_id is not None:
                    waypoint = self.waypoint_by_id[
                        waypoint_id
                    ]

                    waypoint.owner = robot_id
                    waypoint.state = WAYPOINT_RESERVED

                context.state = 'PAUSED'
                context.pause_reason = (
                    'external_navigation_preempted_route'
                )

                context.last_event = (
                    'manual_or_external_goal_replaced_route'
                )

                self.get_logger().warning(
                    'ROUTE PAUSED FOR EXTERNAL GOAL | '
                    f'robot={robot_id} | '
                    f'preserved_waypoint={waypoint_id}'
                )

            elif status == GoalStatus.STATUS_CANCELED:
                waypoint_id = context.current_waypoint_id

                if waypoint_id is not None:
                    waypoint = self.waypoint_by_id[
                        waypoint_id
                    ]

                    waypoint.owner = robot_id
                    waypoint.state = WAYPOINT_RESERVED

                context.state = 'PAUSED'
                context.pause_reason = (
                    'external_navigation_cancel'
                )

                context.last_event = (
                    'route_goal_canceled_externally'
                )

            else:
                reason = (
                    error_message
                    or f'router_terminal_status_{status}'
                )

                if self.skip_waypoint_after_final_abort:
                    waypoint_id = context.current_waypoint_id

                    if waypoint_id is not None:
                        self.waypoint_by_id[waypoint_id].attempts += 1

                    skipped = self.skip_current_waypoint_locked(
                        context,
                        reason=f'final_navigation_abort:{reason}',
                    )

                    context.state = 'WAITING_WAYPOINT'
                    context.last_event = (
                        f'final_abort_skipped:{skipped}:{reason}'
                    )

                    self.process_round_completion_locked()
                    self.allocate_waiting_robots_locked()
                else:
                    self.handle_route_failure_locked(
                        context,
                        reason,
                    )

            self.check_unique_invariant_locked()

        self.publish_status()

    def control_loop(self) -> None:
        send_robot_ids = []
        cancel_handles = []

        with self.lock:
            if self.invariant_error:
                return

            self.process_round_completion_locked()
            self.allocate_waiting_robots_locked()

            now = self.now_sec()

            for robot_id in self.robot_ids:
                context = self.contexts[robot_id]

                if (
                    context.pending_command
                    and context.goal_handle is not None
                    and not context.cancel_sent
                ):
                    context.cancel_sent = True
                    cancel_handles.append(
                        context.goal_handle
                    )

                if (
                    context.active
                    and context.state == 'WAITING_ROUTER'
                    and not context.pending_command
                    and now >= context.next_send_due
                ):
                    send_robot_ids.append(robot_id)

        for handle in cancel_handles:
            self.cancel_handle(handle)

        for robot_id in send_robot_ids:
            self.send_goal(robot_id)

    def publish_status(self) -> None:
        with self.lock:
            invariant_ok = (
                self.check_unique_invariant_locked()
            )

            robot_payloads = {}

            for robot_id in self.robot_ids:
                context = self.contexts[robot_id]

                waypoint_number = -1

                if context.current_waypoint_id is not None:
                    waypoint_number = (
                        self.waypoint_by_id[
                            context.current_waypoint_id
                        ].index
                    )

                robot_payloads[robot_id] = {
                    'robot_id': robot_id,
                    'state': context.state,
                    'active': bool(context.active),
                    'current_waypoint_id':
                        context.current_waypoint_id,
                    'current_waypoint_index':
                        waypoint_number,
                    'retry_count':
                        int(context.retry_count),
                    'completed_waypoints':
                        int(context.completed_waypoints),
                    'skipped_waypoints':
                        int(context.skipped_waypoints),
                    'last_skipped_waypoint_id':
                        context.last_skipped_waypoint_id,
                    'distance_remaining':
                        context.distance_remaining,
                    'router_status':
                        context.router_status,
                    'pose_x': context.pose_x,
                    'pose_y': context.pose_y,
                    'pose_fresh': bool(
                        context.pose_x is not None
                        and context.pose_y is not None
                        and (
                            self.now_sec()
                            - context.pose_stamp_sec
                            <= self.robot_pose_timeout_sec
                        )
                    ),
                    'last_reached_waypoint_id':
                        context.last_reached_waypoint_id,
                    'pause_reason':
                        context.pause_reason,
                    'pending_command':
                        context.pending_command,
                    'last_event':
                        context.last_event,
                }

            waypoint_payload = {
                waypoint.waypoint_id: {
                    'index': waypoint.index,
                    'state': waypoint.state,
                    'owner': waypoint.owner,
                    'attempts': waypoint.attempts,
                    'completed_round':
                        waypoint.completed_round,
                    'visit_count': waypoint.visit_count,
                    'last_completed_by':
                        waypoint.last_completed_by,
                    'skipped_round':
                        waypoint.skipped_round,
                    'skipped_by': waypoint.skipped_by,
                    'skip_reason': waypoint.skip_reason,
                    'x': waypoint.x,
                    'y': waypoint.y,
                }
                for waypoint in self.waypoints
            }

            fleet_payload = {
                'state': (
                    'FAULT'
                    if not invariant_ok
                    else (
                        'RUNNING'
                        if any(
                            context.active
                            for context in self.contexts.values()
                        )
                        else 'IDLE'
                    )
                ),
                'mode': self.mode,
                'yaml_mode': self.yaml_mode,
                'round': self.round_number,
                'route_file': self.route_file,
                'minimum_active_waypoint_separation_m':
                    self.minimum_active_waypoint_separation_m,
                'independent_robot_progress': True,
                'rolling_waypoint_pool_enabled':
                    self.rolling_waypoint_pool_enabled,
                'waypoint_occupancy_radius_m':
                    self.waypoint_occupancy_radius_m,
                'robot_pose_timeout_sec':
                    self.robot_pose_timeout_sec,
                'skip_waypoint_after_final_abort':
                    self.skip_waypoint_after_final_abort,
                'manual_skip_marks_waypoint_skipped':
                    self.manual_skip_marks_waypoint_skipped,
                'unique_waypoint_invariant_ok':
                    invariant_ok,
                'invariant_error':
                    self.invariant_error,
                'robots':
                    robot_payloads,
                'last_event':
                    self.last_event,
            }

        fleet_message = String()
        fleet_message.data = json.dumps(
            fleet_payload,
            separators=(',', ':'),
            sort_keys=True,
        )

        self.fleet_status_pub.publish(
            fleet_message
        )

        waypoint_message = String()
        waypoint_message.data = json.dumps(
            {
                'round': self.round_number,
                'waypoints': waypoint_payload,
            },
            separators=(',', ':'),
            sort_keys=True,
        )

        self.waypoint_status_pub.publish(
            waypoint_message
        )

        for robot_id in self.robot_ids:
            robot_message = String()
            robot_message.data = json.dumps(
                robot_payloads[robot_id],
                separators=(',', ':'),
                sort_keys=True,
            )

            self.robot_status_pubs[robot_id].publish(
                robot_message
            )

            active_message = Bool()
            active_message.data = bool(
                robot_payloads[robot_id]['active']
            )

            self.robot_active_pubs[robot_id].publish(
                active_message
            )

            waypoint_index_message = Int32()
            waypoint_index_message.data = int(
                robot_payloads[
                    robot_id
                ]['current_waypoint_index']
            )

            self.robot_waypoint_pubs[
                robot_id
            ].publish(
                waypoint_index_message
            )

        panel_robot_parts = []

        for robot_id in self.robot_ids:
            robot_payload = robot_payloads[robot_id]

            state = str(
                robot_payload['state']
            )

            waypoint_id = (
                robot_payload[
                    'current_waypoint_id'
                ]
                or '-'
            )

            panel_robot_parts.append(
                f'{robot_id}={state}({waypoint_id})'
            )

        panel_status_message = String()

        panel_status_message.data = (
            'Routes: '
            f"fleet={fleet_payload['state']} | "
            f"round={fleet_payload['round']} | "
            + ' | '.join(panel_robot_parts)
        )

        self.panel_status_pub.publish(
            panel_status_message
        )


def main(args=None) -> None:
    rclpy.init(args=args)

    node = MultiRobotRouteManager()

    executor = MultiThreadedExecutor(
        num_threads=8
    )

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
