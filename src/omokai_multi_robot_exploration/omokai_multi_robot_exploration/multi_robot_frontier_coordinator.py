#!/usr/bin/env python3

from __future__ import annotations

# OMOKAI_PERSISTENT_FINAL_FRONTIER_COMPLETION_V1

import json
import math
from collections import deque
from dataclasses import dataclass, field
from functools import partial
from itertools import count
from typing import Deque, Dict, Iterable, List, Optional, Sequence, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


GridCell = Tuple[int, int]
WorldPoint = Tuple[float, float]


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def distance(a: WorldPoint, b: WorldPoint) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(sin_yaw, cos_yaw)


def path_length(path: Path) -> float:
    total = 0.0
    for previous, current in zip(path.poses, path.poses[1:]):
        total += math.hypot(
            current.pose.position.x - previous.pose.position.x,
            current.pose.position.y - previous.pose.position.y,
        )
    return total


@dataclass(frozen=True)
class Frontier:
    frontier_id: int
    cell: GridCell
    x: float
    y: float
    yaw: float
    cells: int
    length_m: float
    information_gain: float
    recovery_viewpoint: bool = False

    @property
    def point(self) -> WorldPoint:
        return (self.x, self.y)


@dataclass
class RobotState:
    name: str
    base_frame: str
    navigate_action: str
    compute_path_action: str
    navigate_client: ActionClient
    compute_path_client: ActionClient

    pose: Optional[WorldPoint] = None
    pose_yaw: Optional[float] = None
    start_pose: Optional[WorldPoint] = None
    active: bool = False
    state: str = 'WAITING_FOR_RELEASE'

    assigned: Optional[Frontier] = None
    evaluating: Optional[Frontier] = None
    candidate_queue: Deque[Frontier] = field(default_factory=deque)
    goal_handle: object = None
    cancel_requested: bool = False
    quarantined: bool = False
    quarantine_reason: str = ''
    active_before_quarantine: bool = False
    evaluation_token: int = 0
    path_goal_handle: object = None
    # -1.0 is the inactive sentinel. Sim time 0.0 is a valid start time.
    path_check_started_at: float = -1.0
    path_check_timeout_count: int = 0
    last_path_check_timeout_reason: str = ''

    last_distance_remaining: Optional[float] = None
    # Physical progress is measured from map->base TF, not Nav2 feedback.
    last_progress_time: float = 0.0
    last_progress_pose: Optional[WorldPoint] = None
    last_progress_yaw: Optional[float] = None
    stuck_cancel_count: int = 0
    last_goal_point: Optional[WorldPoint] = None

    blacklist: List[Tuple[float, float, float]] = field(default_factory=list)
    recent_goals: Deque[Tuple[float, float, float]] = field(default_factory=deque)

    reserved_path: List[WorldPoint] = field(default_factory=list)
    reservation_conflict_with: Optional[str] = None
    reservation_wait_since: float = 0.0
    unreachable_since: float = 0.0

class MultiRobotFrontierCoordinator(Node):
    """Centralized multi-robot frontier assigner for Nav2.

    This follows the useful design from the ROS 1 rrt_exploration package:

      frontier extraction / clustering
          -> information-gain calculation
          -> robot-frontier revenue calculation
          -> one central assignment decision

    For ROS 2 Jazzy, Euclidean cost is replaced by a real Nav2
    ComputePathToPose request before a NavigateToPose goal is accepted.
    """

    def __init__(self) -> None:
        super().__init__('multi_robot_frontier_coordinator')

        self._declare_parameters()
        self._read_parameters()

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self._map_callback,
            map_qos,
        )
        self.resume_subscription = self.create_subscription(
            Bool,
            '/multi_robot_exploration/resume',
            self._resume_callback,
            10,
        )
        self.quarantine_subscription = self.create_subscription(
            String,
            '/multi_robot_exploration/slam_quarantine',
            self._quarantine_callback,
            20,
        )
        self.status_publisher = self.create_publisher(
            String,
            '/multi_robot_exploration/status',
            10,
        )
        self.marker_publisher = self.create_publisher(
            MarkerArray,
            '/multi_robot_exploration/frontiers',
            10,
        )

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.robots: Dict[str, RobotState] = {}
        for name, base_frame, nav_action, path_action in zip(
            self.robot_names,
            self.base_frames,
            self.navigate_actions,
            self.compute_path_actions,
        ):
            self.robots[name] = RobotState(
                name=name,
                base_frame=base_frame,
                navigate_action=nav_action,
                compute_path_action=path_action,
                navigate_client=ActionClient(
                    self,
                    NavigateToPose,
                    nav_action,
                ),
                compute_path_client=ActionClient(
                    self,
                    ComputePathToPose,
                    path_action,
                ),
            )

        self.latest_map: Optional[OccupancyGrid] = None
        self.map_message_count = 0
        self.enabled = False
        self.no_frontier_count = 0
        self.complete_announced = False
        self.completion_latched = False
        self.completion_reason = ''
        self.final_frontier_exhaustion_since = 0.0
        self.assignment_round = count()
        self.frontier_sequence = count()
        self.last_log_time = 0.0

        self.rollout_stage = 0
        self.rollout_started = False

        # Relaxed startup mode for a tiny map with only a few frontiers and
        # no current navigation/path-evaluation goal. The historical field
        # name is kept for status compatibility.
        self.bootstrap_single_frontier_mode = False

        # Frontier extraction can remain relatively slow, but physical
        # no-motion detection must run much faster than the planning loop.
        self.motion_timer = self.create_timer(
            self.motion_watchdog_period,
            self._motion_watchdog_tick,
        )
        self.timer = self.create_timer(
            self.planning_period,
            self._tick,
        )

        self.get_logger().info(
            'Collaborative frontier coordinator started for: '
            + ', '.join(self.robot_names)
        )

    # ------------------------------------------------------------------
    # Parameters
    # ------------------------------------------------------------------

    def _declare_parameters(self) -> None:
        defaults = {
            'map_topic': '/global_map',
            'global_frame': 'map',
            'planning_period': 2.0,
            'motion_watchdog_period': 0.25,
            'free_threshold': 20,
            'min_frontier_cells': 10,
            'max_frontiers': 80,
            'candidate_count_per_robot': 10,
            'information_radius': 1.0,
            'minimum_information_gain': 0.20,
            'information_multiplier': 3.0,
            'hysteresis_radius': 2.0,
            'hysteresis_gain': 1.5,
            'reservation_radius': 2.0,
            'robot_goal_clearance': 0.90,
            'inactive_robot_goal_clearance': 0.60,
            'ignore_quarantined_robots_for_goal_clearance': True,
            'recent_goal_radius': 0.80,
            'recent_goal_timeout': 120.0,
            'goal_offset': 0.45,
            'minimum_goal_distance': 0.50,
            'minimum_goal_obstacle_clearance': 0.22,
            'failure_blacklist_radius': 0.80,
            'failure_blacklist_timeout': 90.0,
            'path_check_timeout': 12.0,
            'path_check_failure_blacklist_timeout': 30.0,
            'single_frontier_recovery_enabled': True,
            'single_frontier_recovery_backoffs': [
                0.90,
                1.20,
                1.50,
            ],
            'single_frontier_recovery_laterals': [
                0.0,
                0.45,
                -0.45,
                0.75,
                -0.75,
            ],
            'single_frontier_recovery_max_candidates': 8,
            'stuck_timeout': 3.0,
            'progress_epsilon': 0.03,
            'progress_yaw_epsilon': 0.08,
            'no_frontier_confirmations': 10,
            'final_frontier_exhaustion_enabled': True,
            'final_frontier_max_count': 1,
            'final_frontier_exhaustion_timeout': 30.0,
            'final_frontier_required_unreachable_robots': 2,
            'startup_map_messages': 3,
            'staged_rollout': True,
            'robot_release_distance': 0.80,
            'robot_release_clearance': 0.95,
            'rollout_deadlock_timeout': 3.0,
            # During the tiny startup map there may be one frontier per
            # released robot. Use relaxed clearances while at most three
            # startup frontiers exist; normal exploration keeps the full
            # safety clearances below.
            'bootstrap_frontier_limit': 3,
            'bootstrap_goal_clearance': 0.40,
            'bootstrap_minimum_goal_distance': 0.35,
            'path_reservation_enabled': True,
            'path_sample_spacing': 0.10,
            'path_conflict_clearance': 0.70,
            'path_reservation_radius': 0.45,
            'robot_pose_exclusion': 0.65,
            'reservation_trail_points': 2,
            'robot_names': [
                'robot_1',
                'omokai_tb3_rgbd1',
                'omokai_tb3_rgbd2',
            ],
            'base_frames': [
                'base_footprint',
                'omokai_tb3_rgbd1/base_footprint',
                'omokai_tb3_rgbd2/base_footprint',
            ],
            'navigate_actions': [
                '/robot_1/navigate_to_pose',
                '/omokai_tb3_rgbd1/navigate_to_pose',
                '/omokai_tb3_rgbd2/navigate_to_pose',
            ],
            'compute_path_actions': [
                '/robot_1/compute_path_to_pose',
                '/omokai_tb3_rgbd1/compute_path_to_pose',
                '/omokai_tb3_rgbd2/compute_path_to_pose',
            ],
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self) -> None:
        value = lambda name: self.get_parameter(name).value

        self.map_topic = str(value('map_topic'))
        self.global_frame = str(value('global_frame'))
        self.planning_period = float(value('planning_period'))
        self.motion_watchdog_period = max(
            0.05,
            float(value('motion_watchdog_period')),
        )
        self.free_threshold = int(value('free_threshold'))
        self.min_frontier_cells = int(value('min_frontier_cells'))
        self.max_frontiers = int(value('max_frontiers'))
        self.candidate_count_per_robot = int(
            value('candidate_count_per_robot')
        )
        self.information_radius = float(value('information_radius'))
        self.minimum_information_gain = float(
            value('minimum_information_gain')
        )
        self.information_multiplier = float(value('information_multiplier'))
        self.hysteresis_radius = float(value('hysteresis_radius'))
        self.hysteresis_gain = float(value('hysteresis_gain'))
        self.reservation_radius = float(value('reservation_radius'))
        self.robot_goal_clearance = float(value('robot_goal_clearance'))
        self.inactive_robot_goal_clearance = max(
            0.0,
            float(value('inactive_robot_goal_clearance')),
        )
        self.ignore_quarantined_robots_for_goal_clearance = bool(
            value('ignore_quarantined_robots_for_goal_clearance')
        )
        self.recent_goal_radius = float(value('recent_goal_radius'))
        self.recent_goal_timeout = float(value('recent_goal_timeout'))
        self.goal_offset = float(value('goal_offset'))
        self.minimum_goal_distance = max(
            0.0,
            float(value('minimum_goal_distance')),
        )
        self.minimum_goal_obstacle_clearance = max(
            0.0,
            float(value('minimum_goal_obstacle_clearance')),
        )
        self.failure_blacklist_radius = float(
            value('failure_blacklist_radius')
        )
        self.failure_blacklist_timeout = float(
            value('failure_blacklist_timeout')
        )
        self.path_check_timeout = max(
            1.0,
            float(value('path_check_timeout')),
        )
        self.path_check_failure_blacklist_timeout = max(
            1.0,
            float(value('path_check_failure_blacklist_timeout')),
        )
        self.single_frontier_recovery_enabled = bool(
            value('single_frontier_recovery_enabled')
        )
        self.single_frontier_recovery_backoffs = [
            max(0.0, float(item))
            for item in value('single_frontier_recovery_backoffs')
        ]
        self.single_frontier_recovery_laterals = [
            float(item)
            for item in value('single_frontier_recovery_laterals')
        ]
        self.single_frontier_recovery_max_candidates = max(
            1,
            int(value('single_frontier_recovery_max_candidates')),
        )
        self.stuck_timeout = float(value('stuck_timeout'))
        self.progress_epsilon = float(value('progress_epsilon'))
        self.progress_yaw_epsilon = max(
            0.0,
            float(value('progress_yaw_epsilon')),
        )
        self.no_frontier_confirmations = int(
            value('no_frontier_confirmations')
        )
        self.final_frontier_exhaustion_enabled = bool(
            value('final_frontier_exhaustion_enabled')
        )
        self.final_frontier_max_count = max(
            1,
            int(value('final_frontier_max_count')),
        )
        self.final_frontier_exhaustion_timeout = max(
            1.0,
            float(value('final_frontier_exhaustion_timeout')),
        )
        self.final_frontier_required_unreachable_robots = max(
            1,
            int(value('final_frontier_required_unreachable_robots')),
        )
        self.startup_map_messages = int(value('startup_map_messages'))
        self.staged_rollout = bool(value('staged_rollout'))
        self.robot_release_distance = float(value('robot_release_distance'))
        self.robot_release_clearance = float(
            value('robot_release_clearance')
        )
        self.rollout_deadlock_timeout = max(
            0.0,
            float(value('rollout_deadlock_timeout')),
        )
        self.bootstrap_frontier_limit = max(
            1,
            int(value('bootstrap_frontier_limit')),
        )
        self.bootstrap_goal_clearance = max(
            0.0,
            float(value('bootstrap_goal_clearance')),
        )
        self.bootstrap_minimum_goal_distance = max(
            0.0,
            float(value('bootstrap_minimum_goal_distance')),
        )
        self.path_reservation_enabled = bool(
            self.get_parameter('path_reservation_enabled').value
        )
        self.path_sample_spacing = float(
            self.get_parameter('path_sample_spacing').value
        )
        self.path_conflict_clearance = float(
            self.get_parameter('path_conflict_clearance').value
        )
        self.path_reservation_radius = float(
            self.get_parameter('path_reservation_radius').value
        )
        self.robot_pose_exclusion = float(
            self.get_parameter('robot_pose_exclusion').value
        )
        self.reservation_trail_points = int(
            self.get_parameter('reservation_trail_points').value
        )

        self.robot_names = [str(item) for item in value('robot_names')]
        self.base_frames = [str(item) for item in value('base_frames')]
        self.navigate_actions = [
            str(item) for item in value('navigate_actions')
        ]
        self.compute_path_actions = [
            str(item) for item in value('compute_path_actions')
        ]

        lengths = {
            len(self.robot_names),
            len(self.base_frames),
            len(self.navigate_actions),
            len(self.compute_path_actions),
        }
        if len(lengths) != 1:
            raise ValueError(
                'robot_names, base_frames, navigate_actions, and '
                'compute_path_actions must have equal lengths'
            )

    # ------------------------------------------------------------------
    # ROS callbacks and main loop
    # ------------------------------------------------------------------

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _map_callback(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg
        self.map_message_count += 1

    def _resume_callback(self, msg: Bool) -> None:
        self.enabled = bool(msg.data)

        if self.enabled:
            self.complete_announced = False
            self.completion_latched = False
            self.completion_reason = ''
            self.final_frontier_exhaustion_since = 0.0
            self.get_logger().info('Collaborative exploration resumed.')
            return

        self.get_logger().warning('Collaborative exploration paused.')
        for robot in self.robots.values():
            self._cancel_robot_goal(robot, 'PAUSING')

    def _quarantine_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            robot_name = str(payload['robot'])
            quarantined = bool(payload['quarantined'])
            reason = str(payload.get('reason', ''))
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            self.get_logger().warning(
                'Ignored malformed SLAM quarantine event.'
            )
            return

        robot = self.robots.get(robot_name)
        if robot is None:
            return

        if quarantined:
            robot.active_before_quarantine = robot.active
            robot.quarantined = True
            robot.quarantine_reason = reason
            robot.active = False
            self._cancel_path_evaluation(
                robot,
                invalidate_token=True,
            )
            robot.candidate_queue.clear()
            robot.unreachable_since = 0.0

            if robot.goal_handle is not None:
                self._cancel_robot_goal(
                    robot,
                    'QUARANTINED_SLAM_JUMP',
                )
            else:
                robot.assigned = None
                robot.state = 'QUARANTINED_SLAM_JUMP'

            self.get_logger().error(
                f'{robot_name}: removed from frontier assignment '
                f'after SLAM safety event: {reason}'
            )
            return

        robot.quarantined = False
        robot.quarantine_reason = ''
        robot.active = robot.active_before_quarantine
        robot.active_before_quarantine = False
        robot.unreachable_since = 0.0
        if robot.goal_handle is None:
            robot.state = (
                'IDLE'
                if robot.active
                else 'WAITING_FOR_RELEASE'
            )
        self.get_logger().warning(
            f'{robot_name}: SLAM quarantine released.'
        )

    def _motion_watchdog_tick(self) -> None:
        now = self._now()
        self._update_robot_poses(now)
        self._trim_reserved_paths()
        self._check_path_evaluation_timeouts(now)
        self._check_stuck_robots(now)

    def _tick(self) -> None:
        now = self._now()
        self._expire_robot_history(now)

        if not self.enabled:
            self._publish_status('PAUSED', [])
            return

        if self.latest_map is None or self.map_message_count < self.startup_map_messages:
            self._log_throttled('Waiting for a stable initial merged map.', now)
            self._publish_status('WAITING_FOR_MAP', [])
            return

        if not all(robot.pose is not None for robot in self.robots.values()):
            self._log_throttled('Waiting for all robot TF poses.', now)
            self._publish_status('WAITING_FOR_TF', [])
            return

        self._update_rollout_stage()

        frontiers = self._detect_frontiers(self.latest_map)
        self._publish_markers(frontiers)

        active_goal_exists = any(
            robot.goal_handle is not None
            or robot.assigned is not None
            or robot.evaluating is not None
            for robot in self.robots.values()
        )

        if self.completion_latched:
            self._publish_status('COMPLETE_MONITORING', frontiers)
            return

        if self._update_final_frontier_exhaustion(
            frontiers,
            now,
        ):
            self._publish_status('COMPLETE_MONITORING', frontiers)
            return

        self.bootstrap_single_frontier_mode = (
            0 < len(frontiers) <= self.bootstrap_frontier_limit
            and not active_goal_exists
        )

        if not frontiers:
            if not active_goal_exists:
                self.no_frontier_count += 1
            else:
                self.no_frontier_count = 0

            if self.no_frontier_count >= self.no_frontier_confirmations:
                if not self.completion_latched:
                    for robot in self.robots.values():
                        self._cancel_path_evaluation(
                            robot,
                            invalidate_token=True,
                        )
                        robot.candidate_queue.clear()
                        robot.assigned = None
                        robot.reserved_path.clear()
                        robot.reservation_conflict_with = None
                        robot.reservation_wait_since = 0.0
                        if robot.active and not robot.quarantined:
                            robot.state = 'COMPLETE_NO_REACHABLE_FRONTIER'

                    self.completion_latched = True
                    self.complete_announced = True
                    self.final_frontier_exhaustion_since = 0.0
                    self.completion_reason = (
                        '0 frontiers confirmed for '
                        f'{self.no_frontier_count} consecutive checks; '
                        'no active navigation or path-evaluation work remains'
                    )
                    self.get_logger().warning(
                        'Exploration completion latched: '
                        + self.completion_reason
                    )
                self._publish_status('COMPLETE_MONITORING', frontiers)
            elif active_goal_exists:
                self._publish_status('ACTIVE_GOALS_NO_NEW_FRONTIERS', frontiers)
            else:
                self._publish_status('VERIFYING_COMPLETION', frontiers)
            return

        self.no_frontier_count = 0
        self.complete_announced = False

        active_robots = [
            robot for robot in self.robots.values() if robot.active and not robot.quarantined
        ]
        if not active_robots:
            self._publish_status('WAITING_FOR_RELEASE', frontiers)
            return

        if self.bootstrap_single_frontier_mode:
            # Order robots by the closest available startup frontier rather
            # than biasing every robot toward frontiers[0]. Candidate ranking
            # plus the existing goal/path reservations keep assignments
            # distinct after the first robot starts evaluating.
            active_robots.sort(
                key=lambda item: (
                    float('inf')
                    if item.pose is None
                    else min(
                        distance(item.pose, frontier.point)
                        for frontier in frontiers
                    )
                )
            )
            self._log_throttled(
                'Low-frontier bootstrap: evaluating '
                f'{len(frontiers)} startup frontier(s) with relaxed '
                f'clearance; first robot is {active_robots[0].name}.',
                now,
            )
        else:
            shift = next(self.assignment_round) % len(active_robots)
            active_robots = active_robots[shift:] + active_robots[:shift]

        for robot in active_robots:
            if (
                robot.goal_handle is None
                and robot.assigned is None
                and robot.evaluating is None
            ):
                if not robot.candidate_queue:
                    candidates = self._rank_candidates(
                        robot,
                        frontiers,
                        now,
                    )
                    if (
                        not candidates
                        and self.single_frontier_recovery_enabled
                        and len(frontiers) == 1
                    ):
                        candidates = self._rank_single_frontier_recovery(
                            robot,
                            frontiers[0],
                            now,
                        )
                    robot.candidate_queue = deque(
                        candidates[: self.candidate_count_per_robot]
                    )
                self._evaluate_next_candidate(robot)

        self._publish_status('EXPLORING', frontiers)

    def _update_final_frontier_exhaustion(
        self,
        frontiers: Sequence[Frontier],
        now: float,
    ) -> bool:
        """
        Finish exploration when the remaining final frontier has been
        continuously non-productive for every healthy robot.

        Important behavior:

        A ComputePathToPose check temporarily changes a robot state from
        NO_REACHABLE_DISTINCT_FRONTIER to CHECKING_PATH. That transition
        must not reset the final-frontier completion timer.

        The timer is reset only when:
          1. the remaining-frontier count is outside the configured limit;
          2. a real NavigateToPose frontier goal is active;
          3. a robot is in a state that can still represent productive
             exploration;
          4. a new reachable frontier is found and assigned.

        Repeated path-check aborts therefore accumulate completion evidence
        instead of creating an endless retry loop.
        """

        if (
            not self.final_frontier_exhaustion_enabled
            or len(frontiers) == 0
            or len(frontiers) > self.final_frontier_max_count
        ):
            self.final_frontier_exhaustion_since = 0.0
            return False

        healthy = [
            robot
            for robot in self.robots.values()
            if robot.active and not robot.quarantined
        ]

        if not healthy:
            self.final_frontier_exhaustion_since = 0.0
            return False

        # An actual frontier-navigation goal means useful exploration work
        # is still in progress. Do not complete while such a goal exists.
        active_navigation = any(
            robot.goal_handle is not None
            or robot.assigned is not None
            for robot in healthy
        )

        if active_navigation:
            self.final_frontier_exhaustion_since = 0.0
            return False

        # These states all mean that the coordinator is either testing the
        # final frontier or has already failed to find a usable path.
        #
        # CHECKING_PATH and CHECKING_RECOVERY_VIEWPOINT intentionally count
        # as exhaustion evidence. Previously they reset the timer every time
        # another failed ComputePathToPose request was issued.
        exhaustion_states = {
            'NO_REACHABLE_DISTINCT_FRONTIER',
            'CHECKING_PATH',
            'CHECKING_RECOVERY_VIEWPOINT',
            'PATH_CHECK_TIMEOUT_RECOVERY',
            'WAITING_FOR_PLANNER',
            'WAITING_FOR_PATH_RESERVATION',
            'TRYING_ALTERNATIVE_FRONTIER',
            'IDLE',
        }

        robots_with_exhaustion_evidence = [
            robot
            for robot in healthy
            if (
                robot.state in exhaustion_states
                and robot.goal_handle is None
                and robot.assigned is None
            )
        ]

        required_evidence = min(
            len(healthy),
            max(
                1,
                self.final_frontier_required_unreachable_robots,
            ),
        )

        all_healthy_nonproductive = all(
            robot.state in exhaustion_states
            and robot.goal_handle is None
            and robot.assigned is None
            for robot in healthy
        )

        if (
            len(robots_with_exhaustion_evidence)
            < required_evidence
            or not all_healthy_nonproductive
        ):
            self.final_frontier_exhaustion_since = 0.0
            return False

        if self.final_frontier_exhaustion_since <= 0.0:
            self.final_frontier_exhaustion_since = now

            self.get_logger().warning(
                'Final-frontier completion timer started: '
                f'{len(frontiers)} remaining frontier cluster(s); '
                f'{len(robots_with_exhaustion_evidence)}/'
                f'{len(healthy)} healthy robots are checking or have '
                'reported no reachable distinct frontier.'
            )

            return False

        elapsed = (
            now
            - self.final_frontier_exhaustion_since
        )

        if elapsed < self.final_frontier_exhaustion_timeout:
            return False

        # Atomically stop all remaining path evaluations and prevent the
        # candidate queues from recreating the same planner-abort loop.
        for robot in healthy:
            self._cancel_path_evaluation(
                robot,
                invalidate_token=True,
            )

            robot.candidate_queue.clear()
            robot.assigned = None
            robot.reserved_path.clear()
            robot.reservation_conflict_with = None
            robot.reservation_wait_since = 0.0
            robot.state = (
                'COMPLETE_NO_REACHABLE_FRONTIER'
            )

        self.completion_latched = True
        self.complete_announced = True

        self.completion_reason = (
            f'{len(frontiers)} persistent final frontier cluster(s) '
            f'produced no reachable navigation goal for '
            f'{elapsed:.1f} seconds; '
            f'{len(robots_with_exhaustion_evidence)}/'
            f'{len(healthy)} healthy robots exhausted the remaining '
            'path candidates'
        )

        self.get_logger().warning(
            'Exploration completion latched: '
            + self.completion_reason
        )

        return True

    def _log_throttled(self, message: str, now: float) -> None:
        if now - self.last_log_time >= 5.0:
            self.get_logger().info(message)
            self.last_log_time = now

    # ------------------------------------------------------------------
    # Staged release from one common starting area
    # ------------------------------------------------------------------

    def _update_rollout_stage(self) -> None:
        robots = list(self.robots.values())
        now = self._now()

        if not self.rollout_started:
            self.rollout_started = True
            self.rollout_stage = 1
            robots[0].active = not robots[0].quarantined
            robots[0].unreachable_since = 0.0
            robots[0].state = (
                'IDLE'
                if robots[0].active
                else 'QUARANTINED_SLAM_JUMP'
            )

            if not self.staged_rollout:
                for robot in robots[1:]:
                    robot.active = not robot.quarantined
                    robot.unreachable_since = 0.0
                    robot.state = (
                        'IDLE'
                        if robot.active
                        else 'QUARANTINED_SLAM_JUMP'
                    )
                self.rollout_stage = len(robots)
                released = [
                    robot.name
                    for robot in robots
                    if robot.active and not robot.quarantined
                ]
                self.get_logger().warning(
                    'Simultaneous rollout: released '
                    + ', '.join(released)
                    + '.'
                )
                return

            self.get_logger().warning(
                f'Rollout stage 1: released {robots[0].name}.'
            )
            return

        if not self.staged_rollout:
            return

        while self.rollout_stage < len(robots):
            previous = robots[self.rollout_stage - 1]
            next_robot = robots[self.rollout_stage]

            # A quarantined robot must never block later healthy robots.
            if next_robot.quarantined:
                next_robot.active = False
                next_robot.state = 'QUARANTINED_SLAM_JUMP'
                next_robot.unreachable_since = 0.0
                self.rollout_stage += 1
                self.get_logger().warning(
                    f'Rollout stage {self.rollout_stage}: skipped '
                    f'quarantined {next_robot.name}.'
                )
                continue

            if next_robot.pose is None:
                return

            previous_unavailable = previous.quarantined
            deadlocked = (
                previous.active
                and not previous.quarantined
                and previous.state == 'NO_REACHABLE_DISTINCT_FRONTIER'
                and previous.unreachable_since > 0.0
                and now - previous.unreachable_since
                >= self.rollout_deadlock_timeout
            )

            moved = 0.0
            clear = 0.0
            normal_release = False
            if (
                previous.pose is not None
                and previous.start_pose is not None
            ):
                moved = distance(previous.pose, previous.start_pose)
                clear = distance(previous.pose, next_robot.pose)
                normal_release = (
                    moved >= self.robot_release_distance
                    and clear >= self.robot_release_clearance
                )

            if not (
                normal_release
                or deadlocked
                or previous_unavailable
            ):
                return

            next_robot.active = True
            next_robot.state = 'IDLE'
            next_robot.unreachable_since = 0.0
            self.rollout_stage += 1

            if deadlocked:
                reason = (
                    f'{previous.name} had no reachable frontier for '
                    f'{now - previous.unreachable_since:.1f} s'
                )
            elif previous_unavailable:
                reason = f'{previous.name} is quarantined'
            else:
                reason = (
                    f'previous robot moved {moved:.2f} m and '
                    f'clearance is {clear:.2f} m'
                )

            self.get_logger().warning(
                f'Rollout stage {self.rollout_stage}: released '
                f'{next_robot.name}; {reason}.'
            )

    # ------------------------------------------------------------------
    # TF and progress monitoring
    # ------------------------------------------------------------------

    def _update_robot_poses(self, now: float) -> None:
        for robot in self.robots.values():
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.global_frame,
                    robot.base_frame,
                    Time(),
                    timeout=Duration(seconds=0.05),
                )
            except TransformException:
                continue

            new_pose = (
                float(transform.transform.translation.x),
                float(transform.transform.translation.y),
            )
            rotation = transform.transform.rotation
            new_yaw = quaternion_to_yaw(
                float(rotation.x),
                float(rotation.y),
                float(rotation.z),
                float(rotation.w),
            )
            robot.pose = new_pose
            robot.pose_yaw = new_yaw
            if robot.start_pose is None:
                robot.start_pose = new_pose

            # Nav2 distance_remaining has repeatedly reported 0.0 while a
            # robot was still far from its goal. Only real map-frame TF
            # displacement is accepted as navigation progress.
            if robot.goal_handle is None:
                continue

            if (
                robot.last_progress_pose is None
                or robot.last_progress_yaw is None
            ):
                robot.last_progress_pose = new_pose
                robot.last_progress_yaw = new_yaw
                robot.last_progress_time = now
                continue

            translated = (
                distance(new_pose, robot.last_progress_pose)
                >= self.progress_epsilon
            )
            rotated = (
                abs(normalize_angle(new_yaw - robot.last_progress_yaw))
                >= self.progress_yaw_epsilon
            )
            if translated or rotated:
                robot.last_progress_pose = new_pose
                robot.last_progress_yaw = new_yaw
                robot.last_progress_time = now

    def _check_stuck_robots(self, now: float) -> None:
        for robot in self.robots.values():
            if robot.goal_handle is None or robot.cancel_requested:
                continue
            if robot.last_progress_time <= 0.0:
                continue

            no_motion_sec = now - robot.last_progress_time
            if no_motion_sec < self.stuck_timeout:
                continue

            robot.stuck_cancel_count += 1
            self.get_logger().warning(
                f'{robot.name} moved less than '
                f'{self.progress_epsilon:.2f}m and less than '
                f'{math.degrees(self.progress_yaw_epsilon):.1f}deg in '
                f'{no_motion_sec:.2f}s by map-frame TF; '
                'blacklisting this frontier, canceling, and reassigning.'
            )
            self._blacklist_assigned(robot, now)
            self._cancel_robot_goal(robot, 'CANCELING_STUCK_GOAL')

    def _expire_robot_history(self, now: float) -> None:
        for robot in self.robots.values():
            robot.blacklist = [
                entry for entry in robot.blacklist if entry[2] > now
            ]
            while robot.recent_goals and robot.recent_goals[0][2] <= now:
                robot.recent_goals.popleft()

    # ------------------------------------------------------------------
    # Frontier extraction, clustering, and information gain
    # ------------------------------------------------------------------

    def _detect_frontiers(self, grid: OccupancyGrid) -> List[Frontier]:
        width = int(grid.info.width)
        height = int(grid.info.height)
        resolution = float(grid.info.resolution)

        if width <= 0 or height <= 0 or resolution <= 0.0:
            return []

        values = list(grid.data)

        def inside(row: int, col: int) -> bool:
            return 0 <= row < height and 0 <= col < width

        def index(row: int, col: int) -> int:
            return row * width + col

        def is_free(row: int, col: int) -> bool:
            value = values[index(row, col)]
            return 0 <= value <= self.free_threshold

        def is_unknown(row: int, col: int) -> bool:
            return values[index(row, col)] < 0

        frontier_cells = set()
        four_neighbors = ((1, 0), (-1, 0), (0, 1), (0, -1))

        for row in range(height):
            for col in range(width):
                if not is_free(row, col):
                    continue
                if any(
                    inside(row + dr, col + dc)
                    and is_unknown(row + dr, col + dc)
                    for dr, dc in four_neighbors
                ):
                    frontier_cells.add((row, col))

        clusters: List[List[GridCell]] = []
        visited = set()
        eight_neighbors = [
            (dr, dc)
            for dr in (-1, 0, 1)
            for dc in (-1, 0, 1)
            if not (dr == 0 and dc == 0)
        ]

        for seed in frontier_cells:
            if seed in visited:
                continue

            queue = deque([seed])
            visited.add(seed)
            cluster: List[GridCell] = []

            while queue:
                cell = queue.popleft()
                cluster.append(cell)
                row, col = cell

                for dr, dc in eight_neighbors:
                    neighbor = (row + dr, col + dc)
                    if neighbor in frontier_cells and neighbor not in visited:
                        visited.add(neighbor)
                        queue.append(neighbor)

            if len(cluster) >= self.min_frontier_cells:
                clusters.append(cluster)

        frontiers: List[Frontier] = []
        for cluster in clusters:
            frontier = self._cluster_to_frontier(
                grid,
                values,
                cluster,
            )
            if frontier is not None:
                frontiers.append(frontier)

        frontiers.sort(
            key=lambda item: (
                item.information_gain,
                item.length_m,
            ),
            reverse=True,
        )
        return frontiers[: self.max_frontiers]

    def _cluster_to_frontier(
        self,
        grid: OccupancyGrid,
        values: Sequence[int],
        cluster: Sequence[GridCell],
    ) -> Optional[Frontier]:
        width = int(grid.info.width)
        height = int(grid.info.height)
        resolution = float(grid.info.resolution)

        mean_row = sum(cell[0] for cell in cluster) / len(cluster)
        mean_col = sum(cell[1] for cell in cluster) / len(cluster)

        representative = min(
            cluster,
            key=lambda cell: (
                (cell[0] - mean_row) ** 2
                + (cell[1] - mean_col) ** 2
            ),
        )

        row, col = representative
        unknown_vectors: List[Tuple[float, float]] = []
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr = row + dr
            cc = col + dc
            if not (0 <= rr < height and 0 <= cc < width):
                continue
            if values[rr * width + cc] < 0:
                unknown_vectors.append((float(dc), float(dr)))

        unknown_dx = sum(item[0] for item in unknown_vectors)
        unknown_dy = sum(item[1] for item in unknown_vectors)
        norm = math.hypot(unknown_dx, unknown_dy)

        if norm > 1.0e-6:
            unknown_dx /= norm
            unknown_dy /= norm
        else:
            unknown_dx = 1.0
            unknown_dy = 0.0

        center_x, center_y = self._cell_to_world(grid, row, col)

        # Move the goal slightly toward known free space, away from unknown.
        requested_x = center_x - unknown_dx * self.goal_offset
        requested_y = center_y - unknown_dy * self.goal_offset

        goal_cell = self._nearest_free_cell(
            grid,
            values,
            requested_x,
            requested_y,
            search_radius_cells=10,
        )
        if goal_cell is None:
            return None

        goal_x, goal_y = self._cell_to_world(
            grid,
            goal_cell[0],
            goal_cell[1],
        )

        information_gain = self._information_gain(
            grid,
            values,
            center_x,
            center_y,
        )
        if information_gain < self.minimum_information_gain:
            return None

        return Frontier(
            frontier_id=next(self.frontier_sequence),
            cell=representative,
            x=goal_x,
            y=goal_y,
            yaw=math.atan2(unknown_dy, unknown_dx),
            cells=len(cluster),
            length_m=len(cluster) * resolution,
            information_gain=information_gain,
        )

    def _cell_to_world(
        self,
        grid: OccupancyGrid,
        row: int,
        col: int,
    ) -> WorldPoint:
        resolution = float(grid.info.resolution)
        origin = grid.info.origin.position
        return (
            float(origin.x) + (col + 0.5) * resolution,
            float(origin.y) + (row + 0.5) * resolution,
        )

    def _world_to_cell(
        self,
        grid: OccupancyGrid,
        x: float,
        y: float,
    ) -> Optional[GridCell]:
        resolution = float(grid.info.resolution)
        col = int(math.floor((x - grid.info.origin.position.x) / resolution))
        row = int(math.floor((y - grid.info.origin.position.y) / resolution))
        if 0 <= row < grid.info.height and 0 <= col < grid.info.width:
            return (row, col)
        return None

    def _cell_has_obstacle_clearance(
        self,
        grid: OccupancyGrid,
        values: Sequence[int],
        row: int,
        col: int,
    ) -> bool:
        if self.minimum_goal_obstacle_clearance <= 0.0:
            return True

        width = int(grid.info.width)
        height = int(grid.info.height)
        resolution = float(grid.info.resolution)
        radius_cells = max(
            1,
            int(math.ceil(
                self.minimum_goal_obstacle_clearance / resolution
            )),
        )
        radius_squared = radius_cells * radius_cells

        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr * dr + dc * dc > radius_squared:
                    continue
                rr = row + dr
                cc = col + dc
                if not (0 <= rr < height and 0 <= cc < width):
                    return False
                # Unknown cells are permitted near a frontier. Occupied or
                # uncertain observed cells are not safe goal surroundings.
                value = int(values[rr * width + cc])
                if value >= 0 and value > self.free_threshold:
                    return False

        return True

    def _nearest_free_cell(
        self,
        grid: OccupancyGrid,
        values: Sequence[int],
        x: float,
        y: float,
        search_radius_cells: int,
    ) -> Optional[GridCell]:
        seed = self._world_to_cell(grid, x, y)
        if seed is None:
            return None

        width = int(grid.info.width)
        height = int(grid.info.height)
        seed_row, seed_col = seed

        best: Optional[GridCell] = None
        best_distance = float('inf')

        for dr in range(-search_radius_cells, search_radius_cells + 1):
            for dc in range(-search_radius_cells, search_radius_cells + 1):
                row = seed_row + dr
                col = seed_col + dc
                if not (0 <= row < height and 0 <= col < width):
                    continue
                value = values[row * width + col]
                if not (0 <= value <= self.free_threshold):
                    continue
                if not self._cell_has_obstacle_clearance(
                    grid,
                    values,
                    row,
                    col,
                ):
                    continue

                candidate_distance = dr * dr + dc * dc
                if candidate_distance < best_distance:
                    best_distance = candidate_distance
                    best = (row, col)

        return best

    def _information_gain(
        self,
        grid: OccupancyGrid,
        values: Sequence[int],
        x: float,
        y: float,
    ) -> float:
        center = self._world_to_cell(grid, x, y)
        if center is None:
            return 0.0

        width = int(grid.info.width)
        height = int(grid.info.height)
        resolution = float(grid.info.resolution)
        radius_cells = max(
            1,
            int(math.ceil(self.information_radius / resolution)),
        )
        radius_squared = radius_cells * radius_cells

        unknown_count = 0
        center_row, center_col = center
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr * dr + dc * dc > radius_squared:
                    continue
                row = center_row + dr
                col = center_col + dc
                if not (0 <= row < height and 0 <= col < width):
                    continue
                if values[row * width + col] < 0:
                    unknown_count += 1

        return unknown_count * resolution * resolution

    # ------------------------------------------------------------------
    # Revenue ranking and distinct frontier reservations
    # ------------------------------------------------------------------

    def _rank_candidates(
        self,
        robot: RobotState,
        frontiers: Sequence[Frontier],
        now: float,
    ) -> List[Frontier]:
        if robot.pose is None:
            return []

        ranked: List[Tuple[float, Frontier]] = []
        for frontier in frontiers:
            if not self._candidate_available(robot, frontier, now):
                continue

            euclidean_cost = distance(robot.pose, frontier.point)
            gain = frontier.information_gain

            if (
                robot.last_goal_point is not None
                and distance(robot.last_goal_point, frontier.point)
                <= self.hysteresis_radius
            ):
                gain *= self.hysteresis_gain

            revenue = gain * self.information_multiplier - euclidean_cost
            ranked.append((revenue, frontier))

        ranked.sort(key=lambda item: item[0], reverse=True)
        return [item[1] for item in ranked]

    def _rank_single_frontier_recovery(
        self,
        robot: RobotState,
        frontier: Frontier,
        now: float,
    ) -> List[Frontier]:
        """Generate alternative observation poses on the known side.

        A frontier cluster may be valid while its single representative goal
        lies in an inflated or temporarily blocked costmap cell. These
        alternatives stay in already-observed free space, face the same
        unknown region, and let Nav2 approach the frontier from another
        viewpoint instead of leaving the robot idle forever.
        """
        if self.latest_map is None or robot.pose is None:
            return []

        grid = self.latest_map
        values = list(grid.data)
        resolution = max(1.0e-6, float(grid.info.resolution))
        search_radius_cells = max(
            4,
            int(math.ceil(0.30 / resolution)),
        )

        forward_x = math.cos(frontier.yaw)
        forward_y = math.sin(frontier.yaw)
        lateral_x = -forward_y
        lateral_y = forward_x

        seen_cells = set()
        ranked: List[Tuple[float, Frontier]] = []

        for backoff in self.single_frontier_recovery_backoffs:
            for lateral in self.single_frontier_recovery_laterals:
                requested_x = (
                    frontier.x
                    - forward_x * backoff
                    + lateral_x * lateral
                )
                requested_y = (
                    frontier.y
                    - forward_y * backoff
                    + lateral_y * lateral
                )

                cell = self._nearest_free_cell(
                    grid,
                    values,
                    requested_x,
                    requested_y,
                    search_radius_cells=search_radius_cells,
                )
                if cell is None or cell in seen_cells:
                    continue
                seen_cells.add(cell)

                x, y = self._cell_to_world(
                    grid,
                    cell[0],
                    cell[1],
                )
                candidate = Frontier(
                    frontier_id=next(self.frontier_sequence),
                    cell=cell,
                    x=x,
                    y=y,
                    yaw=frontier.yaw,
                    cells=frontier.cells,
                    length_m=frontier.length_m,
                    information_gain=frontier.information_gain,
                    recovery_viewpoint=True,
                )

                if not self._candidate_available(
                    robot,
                    candidate,
                    now,
                ):
                    continue

                travel_cost = distance(robot.pose, candidate.point)
                offset_cost = distance(frontier.point, candidate.point)
                revenue = (
                    candidate.information_gain
                    * self.information_multiplier
                    - travel_cost
                    - 0.25 * offset_cost
                )
                ranked.append((revenue, candidate))

        ranked.sort(key=lambda item: item[0], reverse=True)
        candidates = [
            item[1]
            for item in ranked[
                : self.single_frontier_recovery_max_candidates
            ]
        ]

        if candidates:
            self._log_throttled(
                f'{robot.name}: generated {len(candidates)} alternative '
                'observation viewpoint(s) for the remaining frontier.',
                now,
            )

        return candidates

    def _candidate_available(
        self,
        robot: RobotState,
        frontier: Frontier,
        now: float,
    ) -> bool:
        minimum_goal_distance = (
            self.bootstrap_minimum_goal_distance
            if self.bootstrap_single_frontier_mode
            else self.minimum_goal_distance
        )
        if (
            robot.pose is not None
            and distance(robot.pose, frontier.point)
            < minimum_goal_distance
        ):
            return False

        for x, y, expiry in robot.blacklist:
            if expiry > now and distance((x, y), frontier.point) <= self.failure_blacklist_radius:
                return False

        for x, y, expiry in robot.recent_goals:
            if expiry > now and distance((x, y), frontier.point) <= self.recent_goal_radius:
                return False

        for other in self.robots.values():
            if other.name == robot.name:
                continue

            if (
                other.quarantined
                and self.ignore_quarantined_robots_for_goal_clearance
            ):
                continue

            if self.bootstrap_single_frontier_mode:
                clearance = self.bootstrap_goal_clearance
            else:
                clearance = (
                    self.robot_goal_clearance
                    if other.active and not other.quarantined
                    else self.inactive_robot_goal_clearance
                )
            if (
                other.pose is not None
                and distance(other.pose, frontier.point) < clearance
            ):
                return False

            reserved = other.assigned or other.evaluating
            if reserved is not None and distance(reserved.point, frontier.point) < self.reservation_radius:
                return False

        return True

    # ------------------------------------------------------------------
    # Nav2 ComputePathToPose validation
    # ------------------------------------------------------------------

    def _cancel_path_evaluation(
        self,
        robot: RobotState,
        *,
        invalidate_token: bool,
    ) -> None:
        if invalidate_token:
            robot.evaluation_token += 1

        goal_handle = robot.path_goal_handle
        robot.path_goal_handle = None
        robot.path_check_started_at = -1.0
        robot.evaluating = None

        if goal_handle is not None:
            try:
                goal_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warning(
                    f'{robot.name}: could not cancel stale path check: '
                    f'{exc}'
                )

    def _check_path_evaluation_timeouts(self, now: float) -> None:
        for robot in self.robots.values():
            candidate = robot.evaluating
            if candidate is None or robot.path_check_started_at < 0.0:
                continue

            elapsed = now - robot.path_check_started_at
            if elapsed < self.path_check_timeout:
                continue

            robot.path_check_timeout_count += 1
            robot.last_path_check_timeout_reason = (
                f'ComputePathToPose exceeded '
                f'{self.path_check_timeout:.1f}s for '
                f'({candidate.x:.2f}, {candidate.y:.2f})'
            )
            robot.blacklist.append(
                (
                    candidate.x,
                    candidate.y,
                    now + self.path_check_failure_blacklist_timeout,
                )
            )

            self.get_logger().warning(
                f'{robot.name}: '
                f'{robot.last_path_check_timeout_reason}; '
                'canceling the stale planner request and trying another '
                'observation viewpoint.'
            )

            self._cancel_path_evaluation(
                robot,
                invalidate_token=True,
            )
            robot.state = 'PATH_CHECK_TIMEOUT_RECOVERY'

            if robot.candidate_queue:
                self._evaluate_next_candidate(robot)
            elif robot.unreachable_since <= 0.0:
                robot.unreachable_since = now

    def _evaluate_next_candidate(self, robot: RobotState) -> None:
        if robot.quarantined:
            robot.state = 'QUARANTINED_SLAM_JUMP'
            robot.candidate_queue.clear()
            robot.evaluating = None
            return

        if not robot.active:
            robot.state = 'WAITING_FOR_RELEASE'
            robot.candidate_queue.clear()
            return

        if robot.evaluating is not None or robot.goal_handle is not None:
            return

        if not robot.candidate_queue:
            robot.state = 'NO_REACHABLE_DISTINCT_FRONTIER'
            if robot.unreachable_since <= 0.0:
                robot.unreachable_since = self._now()
            return

        robot.unreachable_since = 0.0

        if not robot.compute_path_client.server_is_ready():
            robot.state = 'WAITING_FOR_PLANNER'
            return

        candidate = robot.candidate_queue.popleft()
        robot.evaluating = candidate
        robot.path_goal_handle = None
        robot.path_check_started_at = self._now()
        robot.evaluation_token += 1
        token = robot.evaluation_token
        robot.state = (
            'CHECKING_RECOVERY_VIEWPOINT'
            if candidate.recovery_viewpoint
            else 'CHECKING_PATH'
        )

        goal = ComputePathToPose.Goal()
        goal.goal = self._pose_for_frontier(candidate)
        goal.start = PoseStamped()
        goal.planner_id = ''
        goal.use_start = False

        future = robot.compute_path_client.send_goal_async(goal)
        future.add_done_callback(
            partial(
                self._path_goal_response,
                robot.name,
                candidate,
                token,
            )
        )

    def _path_goal_response(
        self,
        robot_name: str,
        candidate: Frontier,
        token: int,
        future,
    ) -> None:
        robot = self.robots[robot_name]

        # A quarantine or timeout can arrive while the action goal request
        # itself is pending. Cancel a late accepted goal instead of leaking it.
        try:
            goal_handle = future.result()
        except Exception as exc:
            if token != robot.evaluation_token:
                return
            self.get_logger().warning(
                f'{robot_name}: ComputePathToPose request failed: {exc}'
            )
            robot.path_goal_handle = None
            robot.path_check_started_at = -1.0
            robot.evaluating = None
            self._evaluate_next_candidate(robot)
            return

        if robot.quarantined or token != robot.evaluation_token:
            if goal_handle is not None and goal_handle.accepted:
                try:
                    goal_handle.cancel_goal_async()
                except Exception:
                    pass
            if robot.quarantined:
                robot.candidate_queue.clear()
                robot.state = 'QUARANTINED_SLAM_JUMP'
            return

        if goal_handle is None or not goal_handle.accepted:
            robot.path_goal_handle = None
            robot.path_check_started_at = -1.0
            robot.evaluating = None
            self._evaluate_next_candidate(robot)
            return

        robot.path_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            partial(
                self._path_result,
                robot_name,
                candidate,
                token,
            )
        )

    def _path_result(
        self,
        robot_name: str,
        candidate: Frontier,
        token: int,
        future,
    ) -> None:
        robot = self.robots[robot_name]
        if token != robot.evaluation_token:
            return

        robot.evaluating = None
        robot.path_goal_handle = None
        robot.path_check_started_at = -1.0

        try:
            wrapped = future.result()
        except Exception as exc:
            self.get_logger().warning(
                f'{robot_name}: path result failed: {exc}'
            )
            self._evaluate_next_candidate(robot)
            return

        if (
            wrapped is None
            or wrapped.status != GoalStatus.STATUS_SUCCEEDED
            or wrapped.result is None
            or len(wrapped.result.path.poses) < 2
        ):
            self._evaluate_next_candidate(robot)
            return

        actual_cost = path_length(wrapped.result.path)
        sampled_path = self._sample_path(wrapped.result.path)

        conflict = self._find_narrow_path_conflict(
            robot,
            sampled_path,
        )

        if conflict is not None:
            conflicting_robot, conflict_point, local_clearance = conflict
            robot.reservation_conflict_with = conflicting_robot

            if robot.reservation_wait_since <= 0.0:
                robot.reservation_wait_since = self._now()

            self.get_logger().warning(
                f'{robot_name}: candidate path conflicts with '
                f'{conflicting_robot} in a narrow section near '
                f'({conflict_point[0]:.2f}, '
                f'{conflict_point[1]:.2f}); '
                f'boundary clearance={local_clearance:.2f} m. '
                'Trying another frontier or waiting for release.'
            )

            if robot.candidate_queue:
                robot.state = 'TRYING_ALTERNATIVE_FRONTIER'
                self._evaluate_next_candidate(robot)
            else:
                robot.state = 'WAITING_FOR_PATH_RESERVATION'
            return

        robot.reserved_path = (
            sampled_path
            if self.path_reservation_enabled
            else []
        )
        robot.reservation_conflict_with = None
        robot.reservation_wait_since = 0.0
        robot.unreachable_since = 0.0

        actual_revenue = (
            candidate.information_gain * self.information_multiplier
            - actual_cost
        )

        candidate_kind = (
            'recovery viewpoint'
            if candidate.recovery_viewpoint
            else 'frontier'
        )
        self.get_logger().info(
            f'{robot_name}: {candidate_kind} ({candidate.x:.2f}, '
            f'{candidate.y:.2f}) reachable; path={actual_cost:.2f} m, '
            f'reserved_points={len(robot.reserved_path)}, '
            f'information={candidate.information_gain:.2f} m^2, '
            f'revenue={actual_revenue:.2f}.'
        )
        self._send_navigation_goal(robot, candidate)

    # ------------------------------------------------------------------
    # Nav2 NavigateToPose execution
    # ------------------------------------------------------------------

    def _sample_path(
        self,
        path: Path,
    ) -> List[WorldPoint]:
        points = [
            (
                float(pose.pose.position.x),
                float(pose.pose.position.y),
            )
            for pose in path.poses
        ]

        if len(points) < 2:
            return points

        spacing = max(0.02, self.path_sample_spacing)
        sampled: List[WorldPoint] = [points[0]]

        for first, second in zip(points, points[1:]):
            dx = second[0] - first[0]
            dy = second[1] - first[1]
            segment_length = math.hypot(dx, dy)

            if segment_length <= 1.0e-9:
                continue

            steps = max(
                1,
                int(math.ceil(segment_length / spacing)),
            )

            for step in range(1, steps + 1):
                ratio = step / steps
                sampled.append(
                    (
                        first[0] + ratio * dx,
                        first[1] + ratio * dy,
                    )
                )

        return sampled

    def _map_clearance(
        self,
        point: WorldPoint,
        search_radius: float,
    ) -> float:
        if self.latest_map is None:
            return 0.0

        grid = self.latest_map
        resolution = float(grid.info.resolution)
        if resolution <= 0.0:
            return 0.0

        width = int(grid.info.width)
        height = int(grid.info.height)
        origin_x = float(grid.info.origin.position.x)
        origin_y = float(grid.info.origin.position.y)

        cell_x = int(
            math.floor((point[0] - origin_x) / resolution)
        )
        cell_y = int(
            math.floor((point[1] - origin_y) / resolution)
        )
        radius_cells = max(
            1,
            int(math.ceil(search_radius / resolution)),
        )
        nearest = search_radius

        for offset_y in range(-radius_cells, radius_cells + 1):
            for offset_x in range(-radius_cells, radius_cells + 1):
                x = cell_x + offset_x
                y = cell_y + offset_y
                center_x = origin_x + (x + 0.5) * resolution
                center_y = origin_y + (y + 0.5) * resolution
                boundary_distance = math.hypot(
                    center_x - point[0],
                    center_y - point[1],
                )

                if boundary_distance > nearest:
                    continue

                if x < 0 or y < 0 or x >= width or y >= height:
                    nearest = boundary_distance
                    continue

                value = int(grid.data[y * width + x])
                if value < 0 or value > self.free_threshold:
                    nearest = boundary_distance

        return nearest

    def _find_narrow_path_conflict(
        self,
        robot: RobotState,
        candidate_path: Sequence[WorldPoint],
    ) -> Optional[Tuple[str, WorldPoint, float]]:
        if not self.path_reservation_enabled or not candidate_path:
            return None

        threshold_squared = (
            self.path_conflict_clearance
            * self.path_conflict_clearance
        )
        clearance_search = max(
            0.80,
            self.path_reservation_radius + 0.35,
        )

        for other in self.robots.values():
            if other.name == robot.name or not other.reserved_path:
                continue

            for candidate_point in candidate_path:
                if (
                    robot.pose is not None
                    and distance(candidate_point, robot.pose)
                    < self.robot_pose_exclusion
                ):
                    continue

                for reserved_point in other.reserved_path:
                    if (
                        other.pose is not None
                        and distance(reserved_point, other.pose)
                        < self.robot_pose_exclusion
                    ):
                        continue

                    dx = candidate_point[0] - reserved_point[0]
                    dy = candidate_point[1] - reserved_point[1]
                    if dx * dx + dy * dy >= threshold_squared:
                        continue

                    midpoint = (
                        0.5 * (candidate_point[0] + reserved_point[0]),
                        0.5 * (candidate_point[1] + reserved_point[1]),
                    )
                    local_clearance = self._map_clearance(
                        midpoint,
                        clearance_search,
                    )

                    # Wide/open space remains available to MPPI.
                    if local_clearance > self.path_reservation_radius:
                        continue

                    return other.name, midpoint, local_clearance

        return None

    def _trim_reserved_paths(self) -> None:
        for robot in self.robots.values():
            if not robot.reserved_path or robot.pose is None:
                continue

            nearest_index = min(
                range(len(robot.reserved_path)),
                key=lambda index: distance(
                    robot.reserved_path[index],
                    robot.pose,
                ),
            )
            keep_from = max(
                0,
                nearest_index - max(0, self.reservation_trail_points),
            )

            if keep_from > 0:
                robot.reserved_path = robot.reserved_path[keep_from:]

    def _send_navigation_goal(
        self,
        robot: RobotState,
        frontier: Frontier,
    ) -> None:
        # SLAM quarantine blocks navigation goal creation.
        if robot.quarantined:
            robot.state = 'QUARANTINED_SLAM_JUMP'
            robot.assigned = None
            return

        if not robot.navigate_client.server_is_ready():
            robot.state = 'WAITING_FOR_NAVIGATOR'
            robot.candidate_queue.appendleft(frontier)
            return

        robot.assigned = frontier
        robot.state = 'SENDING_GOAL'
        robot.cancel_requested = False
        robot.last_distance_remaining = None
        robot.last_progress_time = self._now()
        robot.last_progress_pose = robot.pose
        robot.last_progress_yaw = robot.pose_yaw

        goal = NavigateToPose.Goal()
        goal.pose = self._pose_for_frontier(frontier)
        goal.behavior_tree = ''

        future = robot.navigate_client.send_goal_async(
            goal,
            feedback_callback=partial(
                self._navigation_feedback,
                robot.name,
            ),
        )
        future.add_done_callback(
            partial(
                self._navigation_goal_response,
                robot.name,
                frontier,
            )
        )

    def _navigation_goal_response(
        self,
        robot_name: str,
        frontier: Frontier,
        future,
    ) -> None:
        robot = self.robots[robot_name]

        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'{robot_name}: NavigateToPose request failed: {exc}'
            )
            self._record_failure(robot, frontier)
            self._clear_robot_assignment(robot)
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warning(
                f'{robot_name}: NavigateToPose goal was rejected.'
            )
            self._record_failure(robot, frontier)
            self._clear_robot_assignment(robot)
            return

        robot.goal_handle = goal_handle
        if robot.quarantined:
            self.get_logger().warning(
                f'{robot_name}: goal accepted during SLAM quarantine; canceling immediately.'
            )
            self._cancel_robot_goal(
                robot,
                'QUARANTINED_SLAM_JUMP',
            )
            return
        robot.state = 'NAVIGATING'
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            partial(
                self._navigation_result,
                robot_name,
                frontier,
            )
        )

        self.get_logger().warning(
            f'{robot_name} assigned frontier '
            f'({frontier.x:.2f}, {frontier.y:.2f}), '
            f'information={frontier.information_gain:.2f} m^2.'
        )

    def _navigation_feedback(self, robot_name: str, feedback_msg) -> None:
        robot = self.robots[robot_name]
        # Keep Nav2 feedback for diagnostics only. It is not trusted for
        # progress/stuck decisions because it can remain at 0.0 incorrectly.
        robot.last_distance_remaining = float(
            feedback_msg.feedback.distance_remaining
        )

    def _navigation_result(
        self,
        robot_name: str,
        frontier: Frontier,
        future,
    ) -> None:
        robot = self.robots[robot_name]

        try:
            wrapped = future.result()
            status = wrapped.status if wrapped is not None else -1
        except Exception as exc:
            self.get_logger().error(
                f'{robot_name}: navigation result failed: {exc}'
            )
            status = -1

        now = self._now()
        if status == GoalStatus.STATUS_SUCCEEDED:
            robot.last_goal_point = frontier.point
            robot.recent_goals.append(
                (
                    frontier.x,
                    frontier.y,
                    now + self.recent_goal_timeout,
                )
            )
            self.get_logger().info(
                f'{robot_name}: frontier reached successfully.'
            )
        elif status == GoalStatus.STATUS_CANCELED and robot.cancel_requested:
            self.get_logger().warning(
                f'{robot_name}: frontier goal canceled for reassignment.'
            )
        else:
            self._record_failure(robot, frontier)
            self.get_logger().warning(
                f'{robot_name}: frontier navigation failed with status '
                f'{status}; frontier temporarily blacklisted.'
            )

        self._clear_robot_assignment(robot)

    def _pose_for_frontier(self, frontier: Frontier) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self.global_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = frontier.x
        pose.pose.position.y = frontier.y
        pose.pose.orientation = yaw_to_quaternion(frontier.yaw)
        return pose

    def _cancel_robot_goal(self, robot: RobotState, state: str) -> None:
        if robot.goal_handle is None or robot.cancel_requested:
            return
        robot.cancel_requested = True
        robot.state = state
        robot.goal_handle.cancel_goal_async()

    def _blacklist_assigned(self, robot: RobotState, now: float) -> None:
        if robot.assigned is None:
            return
        robot.blacklist.append(
            (
                robot.assigned.x,
                robot.assigned.y,
                now + self.failure_blacklist_timeout,
            )
        )

    def _record_failure(
        self,
        robot: RobotState,
        frontier: Frontier,
    ) -> None:
        robot.blacklist.append(
            (
                frontier.x,
                frontier.y,
                self._now() + self.failure_blacklist_timeout,
            )
        )

    def _clear_robot_assignment(self, robot: RobotState) -> None:
        robot.goal_handle = None
        robot.assigned = None
        self._cancel_path_evaluation(
            robot,
            invalidate_token=True,
        )
        robot.candidate_queue.clear()
        robot.cancel_requested = False
        robot.last_distance_remaining = None
        robot.last_progress_time = 0.0
        robot.last_progress_pose = None
        robot.last_progress_yaw = None
        robot.reserved_path.clear()
        robot.reservation_conflict_with = None
        robot.reservation_wait_since = 0.0
        if robot.quarantined:
            robot.state = 'QUARANTINED_SLAM_JUMP'
        else:
            robot.state = (
                'IDLE'
                if robot.active
                else 'WAITING_FOR_RELEASE'
            )

    # ------------------------------------------------------------------
    # Status and visualization
    # ------------------------------------------------------------------

    def _publish_status(
        self,
        state: str,
        frontiers: Sequence[Frontier],
    ) -> None:
        payload = {
            'state': state,
            'frontiers': len(frontiers),
            'no_frontier_confirmations': self.no_frontier_count,
            'rollout_stage': self.rollout_stage,
            'bootstrap_single_frontier_mode': (
                self.bootstrap_single_frontier_mode
            ),
            'bootstrap_frontier_limit': self.bootstrap_frontier_limit,
            'bootstrap_goal_clearance': self.bootstrap_goal_clearance,
            'bootstrap_minimum_goal_distance': (
                self.bootstrap_minimum_goal_distance
            ),
            'path_check_timeout_sec': self.path_check_timeout,
            'single_frontier_recovery_enabled': (
                self.single_frontier_recovery_enabled
            ),
            'staged_rollout': self.staged_rollout,
            'completion_latched': self.completion_latched,
            'completion_reason': self.completion_reason or None,
            'final_frontier_max_count': self.final_frontier_max_count,
            'final_frontier_exhaustion_timeout_sec': (
                self.final_frontier_exhaustion_timeout
            ),
            'final_frontier_exhaustion_age_sec': (
                0.0
                if self.final_frontier_exhaustion_since <= 0.0
                else round(
                    max(
                        0.0,
                        self._now()
                        - self.final_frontier_exhaustion_since,
                    ),
                    2,
                )
            ),
            'robots': {},
        }

        for robot in self.robots.values():
            payload['robots'][robot.name] = {
                'active': robot.active and not robot.quarantined,
                'quarantined': robot.quarantined,
                'quarantine_reason': (
                    robot.quarantine_reason or None
                ),
                'state': robot.state,
                'reserved_path_points': len(
                    robot.reserved_path
                ),
                'reservation_conflict_with': (
                    robot.reservation_conflict_with
                ),
                'reservation_wait_sec': (
                    round(
                        max(
                            0.0,
                            self._now() - robot.reservation_wait_since,
                        ),
                        2,
                    )
                    if robot.reservation_wait_since > 0.0
                    else 0.0
                ),
                'pose': (
                    None
                    if robot.pose is None
                    else [round(robot.pose[0], 3), round(robot.pose[1], 3)]
                ),
                'yaw': (
                    None
                    if robot.pose_yaw is None
                    else round(robot.pose_yaw, 3)
                ),
                'evaluating_goal': (
                    None
                    if robot.evaluating is None
                    else [
                        round(robot.evaluating.x, 3),
                        round(robot.evaluating.y, 3),
                    ]
                ),
                'evaluating_recovery_viewpoint': (
                    bool(
                        robot.evaluating is not None
                        and robot.evaluating.recovery_viewpoint
                    )
                ),
                'path_check_age_sec': (
                    0.0
                    if robot.path_check_started_at < 0.0
                    else round(
                        max(
                            0.0,
                            self._now() - robot.path_check_started_at,
                        ),
                        2,
                    )
                ),
                'path_check_started_at_sec': (
                    None
                    if robot.path_check_started_at < 0.0
                    else round(robot.path_check_started_at, 3)
                ),
                'path_check_timeout_count': (
                    robot.path_check_timeout_count
                ),
                'last_path_check_timeout_reason': (
                    robot.last_path_check_timeout_reason or None
                ),
                'assigned_goal': (
                    None
                    if robot.assigned is None
                    else [
                        round(robot.assigned.x, 3),
                        round(robot.assigned.y, 3),
                    ]
                ),
                'distance_remaining': (
                    None
                    if robot.last_distance_remaining is None
                    else round(robot.last_distance_remaining, 3)
                ),
                'pose_goal_distance': (
                    None
                    if robot.pose is None or robot.assigned is None
                    else round(distance(robot.pose, robot.assigned.point), 3)
                ),
                'no_motion_sec': (
                    0.0
                    if robot.goal_handle is None
                    or robot.last_progress_time <= 0.0
                    else round(
                        max(0.0, self._now() - robot.last_progress_time),
                        2,
                    )
                ),
                'stuck_cancel_count': robot.stuck_cancel_count,
                'unreachable_sec': (
                    0.0
                    if robot.unreachable_since <= 0.0
                    else round(
                        max(0.0, self._now() - robot.unreachable_since),
                        2,
                    )
                ),
            }

        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self.status_publisher.publish(msg)

    def _publish_markers(self, frontiers: Sequence[Frontier]) -> None:
        marker_array = MarkerArray()

        clear = Marker()
        clear.header.frame_id = self.global_frame
        clear.header.stamp = self.get_clock().now().to_msg()
        clear.action = Marker.DELETEALL
        marker_array.markers.append(clear)

        frontier_marker = Marker()
        frontier_marker.header.frame_id = self.global_frame
        frontier_marker.header.stamp = self.get_clock().now().to_msg()
        frontier_marker.ns = 'frontiers'
        frontier_marker.id = 0
        frontier_marker.type = Marker.POINTS
        frontier_marker.action = Marker.ADD
        frontier_marker.pose.orientation.w = 1.0
        frontier_marker.scale.x = 0.10
        frontier_marker.scale.y = 0.10
        frontier_marker.color.r = 0.0
        frontier_marker.color.g = 1.0
        frontier_marker.color.b = 0.0
        frontier_marker.color.a = 0.9

        for frontier in frontiers:
            point = Point()
            point.x = frontier.x
            point.y = frontier.y
            point.z = 0.05
            frontier_marker.points.append(point)

        marker_array.markers.append(frontier_marker)

        colors = [
            (1.0, 0.2, 0.2),
            (0.2, 0.4, 1.0),
            (1.0, 0.8, 0.0),
        ]
        for index, robot in enumerate(self.robots.values(), start=1):
            frontier = robot.assigned or robot.evaluating
            if frontier is None:
                continue

            marker = Marker()
            marker.header.frame_id = self.global_frame
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'assignments'
            marker.id = index
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = frontier.x
            marker.pose.position.y = frontier.y
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.35
            marker.scale.y = 0.35
            marker.scale.z = 0.35
            red, green, blue = colors[(index - 1) % len(colors)]
            marker.color.r = red
            marker.color.g = green
            marker.color.b = blue
            marker.color.a = 1.0
            marker_array.markers.append(marker)

        self.marker_publisher.publish(marker_array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MultiRobotFrontierCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
