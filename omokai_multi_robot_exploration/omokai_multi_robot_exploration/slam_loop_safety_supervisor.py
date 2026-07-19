#!/usr/bin/env python3

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime
from functools import partial
from pathlib import Path
from threading import RLock
from typing import Callable, Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from slam_toolbox.srv import Pause, SerializePoseGraph
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray


@dataclass
class MapEvidence:
    received_time: float = -1.0e9
    message_count: int = 0
    width: int = 0
    height: int = 0
    resolution: float = 0.0
    known_cells: int = 0
    occupied_cells: int = 0
    free_cells: int = 0


@dataclass
class RobotSafetyState:
    robot: str
    slam_map_frame: str
    odom_frame: str
    slam_node: str
    map_topic: str
    pose_topic: str
    graph_topic: str

    last_transform: Optional[Tuple[float, float, float]] = None
    last_sample_time: Optional[float] = None
    last_suspicious_time: float = -1.0e9

    quarantined: bool = False
    slam_paused_by_supervisor: bool = False
    quarantine_reason: str = ''
    mode: str = 'NORMAL'

    pause_request_pending: bool = False
    pause_request_intent: Optional[bool] = None
    pending_release_reason: str = ''

    translation_jump_m: float = 0.0
    yaw_jump_rad: float = 0.0
    maximum_translation_jump_m: float = 0.0
    maximum_yaw_jump_rad: float = 0.0

    validation_started: float = -1.0e9
    stable_sample_count: int = 0
    unstable_sample_count: int = 0
    correction_window_started: float = -1.0e9
    correction_count_in_window: int = 0
    detection_suppressed_until: float = -1.0e9

    map_evidence: MapEvidence = None
    baseline_map: MapEvidence = None
    baseline_map_message_count: int = 0
    post_correction_map_seen: bool = False
    map_validation_ok: bool = False
    map_validation_reason: str = 'no map validation yet'

    pose_received_time: float = -1.0e9
    pose_position_variance: float = float('nan')
    pose_yaw_variance: float = float('nan')

    graph_received_time: float = -1.0e9
    graph_message_count: int = 0
    graph_marker_count: int = 0
    graph_point_count: int = 0
    baseline_graph_message_count: int = 0
    post_correction_graph_seen: bool = False

    latest_checkpoint: Optional[str] = None
    checkpoint_future: object = None
    last_checkpoint_time: float = -1.0e9

    def __post_init__(self) -> None:
        if self.map_evidence is None:
            self.map_evidence = MapEvidence()
        if self.baseline_map is None:
            self.baseline_map = MapEvidence()


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(sin_yaw, cos_yaw)


class SlamLoopSafetySupervisor(Node):
    """Map-evidence-aware SLAM correction safety supervisor.

    The Jazzy 2.8.5 binary available in this workspace does not expose the
    newer LoopClosureEvent/NewNodeEvent/PoseGraph message interfaces. This
    supervisor therefore treats every map->odom discontinuity above the
    established 0.85 m / 10 degree boundary as a validation trigger rather
    than proof of graph corruption.

    During validation it:
      1. quarantines navigation and freezes the last trusted fused layer,
      2. keeps Slam Toolbox running while the robot is stationary,
      3. waits for a stable correction and a fresh local OccupancyGrid,
      4. rejects a corrected map only when structural evidence is bad,
      5. automatically releases a stable, structurally consistent map.

    Slam Toolbox is paused only for a confirmed hard quarantine. This avoids
    pausing before the corrected map can be published and inspected.
    """

    def __init__(self) -> None:
        super().__init__('slam_loop_safety_supervisor')

        self._declare_parameters()
        self._load_parameters()
        self._state_lock = RLock()

        self._tf_buffer = Buffer(
            cache_time=Duration(seconds=self.tf_buffer_duration),
        )
        self._tf_listener = TransformListener(
            self._tf_buffer,
            self,
            spin_thread=False,
        )

        self._quarantine_pub = self.create_publisher(
            String,
            self.quarantine_topic,
            20,
        )

        status_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(
            String,
            self.status_topic,
            status_qos,
        )

        map_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._states: Dict[str, RobotSafetyState] = {}
        self._pause_clients = {}
        self._serialize_clients = {}
        self._release_services = {}
        self._subscriptions = []

        for robot, slam_map, odom, slam_node in zip(
            self.robot_names,
            self.slam_map_frames,
            self.odom_frames,
            self.slam_nodes,
        ):
            namespace = slam_node.rstrip('/').rsplit('/slam_toolbox', 1)[0]
            if not namespace:
                namespace = f'/{robot}'

            state = RobotSafetyState(
                robot=robot,
                slam_map_frame=slam_map,
                odom_frame=odom,
                slam_node=slam_node.rstrip('/'),
                map_topic=f'{namespace}/map',
                pose_topic=f'{namespace}/pose',
                graph_topic=(
                    f'{slam_node.rstrip("/")}/graph_visualization'
                ),
            )
            self._states[robot] = state

            self._pause_clients[robot] = self.create_client(
                Pause,
                f'{state.slam_node}/pause_new_measurements',
            )
            self._serialize_clients[robot] = self.create_client(
                SerializePoseGraph,
                f'{state.slam_node}/serialize_map',
            )
            self._release_services[robot] = self.create_service(
                Trigger,
                f'/slam_safety/{robot}/release_after_recovery',
                partial(self._release_callback, robot),
            )

            self._subscriptions.append(
                self.create_subscription(
                    OccupancyGrid,
                    state.map_topic,
                    partial(self._map_callback, robot),
                    map_qos,
                )
            )
            self._subscriptions.append(
                self.create_subscription(
                    PoseWithCovarianceStamped,
                    state.pose_topic,
                    partial(self._pose_callback, robot),
                    10,
                )
            )
            self._subscriptions.append(
                self.create_subscription(
                    MarkerArray,
                    state.graph_topic,
                    partial(self._graph_callback, robot),
                    10,
                )
            )

        Path(self.checkpoint_directory).mkdir(
            parents=True,
            exist_ok=True,
        )
        
        self._status_callback_group = MutuallyExclusiveCallbackGroup()

        self._monitor_timer = self.create_timer(
            1.0 / self.monitor_rate,
            self._monitor,
        )
        self._checkpoint_timer = self.create_timer(
            2.0,
            self._checkpoint_tick,
        )
        self._status_timer = self.create_timer(
            1.0,
            self._publish_status,
            callback_group=self._status_callback_group,
        )

        # Publish one initial status sample immediately. Because the status
        # publisher is transient-local, late subscribers can read this latest
        # sample without waiting for the next timer callback.
        self._publish_status()

        self.get_logger().info(
            'SLAM correction evidence validator started: '
            f'detection>{self.translation_jump_threshold_m:.2f}m or '
            f'>{math.degrees(self.yaw_jump_threshold_rad):.1f}deg; '
            f'validation timeout={self.validation_timeout_sec:.1f}s; '
            'single large corrections are no longer permanent-quarantine '
            'proof by magnitude alone.'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('robot_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter(
            'slam_map_frames',
            Parameter.Type.STRING_ARRAY,
        )
        self.declare_parameter('odom_frames', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('slam_nodes', Parameter.Type.STRING_ARRAY)
        self.declare_parameter(
            'quarantine_topic',
            '/multi_robot_exploration/slam_quarantine',
        )
        self.declare_parameter('status_topic', '/slam_safety/status')

        self.declare_parameter('monitor_rate', 10.0)
        self.declare_parameter('tf_timeout', 0.03)
        self.declare_parameter('tf_buffer_duration', 30.0)
        self.declare_parameter('maximum_sample_gap_sec', 1.0)
        self.declare_parameter('startup_grace_sec', 8.0)

        # Established detection boundary. Do not raise this value.
        self.declare_parameter('translation_jump_threshold_m', 0.85)
        self.declare_parameter(
            'yaw_jump_threshold_rad',
            math.radians(10.0),
        )

        # Only clearly impossible single-frame teleports bypass validation.
        self.declare_parameter('catastrophic_translation_m', 5.0)
        self.declare_parameter(
            'catastrophic_yaw_rad',
            math.radians(40.0),
        )

        self.declare_parameter('validation_min_sec', 2.0)
        self.declare_parameter('validation_timeout_sec', 25.0)
        self.declare_parameter(
            'stable_translation_delta_m',
            0.03,
        )
        self.declare_parameter(
            'stable_yaw_delta_rad',
            math.radians(1.0),
        )
        self.declare_parameter('stable_samples_required', 20)
        self.declare_parameter('maximum_unstable_samples', 4)

        self.declare_parameter('correction_repeat_window_sec', 60.0)
        self.declare_parameter('correction_repeat_limit', 4)
        self.declare_parameter('manual_release_grace_sec', 5.0)
        self.declare_parameter('automatic_release_grace_sec', 5.0)

        self.declare_parameter('occupied_threshold', 65)
        self.declare_parameter('minimum_valid_known_cells', 500)
        self.declare_parameter('minimum_known_retained_ratio', 0.60)
        self.declare_parameter(
            'minimum_occupied_retained_ratio',
            0.35,
        )
        self.declare_parameter(
            'maximum_occupied_growth_ratio',
            3.0,
        )
        self.declare_parameter('map_resolution_tolerance', 1.0e-4)
        self.declare_parameter('require_fresh_map_after_correction', True)

        self.declare_parameter('require_pose_evidence', False)
        self.declare_parameter('pose_evidence_timeout_sec', 5.0)
        self.declare_parameter('maximum_position_variance', 2.0)
        self.declare_parameter('maximum_yaw_variance', 1.0)

        self.declare_parameter('checkpoint_interval_sec', 30.0)
        self.declare_parameter('checkpoint_stability_sec', 10.0)
        self.declare_parameter('checkpoint_keep_per_robot', 5)
        self.declare_parameter(
            'checkpoint_directory',
            str(Path.home() / 'omokai_ws' / 'slam_checkpoints'),
        )

    def _load_parameters(self) -> None:
        value = lambda name: self.get_parameter(name).value

        self.robot_names = [str(v) for v in value('robot_names')]
        self.slam_map_frames = [
            str(v) for v in value('slam_map_frames')
        ]
        self.odom_frames = [str(v) for v in value('odom_frames')]
        self.slam_nodes = [str(v) for v in value('slam_nodes')]

        lengths = {
            len(self.robot_names),
            len(self.slam_map_frames),
            len(self.odom_frames),
            len(self.slam_nodes),
        }
        if len(lengths) != 1 or not self.robot_names:
            raise ValueError(
                'robot_names, slam_map_frames, odom_frames, and '
                'slam_nodes must be non-empty equal-length arrays'
            )

        self.quarantine_topic = str(value('quarantine_topic'))
        self.status_topic = str(value('status_topic'))
        self.monitor_rate = max(1.0, float(value('monitor_rate')))
        self.tf_timeout = max(0.0, float(value('tf_timeout')))
        self.tf_buffer_duration = max(
            5.0,
            float(value('tf_buffer_duration')),
        )
        self.maximum_sample_gap_sec = max(
            0.1,
            float(value('maximum_sample_gap_sec')),
        )
        self.startup_grace_sec = max(
            0.0,
            float(value('startup_grace_sec')),
        )

        self.translation_jump_threshold_m = max(
            0.05,
            float(value('translation_jump_threshold_m')),
        )
        self.yaw_jump_threshold_rad = max(
            math.radians(1.0),
            float(value('yaw_jump_threshold_rad')),
        )
        self.catastrophic_translation_m = max(
            self.translation_jump_threshold_m + 0.5,
            float(value('catastrophic_translation_m')),
        )
        self.catastrophic_yaw_rad = max(
            self.yaw_jump_threshold_rad + math.radians(5.0),
            float(value('catastrophic_yaw_rad')),
        )

        self.validation_min_sec = max(
            0.5,
            float(value('validation_min_sec')),
        )
        self.validation_timeout_sec = max(
            self.validation_min_sec + 2.0,
            float(value('validation_timeout_sec')),
        )
        self.stable_translation_delta_m = max(
            0.001,
            float(value('stable_translation_delta_m')),
        )
        self.stable_yaw_delta_rad = max(
            math.radians(0.1),
            float(value('stable_yaw_delta_rad')),
        )
        self.stable_samples_required = max(
            3,
            int(value('stable_samples_required')),
        )
        self.maximum_unstable_samples = max(
            2,
            int(value('maximum_unstable_samples')),
        )

        self.correction_repeat_window_sec = max(
            self.validation_timeout_sec,
            float(value('correction_repeat_window_sec')),
        )
        self.correction_repeat_limit = max(
            2,
            int(value('correction_repeat_limit')),
        )
        self.manual_release_grace_sec = max(
            0.0,
            float(value('manual_release_grace_sec')),
        )
        self.automatic_release_grace_sec = max(
            0.0,
            float(value('automatic_release_grace_sec')),
        )

        self.occupied_threshold = min(
            100,
            max(1, int(value('occupied_threshold'))),
        )
        self.minimum_valid_known_cells = max(
            1,
            int(value('minimum_valid_known_cells')),
        )
        self.minimum_known_retained_ratio = min(
            1.0,
            max(0.05, float(value('minimum_known_retained_ratio'))),
        )
        self.minimum_occupied_retained_ratio = min(
            1.0,
            max(
                0.0,
                float(value('minimum_occupied_retained_ratio')),
            ),
        )
        self.maximum_occupied_growth_ratio = max(
            1.0,
            float(value('maximum_occupied_growth_ratio')),
        )
        self.map_resolution_tolerance = max(
            0.0,
            float(value('map_resolution_tolerance')),
        )
        self.require_fresh_map_after_correction = bool(
            value('require_fresh_map_after_correction')
        )

        self.require_pose_evidence = bool(value('require_pose_evidence'))
        self.pose_evidence_timeout_sec = max(
            0.1,
            float(value('pose_evidence_timeout_sec')),
        )
        self.maximum_position_variance = max(
            0.0,
            float(value('maximum_position_variance')),
        )
        self.maximum_yaw_variance = max(
            0.0,
            float(value('maximum_yaw_variance')),
        )

        self.checkpoint_interval_sec = max(
            10.0,
            float(value('checkpoint_interval_sec')),
        )
        self.checkpoint_stability_sec = max(
            2.0,
            float(value('checkpoint_stability_sec')),
        )
        self.checkpoint_keep_per_robot = max(
            1,
            int(value('checkpoint_keep_per_robot')),
        )
        self.checkpoint_directory = str(value('checkpoint_directory'))

        self._start_time = self._now()

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def _copy_map_evidence(self, source: MapEvidence) -> MapEvidence:
        return MapEvidence(
            received_time=source.received_time,
            message_count=source.message_count,
            width=source.width,
            height=source.height,
            resolution=source.resolution,
            known_cells=source.known_cells,
            occupied_cells=source.occupied_cells,
            free_cells=source.free_cells,
        )

    def _map_callback(self, robot: str, msg: OccupancyGrid) -> None:
        known = 0
        occupied = 0

        for value in msg.data:
            cell = int(value)
            if cell < 0:
                continue
            known += 1
            if cell >= self.occupied_threshold:
                occupied += 1

        with self._state_lock:
            state = self._states[robot]
            evidence = state.map_evidence
            evidence.received_time = self._now()
            evidence.message_count += 1
            evidence.width = int(msg.info.width)
            evidence.height = int(msg.info.height)
            evidence.resolution = float(msg.info.resolution)
            evidence.known_cells = known
            evidence.occupied_cells = occupied
            evidence.free_cells = max(0, known - occupied)

            if (
                state.mode == 'VALIDATING_CORRECTION'
                and evidence.message_count
                > state.baseline_map_message_count
            ):
                state.post_correction_map_seen = True

    def _pose_callback(
        self,
        robot: str,
        msg: PoseWithCovarianceStamped,
    ) -> None:
        covariance = list(msg.pose.covariance)
        position_variance = max(
            abs(float(covariance[0])),
            abs(float(covariance[7])),
        )
        yaw_variance = abs(float(covariance[35]))

        with self._state_lock:
            state = self._states[robot]
            state.pose_received_time = self._now()
            state.pose_position_variance = position_variance
            state.pose_yaw_variance = yaw_variance

    def _graph_callback(self, robot: str, msg: MarkerArray) -> None:
        marker_count = len(msg.markers)
        point_count = 0
        for marker in msg.markers:
            point_count += len(marker.points)

        with self._state_lock:
            state = self._states[robot]
            state.graph_received_time = self._now()
            state.graph_message_count += 1
            state.graph_marker_count = marker_count
            state.graph_point_count = point_count
            if (
                state.mode == 'VALIDATING_CORRECTION'
                and state.graph_message_count
                > state.baseline_graph_message_count
            ):
                state.post_correction_graph_seen = True

    def _lookup_correction(
        self,
        state: RobotSafetyState,
    ) -> Optional[Tuple[float, float, float]]:
        try:
            transform = self._tf_buffer.lookup_transform(
                state.slam_map_frame,
                state.odom_frame,
                Time(),
                timeout=Duration(seconds=self.tf_timeout),
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return (
            float(translation.x),
            float(translation.y),
            yaw_from_quaternion(
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w,
            ),
        )

    def _monitor(self) -> None:
        now = self._now()

        for state in self._states.values():
            current = self._lookup_correction(state)
            if current is None:
                continue

            with self._state_lock:
                if (
                    state.last_transform is None
                    or state.last_sample_time is None
                ):
                    state.last_transform = current
                    state.last_sample_time = now
                    continue

                dt = now - state.last_sample_time
                if dt <= 0.0 or dt > self.maximum_sample_gap_sec:
                    state.last_transform = current
                    state.last_sample_time = now
                    state.stable_sample_count = 0
                    continue

                dx = current[0] - state.last_transform[0]
                dy = current[1] - state.last_transform[1]
                translation_jump = math.hypot(dx, dy)
                yaw_jump = abs(
                    normalize_angle(current[2] - state.last_transform[2])
                )

                state.translation_jump_m = translation_jump
                state.yaw_jump_rad = yaw_jump
                state.maximum_translation_jump_m = max(
                    state.maximum_translation_jump_m,
                    translation_jump,
                )
                state.maximum_yaw_jump_rad = max(
                    state.maximum_yaw_jump_rad,
                    yaw_jump,
                )

                suspicious = (
                    translation_jump > self.translation_jump_threshold_m
                    or yaw_jump > self.yaw_jump_threshold_rad
                )
                catastrophic = (
                    translation_jump >= self.catastrophic_translation_m
                    or yaw_jump >= self.catastrophic_yaw_rad
                )
                outside_startup_grace = (
                    now - self._start_time >= self.startup_grace_sec
                )

                if state.mode == 'VALIDATING_CORRECTION':
                    self._monitor_validation(
                        state,
                        now,
                        translation_jump,
                        yaw_jump,
                        suspicious,
                        catastrophic,
                    )
                elif state.mode in ('HARD_QUARANTINE', 'RELEASING'):
                    pass
                elif outside_startup_grace and catastrophic:
                    self._hard_quarantine(
                        state,
                        self._jump_reason(
                            'catastrophic',
                            translation_jump,
                            yaw_jump,
                            dt,
                        ),
                    )
                elif (
                    outside_startup_grace
                    and suspicious
                    and now >= state.detection_suppressed_until
                ):
                    self._start_validation_hold(
                        state,
                        self._jump_reason(
                            'validation',
                            translation_jump,
                            yaw_jump,
                            dt,
                        ),
                    )

                state.last_transform = current
                state.last_sample_time = now

    @staticmethod
    def _jump_reason(
        severity: str,
        translation_jump: float,
        yaw_jump: float,
        dt: float,
    ) -> str:
        return (
            f'{severity} slam_map->odom correction: '
            f'{translation_jump:.3f}m, '
            f'{math.degrees(yaw_jump):.2f}deg in {dt:.3f}s'
        )

    def _register_correction(self, state: RobotSafetyState) -> bool:
        now = self._now()
        if (
            now - state.correction_window_started
            > self.correction_repeat_window_sec
        ):
            state.correction_window_started = now
            state.correction_count_in_window = 0

        state.correction_count_in_window += 1
        return (
            state.correction_count_in_window
            >= self.correction_repeat_limit
        )

    def _start_validation_hold(
        self,
        state: RobotSafetyState,
        reason: str,
    ) -> None:
        if self._register_correction(state):
            self._hard_quarantine(
                state,
                (
                    f'{reason}; repeated correction validation reached '
                    f'{self.correction_repeat_limit} events within '
                    f'{self.correction_repeat_window_sec:.1f}s'
                ),
            )
            return

        now = self._now()
        state.mode = 'VALIDATING_CORRECTION'
        state.quarantined = True
        state.quarantine_reason = reason
        state.last_suspicious_time = now
        state.validation_started = now
        state.stable_sample_count = 0
        state.unstable_sample_count = 0
        state.pending_release_reason = ''
        state.maximum_translation_jump_m = state.translation_jump_m
        state.maximum_yaw_jump_rad = state.yaw_jump_rad

        state.baseline_map = self._copy_map_evidence(state.map_evidence)
        state.baseline_map_message_count = state.map_evidence.message_count
        state.post_correction_map_seen = False
        state.map_validation_ok = False
        state.map_validation_reason = 'waiting for corrected local map'

        state.baseline_graph_message_count = state.graph_message_count
        state.post_correction_graph_seen = False

        self._publish_event({
            'source': 'slam_loop_safety_supervisor',
            'robot': state.robot,
            'quarantined': True,
            'reason': reason,
            'severity': 'correction_validation_hold',
            'automatic_release_enabled': True,
            'slam_measurements_paused': False,
            'translation_jump_m': round(
                state.translation_jump_m,
                6,
            ),
            'yaw_jump_rad': round(state.yaw_jump_rad, 6),
            'baseline_known_cells': state.baseline_map.known_cells,
            'baseline_occupied_cells': (
                state.baseline_map.occupied_cells
            ),
            'latest_checkpoint': state.latest_checkpoint,
        })

        self.get_logger().warning(
            f'{state.robot}: SLAM correction validation started. '
            'Navigation is stopped and the fused layer is frozen, but '
            'Slam Toolbox remains active so a corrected map can be '
            'published and validated.'
        )

    def _monitor_validation(
        self,
        state: RobotSafetyState,
        now: float,
        translation_jump: float,
        yaw_jump: float,
        suspicious: bool,
        catastrophic: bool,
    ) -> None:
        if catastrophic:
            self._hard_quarantine(
                state,
                self._jump_reason(
                    'catastrophic during validation',
                    translation_jump,
                    yaw_jump,
                    max(1.0 / self.monitor_rate, 1.0e-6),
                ),
            )
            return

        if suspicious:
            state.unstable_sample_count += 1
            state.stable_sample_count = 0
            state.last_suspicious_time = now
            if (
                state.unstable_sample_count
                >= self.maximum_unstable_samples
            ):
                self._hard_quarantine(
                    state,
                    (
                        'SLAM correction remained discontinuous during '
                        f'validation ({state.unstable_sample_count} '
                        'suspicious samples)'
                    ),
                )
                return
        else:
            stable = (
                translation_jump <= self.stable_translation_delta_m
                and yaw_jump <= self.stable_yaw_delta_rad
            )
            if stable:
                state.stable_sample_count += 1
            else:
                state.stable_sample_count = 0

        map_ok, map_reason = self._validate_map_evidence(state)
        state.map_validation_ok = map_ok
        state.map_validation_reason = map_reason

        hold_age = now - state.validation_started
        if hold_age > self.validation_timeout_sec:
            self._hard_quarantine(
                state,
                (
                    'SLAM correction validation timed out after '
                    f'{self.validation_timeout_sec:.1f}s: '
                    f'{map_reason}; stable samples='
                    f'{state.stable_sample_count}/'
                    f'{self.stable_samples_required}'
                ),
            )
            return

        pose_ok, pose_reason = self._validate_pose_evidence(state, now)
        if (
            hold_age >= self.validation_min_sec
            and state.stable_sample_count >= self.stable_samples_required
            and map_ok
            and pose_ok
        ):
            self._begin_release(
                state,
                (
                    'automatic release after stable correction and '
                    f'valid local-map evidence ({map_reason}; '
                    f'{pose_reason})'
                ),
            )

    def _validate_map_evidence(
        self,
        state: RobotSafetyState,
    ) -> Tuple[bool, str]:
        current = state.map_evidence
        baseline = state.baseline_map
        failures: List[str] = []

        if self.require_fresh_map_after_correction:
            if not state.post_correction_map_seen:
                failures.append('no fresh post-correction map yet')

        if current.known_cells < self.minimum_valid_known_cells:
            failures.append(
                f'known cells {current.known_cells} '
                f'< {self.minimum_valid_known_cells}'
            )

        if baseline.known_cells > 0:
            known_ratio = current.known_cells / baseline.known_cells
            if known_ratio < self.minimum_known_retained_ratio:
                failures.append(
                    f'known-cell retention {known_ratio:.3f} '
                    f'< {self.minimum_known_retained_ratio:.3f}'
                )
        else:
            known_ratio = None

        if baseline.occupied_cells > 0:
            occupied_ratio = (
                current.occupied_cells / baseline.occupied_cells
            )
            if (
                occupied_ratio
                < self.minimum_occupied_retained_ratio
            ):
                failures.append(
                    f'occupied-cell retention {occupied_ratio:.3f} '
                    f'< {self.minimum_occupied_retained_ratio:.3f}'
                )
            if occupied_ratio > self.maximum_occupied_growth_ratio:
                failures.append(
                    f'occupied-cell growth {occupied_ratio:.3f} '
                    f'> {self.maximum_occupied_growth_ratio:.3f}'
                )
        else:
            occupied_ratio = None

        if (
            baseline.resolution > 0.0
            and current.resolution > 0.0
            and abs(current.resolution - baseline.resolution)
            > self.map_resolution_tolerance
        ):
            failures.append(
                f'map resolution changed from {baseline.resolution:.6f} '
                f'to {current.resolution:.6f}'
            )

        if failures:
            return False, '; '.join(failures)

        ratio_text = (
            f'known_retained={known_ratio:.3f}'
            if known_ratio is not None
            else 'known_retained=n/a'
        )
        occupied_text = (
            f'occupied_ratio={occupied_ratio:.3f}'
            if occupied_ratio is not None
            else 'occupied_ratio=n/a'
        )
        return (
            True,
            (
                f'fresh map accepted; known={current.known_cells}; '
                f'occupied={current.occupied_cells}; {ratio_text}; '
                f'{occupied_text}'
            ),
        )

    def _validate_pose_evidence(
        self,
        state: RobotSafetyState,
        now: float,
    ) -> Tuple[bool, str]:
        age = now - state.pose_received_time
        fresh = age <= self.pose_evidence_timeout_sec

        if not fresh:
            if self.require_pose_evidence:
                return False, f'no fresh SLAM pose; age={age:.2f}s'
            return True, 'pose evidence optional and currently stale'

        position_variance = state.pose_position_variance
        yaw_variance = state.pose_yaw_variance
        finite = (
            math.isfinite(position_variance)
            and math.isfinite(yaw_variance)
        )
        if not finite:
            if self.require_pose_evidence:
                return False, 'SLAM pose covariance is non-finite'
            return True, 'pose covariance unavailable but optional'

        if position_variance > self.maximum_position_variance:
            return (
                False,
                f'position variance {position_variance:.3f} '
                f'> {self.maximum_position_variance:.3f}',
            )
        if yaw_variance > self.maximum_yaw_variance:
            return (
                False,
                f'yaw variance {yaw_variance:.3f} '
                f'> {self.maximum_yaw_variance:.3f}',
            )

        return (
            True,
            (
                f'pose variance valid: position={position_variance:.3f}, '
                f'yaw={yaw_variance:.3f}'
            ),
        )

    def _hard_quarantine(
        self,
        state: RobotSafetyState,
        reason: str,
    ) -> None:
        state.mode = 'HARD_QUARANTINE'
        state.quarantined = True
        state.quarantine_reason = reason
        state.last_suspicious_time = self._now()
        state.stable_sample_count = 0
        state.pending_release_reason = ''

        self._publish_event({
            'source': 'slam_loop_safety_supervisor',
            'robot': state.robot,
            'quarantined': True,
            'reason': reason,
            'severity': 'hard_quarantine',
            'automatic_release_enabled': False,
            'translation_jump_m': round(
                state.translation_jump_m,
                6,
            ),
            'yaw_jump_rad': round(state.yaw_jump_rad, 6),
            'map_validation_reason': state.map_validation_reason,
            'latest_checkpoint': state.latest_checkpoint,
        })

        if (
            not state.slam_paused_by_supervisor
            and not state.pause_request_pending
        ):
            requested = self._request_pause_state(
                state,
                True,
                self._hard_pause_confirmed,
            )
            if not requested:
                self.get_logger().error(
                    f'{state.robot}: pause_new_measurements service is '
                    'not ready; coordinator and mapper quarantine remain '
                    'active.'
                )

        self.get_logger().error(
            '===================================================='
        )
        self.get_logger().error(
            f'SLAM SAFETY HARD QUARANTINE: {state.robot}'
        )
        self.get_logger().error(reason)
        self.get_logger().error(
            f'Map evidence: {state.map_validation_reason}'
        )
        self.get_logger().error(
            f'Last known-good checkpoint: '
            f'{state.latest_checkpoint or "none yet"}'
        )
        self.get_logger().error(
            'Robot navigation canceled and global-map updates from '
            'this robot are blocked.'
        )
        self.get_logger().error(
            '===================================================='
        )

    def _hard_pause_confirmed(self, state: RobotSafetyState) -> None:
        if state.mode != 'HARD_QUARANTINE':
            return
        self.get_logger().error(
            f'{state.robot}: Slam Toolbox measurements are paused.'
        )

    def _request_pause_state(
        self,
        state: RobotSafetyState,
        intended_paused: bool,
        on_success: Callable[[RobotSafetyState], None],
    ) -> bool:
        if state.pause_request_pending:
            return False

        if state.slam_paused_by_supervisor == intended_paused:
            on_success(state)
            return True

        client = self._pause_clients[state.robot]
        if not client.service_is_ready():
            return False

        state.pause_request_pending = True
        state.pause_request_intent = intended_paused
        future = client.call_async(Pause.Request())
        future.add_done_callback(
            partial(
                self._pause_result,
                state.robot,
                intended_paused,
                on_success,
            )
        )
        return True

    def _pause_result(
        self,
        robot: str,
        intended_paused: bool,
        on_success: Callable[[RobotSafetyState], None],
        future,
    ) -> None:
        with self._state_lock:
            state = self._states[robot]
            state.pause_request_pending = False
            state.pause_request_intent = None

            try:
                # Jazzy Pause.srv exposes only a boolean `status` field, and
                # deployed versions differ in whether it is interpreted as
                # the resulting pause state or a generic operation status.
                # A completed service call without an exception is therefore
                # the only portable success signal. This supervisor is the
                # sole owner of the toggle and records the intended state.
                future.result()
            except Exception as exc:
                self.get_logger().error(
                    f'{robot}: pause toggle service failed: {exc}'
                )
                return

            state.slam_paused_by_supervisor = intended_paused
            on_success(state)

    def _begin_release(
        self,
        state: RobotSafetyState,
        reason: str,
    ) -> None:
        if state.mode == 'RELEASING':
            return

        state.mode = 'RELEASING'
        state.pending_release_reason = reason

        requested = self._request_pause_state(
            state,
            False,
            self._finish_release,
        )
        if not requested:
            state.mode = 'HARD_QUARANTINE'
            state.pending_release_reason = ''
            state.quarantine_reason = (
                f'{state.quarantine_reason}; release failed because '
                'the Slam Toolbox pause toggle service was unavailable'
            )
            self.get_logger().error(
                f'{state.robot}: could not unpause Slam Toolbox; hard '
                'quarantine remains active.'
            )

    def _finish_release(self, state: RobotSafetyState) -> None:
        reason = (
            state.pending_release_reason
            or 'release after SLAM recovery'
        )
        automatic = reason.startswith('automatic')
        now = self._now()

        state.quarantined = False
        state.quarantine_reason = ''
        state.mode = 'NORMAL'
        state.pending_release_reason = ''
        state.last_transform = None
        state.last_sample_time = None
        state.last_suspicious_time = now
        state.detection_suppressed_until = now + (
            self.automatic_release_grace_sec
            if automatic
            else self.manual_release_grace_sec
        )
        state.translation_jump_m = 0.0
        state.yaw_jump_rad = 0.0
        state.maximum_translation_jump_m = 0.0
        state.maximum_yaw_jump_rad = 0.0
        state.stable_sample_count = 0
        state.unstable_sample_count = 0
        state.validation_started = -1.0e9
        state.post_correction_map_seen = False
        state.map_validation_ok = False
        state.map_validation_reason = 'normal monitoring'

        self._publish_event({
            'source': 'slam_loop_safety_supervisor',
            'robot': state.robot,
            'quarantined': False,
            'reason': reason,
            'automatic_release': automatic,
            'latest_checkpoint': state.latest_checkpoint,
        })

        self.get_logger().warning(
            f'{state.robot}: {reason}. A fresh transformed local map is '
            'now required before the fuser replaces the frozen layer.'
        )

    def _release_callback(
        self,
        robot: str,
        request,
        response,
    ):
        del request

        with self._state_lock:
            state = self._states[robot]

            if not state.quarantined:
                response.success = True
                response.message = f'{robot} is not quarantined.'
                return response

            if state.pause_request_pending:
                response.success = False
                response.message = (
                    f'{robot}: a Slam Toolbox pause toggle is already '
                    'in progress; retry after it completes.'
                )
                return response

            state.last_suspicious_time = self._now()
            self._begin_release(
                state,
                'manual release after operator-approved recovery',
            )

            if state.mode == 'HARD_QUARANTINE':
                response.success = False
                response.message = (
                    f'{robot}: release could not start because the Slam '
                    'Toolbox pause toggle service is unavailable.'
                )
                return response

            response.success = True
            if state.quarantined:
                response.message = (
                    f'{robot} release initiated; quarantine will clear '
                    'after Slam Toolbox confirms its state.'
                )
            else:
                response.message = (
                    f'{robot} quarantine released.'
                )
            self.get_logger().warning(response.message)
            return response

    def _publish_event(self, payload: dict) -> None:
        message = String()
        message.data = json.dumps(payload, separators=(',', ':'))
        self._quarantine_pub.publish(message)

    def _checkpoint_tick(self) -> None:
        now = self._now()

        for state in self._states.values():
            if state.quarantined or state.mode != 'NORMAL':
                continue
            if state.last_transform is None:
                continue
            if (
                now - state.last_suspicious_time
                < self.checkpoint_stability_sec
            ):
                continue
            if (
                now - state.last_checkpoint_time
                < self.checkpoint_interval_sec
            ):
                continue
            if (
                state.checkpoint_future is not None
                and not state.checkpoint_future.done()
            ):
                continue

            client = self._serialize_clients[state.robot]
            if not client.service_is_ready():
                continue

            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            robot_dir = Path(self.checkpoint_directory) / state.robot
            robot_dir.mkdir(parents=True, exist_ok=True)
            filename = str(robot_dir / f'posegraph_{timestamp}')

            request = SerializePoseGraph.Request()
            request.filename = filename
            future = client.call_async(request)
            state.checkpoint_future = future
            state.last_checkpoint_time = now
            future.add_done_callback(
                partial(
                    self._checkpoint_result,
                    state.robot,
                    filename,
                )
            )

    def _checkpoint_result(
        self,
        robot: str,
        filename: str,
        future,
    ) -> None:
        state = self._states[robot]
        state.checkpoint_future = None

        try:
            response = future.result()
            result = int(response.result)
        except Exception as exc:
            self.get_logger().warning(
                f'{robot}: pose-graph checkpoint failed: {exc}'
            )
            return

        if result != 0:
            self.get_logger().warning(
                f'{robot}: pose-graph checkpoint returned result={result}.'
            )
            return

        state.latest_checkpoint = filename
        self.get_logger().info(
            f'{robot}: known-good pose graph serialized: {filename}'
        )
        self._prune_checkpoints(robot)

    def _prune_checkpoints(self, robot: str) -> None:
        robot_dir = Path(self.checkpoint_directory) / robot
        bases = sorted(
            {
                path.with_suffix('')
                for path in robot_dir.glob('posegraph_*.*')
            },
            key=lambda item: item.name,
        )
        excess = max(0, len(bases) - self.checkpoint_keep_per_robot)
        for base in bases[:excess]:
            for suffix in ('.posegraph', '.data'):
                candidate = Path(str(base) + suffix)
                try:
                    candidate.unlink()
                except FileNotFoundError:
                    pass

    def _publish_status(self) -> None:
        with self._state_lock:
            modes = {state.mode for state in self._states.values()}
            if 'HARD_QUARANTINE' in modes:
                overall_state = 'HARD_QUARANTINE_ACTIVE'
            elif (
                'VALIDATING_CORRECTION' in modes
                or 'RELEASING' in modes
            ):
                overall_state = 'CORRECTION_VALIDATION_ACTIVE'
            else:
                overall_state = 'MONITORING'

            now = self._now()
            payload = {
                'state': overall_state,
                'validator_mode': 'tf_stability_plus_local_map_evidence',
                'loop_event_interfaces_available': False,
                'translation_jump_threshold_m': (
                    self.translation_jump_threshold_m
                ),
                'yaw_jump_threshold_rad': self.yaw_jump_threshold_rad,
                'catastrophic_translation_m': (
                    self.catastrophic_translation_m
                ),
                'catastrophic_yaw_rad': self.catastrophic_yaw_rad,
                'validation_min_sec': self.validation_min_sec,
                'validation_timeout_sec': self.validation_timeout_sec,
                'stable_samples_required': self.stable_samples_required,
                'checkpoint_directory': self.checkpoint_directory,
                'robots': {},
            }

            for state in self._states.values():
                pose_age = now - state.pose_received_time
                map_age = now - state.map_evidence.received_time
                graph_age = now - state.graph_received_time

                payload['robots'][state.robot] = {
                    'mode': state.mode,
                    'quarantined': state.quarantined,
                    'slam_paused_by_supervisor': (
                        state.slam_paused_by_supervisor
                    ),
                    'pause_request_pending': (
                        state.pause_request_pending
                    ),
                    'pause_request_intent': (
                        state.pause_request_intent
                    ),
                    'reason': state.quarantine_reason or None,
                    'last_translation_jump_m': round(
                        state.translation_jump_m,
                        6,
                    ),
                    'last_yaw_jump_rad': round(
                        state.yaw_jump_rad,
                        6,
                    ),
                    'maximum_translation_jump_m': round(
                        state.maximum_translation_jump_m,
                        6,
                    ),
                    'maximum_yaw_jump_rad': round(
                        state.maximum_yaw_jump_rad,
                        6,
                    ),
                    'validation_age_sec': (
                        round(now - state.validation_started, 3)
                        if state.mode == 'VALIDATING_CORRECTION'
                        else None
                    ),
                    'stable_sample_count': state.stable_sample_count,
                    'unstable_sample_count': state.unstable_sample_count,
                    'correction_count_in_window': (
                        state.correction_count_in_window
                    ),
                    'detection_suppressed_sec': max(
                        0.0,
                        round(state.detection_suppressed_until - now, 3),
                    ),
                    'map_topic': state.map_topic,
                    'map_age_sec': (
                        round(map_age, 3)
                        if state.map_evidence.message_count > 0
                        else None
                    ),
                    'map_message_count': (
                        state.map_evidence.message_count
                    ),
                    'map_known_cells': state.map_evidence.known_cells,
                    'map_occupied_cells': (
                        state.map_evidence.occupied_cells
                    ),
                    'baseline_known_cells': (
                        state.baseline_map.known_cells
                    ),
                    'baseline_occupied_cells': (
                        state.baseline_map.occupied_cells
                    ),
                    'post_correction_map_seen': (
                        state.post_correction_map_seen
                    ),
                    'map_validation_ok': state.map_validation_ok,
                    'map_validation_reason': (
                        state.map_validation_reason
                    ),
                    'pose_age_sec': (
                        round(pose_age, 3)
                        if state.pose_received_time > -1.0e8
                        else None
                    ),
                    'pose_position_variance': (
                        round(state.pose_position_variance, 6)
                        if math.isfinite(state.pose_position_variance)
                        else None
                    ),
                    'pose_yaw_variance': (
                        round(state.pose_yaw_variance, 6)
                        if math.isfinite(state.pose_yaw_variance)
                        else None
                    ),
                    'graph_age_sec': (
                        round(graph_age, 3)
                        if state.graph_message_count > 0
                        else None
                    ),
                    'graph_message_count': state.graph_message_count,
                    'graph_marker_count': state.graph_marker_count,
                    'graph_point_count': state.graph_point_count,
                    'post_correction_graph_seen': (
                        state.post_correction_graph_seen
                    ),
                    'latest_checkpoint': state.latest_checkpoint,
                    'transform_available': (
                        state.last_transform is not None
                    ),
                }

        message = String()
        message.data = json.dumps(payload, separators=(',', ':'))
        self._status_pub.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SlamLoopSafetySupervisor()
    executor = MultiThreadedExecutor(num_threads=4)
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
