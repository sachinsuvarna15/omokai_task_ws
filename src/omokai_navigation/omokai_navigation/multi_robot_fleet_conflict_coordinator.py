#!/usr/bin/env python3

"""Phase-1 real-world fleet state and conflict monitor.

Current position and heading come from TF in the common map frame.
AMCL is used for covariance / localization confidence only.

Inputs:
  TF: map -> robot base frame
  AMCL pose covariance
  wheel odometry
  Nav2 global plan
  navigation and localization status

Gazebo ground-truth topics are never subscribed.

This phase is MONITOR_ONLY. It predicts conflicts and suggests right-of-way,
but never pauses, resumes, slows, or stops a robot.
"""

import json
import math
import time

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import rclpy

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


ACTIVE_NAVIGATION_STATES = {
    'SENDING',
    'REPLACING',
    'PLANNING',
    'REPLANNING',
    'RESUMING',
    'ESCAPE_RETRY',
    'NAVIGATING',
    'ESCAPE_ALIGNING',
}


@dataclass
class RobotRuntime:
    amcl_pose: Optional[PoseWithCovarianceStamped] = None
    amcl_wall: Optional[float] = None

    odom: Optional[Odometry] = None
    odom_wall: Optional[float] = None

    plan: Optional[Path] = None
    plan_wall: Optional[float] = None

    navigation_state: str = 'UNKNOWN'
    localization_state: str = 'UNKNOWN'
    localization_ready: bool = False


@dataclass
class PairMemory:
    active: bool = False
    priority_robot: str = ''
    generation: int = 0


class MultiRobotFleetConflictCoordinator(Node):

    def __init__(self) -> None:
        super().__init__('multi_robot_fleet_conflict_coordinator')

        self.declare_parameter(
            'robot_ids',
            ['robot_1', 'robot_2', 'robot_3'],
        )
        self.declare_parameter(
            'base_frames',
            [
                'base_footprint',
                'omokai_tb3_rgbd1/base_footprint',
                'omokai_tb3_rgbd2/base_footprint',
            ],
        )
        self.declare_parameter(
            'amcl_pose_topics',
            [
                '/robot_1/amcl_pose',
                '/omokai_tb3_rgbd1/amcl_pose',
                '/omokai_tb3_rgbd2/amcl_pose',
            ],
        )
        self.declare_parameter(
            'odom_topics',
            [
                '/odom',
                '/omokai_tb3_rgbd1/odom',
                '/omokai_tb3_rgbd2/odom',
            ],
        )
        self.declare_parameter(
            'plan_topics',
            [
                '/robot_1/plan',
                '/omokai_tb3_rgbd1/plan',
                '/omokai_tb3_rgbd2/plan',
            ],
        )
        self.declare_parameter(
            'navigation_status_topics',
            [
                '/omokai/navigation/robot_1/status',
                '/omokai/navigation/robot_2/status',
                '/omokai/navigation/robot_3/status',
            ],
        )
        self.declare_parameter(
            'localization_state_topics',
            [
                '/omokai/robot_1/localization/state',
                '/omokai/robot_2/localization/state',
                '/omokai/robot_3/localization/state',
            ],
        )
        self.declare_parameter(
            'localization_ready_topics',
            [
                '/omokai/robot_1/localization/ready',
                '/omokai/robot_2/localization/ready',
                '/omokai/robot_3/localization/ready',
            ],
        )

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('publish_rate_hz', 5.0)
        self.declare_parameter('prediction_horizon_sec', 4.0)

        # Kept with the existing launch parameter name. It now applies to
        # the live TF pose, not to event-driven /amcl_pose messages.
        self.declare_parameter('pose_stale_timeout_sec', 2.0)
        self.declare_parameter('odom_stale_timeout_sec', 0.75)
        self.declare_parameter('plan_stale_timeout_sec', 3.0)

        self.declare_parameter('robot_radius_m', 0.18)
        self.declare_parameter('base_separation_margin_m', 0.24)
        self.declare_parameter('warning_margin_m', 0.35)
        self.declare_parameter('release_margin_m', 0.20)
        self.declare_parameter('emergency_extra_margin_m', 0.08)

        self.declare_parameter('uncertainty_scale', 2.0)
        self.declare_parameter('maximum_used_stddev_m', 0.45)
        self.declare_parameter('maximum_valid_stddev_m', 0.60)
        self.declare_parameter('stationary_speed_mps', 0.035)

        self.robot_ids = self._string_list('robot_ids')
        self.base_frames = self._string_list('base_frames')
        self.amcl_topics = self._string_list('amcl_pose_topics')
        self.odom_topics = self._string_list('odom_topics')
        self.plan_topics = self._string_list('plan_topics')
        self.navigation_topics = self._string_list(
            'navigation_status_topics'
        )
        self.localization_state_topics = self._string_list(
            'localization_state_topics'
        )
        self.localization_ready_topics = self._string_list(
            'localization_ready_topics'
        )

        self.map_frame = str(
            self.get_parameter('map_frame').value
        ).strip() or 'map'

        if len(self.robot_ids) < 2:
            raise RuntimeError('At least two robots are required.')

        if len(set(self.robot_ids)) != len(self.robot_ids):
            raise RuntimeError('robot_ids must be unique.')

        for name, values in {
            'base_frames': self.base_frames,
            'amcl_pose_topics': self.amcl_topics,
            'odom_topics': self.odom_topics,
            'plan_topics': self.plan_topics,
            'navigation_status_topics': self.navigation_topics,
            'localization_state_topics':
                self.localization_state_topics,
            'localization_ready_topics':
                self.localization_ready_topics,
        }.items():
            if len(values) != len(self.robot_ids):
                raise RuntimeError(
                    f'{name} must contain '
                    f'{len(self.robot_ids)} entries.'
                )

        self.robot_base_frames = dict(
            zip(self.robot_ids, self.base_frames)
        )

        self.publish_rate_hz = max(
            1.0,
            float(self.get_parameter('publish_rate_hz').value),
        )
        self.prediction_horizon_sec = max(
            0.5,
            float(
                self.get_parameter(
                    'prediction_horizon_sec'
                ).value
            ),
        )

        # Minimum 2 s avoids false invalidation from scheduling jitter while
        # still rejecting a genuinely stale map->base transform.
        self.pose_stale_timeout_sec = max(
            2.0,
            float(
                self.get_parameter(
                    'pose_stale_timeout_sec'
                ).value
            ),
        )
        self.odom_stale_timeout_sec = max(
            0.10,
            float(
                self.get_parameter(
                    'odom_stale_timeout_sec'
                ).value
            ),
        )
        self.plan_stale_timeout_sec = max(
            0.20,
            float(
                self.get_parameter(
                    'plan_stale_timeout_sec'
                ).value
            ),
        )

        self.robot_radius_m = max(
            0.05,
            float(self.get_parameter('robot_radius_m').value),
        )
        self.base_separation_margin_m = max(
            0.0,
            float(
                self.get_parameter(
                    'base_separation_margin_m'
                ).value
            ),
        )
        self.warning_margin_m = max(
            0.05,
            float(self.get_parameter('warning_margin_m').value),
        )
        self.release_margin_m = max(
            0.05,
            float(self.get_parameter('release_margin_m').value),
        )
        self.emergency_extra_margin_m = max(
            0.0,
            float(
                self.get_parameter(
                    'emergency_extra_margin_m'
                ).value
            ),
        )
        self.uncertainty_scale = max(
            0.0,
            float(self.get_parameter('uncertainty_scale').value),
        )
        self.maximum_used_stddev_m = max(
            0.01,
            float(
                self.get_parameter(
                    'maximum_used_stddev_m'
                ).value
            ),
        )
        self.maximum_valid_stddev_m = max(
            self.maximum_used_stddev_m,
            float(
                self.get_parameter(
                    'maximum_valid_stddev_m'
                ).value
            ),
        )
        self.stationary_speed_mps = max(
            0.0,
            float(
                self.get_parameter(
                    'stationary_speed_mps'
                ).value
            ),
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

        self.runtime: Dict[str, RobotRuntime] = {
            robot_id: RobotRuntime()
            for robot_id in self.robot_ids
        }
        self.pair_memory: Dict[
            Tuple[str, str],
            PairMemory,
        ] = {}
        self.last_pair_signature: Dict[
            Tuple[str, str],
            str,
        ] = {}

        self.state_publishers = {
            robot_id: self.create_publisher(
                String,
                f'/omokai/fleet/{robot_id}/state',
                retained_qos,
            )
            for robot_id in self.robot_ids
        }
        self.yield_publishers = {
            robot_id: self.create_publisher(
                Bool,
                f'/omokai/fleet/{robot_id}/yield',
                retained_qos,
            )
            for robot_id in self.robot_ids
        }
        self.yield_reason_publishers = {
            robot_id: self.create_publisher(
                String,
                f'/omokai/fleet/{robot_id}/yield_reason',
                retained_qos,
            )
            for robot_id in self.robot_ids
        }
        self.conflicts_publisher = self.create_publisher(
            String,
            '/omokai/fleet/conflicts',
            retained_qos,
        )
        self.status_publisher = self.create_publisher(
            String,
            '/omokai/fleet/status',
            retained_qos,
        )

        self.fleet_subscriptions = []

        for index, robot_id in enumerate(self.robot_ids):
            self.fleet_subscriptions.extend([
                self.create_subscription(
                    PoseWithCovarianceStamped,
                    self.amcl_topics[index],
                    lambda message, rid=robot_id:
                    self._amcl_callback(rid, message),
                    sensor_qos,
                ),
                self.create_subscription(
                    Odometry,
                    self.odom_topics[index],
                    lambda message, rid=robot_id:
                    self._odom_callback(rid, message),
                    sensor_qos,
                ),
                self.create_subscription(
                    Path,
                    self.plan_topics[index],
                    lambda message, rid=robot_id:
                    self._plan_callback(rid, message),
                    sensor_qos,
                ),
                self.create_subscription(
                    String,
                    self.navigation_topics[index],
                    lambda message, rid=robot_id:
                    self._navigation_callback(rid, message),
                    retained_qos,
                ),
                self.create_subscription(
                    String,
                    self.localization_state_topics[index],
                    lambda message, rid=robot_id:
                    self._localization_state_callback(
                        rid,
                        message,
                    ),
                    retained_qos,
                ),
                self.create_subscription(
                    Bool,
                    self.localization_ready_topics[index],
                    lambda message, rid=robot_id:
                    self._localization_ready_callback(
                        rid,
                        message,
                    ),
                    retained_qos,
                ),
            ])

        self.timer = self.create_timer(
            1.0 / self.publish_rate_hz,
            self._evaluate_and_publish,
        )

        self.get_logger().info(
            'Fleet Conflict Coordinator Phase 1 started | '
            'MODE=MONITOR_ONLY | '
            'pose=TF(map->base) | confidence=AMCL covariance | '
            'prediction=ODOM | path=Nav2 plan | '
            'Gazebo ground-truth subscriptions=NONE'
        )

    def _string_list(self, name: str) -> List[str]:
        return [
            str(value).strip()
            for value in self.get_parameter(name).value
        ]

    @staticmethod
    def _age(
        received_wall: Optional[float],
        now_wall: float,
    ) -> float:
        if received_wall is None:
            return math.inf
        return max(0.0, now_wall - received_wall)

    @staticmethod
    def _yaw(quaternion) -> float:
        siny_cosp = 2.0 * (
            float(quaternion.w) * float(quaternion.z)
            + float(quaternion.x) * float(quaternion.y)
        )
        cosy_cosp = 1.0 - 2.0 * (
            float(quaternion.y) * float(quaternion.y)
            + float(quaternion.z) * float(quaternion.z)
        )
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _safe_number(value: float) -> Optional[float]:
        if not math.isfinite(value):
            return None
        return round(float(value), 4)

    def _amcl_callback(
        self,
        robot_id: str,
        message: PoseWithCovarianceStamped,
    ) -> None:
        self.runtime[robot_id].amcl_pose = message
        self.runtime[robot_id].amcl_wall = time.monotonic()

    def _odom_callback(
        self,
        robot_id: str,
        message: Odometry,
    ) -> None:
        self.runtime[robot_id].odom = message
        self.runtime[robot_id].odom_wall = time.monotonic()

    def _plan_callback(
        self,
        robot_id: str,
        message: Path,
    ) -> None:
        self.runtime[robot_id].plan = message
        self.runtime[robot_id].plan_wall = time.monotonic()

    def _navigation_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        self.runtime[robot_id].navigation_state = (
            str(message.data)
            .split('|', 1)[0]
            .strip()
            .upper()
            or 'UNKNOWN'
        )

    def _localization_state_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        self.runtime[robot_id].localization_state = (
            str(message.data).strip().upper() or 'UNKNOWN'
        )

    def _localization_ready_callback(
        self,
        robot_id: str,
        message: Bool,
    ) -> None:
        self.runtime[robot_id].localization_ready = bool(
            message.data
        )

    def _amcl_stddev(self, runtime: RobotRuntime) -> float:
        if runtime.amcl_pose is None:
            return math.inf

        covariance = runtime.amcl_pose.pose.covariance

        return math.sqrt(
            max(
                0.0,
                float(covariance[0]),
                float(covariance[7]),
            )
        )

    def _tf_pose(self, robot_id: str) -> dict:
        base_frame = self.robot_base_frames[robot_id]

        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                base_frame,
                Time(),
            )
        except TransformException as error:
            return {
                'valid': False,
                'x': math.nan,
                'y': math.nan,
                'yaw': math.nan,
                'age_sec': math.inf,
                'reason': str(error),
            }

        translation = transform.transform.translation
        rotation = transform.transform.rotation

        stamp_ns = (
            int(transform.header.stamp.sec) * 1_000_000_000
            + int(transform.header.stamp.nanosec)
        )
        now_ns = self.get_clock().now().nanoseconds

        if stamp_ns > 0:
            age_sec = max(
                0.0,
                float(now_ns - stamp_ns) / 1.0e9,
            )
        else:
            age_sec = 0.0

        return {
            'valid': (
                str(transform.header.frame_id).strip()
                == self.map_frame
                and age_sec <= self.pose_stale_timeout_sec
            ),
            'x': float(translation.x),
            'y': float(translation.y),
            'yaw': self._yaw(rotation),
            'age_sec': age_sec,
            'reason': (
                'fresh TF'
                if age_sec <= self.pose_stale_timeout_sec
                else (
                    f'TF stale: {age_sec:.3f}s > '
                    f'{self.pose_stale_timeout_sec:.3f}s'
                )
            ),
        }

    def _snapshot(
        self,
        robot_id: str,
        now_wall: float,
    ) -> dict:
        runtime = self.runtime[robot_id]

        amcl_age = self._age(runtime.amcl_wall, now_wall)
        odom_age = self._age(runtime.odom_wall, now_wall)
        plan_age = self._age(runtime.plan_wall, now_wall)

        stddev = self._amcl_stddev(runtime)
        tf_pose = self._tf_pose(robot_id)

        covariance_valid = (
            runtime.amcl_pose is not None
            and str(
                runtime.amcl_pose.header.frame_id
            ).strip() == self.map_frame
            and math.isfinite(stddev)
            and stddev <= self.maximum_valid_stddev_m
        )

        invalid_reasons: List[str] = []

        if not tf_pose['valid']:
            invalid_reasons.append(tf_pose['reason'])

        if not runtime.localization_ready:
            invalid_reasons.append('localization_ready=false')

        if runtime.amcl_pose is None:
            invalid_reasons.append('no AMCL covariance received')
        elif not covariance_valid:
            invalid_reasons.append(
                'AMCL covariance invalid, outside map frame, '
                'or above configured limit'
            )

        pose_valid = (
            tf_pose['valid']
            and runtime.localization_ready
            and covariance_valid
        )

        odom_valid = (
            runtime.odom is not None
            and odom_age <= self.odom_stale_timeout_sec
        )
        plan_valid = (
            runtime.plan is not None
            and plan_age <= self.plan_stale_timeout_sec
            and len(runtime.plan.poses) >= 2
        )

        map_vx = 0.0
        map_vy = 0.0

        if (
            odom_valid
            and math.isfinite(tf_pose['yaw'])
        ):
            twist = runtime.odom.twist.twist
            body_vx = float(twist.linear.x)
            body_vy = float(twist.linear.y)

            cosine = math.cos(tf_pose['yaw'])
            sine = math.sin(tf_pose['yaw'])

            map_vx = cosine * body_vx - sine * body_vy
            map_vy = sine * body_vx + cosine * body_vy

        return {
            'runtime': runtime,
            'pose_source': 'TF',
            'pose_age': tf_pose['age_sec'],
            'amcl_age': amcl_age,
            'odom_age': odom_age,
            'plan_age': plan_age,
            'stddev': stddev,
            'used_stddev': min(
                self.maximum_used_stddev_m,
                (
                    stddev
                    if math.isfinite(stddev)
                    else self.maximum_used_stddev_m
                ),
            ),
            'pose_valid': pose_valid,
            'covariance_valid': covariance_valid,
            'odom_valid': odom_valid,
            'plan_valid': plan_valid,
            'invalid_reasons': invalid_reasons,
            'x': tf_pose['x'],
            'y': tf_pose['y'],
            'yaw': tf_pose['yaw'],
            'vx': map_vx,
            'vy': map_vy,
            'speed': math.hypot(map_vx, map_vy),
        }

    def _choose_priority(
        self,
        robot_a: str,
        robot_b: str,
        state_a: dict,
        state_b: dict,
        memory: PairMemory,
    ) -> str:
        a_stationary = (
            state_a['speed'] <= self.stationary_speed_mps
        )
        b_stationary = (
            state_b['speed'] <= self.stationary_speed_mps
        )

        if a_stationary != b_stationary:
            # A stationary robot is treated as an obstacle with right of way.
            return robot_a if a_stationary else robot_b

        a_active = (
            state_a['runtime'].navigation_state
            in ACTIVE_NAVIGATION_STATES
        )
        b_active = (
            state_b['runtime'].navigation_state
            in ACTIVE_NAVIGATION_STATES
        )

        if a_active != b_active:
            # An inactive/parked robot cannot practically yield.
            return robot_a if not a_active else robot_b

        ordered = (robot_a, robot_b)
        return ordered[memory.generation % 2]

    def _pair_conflict(
        self,
        robot_a: str,
        robot_b: str,
        state_a: dict,
        state_b: dict,
    ) -> dict:
        pair = tuple(sorted((robot_a, robot_b)))
        memory = self.pair_memory.setdefault(
            pair,
            PairMemory(),
        )

        if (
            not state_a['pose_valid']
            or not state_b['pose_valid']
        ):
            memory.active = False
            memory.priority_robot = ''

            reasons = []

            if not state_a['pose_valid']:
                reasons.append(
                    f'{robot_a}: '
                    + ', '.join(state_a['invalid_reasons'])
                )

            if not state_b['pose_valid']:
                reasons.append(
                    f'{robot_b}: '
                    + ', '.join(state_b['invalid_reasons'])
                )

            return {
                'robot_a': robot_a,
                'robot_b': robot_b,
                'severity': 'UNAVAILABLE',
                'current_distance_m': None,
                'predicted_min_distance_m': None,
                'time_to_min_distance_sec': None,
                'required_separation_m': None,
                'priority_robot': '',
                'suggested_yield_robot': '',
                'enforced': False,
                'reason': '; '.join(reasons),
            }

        dx = state_b['x'] - state_a['x']
        dy = state_b['y'] - state_a['y']
        current_distance = math.hypot(dx, dy)

        relative_vx = state_b['vx'] - state_a['vx']
        relative_vy = state_b['vy'] - state_a['vy']
        relative_speed_sq = (
            relative_vx * relative_vx
            + relative_vy * relative_vy
        )

        time_to_minimum = 0.0

        if (
            state_a['odom_valid']
            and state_b['odom_valid']
            and relative_speed_sq > 1.0e-6
        ):
            time_to_minimum = -(
                dx * relative_vx + dy * relative_vy
            ) / relative_speed_sq

            time_to_minimum = max(
                0.0,
                min(
                    self.prediction_horizon_sec,
                    time_to_minimum,
                ),
            )

        predicted_distance = math.hypot(
            dx + relative_vx * time_to_minimum,
            dy + relative_vy * time_to_minimum,
        )

        required_separation = (
            2.0 * self.robot_radius_m
            + self.base_separation_margin_m
            + self.uncertainty_scale
            * (
                state_a['used_stddev']
                + state_b['used_stddev']
            )
        )
        warning_distance = (
            required_separation + self.warning_margin_m
        )
        release_distance = (
            required_separation + self.release_margin_m
        )
        emergency_distance = (
            2.0 * self.robot_radius_m
            + self.emergency_extra_margin_m
        )

        approaching = (
            dx * relative_vx + dy * relative_vy
        ) < 0.0

        conflict_required = (
            current_distance <= required_separation
            or (
                approaching
                and time_to_minimum > 0.0
                and predicted_distance <= required_separation
            )
        )

        if memory.active:
            conflict_required = not (
                current_distance > release_distance
                and predicted_distance > release_distance
            )

        if conflict_required and not memory.active:
            memory.active = True
            memory.generation += 1
            memory.priority_robot = self._choose_priority(
                robot_a,
                robot_b,
                state_a,
                state_b,
                memory,
            )
        elif not conflict_required:
            memory.active = False
            memory.priority_robot = ''

        if current_distance <= emergency_distance:
            severity = 'EMERGENCY'
        elif memory.active:
            severity = 'YIELD_REQUIRED'
        elif (
            current_distance <= warning_distance
            or (
                approaching
                and predicted_distance <= warning_distance
            )
        ):
            severity = 'WARNING'
        else:
            severity = 'CLEAR'

        priority_robot = (
            memory.priority_robot
            if memory.active
            else ''
        )
        suggested_yield_robot = ''

        if priority_robot:
            suggested_yield_robot = (
                robot_b
                if priority_robot == robot_a
                else robot_a
            )

        result = {
            'robot_a': robot_a,
            'robot_b': robot_b,
            'severity': severity,
            'current_distance_m':
                round(current_distance, 4),
            'predicted_min_distance_m':
                round(predicted_distance, 4),
            'time_to_min_distance_sec':
                round(time_to_minimum, 4),
            'required_separation_m':
                round(required_separation, 4),
            'priority_robot': priority_robot,
            'suggested_yield_robot':
                suggested_yield_robot,
            'enforced': False,
            'reason': (
                'Monitor-only prediction from current shared-map '
                'TF poses, AMCL covariance, and map-frame velocity.'
            ),
        }

        signature = (
            f'{severity}|{priority_robot}|'
            f'{suggested_yield_robot}'
        )

        if self.last_pair_signature.get(pair) != signature:
            self.last_pair_signature[pair] = signature

            text = (
                f'FLEET PAIR {robot_a}<->{robot_b} | '
                f'{severity} | '
                f'current={current_distance:.3f} m | '
                f'predicted={predicted_distance:.3f} m in '
                f'{time_to_minimum:.2f} s | '
                f'required={required_separation:.3f} m'
            )

            if severity in {
                'EMERGENCY',
                'YIELD_REQUIRED',
            }:
                self.get_logger().warning(
                    text
                    + f' | priority={priority_robot} | '
                    + (
                        'suggested_yield='
                        f'{suggested_yield_robot}'
                    )
                )
            else:
                self.get_logger().info(text)

        return result

    def _evaluate_and_publish(self) -> None:
        now_wall = time.monotonic()

        snapshots = {
            robot_id: self._snapshot(
                robot_id,
                now_wall,
            )
            for robot_id in self.robot_ids
        }

        for robot_id, snapshot in snapshots.items():
            runtime: RobotRuntime = snapshot['runtime']

            state = {
                'schema': 'omokai.fleet.robot_state.v2',
                'mode': 'MONITOR_ONLY',
                'robot_id': robot_id,
                'frame_id': self.map_frame,
                'base_frame':
                    self.robot_base_frames[robot_id],
                'pose': {
                    'source': snapshot['pose_source'],
                    'valid': snapshot['pose_valid'],
                    'x': self._safe_number(snapshot['x']),
                    'y': self._safe_number(snapshot['y']),
                    'yaw':
                        self._safe_number(snapshot['yaw']),
                    'tf_age_sec':
                        self._safe_number(
                            snapshot['pose_age']
                        ),
                    'invalid_reasons':
                        snapshot['invalid_reasons'],
                },
                'localization_confidence': {
                    'source': 'AMCL_COVARIANCE',
                    'valid':
                        snapshot['covariance_valid'],
                    'stddev_m':
                        self._safe_number(
                            snapshot['stddev']
                        ),
                    'last_amcl_receipt_age_sec':
                        self._safe_number(
                            snapshot['amcl_age']
                        ),
                    'localization_ready':
                        runtime.localization_ready,
                    'localization_state':
                        runtime.localization_state,
                },
                'velocity_map': {
                    'valid': snapshot['odom_valid'],
                    'vx': round(snapshot['vx'], 4),
                    'vy': round(snapshot['vy'], 4),
                    'speed':
                        round(snapshot['speed'], 4),
                    'age_sec':
                        self._safe_number(
                            snapshot['odom_age']
                        ),
                },
                'plan': {
                    'valid': snapshot['plan_valid'],
                    'pose_count': (
                        len(runtime.plan.poses)
                        if runtime.plan is not None
                        else 0
                    ),
                    'age_sec':
                        self._safe_number(
                            snapshot['plan_age']
                        ),
                },
                'navigation_state':
                    runtime.navigation_state,
            }

            message = String()
            message.data = json.dumps(
                state,
                separators=(',', ':'),
                sort_keys=True,
            )
            self.state_publishers[robot_id].publish(message)

        conflicts = []
        yield_suggestions: Dict[str, List[str]] = {
            robot_id: []
            for robot_id in self.robot_ids
        }

        for index, robot_a in enumerate(self.robot_ids):
            for robot_b in self.robot_ids[index + 1:]:
                conflict = self._pair_conflict(
                    robot_a,
                    robot_b,
                    snapshots[robot_a],
                    snapshots[robot_b],
                )
                conflicts.append(conflict)

                if (
                    conflict['severity']
                    in {'YIELD_REQUIRED', 'EMERGENCY'}
                    and conflict['suggested_yield_robot']
                ):
                    yield_suggestions[
                        conflict['suggested_yield_robot']
                    ].append(
                        f'{robot_a}<->{robot_b}:'
                        f'{conflict["severity"]}'
                    )

        conflict_message = String()
        conflict_message.data = json.dumps(
            {
                'schema': 'omokai.fleet.conflicts.v2',
                'mode': 'MONITOR_ONLY',
                'frame_id': self.map_frame,
                'conflicts': conflicts,
            },
            separators=(',', ':'),
            sort_keys=True,
        )
        self.conflicts_publisher.publish(conflict_message)

        for robot_id in self.robot_ids:
            # Phase 1 never enforces movement changes.
            yield_message = Bool()
            yield_message.data = False
            self.yield_publishers[robot_id].publish(
                yield_message
            )

            reason_message = String()

            if yield_suggestions[robot_id]:
                reason_message.data = (
                    'MONITOR_ONLY suggestion: '
                    + ', '.join(
                        yield_suggestions[robot_id]
                    )
                )
            else:
                reason_message.data = (
                    'MONITOR_ONLY: no yield suggestion'
                )

            self.yield_reason_publishers[robot_id].publish(
                reason_message
            )

        valid_count = sum(
            1
            for state in snapshots.values()
            if state['pose_valid']
        )
        active_count = sum(
            1
            for conflict in conflicts
            if conflict['severity']
            in {'YIELD_REQUIRED', 'EMERGENCY'}
        )
        warning_count = sum(
            1
            for conflict in conflicts
            if conflict['severity'] == 'WARNING'
        )

        status = String()
        status.data = (
            'MODE=MONITOR_ONLY'
            ' | pose_source=TF'
            f' | valid_poses={valid_count}/'
            f'{len(self.robot_ids)}'
            f' | active_conflicts={active_count}'
            f' | warnings={warning_count}'
        )
        self.status_publisher.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MultiRobotFleetConflictCoordinator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
