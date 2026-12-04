#!/usr/bin/env python3

import json
import math
import statistics
import threading
import time

from collections import deque
from dataclasses import dataclass, field
from typing import Any, Deque, Dict, List, Optional, Tuple

import rclpy

from geometry_msgs.msg import Pose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


NAVIGATION_ACTIVE_STATES = {
    'SENDING',
    'REPLACING',
    'PLANNING',
    'REPLANNING',
    'RESUMING',
    'NAVIGATING',
    'ESCAPE_CHECK',
    'ESCAPING',
    'ESCAPE_PLANNING',
    'ESCAPE_ALIGNING',
    'ESCAPE_RETRY',
}

ROUTE_RUNNING_STATES = {
    'RUNNING',
    'SENDING',
    'WAITING_ROUTER',
    'WAITING_WAYPOINT',
}

LOCALIZATION_READY_STATES = {
    'IDLE',
    'LOCALIZATION_READY',
}

RECOVERY_STATES = {
    'HARD_STOPPING',
    'WAITING_RESET_AREA',
    'WAITING_SET_POSE_SERVICE',
    'RESETTING',
    'RESET_PULSE_WAIT',
    'SETTLING',
    'WAITING_LOCALIZATION_SERVICE',
    'RELOCALIZING',
    'WAITING_COSTMAP_SERVICES',
    'CLEARING_COSTMAPS',
    'WAITING_ROUTE_RESUME',
    'RESUMING_ROUTE',
}


@dataclass(frozen=True)
class PoseSnapshot:
    wall_time: float
    x: float
    y: float
    z: float
    yaw: float


@dataclass(frozen=True)
class RobotConfig:
    robot_id: str
    model_name: str

    ground_truth_topic: str
    odom_topic: str
    navigation_status_topic: str
    route_status_topic: str

    localization_ready_topic: str
    localization_state_topic: str
    localization_service: str

    route_pause_service: str
    route_resume_service: str

    local_costmap_clear_service: str
    global_costmap_clear_service: str

    home_x: float
    home_y: float
    home_z: float
    home_yaw: float


@dataclass
class RobotContext:
    config: RobotConfig

    state: str = 'WAITING_FOR_GROUND_TRUTH'
    ready: bool = False

    latest_pose: Optional[PoseSnapshot] = None
    latest_pose_wall: Optional[float] = None

    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    tilt_samples: Deque[Tuple[float, float, float]] = field(
        default_factory=lambda: deque(maxlen=7)
    )

    safe_history: Deque[PoseSnapshot] = field(
        default_factory=lambda: deque(maxlen=100)
    )

    latest_odom_wall: Optional[float] = None
    linear_speed: float = math.inf
    angular_speed: float = math.inf

    navigation_status: str = 'UNKNOWN'
    route_status: Dict[str, Any] = field(default_factory=dict)

    localization_ready: bool = False
    localization_state: str = 'UNKNOWN'

    startup_stable_since: Optional[float] = None
    unstable_since: Optional[float] = None
    toppled_since: Optional[float] = None

    recovery_reason: str = ''
    incident_count: int = 0

    resume_route_after_recovery: bool = False
    route_was_previously_paused: bool = False

    recovery_target: Optional[PoseSnapshot] = None
    recovery_started_wall: float = 0.0

    last_cancel_publish_wall: float = 0.0

    pause_future: Any = None

    reset_future: Any = None
    reset_attempts: int = 0
    reset_pulses_remaining: int = 0
    reset_next_pulse_wall: float = 0.0
    reset_area_deadline: float = 0.0
    reset_settle_deadline: float = 0.0
    reset_stable_since: Optional[float] = None

    localization_future: Any = None
    localization_attempts: int = 0
    localization_request_wall: float = 0.0
    localization_deadline: float = 0.0
    localization_cycle_started: bool = False

    clear_futures: List[Any] = field(default_factory=list)
    costmap_deadline: float = 0.0

    resume_future: Any = None
    resume_deadline: float = 0.0
    next_resume_attempt_wall: float = 0.0

    last_status_publish_wall: float = 0.0


class MultiRobotPhysicalStabilitySupervisor(Node):

    def __init__(self) -> None:
        super().__init__(
            'multi_robot_physical_stability_supervisor'
        )

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        self.declare_parameter('warning_tilt_deg', 15.0)
        self.declare_parameter('unstable_tilt_deg', 22.0)
        self.declare_parameter('toppled_tilt_deg', 40.0)

        self.declare_parameter(
            'unstable_confirmation_sec',
            0.60,
        )

        self.declare_parameter(
            'toppled_confirmation_sec',
            0.20,
        )

        self.declare_parameter('recovered_tilt_deg', 6.0)
        self.declare_parameter(
            'recovered_confirmation_sec',
            1.00,
        )

        self.declare_parameter(
            'startup_confirmation_sec',
            0.50,
        )

        self.declare_parameter(
            'ground_truth_timeout_wall_sec',
            3.00,
        )

        self.declare_parameter(
            'odom_timeout_wall_sec',
            1.00,
        )

        self.declare_parameter(
            'maximum_stopped_linear_speed_mps',
            0.03,
        )

        self.declare_parameter(
            'maximum_stopped_angular_speed_rps',
            0.05,
        )

        self.declare_parameter(
            'safe_pose_lookback_sec',
            1.00,
        )

        self.declare_parameter(
            'minimum_reset_separation_m',
            0.55,
        )

        self.declare_parameter('reset_lift_m', 0.06)
        self.declare_parameter('minimum_reset_z_m', 0.08)
        self.declare_parameter('reset_pose_pulses', 3)
        self.declare_parameter('reset_pulse_period_sec', 0.15)
        self.declare_parameter('maximum_reset_attempts', 3)
        self.declare_parameter('reset_settle_timeout_sec', 4.0)

        self.declare_parameter(
            'localization_timeout_sec',
            35.0,
        )

        self.declare_parameter(
            'maximum_localization_attempts',
            2,
        )

        self.declare_parameter(
            'resume_timeout_sec',
            12.0,
        )

        self.declare_parameter(
            'recover_toppled_while_idle',
            True,
        )

        # AUTO_TILT_RECOVERY_V2
        # Recover sustained unstable tilt even while the route is paused or
        # the robot is otherwise idle. Also hard-stop a resumed / navigating
        # robot before a moderate lean can become a full rollover.
        self.declare_parameter(
            'recover_unstable_while_idle',
            True,
        )
        self.declare_parameter(
            'resume_guard_tilt_deg',
            12.0,
        )

        self.declare_parameter(
            'set_pose_service',
            '/world/default/set_pose',
        )

        self.warning_tilt = math.radians(
            float(
                self.get_parameter(
                    'warning_tilt_deg'
                ).value
            )
        )

        self.unstable_tilt = math.radians(
            float(
                self.get_parameter(
                    'unstable_tilt_deg'
                ).value
            )
        )

        self.toppled_tilt = math.radians(
            float(
                self.get_parameter(
                    'toppled_tilt_deg'
                ).value
            )
        )

        self.recovered_tilt = math.radians(
            float(
                self.get_parameter(
                    'recovered_tilt_deg'
                ).value
            )
        )

        self.unstable_confirmation_sec = max(
            0.10,
            float(
                self.get_parameter(
                    'unstable_confirmation_sec'
                ).value
            ),
        )

        self.toppled_confirmation_sec = max(
            0.10,
            float(
                self.get_parameter(
                    'toppled_confirmation_sec'
                ).value
            ),
        )

        self.recovered_confirmation_sec = max(
            0.25,
            float(
                self.get_parameter(
                    'recovered_confirmation_sec'
                ).value
            ),
        )

        self.startup_confirmation_sec = max(
            0.20,
            float(
                self.get_parameter(
                    'startup_confirmation_sec'
                ).value
            ),
        )

        self.ground_truth_timeout = max(
            0.25,
            float(
                self.get_parameter(
                    'ground_truth_timeout_wall_sec'
                ).value
            ),
        )

        self.odom_timeout = max(
            0.25,
            float(
                self.get_parameter(
                    'odom_timeout_wall_sec'
                ).value
            ),
        )

        self.maximum_stopped_linear_speed = max(
            0.0,
            float(
                self.get_parameter(
                    'maximum_stopped_linear_speed_mps'
                ).value
            ),
        )

        self.maximum_stopped_angular_speed = max(
            0.0,
            float(
                self.get_parameter(
                    'maximum_stopped_angular_speed_rps'
                ).value
            ),
        )

        self.safe_pose_lookback_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'safe_pose_lookback_sec'
                ).value
            ),
        )

        self.minimum_reset_separation = max(
            0.30,
            float(
                self.get_parameter(
                    'minimum_reset_separation_m'
                ).value
            ),
        )

        self.reset_lift = max(
            0.0,
            float(
                self.get_parameter(
                    'reset_lift_m'
                ).value
            ),
        )

        self.minimum_reset_z = max(
            0.01,
            float(
                self.get_parameter(
                    'minimum_reset_z_m'
                ).value
            ),
        )

        self.reset_pose_pulses = max(
            1,
            int(
                self.get_parameter(
                    'reset_pose_pulses'
                ).value
            ),
        )

        self.reset_pulse_period = max(
            0.05,
            float(
                self.get_parameter(
                    'reset_pulse_period_sec'
                ).value
            ),
        )

        self.maximum_reset_attempts = max(
            1,
            int(
                self.get_parameter(
                    'maximum_reset_attempts'
                ).value
            ),
        )

        self.reset_settle_timeout = max(
            1.0,
            float(
                self.get_parameter(
                    'reset_settle_timeout_sec'
                ).value
            ),
        )

        self.localization_timeout = max(
            5.0,
            float(
                self.get_parameter(
                    'localization_timeout_sec'
                ).value
            ),
        )

        self.maximum_localization_attempts = max(
            1,
            int(
                self.get_parameter(
                    'maximum_localization_attempts'
                ).value
            ),
        )

        self.resume_timeout = max(
            2.0,
            float(
                self.get_parameter(
                    'resume_timeout_sec'
                ).value
            ),
        )

        self.recover_toppled_while_idle = bool(
            self.get_parameter(
                'recover_toppled_while_idle'
            ).value
        )

        # AUTO_TILT_RECOVERY_V2
        self.recover_unstable_while_idle = bool(
            self.get_parameter(
                'recover_unstable_while_idle'
            ).value
        )

        self.resume_guard_tilt = math.radians(
            max(
                1.0,
                float(
                    self.get_parameter(
                        'resume_guard_tilt_deg'
                    ).value
                ),
            )
        )

        self.set_pose_service = str(
            self.get_parameter(
                'set_pose_service'
            ).value
        )

        self.configs = {
            'robot_1': RobotConfig(
                robot_id='robot_1',
                model_name='omokai_tb3_rgbd',
                ground_truth_topic=(
                    '/omokai/robot_1/ground_truth_pose'
                ),
                odom_topic='/odom',
                navigation_status_topic=(
                    '/omokai/navigation/robot_1/status'
                ),
                route_status_topic=(
                    '/omokai/routes/robot_1/status'
                ),
                localization_ready_topic=(
                    '/omokai/robot_1/localization/ready'
                ),
                localization_state_topic=(
                    '/omokai/robot_1/localization/state'
                ),
                localization_service=(
                    '/omokai/robot_1/localization/'
                    'set_2d_pose_from_gt'
                ),
                route_pause_service=(
                    '/omokai/routes/robot_1/pause'
                ),
                route_resume_service=(
                    '/omokai/routes/robot_1/resume'
                ),
                local_costmap_clear_service=(
                    '/robot_1/local_costmap/'
                    'clear_entirely_local_costmap'
                ),
                global_costmap_clear_service=(
                    '/robot_1/global_costmap/'
                    'clear_entirely_global_costmap'
                ),
                home_x=-2.464,
                home_y=6.774,
                home_z=0.08,
                home_yaw=-1.624,
            ),
            'robot_2': RobotConfig(
                robot_id='robot_2',
                model_name='omokai_tb3_rgbd1',
                ground_truth_topic=(
                    '/omokai/robot_2/ground_truth_pose'
                ),
                odom_topic='/omokai_tb3_rgbd1/odom',
                navigation_status_topic=(
                    '/omokai/navigation/robot_2/status'
                ),
                route_status_topic=(
                    '/omokai/routes/robot_2/status'
                ),
                localization_ready_topic=(
                    '/omokai/robot_2/localization/ready'
                ),
                localization_state_topic=(
                    '/omokai/robot_2/localization/state'
                ),
                localization_service=(
                    '/omokai/robot_2/localization/'
                    'set_2d_pose_from_gt'
                ),
                route_pause_service=(
                    '/omokai/routes/robot_2/pause'
                ),
                route_resume_service=(
                    '/omokai/routes/robot_2/resume'
                ),
                local_costmap_clear_service=(
                    '/omokai_tb3_rgbd1/local_costmap/'
                    'clear_entirely_local_costmap'
                ),
                global_costmap_clear_service=(
                    '/omokai_tb3_rgbd1/global_costmap/'
                    'clear_entirely_global_costmap'
                ),
                home_x=-1.6569501876831055,
                home_y=6.801538944244385,
                home_z=0.08,
                home_yaw=-1.57,
            ),
            'robot_3': RobotConfig(
                robot_id='robot_3',
                model_name='omokai_tb3_rgbd2',
                ground_truth_topic=(
                    '/omokai/robot_3/ground_truth_pose'
                ),
                odom_topic='/omokai_tb3_rgbd2/odom',
                navigation_status_topic=(
                    '/omokai/navigation/robot_3/status'
                ),
                route_status_topic=(
                    '/omokai/routes/robot_3/status'
                ),
                localization_ready_topic=(
                    '/omokai/robot_3/localization/ready'
                ),
                localization_state_topic=(
                    '/omokai/robot_3/localization/state'
                ),
                localization_service=(
                    '/omokai/robot_3/localization/'
                    'set_2d_pose_from_gt'
                ),
                route_pause_service=(
                    '/omokai/routes/robot_3/pause'
                ),
                route_resume_service=(
                    '/omokai/routes/robot_3/resume'
                ),
                local_costmap_clear_service=(
                    '/omokai_tb3_rgbd2/local_costmap/'
                    'clear_entirely_local_costmap'
                ),
                global_costmap_clear_service=(
                    '/omokai_tb3_rgbd2/global_costmap/'
                    'clear_entirely_global_costmap'
                ),
                home_x=-3.2569501876831055,
                home_y=6.801538944244385,
                home_z=0.08,
                home_yaw=-1.57,
            ),
        }

        self.contexts = {
            robot_id: RobotContext(config=config)
            for robot_id, config in self.configs.items()
        }

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.aggregate_status_pub = self.create_publisher(
            String,
            '/omokai/physical_stability/status',
            retained_qos,
        )

        self.cancel_request_pub = self.create_publisher(
            String,
            '/omokai/navigation/cancel_request',
            10,
        )

        self.ready_pubs: Dict[str, Any] = {}
        self.state_pubs: Dict[str, Any] = {}
        self.status_pubs: Dict[str, Any] = {}
        self.incident_pubs: Dict[str, Any] = {}

        self.set_pose_client = self.create_client(
            SetEntityPose,
            self.set_pose_service,
            callback_group=self.callback_group,
        )

        self.pause_clients: Dict[str, Any] = {}
        self.resume_clients: Dict[str, Any] = {}
        self.localization_clients: Dict[str, Any] = {}
        self.local_clear_clients: Dict[str, Any] = {}
        self.global_clear_clients: Dict[str, Any] = {}

        self.subscription_handles: List[Any] = []
        self.service_handles: List[Any] = []

        for robot_id, config in self.configs.items():
            self.ready_pubs[robot_id] = self.create_publisher(
                Bool,
                f'/omokai/{robot_id}/physical_stability/ready',
                retained_qos,
            )

            self.state_pubs[robot_id] = self.create_publisher(
                String,
                f'/omokai/{robot_id}/physical_stability/state',
                retained_qos,
            )

            self.status_pubs[robot_id] = self.create_publisher(
                String,
                f'/omokai/{robot_id}/physical_stability/status',
                retained_qos,
            )

            self.incident_pubs[robot_id] = self.create_publisher(
                String,
                f'/omokai/{robot_id}/physical_stability/incident',
                retained_qos,
            )

            self.pause_clients[robot_id] = self.create_client(
                Trigger,
                config.route_pause_service,
                callback_group=self.callback_group,
            )

            self.resume_clients[robot_id] = self.create_client(
                Trigger,
                config.route_resume_service,
                callback_group=self.callback_group,
            )

            self.localization_clients[robot_id] = self.create_client(
                Trigger,
                config.localization_service,
                callback_group=self.callback_group,
            )

            self.local_clear_clients[robot_id] = self.create_client(
                ClearEntireCostmap,
                config.local_costmap_clear_service,
                callback_group=self.callback_group,
            )

            self.global_clear_clients[robot_id] = self.create_client(
                ClearEntireCostmap,
                config.global_costmap_clear_service,
                callback_group=self.callback_group,
            )

            self.subscription_handles.extend([
                self.create_subscription(
                    Pose,
                    config.ground_truth_topic,
                    lambda message, rid=robot_id:
                    self.ground_truth_callback(rid, message),
                    10,
                    callback_group=self.callback_group,
                ),
                self.create_subscription(
                    Odometry,
                    config.odom_topic,
                    lambda message, rid=robot_id:
                    self.odom_callback(rid, message),
                    sensor_qos,
                    callback_group=self.callback_group,
                ),
                self.create_subscription(
                    String,
                    config.navigation_status_topic,
                    lambda message, rid=robot_id:
                    self.navigation_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                ),
                self.create_subscription(
                    String,
                    config.route_status_topic,
                    lambda message, rid=robot_id:
                    self.route_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                ),
                self.create_subscription(
                    Bool,
                    config.localization_ready_topic,
                    lambda message, rid=robot_id:
                    self.localization_ready_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                ),
                self.create_subscription(
                    String,
                    config.localization_state_topic,
                    lambda message, rid=robot_id:
                    self.localization_state_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                ),
            ])

            self.service_handles.append(
                self.create_service(
                    Trigger,
                    (
                        f'/omokai/{robot_id}/'
                        'physical_stability/recover_now'
                    ),
                    lambda request, response, rid=robot_id:
                    self.manual_recovery_callback(
                        rid,
                        request,
                        response,
                    ),
                    callback_group=self.callback_group,
                )
            )

            self.publish_ready(
                self.contexts[robot_id],
                False,
                force=True,
            )

            self.publish_state(
                self.contexts[robot_id],
                'WAITING_FOR_GROUND_TRUTH',
                force=True,
            )

        self.control_timer = self.create_timer(
            0.05,
            self.control_tick,
            callback_group=self.callback_group,
        )

        self.status_timer = self.create_timer(
            0.50,
            self.publish_all_status,
            callback_group=self.callback_group,
        )

        self.get_logger().info(
            '=============================================='
        )
        self.get_logger().info(
            'Multi-Robot Physical Stability Supervisor started'
        )
        self.get_logger().info(
            'Continuous filtered roll/pitch monitoring: ENABLED'
        )
        self.get_logger().info(
            'Small and momentary tilt rejection: ENABLED'
        )
        self.get_logger().info(
            'Route waypoint preservation during recovery: ENABLED'
        )
        self.get_logger().info(
            'Gazebo upright pose reset: '
            f'{self.set_pose_service}'
        )
        self.get_logger().info(
            '=============================================='
        )

    @staticmethod
    def quaternion_to_rpy(
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ) -> Tuple[float, float, float]:
        norm = math.sqrt(
            qx * qx
            + qy * qy
            + qz * qz
            + qw * qw
        )

        if norm < 1e-9:
            raise ValueError('Zero-length orientation quaternion.')

        qx /= norm
        qy /= norm
        qz /= norm
        qw /= norm

        sin_roll = 2.0 * (qw * qx + qy * qz)
        cos_roll = 1.0 - 2.0 * (qx * qx + qy * qy)
        roll = math.atan2(sin_roll, cos_roll)

        sin_pitch = 2.0 * (qw * qy - qz * qx)
        sin_pitch = max(-1.0, min(1.0, sin_pitch))
        pitch = math.asin(sin_pitch)

        sin_yaw = 2.0 * (qw * qz + qx * qy)
        cos_yaw = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(sin_yaw, cos_yaw)

        return roll, pitch, yaw

    @staticmethod
    def yaw_quaternion(yaw: float) -> Tuple[float, float, float, float]:
        half = 0.5 * yaw
        return 0.0, 0.0, math.sin(half), math.cos(half)

    def now_wall(self) -> float:
        return time.monotonic()

    def filtered_angles(
        self,
        context: RobotContext,
    ) -> Tuple[float, float, float]:
        if not context.tilt_samples:
            return math.inf, math.inf, math.inf

        rolls = [
            sample[0]
            for sample in context.tilt_samples
        ]

        pitches = [
            sample[1]
            for sample in context.tilt_samples
        ]

        roll = float(statistics.median(rolls))
        pitch = float(statistics.median(pitches))

        return roll, pitch, max(abs(roll), abs(pitch))

    def publish_ready(
        self,
        context: RobotContext,
        value: bool,
        *,
        force: bool = False,
    ) -> None:
        value = bool(value)

        if not force and value == context.ready:
            return

        context.ready = value

        message = Bool()
        message.data = value

        self.ready_pubs[
            context.config.robot_id
        ].publish(message)

    def publish_state(
        self,
        context: RobotContext,
        value: str,
        *,
        force: bool = False,
    ) -> None:
        value = str(value)

        if not force and value == context.state:
            return

        previous = context.state
        context.state = value

        message = String()
        message.data = value

        self.state_pubs[
            context.config.robot_id
        ].publish(message)

        self.get_logger().info(
            'PHYSICAL STABILITY STATE | '
            f'robot={context.config.robot_id} | '
            f'{previous} -> {value}'
        )

    def publish_incident(
        self,
        context: RobotContext,
        event: str,
    ) -> None:
        filtered_roll, filtered_pitch, filtered_tilt = (
            self.filtered_angles(context)
        )

        payload = {
            'event': event,
            'robot_id': context.config.robot_id,
            'model_name': context.config.model_name,
            'incident_count': context.incident_count,
            'state': context.state,
            'reason': context.recovery_reason,
            'roll_deg': math.degrees(context.roll),
            'pitch_deg': math.degrees(context.pitch),
            'filtered_roll_deg': (
                math.degrees(filtered_roll)
                if math.isfinite(filtered_roll)
                else None
            ),
            'filtered_pitch_deg': (
                math.degrees(filtered_pitch)
                if math.isfinite(filtered_pitch)
                else None
            ),
            'filtered_tilt_deg': (
                math.degrees(filtered_tilt)
                if math.isfinite(filtered_tilt)
                else None
            ),
            'navigation_status': context.navigation_status,
            'route_status': context.route_status,
            'linear_speed': (
                context.linear_speed
                if math.isfinite(context.linear_speed)
                else None
            ),
            'angular_speed': (
                context.angular_speed
                if math.isfinite(context.angular_speed)
                else None
            ),
        }

        if context.latest_pose is not None:
            payload['current_pose'] = {
                'x': context.latest_pose.x,
                'y': context.latest_pose.y,
                'z': context.latest_pose.z,
                'yaw': context.latest_pose.yaw,
            }

        if context.recovery_target is not None:
            payload['recovery_target'] = {
                'x': context.recovery_target.x,
                'y': context.recovery_target.y,
                'z': context.recovery_target.z,
                'yaw': context.recovery_target.yaw,
            }

        message = String()
        message.data = json.dumps(
            payload,
            separators=(',', ':'),
            sort_keys=True,
        )

        self.incident_pubs[
            context.config.robot_id
        ].publish(message)

    def ground_truth_callback(
        self,
        robot_id: str,
        message: Pose,
    ) -> None:
        now = self.now_wall()

        try:
            roll, pitch, yaw = self.quaternion_to_rpy(
                float(message.orientation.x),
                float(message.orientation.y),
                float(message.orientation.z),
                float(message.orientation.w),
            )
        except ValueError as error:
            self.get_logger().warning(
                f'{robot_id} ground-truth quaternion rejected: {error}'
            )
            return

        snapshot = PoseSnapshot(
            wall_time=now,
            x=float(message.position.x),
            y=float(message.position.y),
            z=float(message.position.z),
            yaw=yaw,
        )

        with self.lock:
            context = self.contexts[robot_id]

            context.latest_pose = snapshot
            context.latest_pose_wall = now

            context.roll = roll
            context.pitch = pitch
            context.yaw = yaw

            context.tilt_samples.append(
                (roll, pitch, now)
            )

            _filtered_roll, _filtered_pitch, filtered_tilt = (
                self.filtered_angles(context)
            )

            if (
                context.state not in RECOVERY_STATES
                and context.state != 'RECOVERY_FAILED'
                and filtered_tilt <= self.recovered_tilt
            ):
                context.safe_history.append(snapshot)

    def odom_callback(
        self,
        robot_id: str,
        message: Odometry,
    ) -> None:
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular

        with self.lock:
            context = self.contexts[robot_id]

            context.latest_odom_wall = self.now_wall()

            context.linear_speed = math.sqrt(
                float(linear.x) ** 2
                + float(linear.y) ** 2
                + float(linear.z) ** 2
            )

            context.angular_speed = math.sqrt(
                float(angular.x) ** 2
                + float(angular.y) ** 2
                + float(angular.z) ** 2
            )

    def navigation_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        status = (
            str(message.data)
            .split('|', 1)[0]
            .strip()
            .upper()
        )

        with self.lock:
            self.contexts[robot_id].navigation_status = (
                status or 'UNKNOWN'
            )

    def route_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        try:
            payload = json.loads(str(message.data))
        except (TypeError, ValueError, json.JSONDecodeError):
            return

        if not isinstance(payload, dict):
            return

        with self.lock:
            self.contexts[robot_id].route_status = payload

    def localization_ready_callback(
        self,
        robot_id: str,
        message: Bool,
    ) -> None:
        now = self.now_wall()

        with self.lock:
            context = self.contexts[robot_id]
            context.localization_ready = bool(message.data)

            if (
                context.state == 'RELOCALIZING'
                and now >= context.localization_request_wall
                and not context.localization_ready
            ):
                context.localization_cycle_started = True

    def localization_state_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        now = self.now_wall()
        value = str(message.data).strip().upper()

        with self.lock:
            context = self.contexts[robot_id]
            context.localization_state = value

            if (
                context.state == 'RELOCALIZING'
                and now >= context.localization_request_wall
                and value not in LOCALIZATION_READY_STATES
            ):
                context.localization_cycle_started = True

    def route_is_running(
        self,
        context: RobotContext,
    ) -> bool:
        if not bool(context.route_status.get('active', False)):
            return False

        route_state = str(
            context.route_status.get('state', '')
        ).strip().upper()

        return route_state in ROUTE_RUNNING_STATES

    def navigation_is_active(
        self,
        context: RobotContext,
    ) -> bool:
        return (
            context.navigation_status
            in NAVIGATION_ACTIVE_STATES
        )

    def pose_is_fresh(
        self,
        context: RobotContext,
        now: float,
    ) -> bool:
        return bool(
            context.latest_pose_wall is not None
            and now - context.latest_pose_wall
            <= self.ground_truth_timeout
        )

    def odom_is_fresh(
        self,
        context: RobotContext,
        now: float,
    ) -> bool:
        return bool(
            context.latest_odom_wall is not None
            and now - context.latest_odom_wall
            <= self.odom_timeout
        )

    def robot_is_stationary(
        self,
        context: RobotContext,
        now: float,
    ) -> bool:
        return bool(
            self.odom_is_fresh(context, now)
            and context.linear_speed
            <= self.maximum_stopped_linear_speed
            and context.angular_speed
            <= self.maximum_stopped_angular_speed
        )

    def select_recovery_target(
        self,
        context: RobotContext,
        now: float,
    ) -> PoseSnapshot:
        cutoff = now - self.safe_pose_lookback_sec

        for snapshot in reversed(context.safe_history):
            if snapshot.wall_time <= cutoff:
                return PoseSnapshot(
                    wall_time=now,
                    x=snapshot.x,
                    y=snapshot.y,
                    z=max(
                        snapshot.z + self.reset_lift,
                        self.minimum_reset_z,
                    ),
                    yaw=snapshot.yaw,
                )

        if context.safe_history:
            snapshot = context.safe_history[0]

            return PoseSnapshot(
                wall_time=now,
                x=snapshot.x,
                y=snapshot.y,
                z=max(
                    snapshot.z + self.reset_lift,
                    self.minimum_reset_z,
                ),
                yaw=snapshot.yaw,
            )

        if context.latest_pose is not None:
            snapshot = context.latest_pose

            return PoseSnapshot(
                wall_time=now,
                x=snapshot.x,
                y=snapshot.y,
                z=max(
                    snapshot.z + self.reset_lift,
                    self.minimum_reset_z,
                ),
                yaw=snapshot.yaw,
            )

        config = context.config

        return PoseSnapshot(
            wall_time=now,
            x=config.home_x,
            y=config.home_y,
            z=config.home_z,
            yaw=config.home_yaw,
        )

    def target_is_clear(
        self,
        context: RobotContext,
        target: PoseSnapshot,
        now: float,
    ) -> bool:
        for other_id, other in self.contexts.items():
            if other_id == context.config.robot_id:
                continue

            if (
                other.latest_pose is None
                or other.latest_pose_wall is None
                or now - other.latest_pose_wall
                > self.ground_truth_timeout
            ):
                continue

            distance = math.hypot(
                target.x - other.latest_pose.x,
                target.y - other.latest_pose.y,
            )

            if distance < self.minimum_reset_separation:
                return False

        return True

    def publish_navigation_cancel(
        self,
        context: RobotContext,
        *,
        force: bool = False,
    ) -> None:
        now = self.now_wall()

        if (
            not force
            and now - context.last_cancel_publish_wall < 0.50
        ):
            return

        context.last_cancel_publish_wall = now

        message = String()
        message.data = context.config.robot_id

        self.cancel_request_pub.publish(message)

    def request_route_pause(
        self,
        context: RobotContext,
    ) -> None:
        client = self.pause_clients[
            context.config.robot_id
        ]

        if not client.service_is_ready():
            context.pause_future = None
            return

        context.pause_future = client.call_async(
            Trigger.Request()
        )

    def begin_recovery(
        self,
        context: RobotContext,
        reason: str,
    ) -> None:
        if context.state in RECOVERY_STATES:
            return

        now = self.now_wall()

        context.incident_count += 1
        context.recovery_reason = str(reason)
        context.recovery_started_wall = now

        # UNIVERSAL_FRONT_GOAL_PRESERVATION_V1
        # This records whether navigation was active only for diagnostics.
        # The router preserves the exact front action independently of
        # whether it came from RViz, Route, Sweep, Fleet or another manager.
        context.resume_route_after_recovery = bool(
            self.navigation_is_active(context)
            or self.route_is_running(context)
        )

        context.route_was_previously_paused = False

        context.recovery_target = (
            self.select_recovery_target(
                context,
                now,
            )
        )

        context.pause_future = None
        context.reset_future = None
        context.reset_attempts = 0
        context.reset_pulses_remaining = 0
        context.reset_stable_since = None

        context.localization_future = None
        context.localization_attempts = 0
        context.localization_cycle_started = False

        context.clear_futures = []
        context.resume_future = None

        self.publish_ready(context, False)
        self.publish_state(context, 'HARD_STOPPING')

        # Do not call the normal cancel topic here. Publishing
        # physical ready=false makes the final velocity gate hard-stop,
        # while the router cancels only the backend and retains the front
        # action for universal recovery resume.

        self.publish_incident(
            context,
            'PHYSICAL_INSTABILITY_CONFIRMED',
        )

        self.get_logger().error(
            'PHYSICAL INSTABILITY CONFIRMED | '
            f'robot={context.config.robot_id} | '
            f'reason={reason} | '
            f'navigation_was_active='
            f'{context.resume_route_after_recovery}'
        )

    def manual_recovery_callback(
        self,
        robot_id: str,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        with self.lock:
            context = self.contexts[robot_id]

            if context.state in RECOVERY_STATES:
                response.success = False
                response.message = (
                    f'{robot_id} physical recovery is already active.'
                )
                return response

            if context.latest_pose is None:
                response.success = False
                response.message = (
                    f'{robot_id} has no ground-truth pose.'
                )
                return response

            self.begin_recovery(
                context,
                'manual recover_now request',
            )

        response.success = True
        response.message = (
            f'{robot_id} physical recovery started.'
        )

        return response

    def fail_recovery(
        self,
        context: RobotContext,
        reason: str,
    ) -> None:
        context.recovery_reason = str(reason)

        self.publish_ready(context, False)
        self.publish_state(context, 'RECOVERY_FAILED')

        # Keep the preserved front mission pending and physically
        # hard-stopped. An explicit user cancel may still terminate it.
        self.publish_incident(
            context,
            'PHYSICAL_RECOVERY_FAILED',
        )

        self.get_logger().error(
            'PHYSICAL RECOVERY FAILED | '
            f'robot={context.config.robot_id} | '
            f'{reason}'
        )

    def begin_reset_cycle(
        self,
        context: RobotContext,
    ) -> None:
        context.reset_attempts += 1

        if context.reset_attempts > self.maximum_reset_attempts:
            self.fail_recovery(
                context,
                'Maximum Gazebo upright-reset attempts exceeded.',
            )
            return

        context.reset_pulses_remaining = (
            self.reset_pose_pulses
        )

        context.reset_future = None
        context.reset_stable_since = None

        self.publish_state(
            context,
            'WAITING_SET_POSE_SERVICE',
        )

    def request_reset_pulse(
        self,
        context: RobotContext,
    ) -> None:
        target = context.recovery_target

        if target is None:
            self.fail_recovery(
                context,
                'No safe reset target is available.',
            )
            return

        if not self.set_pose_client.service_is_ready():
            return

        request = SetEntityPose.Request()

        request.entity.name = context.config.model_name

        # ros_gz_interfaces/Entity.MODEL is 2 in the installed
        # Jazzy interface shown by ros2 interface show.
        request.entity.type = 2

        request.pose.position.x = target.x
        request.pose.position.y = target.y
        request.pose.position.z = target.z

        qx, qy, qz, qw = self.yaw_quaternion(
            target.yaw
        )

        request.pose.orientation.x = qx
        request.pose.orientation.y = qy
        request.pose.orientation.z = qz
        request.pose.orientation.w = qw

        context.reset_future = (
            self.set_pose_client.call_async(request)
        )

        self.publish_state(
            context,
            'RESETTING',
        )

        self.get_logger().warning(
            'GAZEBO UPRIGHT RESET PULSE | '
            f'robot={context.config.robot_id} | '
            f'model={context.config.model_name} | '
            f'attempt={context.reset_attempts}/'
            f'{self.maximum_reset_attempts} | '
            f'pulses_remaining='
            f'{context.reset_pulses_remaining} | '
            f'pose=({target.x:.3f}, '
            f'{target.y:.3f}, {target.z:.3f}, '
            f'yaw={target.yaw:.3f})'
        )

    def begin_localization_recovery(
        self,
        context: RobotContext,
    ) -> None:
        if (
            context.localization_attempts
            >= self.maximum_localization_attempts
        ):
            self.fail_recovery(
                context,
                'Maximum localization recovery attempts exceeded.',
            )
            return

        client = self.localization_clients[
            context.config.robot_id
        ]

        if not client.service_is_ready():
            self.publish_state(
                context,
                'WAITING_LOCALIZATION_SERVICE',
            )
            return

        now = self.now_wall()

        context.localization_attempts += 1
        context.localization_request_wall = now
        context.localization_deadline = (
            now + self.localization_timeout
        )
        context.localization_cycle_started = False

        context.localization_future = client.call_async(
            Trigger.Request()
        )

        self.publish_state(
            context,
            'RELOCALIZING',
        )

        self.get_logger().warning(
            'PHYSICAL RECOVERY LOCALIZATION STARTED | '
            f'robot={context.config.robot_id} | '
            f'attempt={context.localization_attempts}/'
            f'{self.maximum_localization_attempts}'
        )

    def request_costmap_clear(
        self,
        context: RobotContext,
    ) -> None:
        robot_id = context.config.robot_id

        local_client = self.local_clear_clients[robot_id]
        global_client = self.global_clear_clients[robot_id]

        if (
            not local_client.service_is_ready()
            or not global_client.service_is_ready()
        ):
            self.publish_state(
                context,
                'WAITING_COSTMAP_SERVICES',
            )

            if context.costmap_deadline <= 0.0:
                context.costmap_deadline = (
                    self.now_wall() + 8.0
                )

            return

        context.clear_futures = [
            local_client.call_async(
                ClearEntireCostmap.Request()
            ),
            global_client.call_async(
                ClearEntireCostmap.Request()
            ),
        ]

        context.costmap_deadline = (
            self.now_wall() + 5.0
        )

        self.publish_state(
            context,
            'CLEARING_COSTMAPS',
        )

    def finish_recovery(
        self,
        context: RobotContext,
    ) -> None:
        _roll, _pitch, filtered_tilt = (
            self.filtered_angles(context)
        )

        if filtered_tilt > self.recovered_tilt:
            self.begin_reset_cycle(context)
            return

        self.publish_ready(context, True)

        context.unstable_since = None
        context.toppled_since = None
        context.startup_stable_since = None
        context.safe_history.clear()

        self.publish_incident(
            context,
            'PHYSICAL_RECOVERY_ACCEPTED',
        )

        # physical ready=true is the universal release signal.
        # The router now resends the preserved backend while keeping the
        # original front action and mission-manager ownership unchanged.
        context.recovery_reason = ''

        self.publish_state(
            context,
            'STABLE',
        )

        self.get_logger().info(
            'UNIVERSAL NAVIGATION RESUME RELEASED | '
            f'robot={context.config.robot_id} | '
            'manual, route, sweep and fleet front goals use '
            'the same preserved-action path'
        )

    def process_reset_result(
        self,
        context: RobotContext,
    ) -> None:
        future = context.reset_future

        if future is None or not future.done():
            return

        context.reset_future = None

        try:
            response = future.result()
            success = bool(response.success)
        except Exception as error:
            success = False
            self.get_logger().error(
                'SetEntityPose service exception | '
                f'robot={context.config.robot_id} | {error}'
            )

        if not success:
            if context.reset_attempts < self.maximum_reset_attempts:
                self.begin_reset_cycle(context)
            else:
                self.fail_recovery(
                    context,
                    'Gazebo SetEntityPose returned failure.',
                )
            return

        context.reset_pulses_remaining -= 1

        if context.reset_pulses_remaining > 0:
            context.reset_next_pulse_wall = (
                self.now_wall()
                + self.reset_pulse_period
            )

            self.publish_state(
                context,
                'RESET_PULSE_WAIT',
            )
            return

        now = self.now_wall()

        context.reset_settle_deadline = (
            now + self.reset_settle_timeout
        )

        context.reset_stable_since = None

        self.publish_state(
            context,
            'SETTLING',
        )

    def process_recovery(
        self,
        context: RobotContext,
        now: float,
    ) -> None:
        if context.state == 'RECOVERY_FAILED':
            return

        if context.state == 'HARD_STOPPING':
            if (
                context.recovery_target is None
                or not self.target_is_clear(
                    context,
                    context.recovery_target,
                    now,
                )
            ):
                context.reset_area_deadline = (
                    now + 5.0
                )

                self.publish_state(
                    context,
                    'WAITING_RESET_AREA',
                )
                return

            if (
                now - context.recovery_started_wall >= 0.60
                or self.robot_is_stationary(context, now)
            ):
                self.begin_reset_cycle(context)

            return

        if context.state == 'WAITING_RESET_AREA':
            target = context.recovery_target

            if (
                target is not None
                and self.target_is_clear(
                    context,
                    target,
                    now,
                )
            ):
                self.begin_reset_cycle(context)
                return

            if now >= context.reset_area_deadline:
                config = context.config

                fallback = PoseSnapshot(
                    wall_time=now,
                    x=config.home_x,
                    y=config.home_y,
                    z=config.home_z,
                    yaw=config.home_yaw,
                )

                if self.target_is_clear(
                    context,
                    fallback,
                    now,
                ):
                    context.recovery_target = fallback
                    self.begin_reset_cycle(context)
                else:
                    self.fail_recovery(
                        context,
                        'Both last-safe and home reset areas are occupied.',
                    )

            return

        if context.state == 'WAITING_SET_POSE_SERVICE':
            if self.set_pose_client.service_is_ready():
                self.request_reset_pulse(context)
                return

            if (
                now - context.recovery_started_wall > 15.0
            ):
                self.fail_recovery(
                    context,
                    'Gazebo SetEntityPose service is unavailable.',
                )

            return

        if context.state == 'RESETTING':
            self.process_reset_result(context)
            return

        if context.state == 'RESET_PULSE_WAIT':
            if now >= context.reset_next_pulse_wall:
                self.request_reset_pulse(context)
            return

        if context.state == 'SETTLING':
            _roll, _pitch, filtered_tilt = (
                self.filtered_angles(context)
            )

            stable = bool(
                self.pose_is_fresh(context, now)
                and filtered_tilt <= self.recovered_tilt
                and self.robot_is_stationary(context, now)
            )

            if stable:
                if context.reset_stable_since is None:
                    context.reset_stable_since = now

                if (
                    now - context.reset_stable_since
                    >= self.recovered_confirmation_sec
                ):
                    self.begin_localization_recovery(context)
                    return
            else:
                context.reset_stable_since = None

            if now >= context.reset_settle_deadline:
                if (
                    context.reset_attempts
                    < self.maximum_reset_attempts
                ):
                    self.begin_reset_cycle(context)
                else:
                    self.fail_recovery(
                        context,
                        'Robot did not settle upright after Gazebo reset.',
                    )

            return

        if context.state == 'WAITING_LOCALIZATION_SERVICE':
            self.begin_localization_recovery(context)
            return

        if context.state == 'RELOCALIZING':
            future = context.localization_future

            if future is not None and future.done():
                try:
                    response = future.result()
                    accepted = bool(response.success)
                except Exception as error:
                    accepted = False
                    self.get_logger().error(
                        'Localization service exception | '
                        f'robot={context.config.robot_id} | '
                        f'{error}'
                    )

                if not accepted:
                    context.localization_future = None

                    if (
                        context.localization_attempts
                        < self.maximum_localization_attempts
                    ):
                        self.begin_localization_recovery(
                            context
                        )
                    else:
                        self.fail_recovery(
                            context,
                            'Localization recovery service rejected request.',
                        )
                    return

            localization_accepted = bool(
                context.localization_ready
                and context.localization_state
                in LOCALIZATION_READY_STATES
                and (
                    context.localization_cycle_started
                    or now
                    - context.localization_request_wall
                    >= 2.0
                )
            )

            if localization_accepted:
                context.costmap_deadline = 0.0
                self.request_costmap_clear(context)
                return

            if now >= context.localization_deadline:
                if (
                    context.localization_attempts
                    < self.maximum_localization_attempts
                ):
                    context.localization_future = None
                    self.begin_localization_recovery(context)
                else:
                    self.fail_recovery(
                        context,
                        'Localization did not become ready before timeout.',
                    )

            return

        if context.state == 'WAITING_COSTMAP_SERVICES':
            local_ready = self.local_clear_clients[
                context.config.robot_id
            ].service_is_ready()

            global_ready = self.global_clear_clients[
                context.config.robot_id
            ].service_is_ready()

            if local_ready and global_ready:
                self.request_costmap_clear(context)
                return

            if now >= context.costmap_deadline:
                self.fail_recovery(
                    context,
                    'Costmap clear services are unavailable.',
                )

            return

        if context.state == 'CLEARING_COSTMAPS':
            completed = bool(
                context.clear_futures
                and all(
                    future.done()
                    for future in context.clear_futures
                )
            )

            if completed:
                errors = []

                for future in context.clear_futures:
                    try:
                        future.result()
                    except Exception as error:
                        errors.append(str(error))

                if errors:
                    self.fail_recovery(
                        context,
                        'Costmap clear failed: '
                        + '; '.join(errors),
                    )
                else:
                    self.finish_recovery(context)

                return

            if now >= context.costmap_deadline:
                self.fail_recovery(
                    context,
                    'Costmap clearing timed out.',
                )

            return

        if context.state == 'WAITING_ROUTE_RESUME':
            route_state = str(
                context.route_status.get('state', '')
            ).strip().upper()

            if route_state in ROUTE_RUNNING_STATES:
                context.recovery_reason = ''
                self.publish_state(context, 'STABLE')
                return

            if (
                now >= context.next_resume_attempt_wall
                and route_state == 'PAUSED'
            ):
                client = self.resume_clients[
                    context.config.robot_id
                ]

                if client.service_is_ready():
                    context.resume_future = client.call_async(
                        Trigger.Request()
                    )

                    self.publish_state(
                        context,
                        'RESUMING_ROUTE',
                    )

            if now >= context.resume_deadline:
                context.recovery_reason = (
                    'Robot recovered, but the route remained paused.'
                )

                self.publish_state(
                    context,
                    'RECOVERED_ROUTE_PAUSED',
                )

            return

        if context.state == 'RESUMING_ROUTE':
            future = context.resume_future

            if future is None or not future.done():
                if now >= context.resume_deadline:
                    self.publish_state(
                        context,
                        'RECOVERED_ROUTE_PAUSED',
                    )
                return

            try:
                response = future.result()
                accepted = bool(response.success)
                message = str(response.message)
            except Exception as error:
                accepted = False
                message = str(error)

            context.resume_future = None

            if accepted:
                context.recovery_reason = ''
                self.publish_state(context, 'STABLE')

                self.get_logger().info(
                    'ROUTE RESUMED AFTER PHYSICAL RECOVERY | '
                    f'robot={context.config.robot_id}'
                )
                return

            if now < context.resume_deadline:
                context.next_resume_attempt_wall = (
                    now + 0.50
                )

                self.publish_state(
                    context,
                    'WAITING_ROUTE_RESUME',
                )
            else:
                context.recovery_reason = (
                    'Robot recovered, but route resume failed: '
                    + message
                )

                self.publish_state(
                    context,
                    'RECOVERED_ROUTE_PAUSED',
                )

    def monitor_context(
        self,
        context: RobotContext,
        now: float,
    ) -> None:
        if context.state == 'RECOVERY_FAILED':
            self.process_recovery(context, now)
            return

        if context.state in RECOVERY_STATES:
            self.process_recovery(context, now)
            return

        if not self.pose_is_fresh(context, now):
            self.publish_ready(context, False)
            self.publish_state(
                context,
                'GROUND_TRUTH_STALE',
            )

            # The velocity gate holds zero and the router keeps the
            # exact front goal alive during a genuine stale-data hold.
            return

        _roll, _pitch, filtered_tilt = (
            self.filtered_angles(context)
        )

        if not math.isfinite(filtered_tilt):
            self.publish_ready(context, False)
            self.publish_state(
                context,
                'WAITING_FOR_GROUND_TRUTH',
            )
            return

        if not context.ready:
            if filtered_tilt <= self.recovered_tilt:
                if context.startup_stable_since is None:
                    context.startup_stable_since = now

                if (
                    now - context.startup_stable_since
                    >= self.startup_confirmation_sec
                ):
                    self.publish_ready(context, True)
                    self.publish_state(context, 'STABLE')
            else:
                context.startup_stable_since = None
                self.publish_state(
                    context,
                    'INITIALIZING_STABILITY',
                )

            return

        # AUTO_TILT_RECOVERY_V2
        navigation_or_route_active = bool(
            self.navigation_is_active(context)
            or self.route_is_running(context)
        )

        automatic_recovery_allowed = bool(
            navigation_or_route_active
            or (
                self.recover_unstable_while_idle
                and filtered_tilt >= self.unstable_tilt
            )
            or (
                self.recover_toppled_while_idle
                and filtered_tilt >= self.toppled_tilt
            )
        )

        # Resume / active-motion interlock:
        # physical ready becomes false immediately through begin_recovery(),
        # so the final cmd_vel gate publishes zero before the robot can drive
        # farther while already leaning.
        if (
            navigation_or_route_active
            and filtered_tilt >= self.resume_guard_tilt
        ):
            self.begin_recovery(
                context,
                (
                    'active-motion tilt interlock '
                    f'{math.degrees(filtered_tilt):.1f} deg '
                    f'>= {math.degrees(self.resume_guard_tilt):.1f} deg'
                ),
            )
            return

        if filtered_tilt >= self.toppled_tilt:
            if context.toppled_since is None:
                context.toppled_since = now

            if (
                automatic_recovery_allowed
                and now - context.toppled_since
                >= self.toppled_confirmation_sec
            ):
                self.begin_recovery(
                    context,
                    (
                        'urgent toppled tilt '
                        f'{math.degrees(filtered_tilt):.1f} deg '
                        f'for >= {self.toppled_confirmation_sec:.2f}s'
                    ),
                )
                return
        else:
            context.toppled_since = None

        if filtered_tilt >= self.unstable_tilt:
            if context.unstable_since is None:
                context.unstable_since = now

            if (
                automatic_recovery_allowed
                and now - context.unstable_since
                >= self.unstable_confirmation_sec
            ):
                self.begin_recovery(
                    context,
                    (
                        'sustained unstable tilt '
                        f'{math.degrees(filtered_tilt):.1f} deg '
                        f'for >= {self.unstable_confirmation_sec:.2f}s'
                    ),
                )
                return

            self.publish_state(
                context,
                'MONITORING_UNSTABLE_TILT',
            )
            return

        context.unstable_since = None

        if filtered_tilt >= self.warning_tilt:
            self.publish_state(
                context,
                'TILT_WARNING',
            )
        else:
            self.publish_state(
                context,
                'STABLE',
            )

    def control_tick(self) -> None:
        now = self.now_wall()

        with self.lock:
            for context in self.contexts.values():
                self.monitor_context(context, now)

    def publish_all_status(self) -> None:
        now = self.now_wall()
        aggregate = {}

        with self.lock:
            for robot_id, context in self.contexts.items():
                filtered_roll, filtered_pitch, filtered_tilt = (
                    self.filtered_angles(context)
                )

                payload = {
                    'robot_id': robot_id,
                    'model_name': context.config.model_name,
                    'state': context.state,
                    'ready': context.ready,
                    'roll_deg': math.degrees(context.roll),
                    'pitch_deg': math.degrees(context.pitch),
                    'filtered_roll_deg': (
                        math.degrees(filtered_roll)
                        if math.isfinite(filtered_roll)
                        else None
                    ),
                    'filtered_pitch_deg': (
                        math.degrees(filtered_pitch)
                        if math.isfinite(filtered_pitch)
                        else None
                    ),
                    'filtered_tilt_deg': (
                        math.degrees(filtered_tilt)
                        if math.isfinite(filtered_tilt)
                        else None
                    ),
                    'navigation_status':
                        context.navigation_status,
                    'route_state':
                        context.route_status.get('state'),
                    'route_waypoint':
                        context.route_status.get(
                            'current_waypoint_id'
                        ),
                    'localization_ready':
                        context.localization_ready,
                    'localization_state':
                        context.localization_state,
                    'linear_speed': (
                        context.linear_speed
                        if math.isfinite(context.linear_speed)
                        else None
                    ),
                    'angular_speed': (
                        context.angular_speed
                        if math.isfinite(context.angular_speed)
                        else None
                    ),
                    'incident_count':
                        context.incident_count,
                    'recovery_reason':
                        context.recovery_reason,
                }

                message = String()
                message.data = json.dumps(
                    payload,
                    separators=(',', ':'),
                    sort_keys=True,
                )

                self.status_pubs[robot_id].publish(
                    message
                )

                ready_message = Bool()
                ready_message.data = context.ready

                self.ready_pubs[robot_id].publish(
                    ready_message
                )

                aggregate[robot_id] = payload

        aggregate_message = String()
        aggregate_message.data = json.dumps(
            aggregate,
            separators=(',', ':'),
            sort_keys=True,
        )

        self.aggregate_status_pub.publish(
            aggregate_message
        )


def main(args=None) -> None:
    rclpy.init(args=args)

    node = MultiRobotPhysicalStabilitySupervisor()

    executor = MultiThreadedExecutor(
        num_threads=8
    )

    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for context in node.contexts.values():
            node.publish_ready(
                context,
                False,
                force=True,
            )

        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
