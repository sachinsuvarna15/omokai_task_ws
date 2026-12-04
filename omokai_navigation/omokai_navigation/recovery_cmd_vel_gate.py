#!/usr/bin/env python3
# OMOKAI_FLEET_PREMOTION_SETTLE_RAMP_V4

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, String


class RecoveryCmdVelGate(Node):
    """Final velocity gate for one robot.

    The normal navigation path is unchanged unless an explicit fleet resume
    transaction is active.  During that opt-in transaction the gate holds a
    hard zero while the fresh Nav2 action is accepted.  NAVIGATING therefore
    releases the Gazebo pose-only MotionLock, but no wheel motion is allowed.
    The gate then proves fresh controller input plus stationary odometry before
    accepting a cohort RELEASE command and applying a bounded acceleration
    ramp.
    """

    LOCALIZATION_MOTION_ALLOWED = {
        'IDLE',
        'LOCALIZATION_READY',
    }

    NORMAL_NAVIGATION_MOTION_ALLOWED = {
        'SENDING',
        'REPLACING',
        'PLANNING',
        'REPLANNING',
        'RESUMING',
        'ESCAPE_RETRY',
        'NAVIGATING',
        'ESCAPE_ALIGNING',
    }

    SHELF_ESCAPE_NAVIGATION_ALLOWED = {
        'IDLE',
        'ABORTED',
        'CANCELED',
        'REACHED',
        'ERROR',
        'ESCAPE_CHECK',
        'ESCAPING',
    }

    FLEET_PREPARE_TERMINAL_STATES = {
        'IDLE',
        'CANCELED',
        'PAUSED',
        'REACHED',
    }

    def __init__(self) -> None:
        super().__init__('recovery_cmd_vel_gate')

        self.declare_parameter('input_topic', 'cmd_vel_collision_checked')
        self.declare_parameter('output_topic', 'cmd_vel')
        self.declare_parameter(
            'localization_state_topic',
            '/omokai/robot_1/localization/state',
        )
        self.declare_parameter(
            'navigation_status_topic',
            '/omokai/navigation/robot_1/status',
        )
        self.declare_parameter(
            'physical_stability_ready_topic',
            '/omokai/robot_1/physical_stability/ready',
        )

        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('input_timeout_sec', 0.35)

        # Fleet-only transaction endpoints.  Empty values are derived from the
        # per-robot navigation status topic, so the existing launch file and all
        # normal multirobot callers remain unchanged.
        self.declare_parameter('fleet_resume_command_topic', '')
        self.declare_parameter('fleet_resume_state_topic', '')
        self.declare_parameter('fleet_resume_odom_topic', '')
        self.declare_parameter('fleet_resume_prepare_timeout_sec', 20.0)
        self.declare_parameter('fleet_resume_unlock_settle_sec', 0.75)
        self.declare_parameter('fleet_resume_odom_timeout_sec', 0.40)
        self.declare_parameter('fleet_resume_linear_stop_mps', 0.015)
        self.declare_parameter('fleet_resume_angular_stop_rps', 0.050)
        self.declare_parameter('fleet_resume_input_nonzero_epsilon', 0.001)
        self.declare_parameter('fleet_resume_linear_acceleration_mps2', 0.06)
        self.declare_parameter('fleet_resume_angular_acceleration_rps2', 0.30)
        self.declare_parameter('fleet_resume_ramp_min_duration_sec', 8.0)
        self.declare_parameter('fleet_resume_ramp_match_sec', 1.0)
        self.declare_parameter('fleet_resume_linear_match_mps', 0.010)
        self.declare_parameter('fleet_resume_angular_match_rps', 0.030)

        # Existing bounded shelf-escape override.
        self.declare_parameter('override_input_topic', '')
        self.declare_parameter('override_active_topic', '')
        self.declare_parameter('override_input_timeout_sec', 0.20)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        localization_state_topic = str(
            self.get_parameter('localization_state_topic').value
        )
        navigation_status_topic = str(
            self.get_parameter('navigation_status_topic').value
        )
        physical_stability_ready_topic = str(
            self.get_parameter(
                'physical_stability_ready_topic'
            ).value
        )

        publish_rate_hz = max(
            5.0,
            float(self.get_parameter('publish_rate_hz').value),
        )
        self.input_timeout_sec = max(
            0.05,
            float(self.get_parameter('input_timeout_sec').value),
        )

        navigation_topic_base = navigation_status_topic.rstrip('/')
        if navigation_topic_base.endswith('/status'):
            navigation_topic_base = navigation_topic_base[:-len('/status')]

        self.fleet_resume_command_topic = str(
            self.get_parameter('fleet_resume_command_topic').value
        ).strip() or (navigation_topic_base + '/fleet_resume_command')
        self.fleet_resume_state_topic = str(
            self.get_parameter('fleet_resume_state_topic').value
        ).strip() or (navigation_topic_base + '/fleet_resume_state')

        derived_odom_topic = self._derive_odom_topic(output_topic)
        self.fleet_resume_odom_topic = str(
            self.get_parameter('fleet_resume_odom_topic').value
        ).strip() or derived_odom_topic

        self.fleet_resume_prepare_timeout_sec = max(
            2.0,
            float(
                self.get_parameter(
                    'fleet_resume_prepare_timeout_sec'
                ).value
            ),
        )
        self.fleet_resume_unlock_settle_sec = max(
            0.20,
            float(
                self.get_parameter(
                    'fleet_resume_unlock_settle_sec'
                ).value
            ),
        )
        self.fleet_resume_odom_timeout_sec = max(
            0.05,
            float(
                self.get_parameter(
                    'fleet_resume_odom_timeout_sec'
                ).value
            ),
        )
        self.fleet_resume_linear_stop_mps = max(
            0.001,
            float(
                self.get_parameter(
                    'fleet_resume_linear_stop_mps'
                ).value
            ),
        )
        self.fleet_resume_angular_stop_rps = max(
            0.001,
            float(
                self.get_parameter(
                    'fleet_resume_angular_stop_rps'
                ).value
            ),
        )
        self.fleet_resume_input_nonzero_epsilon = max(
            0.0,
            float(
                self.get_parameter(
                    'fleet_resume_input_nonzero_epsilon'
                ).value
            ),
        )
        self.fleet_resume_linear_acceleration_mps2 = max(
            0.001,
            float(
                self.get_parameter(
                    'fleet_resume_linear_acceleration_mps2'
                ).value
            ),
        )
        self.fleet_resume_angular_acceleration_rps2 = max(
            0.001,
            float(
                self.get_parameter(
                    'fleet_resume_angular_acceleration_rps2'
                ).value
            ),
        )
        self.fleet_resume_ramp_min_duration_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'fleet_resume_ramp_min_duration_sec'
                ).value
            ),
        )
        self.fleet_resume_ramp_match_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'fleet_resume_ramp_match_sec'
                ).value
            ),
        )
        self.fleet_resume_linear_match_mps = max(
            0.001,
            float(
                self.get_parameter(
                    'fleet_resume_linear_match_mps'
                ).value
            ),
        )
        self.fleet_resume_angular_match_rps = max(
            0.001,
            float(
                self.get_parameter(
                    'fleet_resume_angular_match_rps'
                ).value
            ),
        )

        override_input_topic = str(
            self.get_parameter('override_input_topic').value
        ).strip()
        override_active_topic = str(
            self.get_parameter('override_active_topic').value
        ).strip()
        self.override_input_timeout_sec = max(
            0.05,
            float(
                self.get_parameter(
                    'override_input_timeout_sec'
                ).value
            ),
        )

        command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        reliable_command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.output_publisher = self.create_publisher(
            Twist,
            output_topic,
            10,
        )
        self.input_subscription = self.create_subscription(
            Twist,
            input_topic,
            self.input_callback,
            command_qos,
        )
        self.localization_state_subscription = self.create_subscription(
            String,
            localization_state_topic,
            self.localization_state_callback,
            retained_qos,
        )
        self.navigation_status_subscription = self.create_subscription(
            String,
            navigation_status_topic,
            self.navigation_status_callback,
            retained_qos,
        )
        self.physical_stability_subscription = self.create_subscription(
            Bool,
            physical_stability_ready_topic,
            self.physical_stability_ready_callback,
            retained_qos,
        )
        self.fleet_resume_command_subscription = self.create_subscription(
            String,
            self.fleet_resume_command_topic,
            self.fleet_resume_command_callback,
            reliable_command_qos,
        )
        self.fleet_resume_state_publisher = self.create_publisher(
            String,
            self.fleet_resume_state_topic,
            retained_qos,
        )
        self.fleet_resume_odom_subscription = self.create_subscription(
            Odometry,
            self.fleet_resume_odom_topic,
            self.fleet_resume_odom_callback,
            command_qos,
        )

        self.override_input_subscription = None
        self.override_active_subscription = None
        if override_input_topic:
            self.override_input_subscription = self.create_subscription(
                Twist,
                override_input_topic,
                self.override_input_callback,
                command_qos,
            )
        if override_active_topic:
            self.override_active_subscription = self.create_subscription(
                Bool,
                override_active_topic,
                self.override_active_callback,
                retained_qos,
            )

        self.latest_input: Optional[Twist] = None
        self.latest_input_wall_time: Optional[float] = None

        self.override_active = False
        self.latest_override_input: Optional[Twist] = None
        self.latest_override_wall_time: Optional[float] = None

        self.localization_state = 'UNKNOWN'
        self.navigation_status = 'IDLE'
        self.physical_stability_ready = False

        self.latest_odom_linear_speed = math.inf
        self.latest_odom_angular_speed = math.inf
        self.latest_odom_wall_time: Optional[float] = None

        # Fleet-only state.  All fields remain inactive for normal multirobot,
        # normal RViz, route-manager and escape operation.
        self.fleet_resume_token = ''
        self.fleet_resume_phase = 'IDLE'
        self.fleet_resume_prepare_active = False
        self.fleet_resume_ramp_active = False
        self.fleet_resume_prepare_started_wall: Optional[float] = None
        self.fleet_resume_nav_seen_wall: Optional[float] = None
        self.fleet_resume_ready_since_wall: Optional[float] = None
        self.fleet_resume_ramp_started_wall: Optional[float] = None
        self.fleet_resume_ramp_last_wall: Optional[float] = None
        self.fleet_resume_match_since_wall: Optional[float] = None
        self.fleet_resume_output = Twist()
        self.fleet_resume_last_detail = ''
        self.fleet_resume_state_last_published = ''

        self.last_hold_state: Optional[bool] = None
        self.last_hold_reason = ''

        self.timer = self.create_timer(
            1.0 / publish_rate_hz,
            self.publish_output,
        )

        self.publish_zero()
        self.publish_fleet_resume_state('IDLE', token='')
        self.get_logger().info(
            'Recovery command-velocity gate started | '
            f'input={input_topic} | output={output_topic} | '
            f'localization_state={localization_state_topic} | '
            f'navigation_status={navigation_status_topic} | '
            f'physical_ready={physical_stability_ready_topic} | '
            f'fleet_resume_command={self.fleet_resume_command_topic} | '
            f'fleet_resume_state={self.fleet_resume_state_topic} | '
            f'fleet_resume_odom={self.fleet_resume_odom_topic} | '
            'normal multirobot path unchanged unless a matching PREPARE token '
            'is explicitly received'
        )

    @staticmethod
    def _derive_odom_topic(output_topic: str) -> str:
        normalized = str(output_topic).strip()
        if normalized.endswith('/cmd_vel'):
            prefix = normalized[:-len('/cmd_vel')]
            return (prefix + '/odom') if prefix else '/odom'
        return '/odom'

    @staticmethod
    def copy_twist(message: Twist) -> Twist:
        copied = Twist()
        copied.linear.x = float(message.linear.x)
        copied.linear.y = float(message.linear.y)
        copied.linear.z = float(message.linear.z)
        copied.angular.x = float(message.angular.x)
        copied.angular.y = float(message.angular.y)
        copied.angular.z = float(message.angular.z)
        return copied

    @staticmethod
    def _axis_resume_limit(
        current: float,
        target: float,
        maximum_step: float,
    ) -> float:
        # Immediate deceleration is safety-preserving.  A sign reversal passes
        # through zero.  Only increasing commanded magnitude is rate limited.
        if abs(target) <= 1.0e-9:
            return 0.0
        if current * target < 0.0:
            return 0.0
        if abs(target) <= abs(current):
            return target
        delta = target - current
        if delta > maximum_step:
            return current + maximum_step
        if delta < -maximum_step:
            return current - maximum_step
        return target

    def input_callback(self, message: Twist) -> None:
        self.latest_input = self.copy_twist(message)
        self.latest_input_wall_time = time.monotonic()

    def fleet_resume_odom_callback(self, message: Odometry) -> None:
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular
        self.latest_odom_linear_speed = math.sqrt(
            float(linear.x) ** 2
            + float(linear.y) ** 2
            + float(linear.z) ** 2
        )
        self.latest_odom_angular_speed = max(
            abs(float(angular.x)),
            abs(float(angular.y)),
            abs(float(angular.z)),
        )
        self.latest_odom_wall_time = time.monotonic()

    def override_input_callback(self, message: Twist) -> None:
        self.latest_override_input = self.copy_twist(message)
        self.latest_override_wall_time = time.monotonic()

    def override_active_callback(self, message: Bool) -> None:
        requested = bool(message.data)
        if requested != self.override_active:
            self.override_active = requested
            if requested and (
                self.fleet_resume_prepare_active
                or self.fleet_resume_ramp_active
            ):
                self.abort_fleet_resume_transaction(
                    'shelf escape override became active'
                )
            self.publish_zero()
            if requested:
                self.get_logger().warning(
                    'SAFE SHELF ESCAPE OVERRIDE ACTIVE | '
                    'normal Collision Monitor output is temporarily replaced '
                    'by the independently guarded bounded escape command.'
                )
            else:
                self.get_logger().info(
                    'Safe shelf escape override released. '
                    'Normal collision-checked command path restored.'
                )
        else:
            self.override_active = requested

    def localization_state_callback(self, message: String) -> None:
        self.localization_state = str(message.data).strip().upper()
        self.evaluate_transition_and_stop_immediately()

    def navigation_status_callback(self, message: String) -> None:
        self.navigation_status = (
            str(message.data)
            .split('|', 1)[0]
            .strip()
            .upper()
        )
        self.evaluate_transition_and_stop_immediately()

    def physical_stability_ready_callback(self, message: Bool) -> None:
        self.physical_stability_ready = bool(message.data)
        self.evaluate_transition_and_stop_immediately()

    def publish_fleet_resume_state(
        self,
        phase: str,
        *,
        token: Optional[str] = None,
        detail: str = '',
        force: bool = False,
    ) -> None:
        normalized_phase = str(phase).strip().upper() or 'UNKNOWN'
        active_token = self.fleet_resume_token if token is None else str(token)
        sanitized_detail = str(detail).replace('|', '/').strip()
        fields = [normalized_phase, active_token]
        if sanitized_detail:
            fields.append(sanitized_detail)
        payload = '|'.join(fields)
        if not force and payload == self.fleet_resume_state_last_published:
            return
        self.fleet_resume_phase = normalized_phase
        self.fleet_resume_last_detail = sanitized_detail
        self.fleet_resume_state_last_published = payload
        self.fleet_resume_state_publisher.publish(String(data=payload))

    def fleet_resume_command_callback(self, message: String) -> None:
        raw = str(message.data).strip()
        parts = raw.split('|', 2)
        action = parts[0].strip().upper() if parts else ''
        token = parts[1].strip() if len(parts) >= 2 else ''

        if action == 'PREPARE':
            self.prepare_fleet_resume_transaction(token)
        elif action == 'RELEASE':
            self.release_fleet_resume_transaction(token)
        elif action == 'ABORT':
            if not token or token == self.fleet_resume_token:
                self.abort_fleet_resume_transaction('coordinator abort command')
        elif action == 'CLEAR':
            self.clear_fleet_resume_transaction(token)
        else:
            self.get_logger().warning(
                'IGNORED FLEET RESUME COMMAND | '
                f'unsupported payload={raw!r}'
            )

    def prepare_fleet_resume_transaction(self, token: str) -> None:
        token = str(token).strip()
        if not token:
            self.publish_fleet_resume_state(
                'REJECTED', token='', detail='empty token', force=True
            )
            return

        if self.override_active:
            self.publish_fleet_resume_state(
                'REJECTED', token=token, detail='escape override active', force=True
            )
            return
        if not self.physical_stability_ready:
            self.publish_fleet_resume_state(
                'REJECTED',
                token=token,
                detail='physical_stability_ready=false',
                force=True,
            )
            return
        if self.localization_state not in self.LOCALIZATION_MOTION_ALLOWED:
            self.publish_fleet_resume_state(
                'REJECTED',
                token=token,
                detail=f'localization_state={self.localization_state}',
                force=True,
            )
            return
        if self.navigation_status not in self.FLEET_PREPARE_TERMINAL_STATES:
            self.publish_fleet_resume_state(
                'REJECTED',
                token=token,
                detail=f'navigation_status={self.navigation_status}',
                force=True,
            )
            return

        self.fleet_resume_token = token
        self.fleet_resume_prepare_active = True
        self.fleet_resume_ramp_active = False
        self.fleet_resume_prepare_started_wall = time.monotonic()
        self.fleet_resume_nav_seen_wall = None
        self.fleet_resume_ready_since_wall = None
        self.fleet_resume_ramp_started_wall = None
        self.fleet_resume_ramp_last_wall = None
        self.fleet_resume_match_since_wall = None
        self.fleet_resume_output = Twist()

        # Never replay a controller command that predates PREPARE.
        self.latest_input = None
        self.latest_input_wall_time = None
        self.publish_zero()
        self.publish_fleet_resume_state(
            'PREPARED',
            detail='hard zero armed; waiting for fresh front action',
            force=True,
        )
        self.get_logger().warning(
            'FLEET RESUME PREPARED | '
            f'token={token} | hard zero active; normal fresh action may now '
            'enter NAVIGATING and release MotionLock without wheel motion'
        )

    def release_fleet_resume_transaction(self, token: str) -> None:
        token = str(token).strip()
        if token != self.fleet_resume_token or not token:
            self.get_logger().warning(
                'IGNORED FLEET RESUME RELEASE | token mismatch'
            )
            return
        if not self.fleet_resume_prepare_active:
            self.get_logger().warning(
                'IGNORED FLEET RESUME RELEASE | transaction is not prepared'
            )
            return
        if self.fleet_resume_phase != 'READY':
            self.publish_fleet_resume_state(
                self.fleet_resume_phase,
                detail='release rejected until READY',
                force=True,
            )
            return

        now = time.monotonic()
        self.fleet_resume_prepare_active = False
        self.fleet_resume_ramp_active = True
        self.fleet_resume_ramp_started_wall = now
        self.fleet_resume_ramp_last_wall = now
        self.fleet_resume_match_since_wall = None
        self.fleet_resume_output = Twist()
        self.publish_zero()
        self.publish_fleet_resume_state(
            'RAMPING',
            detail='cohort release accepted; bounded acceleration active',
            force=True,
        )
        self.get_logger().warning(
            'FLEET RESUME RAMP STARTED | '
            f'token={token} | linear_accel='
            f'{self.fleet_resume_linear_acceleration_mps2:.3f}m/s^2 | '
            f'angular_accel={self.fleet_resume_angular_acceleration_rps2:.3f}rad/s^2'
        )

    def abort_fleet_resume_transaction(self, reason: str) -> None:
        if not self.fleet_resume_token:
            return
        self.fleet_resume_prepare_active = True
        self.fleet_resume_ramp_active = False
        self.fleet_resume_ready_since_wall = None
        self.fleet_resume_match_since_wall = None
        self.fleet_resume_output = Twist()
        self.publish_zero()
        self.publish_fleet_resume_state(
            'ABORTED_HOLD', detail=reason, force=True
        )
        self.get_logger().error(
            'FLEET RESUME TRANSACTION ABORTED TO HARD ZERO | '
            f'token={self.fleet_resume_token} | reason={reason}'
        )

    def clear_fleet_resume_transaction(self, token: str) -> None:
        token = str(token).strip()
        if token and self.fleet_resume_token and token != self.fleet_resume_token:
            return
        # CLEAR is accepted only when normal navigation itself is not allowed.
        # This prevents a stale coordinator message from bypassing a safety hold.
        if self.navigation_status in self.NORMAL_NAVIGATION_MOTION_ALLOWED:
            self.get_logger().warning(
                'IGNORED FLEET RESUME CLEAR | navigation is motion-authorized'
            )
            return
        self.fleet_resume_token = ''
        self.fleet_resume_prepare_active = False
        self.fleet_resume_ramp_active = False
        self.fleet_resume_prepare_started_wall = None
        self.fleet_resume_nav_seen_wall = None
        self.fleet_resume_ready_since_wall = None
        self.fleet_resume_ramp_started_wall = None
        self.fleet_resume_ramp_last_wall = None
        self.fleet_resume_match_since_wall = None
        self.fleet_resume_output = Twist()
        self.publish_zero()
        self.publish_fleet_resume_state('IDLE', token='', force=True)

    def motion_is_held(self) -> tuple[bool, str]:
        if not self.physical_stability_ready:
            return True, 'physical_stability_ready=false'

        if self.localization_state not in self.LOCALIZATION_MOTION_ALLOWED:
            return True, f'localization_state={self.localization_state}'

        if self.fleet_resume_prepare_active:
            return True, f'fleet_resume_phase={self.fleet_resume_phase}'

        if self.navigation_status not in self.NORMAL_NAVIGATION_MOTION_ALLOWED:
            return True, f'navigation_status={self.navigation_status}'

        return False, 'motion released'

    def evaluate_transition_and_stop_immediately(self) -> None:
        held, reason = self.motion_is_held()

        if held:
            # During an explicit fleet PREPARE, only commands older than the
            # fresh NAVIGATING transition are invalid.  Continuous fresh input
            # arriving after that transition must remain observable so READY can
            # prove that the planner/controller is prepared behind the zero gate.
            preserve_fresh_prepare_input = bool(
                self.fleet_resume_prepare_active
                and self.fleet_resume_nav_seen_wall is not None
                and self.latest_input_wall_time is not None
                and self.latest_input_wall_time >= self.fleet_resume_nav_seen_wall
            )
            if not preserve_fresh_prepare_input:
                self.latest_input = None
                self.latest_input_wall_time = None

            self.latest_override_input = None
            self.latest_override_wall_time = None
            self.publish_zero()

        if held != self.last_hold_state or reason != self.last_hold_reason:
            self.last_hold_state = held
            self.last_hold_reason = reason

            if held:
                self.get_logger().warning(
                    'MOTION HOLD ACTIVE | publishing zero velocity | '
                    f'{reason}'
                )
            else:
                self.get_logger().info(
                    'MOTION HOLD RELEASED | localization and router '
                    'both permit motion.'
                )

    def publish_zero(self) -> None:
        self.output_publisher.publish(Twist())

    def _fresh_input_ready(self, now: float) -> tuple[bool, str]:
        if (
            self.latest_input is None
            or self.latest_input_wall_time is None
        ):
            return False, 'fresh controller input missing'
        if now - self.latest_input_wall_time > self.input_timeout_sec:
            return False, 'controller input stale'
        if (
            self.fleet_resume_nav_seen_wall is None
            or self.latest_input_wall_time < self.fleet_resume_nav_seen_wall
        ):
            return False, 'controller input predates NAVIGATING unlock'
        magnitude = max(
            abs(float(self.latest_input.linear.x)),
            abs(float(self.latest_input.angular.z)),
        )
        if magnitude < self.fleet_resume_input_nonzero_epsilon:
            return False, 'waiting for nonzero fresh controller command'
        return True, ''

    def _stationary_odom_ready(self, now: float) -> tuple[bool, str]:
        if self.latest_odom_wall_time is None:
            return False, 'odometry missing'
        if (
            self.fleet_resume_nav_seen_wall is not None
            and self.latest_odom_wall_time < self.fleet_resume_nav_seen_wall
        ):
            return False, 'odometry predates NAVIGATING unlock'
        if now - self.latest_odom_wall_time > self.fleet_resume_odom_timeout_sec:
            return False, 'odometry stale'
        if self.latest_odom_linear_speed > self.fleet_resume_linear_stop_mps:
            return False, (
                f'linear_speed={self.latest_odom_linear_speed:.4f}m/s'
            )
        if self.latest_odom_angular_speed > self.fleet_resume_angular_stop_rps:
            return False, (
                f'angular_speed={self.latest_odom_angular_speed:.4f}rad/s'
            )
        return True, ''

    def update_fleet_resume_prepare(self, now: float) -> None:
        if not self.fleet_resume_prepare_active:
            return

        if (
            self.fleet_resume_prepare_started_wall is not None
            and now - self.fleet_resume_prepare_started_wall
            > self.fleet_resume_prepare_timeout_sec
            and self.fleet_resume_phase not in {'READY', 'ABORTED_HOLD'}
        ):
            self.abort_fleet_resume_transaction(
                'prepare timeout before stationary controller-ready proof'
            )
            return

        if not self.physical_stability_ready:
            self.fleet_resume_ready_since_wall = None
            self.publish_fleet_resume_state(
                'WAITING_PHYSICAL', detail='physical_stability_ready=false'
            )
            return
        if self.localization_state not in self.LOCALIZATION_MOTION_ALLOWED:
            self.fleet_resume_ready_since_wall = None
            self.publish_fleet_resume_state(
                'WAITING_LOCALIZATION',
                detail=f'localization_state={self.localization_state}',
            )
            return

        if self.navigation_status != 'NAVIGATING':
            self.fleet_resume_nav_seen_wall = None
            self.fleet_resume_ready_since_wall = None
            self.publish_fleet_resume_state(
                'WAITING_NAV',
                detail=f'navigation_status={self.navigation_status}',
            )
            return

        if self.fleet_resume_nav_seen_wall is None:
            self.fleet_resume_nav_seen_wall = now
            self.fleet_resume_ready_since_wall = None
            # Discard anything observed before NAVIGATING unlocked MotionLock.
            self.latest_input = None
            self.latest_input_wall_time = None
            self.publish_fleet_resume_state(
                'UNLOCK_SETTLING',
                detail='NAVIGATING observed; MotionLock released under hard zero',
                force=True,
            )
            self.get_logger().warning(
                'FLEET RESUME MOTIONLOCK RELEASED UNDER ZERO | '
                f'token={self.fleet_resume_token} | proving stationary odometry '
                'and fresh controller readiness before cohort release'
            )
            return

        input_ready, input_reason = self._fresh_input_ready(now)
        odom_ready, odom_reason = self._stationary_odom_ready(now)
        conditions_ready = input_ready and odom_ready

        if not conditions_ready:
            self.fleet_resume_ready_since_wall = None
            detail = input_reason if not input_ready else odom_reason
            self.publish_fleet_resume_state('UNLOCK_SETTLING', detail=detail)
            return

        if self.fleet_resume_ready_since_wall is None:
            self.fleet_resume_ready_since_wall = now

        stable_elapsed = now - self.fleet_resume_ready_since_wall
        if stable_elapsed < self.fleet_resume_unlock_settle_sec:
            self.publish_fleet_resume_state(
                'UNLOCK_SETTLING',
                detail=(
                    f'stationary/controller-ready {stable_elapsed:.2f}/'
                    f'{self.fleet_resume_unlock_settle_sec:.2f}s'
                ),
            )
            return

        self.publish_fleet_resume_state(
            'READY',
            detail=(
                f'linear={self.latest_odom_linear_speed:.4f}m/s; '
                f'angular={self.latest_odom_angular_speed:.4f}rad/s; '
                'fresh controller command buffered behind hard zero'
            ),
            force=self.fleet_resume_phase != 'READY',
        )

    def publish_fleet_resume_ramp(self, now: float) -> None:
        if not self.fleet_resume_ramp_active:
            return

        # A short preserved stage may legitimately finish before the minimum
        # protection window expires.  REACHED is already a hard-zero state, so
        # complete the transaction safely instead of treating it as a fault.
        if self.navigation_status == 'REACHED':
            elapsed = now - (self.fleet_resume_ramp_started_wall or now)
            self.fleet_resume_ramp_active = False
            self.fleet_resume_output = Twist()
            self.publish_zero()
            self.publish_fleet_resume_state(
                'COMPLETE',
                detail=(
                    'goal reached during bounded ramp; hard zero retained; '
                    f'elapsed={elapsed:.2f}s'
                ),
                force=True,
            )
            self.get_logger().warning(
                'FLEET RESUME RAMP COMPLETED BY GOAL REACHED | '
                f'token={self.fleet_resume_token} | elapsed={elapsed:.2f}s'
            )
            return

        if not self.physical_stability_ready:
            self.abort_fleet_resume_transaction(
                'physical stability became false during ramp'
            )
            return
        if self.localization_state not in self.LOCALIZATION_MOTION_ALLOWED:
            self.abort_fleet_resume_transaction(
                f'localization_state={self.localization_state} during ramp'
            )
            return
        if self.navigation_status not in self.NORMAL_NAVIGATION_MOTION_ALLOWED:
            self.abort_fleet_resume_transaction(
                f'navigation_status={self.navigation_status} during ramp'
            )
            return
        if (
            self.latest_input is None
            or self.latest_input_wall_time is None
            or now - self.latest_input_wall_time > self.input_timeout_sec
        ):
            self.fleet_resume_output = Twist()
            self.publish_zero()
            self.fleet_resume_match_since_wall = None
            self.publish_fleet_resume_state(
                'RAMPING', detail='fresh controller input temporarily unavailable'
            )
            return

        last = self.fleet_resume_ramp_last_wall or now
        dt = min(0.10, max(0.001, now - last))
        self.fleet_resume_ramp_last_wall = now

        target = self.latest_input
        linear_step = self.fleet_resume_linear_acceleration_mps2 * dt
        angular_step = self.fleet_resume_angular_acceleration_rps2 * dt

        command = Twist()
        command.linear.x = self._axis_resume_limit(
            float(self.fleet_resume_output.linear.x),
            float(target.linear.x),
            linear_step,
        )
        command.angular.z = self._axis_resume_limit(
            float(self.fleet_resume_output.angular.z),
            float(target.angular.z),
            angular_step,
        )
        self.fleet_resume_output = self.copy_twist(command)
        self.output_publisher.publish(command)

        linear_match = abs(
            float(command.linear.x) - float(target.linear.x)
        ) <= self.fleet_resume_linear_match_mps
        angular_match = abs(
            float(command.angular.z) - float(target.angular.z)
        ) <= self.fleet_resume_angular_match_rps

        if linear_match and angular_match:
            if self.fleet_resume_match_since_wall is None:
                self.fleet_resume_match_since_wall = now
        else:
            self.fleet_resume_match_since_wall = None

        ramp_elapsed = now - (self.fleet_resume_ramp_started_wall or now)
        match_elapsed = (
            now - self.fleet_resume_match_since_wall
            if self.fleet_resume_match_since_wall is not None
            else 0.0
        )
        self.publish_fleet_resume_state(
            'RAMPING',
            detail=(
                f'elapsed={ramp_elapsed:.2f}s; match={match_elapsed:.2f}s; '
                f'out=({command.linear.x:.3f},{command.angular.z:.3f}); '
                f'target=({target.linear.x:.3f},{target.angular.z:.3f})'
            ),
        )

        if (
            ramp_elapsed >= self.fleet_resume_ramp_min_duration_sec
            and match_elapsed >= self.fleet_resume_ramp_match_sec
        ):
            self.fleet_resume_ramp_active = False
            self.publish_fleet_resume_state(
                'COMPLETE',
                detail='bounded ramp complete; normal command passthrough restored',
                force=True,
            )
            self.get_logger().warning(
                'FLEET RESUME RAMP COMPLETE | '
                f'token={self.fleet_resume_token} | '
                f'elapsed={ramp_elapsed:.2f}s'
            )

    def publish_output(self) -> None:
        now = time.monotonic()

        if self.override_active:
            if not self.physical_stability_ready:
                self.publish_zero()
                return
            if self.localization_state not in self.LOCALIZATION_MOTION_ALLOWED:
                self.publish_zero()
                return
            if self.navigation_status not in self.SHELF_ESCAPE_NAVIGATION_ALLOWED:
                self.publish_zero()
                return
            if (
                self.latest_override_input is None
                or self.latest_override_wall_time is None
                or now - self.latest_override_wall_time
                > self.override_input_timeout_sec
            ):
                self.publish_zero()
                return
            self.output_publisher.publish(
                self.copy_twist(self.latest_override_input)
            )
            return

        if self.fleet_resume_prepare_active:
            self.update_fleet_resume_prepare(now)
            self.publish_zero()
            return

        if self.fleet_resume_ramp_active:
            self.publish_fleet_resume_ramp(now)
            return

        held, _ = self.motion_is_held()
        if held:
            self.publish_zero()
            return

        if (
            self.latest_input is None
            or self.latest_input_wall_time is None
            or now - self.latest_input_wall_time > self.input_timeout_sec
        ):
            self.publish_zero()
            return

        self.output_publisher.publish(
            self.copy_twist(self.latest_input)
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RecoveryCmdVelGate()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_zero()
        except Exception:
            pass

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
