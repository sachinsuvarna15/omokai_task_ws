#!/usr/bin/env python3

import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, String


class RecoveryCmdVelGate(Node):
    # Final velocity gate for one robot.
    #
    # The collision monitor publishes into this gate instead of directly to
    # Gazebo. During localization recovery, synchronized alignment waiting, or
    # goal replacement/cancellation, the gate publishes only zero velocity.
    #
    # Motion is released only when localization is accepted, the router reports
    # NAVIGATING, and a fresh collision-checked command exists.

    LOCALIZATION_MOTION_ALLOWED = {
        'IDLE',
        'LOCALIZATION_READY',
    }

    # GOAL_REACHED_HARD_STOP_ALLOWLIST
    # Normal collision-checked commands may pass only while a backend goal is
    # actively navigating or while the router is running the explicit
    # path-aligned Spin action. REACHED, IDLE, ABORTED, CANCELED, ERROR and all
    # transition states continuously publish zero velocity.
    # NORMAL_NAV_FIRST_EMERGENCY_ABORT_POLICY_V1
    # Ordinary sending, goal replacement, replanning and resume
    # handoff are not artificial hard-stop states.
    #
    # A previous collision-checked command may survive only until
    # the existing input freshness timeout. If Nav2 does not send
    # another fresh command, the gate still publishes zero safely.
    #
    # REACHED, explicit CANCELED, localization recovery, emergency
    # ABORTED, ESCAPE_CHECK and ESCAPING remain hard-stop states.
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

    # SAFE_SHELF_ESCAPE_OVERRIDE
    SHELF_ESCAPE_NAVIGATION_ALLOWED = {
        'IDLE',
        'ABORTED',
        'CANCELED',
        'REACHED',
        'ERROR',
        'ESCAPE_CHECK',
        'ESCAPING',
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

        # PHYSICAL_STABILITY_GATE_V1
        self.declare_parameter(
            'physical_stability_ready_topic',
            '/omokai/robot_1/physical_stability/ready',
        )

        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('input_timeout_sec', 0.35)

        # SAFE_SHELF_ESCAPE_OVERRIDE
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

        # SAFE_SHELF_ESCAPE_OVERRIDE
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

        # SAFE_SHELF_ESCAPE_OVERRIDE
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

        # SAFE_SHELF_ESCAPE_OVERRIDE
        self.override_active = False
        self.latest_override_input: Optional[Twist] = None
        self.latest_override_wall_time: Optional[float] = None

        # Fail safe until a retained localization state arrives.
        self.localization_state = 'UNKNOWN'
        self.navigation_status = 'IDLE'

        # Fail safe until the retained supervisor readiness arrives.
        self.physical_stability_ready = False

        self.last_hold_state: Optional[bool] = None
        self.last_hold_reason = ''

        self.timer = self.create_timer(
            1.0 / publish_rate_hz,
            self.publish_output,
        )

        self.publish_zero()
        self.get_logger().info(
            'Recovery command-velocity gate started | '
            f'input={input_topic} | output={output_topic} | '
            f'localization_state={localization_state_topic} | '
            f'navigation_status={navigation_status_topic} | '
            f'physical_ready={physical_stability_ready_topic}'
        )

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

    def input_callback(self, message: Twist) -> None:
        self.latest_input = self.copy_twist(message)
        self.latest_input_wall_time = time.monotonic()

    # SAFE_SHELF_ESCAPE_OVERRIDE
    def override_input_callback(self, message: Twist) -> None:
        self.latest_override_input = self.copy_twist(message)
        self.latest_override_wall_time = time.monotonic()

    def override_active_callback(self, message: Bool) -> None:
        requested = bool(message.data)

        if requested != self.override_active:
            self.override_active = requested
            self.publish_zero()

            if requested:
                self.get_logger().warning(
                    'SAFE SHELF ESCAPE OVERRIDE ACTIVE | '
                    'normal Collision Monitor output is temporarily '
                    'replaced by the independently rear-scan-guarded '
                    'bounded reverse command.'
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

    def physical_stability_ready_callback(
        self,
        message: Bool,
    ) -> None:
        self.physical_stability_ready = bool(message.data)
        self.evaluate_transition_and_stop_immediately()

    def motion_is_held(self) -> tuple[bool, str]:
        if not self.physical_stability_ready:
            return True, 'physical_stability_ready=false'

        if self.localization_state not in self.LOCALIZATION_MOTION_ALLOWED:
            return True, f'localization_state={self.localization_state}'

        if (
            self.navigation_status
            not in self.NORMAL_NAVIGATION_MOTION_ALLOWED
        ):
            return True, f'navigation_status={self.navigation_status}'

        return False, 'motion released'

    def evaluate_transition_and_stop_immediately(self) -> None:
        held, reason = self.motion_is_held()

        if held:
            # Do not wait for the periodic timer when recovery begins.
            # Invalidate the old controller command as well, so accepting a
            # later goal cannot briefly replay a pre-REACHED velocity.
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

    def publish_output(self) -> None:
        # SAFE_SHELF_ESCAPE_OVERRIDE
        if self.override_active:
            if not self.physical_stability_ready:
                self.publish_zero()
                return

            if (
                self.localization_state
                not in self.LOCALIZATION_MOTION_ALLOWED
            ):
                self.publish_zero()
                return

            if (
                self.navigation_status
                not in self.SHELF_ESCAPE_NAVIGATION_ALLOWED
            ):
                self.publish_zero()
                return

            if (
                self.latest_override_input is None
                or self.latest_override_wall_time is None
                or (
                    time.monotonic()
                    - self.latest_override_wall_time
                    > self.override_input_timeout_sec
                )
            ):
                self.publish_zero()
                return

            self.output_publisher.publish(
                self.copy_twist(self.latest_override_input)
            )
            return

        held, _ = self.motion_is_held()

        if held:
            self.publish_zero()
            return

        if (
            self.latest_input is None
            or self.latest_input_wall_time is None
            or (
                time.monotonic() - self.latest_input_wall_time
                > self.input_timeout_sec
            )
        ):
            # A stale command must never remain latched at Gazebo.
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

