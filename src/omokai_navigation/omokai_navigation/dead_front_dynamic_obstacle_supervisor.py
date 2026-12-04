#!/usr/bin/env python3

import math
import time
from dataclasses import dataclass
from typing import Dict, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String


@dataclass
class RobotContext:
    router_status: str = 'UNKNOWN'
    physical_ready: bool = False
    localization_ready: bool = False
    latest_forward_command: float = 0.0
    latest_command_wall: Optional[float] = None
    blocked_scan_count: int = 0
    clear_scan_count: int = 0
    request_latched: bool = False
    escape_seen: bool = False
    cooldown_until_wall: float = 0.0
    last_request_wall: float = 0.0
    last_front_distance: Optional[float] = None


class DeadFrontDynamicObstacleSupervisor(Node):
    """Request a pause-like bounded escape only for a close dead-front object.

    Obstacles farther ahead or outside the narrow dead-front sector are left to
    the existing Nav2 costmap, path-validity checker, and normal replanning.
    This node never publishes velocity and never changes Collision Monitor.
    """

    ACTIVE_NAVIGATION_STATES = {'NAVIGATING'}
    ESCAPE_STATES = {
        'FRONT_OBSTACLE_HOLD',
        'FRONT_OBSTACLE_BLOCKED',
        'ESCAPE_CHECK',
        'ESCAPING',
        'ESCAPE_PLANNING',
        'ESCAPE_ALIGNING',
        'ESCAPE_RETRY',
    }
    TERMINAL_OR_RECOVERY_STATES = {
        'CANCELED',
        'ABORTED',
        'REACHED',
        'ERROR',
        'RECOVERING',
        'PHYSICAL_RECOVERY_HOLD',
        'SYNC_WAIT',
    }

    def __init__(self) -> None:
        super().__init__('dead_front_dynamic_obstacle_supervisor')

        self.declare_parameter('enabled', True)
        self.declare_parameter('dead_front_half_angle_deg', 12.0)
        self.declare_parameter('dead_front_trigger_distance_m', 0.40)
        self.declare_parameter('dead_front_release_distance_m', 0.48)
        self.declare_parameter('required_blocked_scans', 1)
        self.declare_parameter('required_clear_scans', 3)
        self.declare_parameter('minimum_valid_beams', 3)
        self.declare_parameter('minimum_forward_command_mps', 0.02)
        self.declare_parameter('command_freshness_wall_sec', 0.60)
        self.declare_parameter('post_escape_cooldown_wall_sec', 1.0)
        self.declare_parameter('request_repeat_guard_wall_sec', 1.0)

        self.enabled = bool(self.get_parameter('enabled').value)
        self.half_angle_rad = math.radians(
            max(1.0, float(self.get_parameter('dead_front_half_angle_deg').value))
        )
        self.trigger_distance = max(
            0.10,
            float(self.get_parameter('dead_front_trigger_distance_m').value),
        )
        self.release_distance = max(
            self.trigger_distance + 0.02,
            float(self.get_parameter('dead_front_release_distance_m').value),
        )
        self.required_blocked_scans = max(
            1,
            int(self.get_parameter('required_blocked_scans').value),
        )
        self.required_clear_scans = max(
            1,
            int(self.get_parameter('required_clear_scans').value),
        )
        self.minimum_valid_beams = max(
            1,
            int(self.get_parameter('minimum_valid_beams').value),
        )
        self.minimum_forward_command = max(
            0.0,
            float(self.get_parameter('minimum_forward_command_mps').value),
        )
        self.command_freshness = max(
            0.10,
            float(self.get_parameter('command_freshness_wall_sec').value),
        )
        self.post_escape_cooldown = max(
            0.0,
            float(self.get_parameter('post_escape_cooldown_wall_sec').value),
        )
        self.request_repeat_guard = max(
            0.25,
            float(self.get_parameter('request_repeat_guard_wall_sec').value),
        )

        self.contexts: Dict[str, RobotContext] = {
            robot_id: RobotContext()
            for robot_id in ('robot_1', 'robot_2', 'robot_3')
        }

        scan_topics = {
            'robot_1': '/scan',
            'robot_2': '/omokai_tb3_rgbd1/scan',
            'robot_3': '/omokai_tb3_rgbd2/scan',
        }
        command_topics = {
            'robot_1': '/robot_1/cmd_vel_smoothed',
            'robot_2': '/omokai_tb3_rgbd1/cmd_vel_smoothed',
            'robot_3': '/omokai_tb3_rgbd2/cmd_vel_smoothed',
        }
        router_status_topics = {
            robot_id: f'/omokai/navigation/{robot_id}/status'
            for robot_id in self.contexts
        }
        physical_ready_topics = {
            robot_id: f'/omokai/{robot_id}/physical_stability/ready'
            for robot_id in self.contexts
        }
        localization_ready_topics = {
            robot_id: f'/omokai/{robot_id}/localization/ready'
            for robot_id in self.contexts
        }

        sensor_qos = QoSProfile(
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

        self.request_publisher = self.create_publisher(
            String,
            '/omokai/navigation/dead_front_obstacle_request',
            10,
        )
        self.status_publisher = self.create_publisher(
            String,
            '/omokai/navigation/dead_front_obstacle_status',
            retained_qos,
        )

        self.subscription_handles = []
        for robot_id in self.contexts:
            self.subscription_handles.extend([
                self.create_subscription(
                    LaserScan,
                    scan_topics[robot_id],
                    lambda message, rid=robot_id: self.scan_callback(rid, message),
                    sensor_qos,
                ),
                self.create_subscription(
                    Twist,
                    command_topics[robot_id],
                    lambda message, rid=robot_id: self.command_callback(rid, message),
                    sensor_qos,
                ),
                self.create_subscription(
                    String,
                    router_status_topics[robot_id],
                    lambda message, rid=robot_id: self.router_status_callback(rid, message),
                    retained_qos,
                ),
                self.create_subscription(
                    Bool,
                    physical_ready_topics[robot_id],
                    lambda message, rid=robot_id: self.physical_ready_callback(rid, message),
                    retained_qos,
                ),
                self.create_subscription(
                    Bool,
                    localization_ready_topics[robot_id],
                    lambda message, rid=robot_id: self.localization_ready_callback(rid, message),
                    retained_qos,
                ),
            ])

        self.get_logger().info(
            'Dead-front dynamic-obstacle supervisor started | '
            f'enabled={self.enabled} | sector=+/-{math.degrees(self.half_angle_rad):.1f} deg | '
            f'trigger<={self.trigger_distance:.2f} m | '
            f'release>={self.release_distance:.2f} m | '
            'farther/path-side obstacles remain owned by normal Nav2 replanning.'
        )

    @staticmethod
    def status_prefix(value: str) -> str:
        return str(value).split('|', 1)[0].strip().upper()

    def command_callback(self, robot_id: str, message: Twist) -> None:
        context = self.contexts[robot_id]
        context.latest_forward_command = float(message.linear.x)
        context.latest_command_wall = time.monotonic()

    def physical_ready_callback(self, robot_id: str, message: Bool) -> None:
        context = self.contexts[robot_id]
        context.physical_ready = bool(message.data)
        if not context.physical_ready:
            self.reset_detection(context, clear_latch=True)

    def localization_ready_callback(self, robot_id: str, message: Bool) -> None:
        context = self.contexts[robot_id]
        context.localization_ready = bool(message.data)
        if not context.localization_ready:
            self.reset_detection(context, clear_latch=True)

    def router_status_callback(self, robot_id: str, message: String) -> None:
        context = self.contexts[robot_id]
        previous = context.router_status
        current = self.status_prefix(message.data)
        context.router_status = current

        if current in self.ESCAPE_STATES:
            context.request_latched = True
            context.escape_seen = True
            context.blocked_scan_count = 0
            return

        if current == 'NAVIGATING' and previous in self.ESCAPE_STATES:
            context.request_latched = False
            context.escape_seen = False
            context.blocked_scan_count = 0
            context.clear_scan_count = 0
            context.cooldown_until_wall = (
                time.monotonic() + self.post_escape_cooldown
            )
            self.publish_diagnostic(
                robot_id,
                'RESUMED_NORMAL_NAVIGATION',
                context.last_front_distance,
            )
            return

        if current in self.TERMINAL_OR_RECOVERY_STATES:
            self.reset_detection(context, clear_latch=True)

    @staticmethod
    def reset_detection(
        context: RobotContext,
        *,
        clear_latch: bool,
    ) -> None:
        context.blocked_scan_count = 0
        context.clear_scan_count = 0
        if clear_latch:
            context.request_latched = False
            context.escape_seen = False

    def front_sector_distances(self, message: LaserScan) -> list[float]:
        distances = []
        angle = float(message.angle_min)
        increment = float(message.angle_increment)
        minimum = max(0.02, float(message.range_min))
        maximum = min(float(message.range_max), self.release_distance + 0.25)

        for value in message.ranges:
            normalized_angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(normalized_angle) <= self.half_angle_rad:
                distance = float(value)
                if math.isfinite(distance) and minimum <= distance <= maximum:
                    distances.append(distance)
            angle += increment

        return distances

    def forward_command_is_fresh(self, context: RobotContext, now: float) -> bool:
        return bool(
            context.latest_command_wall is not None
            and now - context.latest_command_wall <= self.command_freshness
            and context.latest_forward_command >= self.minimum_forward_command
        )

    def scan_callback(self, robot_id: str, message: LaserScan) -> None:
        if not self.enabled:
            return

        context = self.contexts[robot_id]
        now = time.monotonic()
        distances = self.front_sector_distances(message)
        context.last_front_distance = min(distances) if distances else None

        close_beams = sum(
            1 for distance in distances
            if distance <= self.trigger_distance
        )
        dead_front_blocked = (
            close_beams >= self.minimum_valid_beams
            and context.last_front_distance is not None
            and context.last_front_distance <= self.trigger_distance
        )
        front_released = (
            context.last_front_distance is None
            or context.last_front_distance >= self.release_distance
        )

        if front_released:
            context.clear_scan_count += 1
            context.blocked_scan_count = 0
            if context.clear_scan_count >= self.required_clear_scans:
                if not context.escape_seen:
                    context.request_latched = False
                context.clear_scan_count = self.required_clear_scans
        else:
            context.clear_scan_count = 0

        eligible = bool(
            context.router_status in self.ACTIVE_NAVIGATION_STATES
            and context.physical_ready
            and context.localization_ready
            and not context.request_latched
            and now >= context.cooldown_until_wall
            and now - context.last_request_wall >= self.request_repeat_guard
            and self.forward_command_is_fresh(context, now)
        )

        if not eligible or not dead_front_blocked:
            if not dead_front_blocked:
                context.blocked_scan_count = 0
            return

        context.blocked_scan_count += 1
        if context.blocked_scan_count < self.required_blocked_scans:
            return

        context.request_latched = True
        context.escape_seen = False
        context.last_request_wall = now
        context.blocked_scan_count = 0

        request = String()
        request.data = robot_id
        self.request_publisher.publish(request)

        self.publish_diagnostic(
            robot_id,
            'DEAD_FRONT_ESCAPE_REQUESTED',
            context.last_front_distance,
        )
        self.get_logger().warning(
            'DEAD-FRONT DYNAMIC OBSTACLE | pause-like hold requested | '
            f'robot={robot_id} | distance={context.last_front_distance:.3f} m | '
            f'close_beams={close_beams} | '
            f'forward_command={context.latest_forward_command:.3f} m/s'
        )

    def publish_diagnostic(
        self,
        robot_id: str,
        state: str,
        distance: Optional[float],
    ) -> None:
        message = String()
        distance_text = 'unknown' if distance is None else f'{distance:.3f}'
        message.data = (
            f'{state} | robot={robot_id} | front_distance_m={distance_text}'
        )
        self.status_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DeadFrontDynamicObstacleSupervisor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
