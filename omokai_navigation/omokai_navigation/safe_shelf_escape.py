#!/usr/bin/env python3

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
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class SafeShelfEscape(Node):
    """Proximity-only, rear-scan-guarded reverse stage.

    This node never turns randomly and never moves forward.

    It starts only when:
      - the router enters ESCAPE_CHECK after a Nav2 abort;
      - localization is accepted;
      - a fresh LaserScan proves an obstacle is close in front;
      - a fresh LaserScan proves enough rear clearance exists.

    After the bounded reverse, it reports REVERSED. The router then clears
    costmaps, computes a real fresh path, and invokes Nav2's collision-checked
    Spin action using the heading of that path.
    """

    LOCALIZATION_ALLOWED = {
        'IDLE',
        'LOCALIZATION_READY',
    }

    NAVIGATION_ALLOWED = {
        'IDLE',
        'ABORTED',
        'CANCELED',
        'REACHED',
        'ERROR',
        'ESCAPE_CHECK',
        'ESCAPING',
    }

    def __init__(self) -> None:
        super().__init__('safe_shelf_escape')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter(
            'localization_state_topic',
            '/omokai/robot_1/localization/state',
        )
        self.declare_parameter(
            'navigation_status_topic',
            '/omokai/navigation/robot_1/status',
        )

        # PHYSICAL_STABILITY_SHELF_V1
        self.declare_parameter(
            'physical_stability_ready_topic',
            '/omokai/robot_1/physical_stability/ready',
        )

        self.declare_parameter(
            'command_topic',
            '/omokai/robot_1/shelf_escape/cmd_vel',
        )
        self.declare_parameter(
            'active_topic',
            '/omokai/robot_1/shelf_escape/active',
        )
        self.declare_parameter(
            'status_topic',
            '/omokai/robot_1/shelf_escape/status',
        )
        self.declare_parameter(
            'start_service',
            '/omokai/robot_1/shelf_escape/start',
        )

        self.declare_parameter('automatic_mode_enabled', True)
        self.declare_parameter('front_sector_half_angle_deg', 70.0)
        self.declare_parameter('rear_sector_half_angle_deg', 60.0)
        self.declare_parameter(
            'maximum_front_clearance_for_escape_m',
            0.45,
        )
        self.declare_parameter('minimum_valid_front_beams', 8)
        self.declare_parameter('minimum_valid_rear_beams', 8)

        self.declare_parameter('reverse_speed_mps', -0.05)
        self.declare_parameter('max_reverse_distance_m', 0.20)
        self.declare_parameter('required_start_clearance_m', 0.38)
        self.declare_parameter('stop_clearance_m', 0.25)

        self.declare_parameter('input_freshness_wall_sec', 0.75)
        self.declare_parameter('timeout_wall_sec', 15.0)
        self.declare_parameter('command_rate_hz', 20.0)

        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        localization_topic = str(
            self.get_parameter('localization_state_topic').value
        )
        navigation_topic = str(
            self.get_parameter('navigation_status_topic').value
        )
        physical_stability_topic = str(
            self.get_parameter(
                'physical_stability_ready_topic'
            ).value
        )
        command_topic = str(
            self.get_parameter('command_topic').value
        )
        active_topic = str(
            self.get_parameter('active_topic').value
        )
        status_topic = str(
            self.get_parameter('status_topic').value
        )
        start_service = str(
            self.get_parameter('start_service').value
        )

        self.automatic_mode_enabled = bool(
            self.get_parameter('automatic_mode_enabled').value
        )
        self.front_half_angle = math.radians(
            self.clamp(
                float(
                    self.get_parameter(
                        'front_sector_half_angle_deg'
                    ).value
                ),
                10.0,
                90.0,
            )
        )
        self.rear_half_angle = math.radians(
            self.clamp(
                float(
                    self.get_parameter(
                        'rear_sector_half_angle_deg'
                    ).value
                ),
                10.0,
                90.0,
            )
        )
        self.maximum_front_clearance = max(
            0.15,
            float(
                self.get_parameter(
                    'maximum_front_clearance_for_escape_m'
                ).value
            ),
        )
        self.minimum_valid_front_beams = max(
            3,
            int(
                self.get_parameter(
                    'minimum_valid_front_beams'
                ).value
            ),
        )
        self.minimum_valid_rear_beams = max(
            3,
            int(
                self.get_parameter(
                    'minimum_valid_rear_beams'
                ).value
            ),
        )

        self.reverse_speed = min(
            -0.01,
            float(self.get_parameter('reverse_speed_mps').value),
        )
        self.max_reverse_distance = max(
            0.02,
            float(
                self.get_parameter(
                    'max_reverse_distance_m'
                ).value
            ),
        )
        self.required_start_clearance = max(
            0.20,
            float(
                self.get_parameter(
                    'required_start_clearance_m'
                ).value
            ),
        )
        self.stop_clearance = max(
            0.15,
            float(
                self.get_parameter(
                    'stop_clearance_m'
                ).value
            ),
        )
        self.input_freshness = max(
            0.10,
            float(
                self.get_parameter(
                    'input_freshness_wall_sec'
                ).value
            ),
        )
        self.timeout_wall = max(
            2.0,
            float(
                self.get_parameter(
                    'timeout_wall_sec'
                ).value
            ),
        )
        command_rate_hz = max(
            5.0,
            float(
                self.get_parameter(
                    'command_rate_hz'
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

        self.command_pub = self.create_publisher(
            Twist,
            command_topic,
            10,
        )
        self.active_pub = self.create_publisher(
            Bool,
            active_topic,
            retained_qos,
        )
        self.status_pub = self.create_publisher(
            String,
            status_topic,
            retained_qos,
        )

        self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            sensor_qos,
        )
        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            sensor_qos,
        )
        self.create_subscription(
            String,
            localization_topic,
            self.localization_callback,
            retained_qos,
        )
        self.create_subscription(
            String,
            navigation_topic,
            self.navigation_callback,
            retained_qos,
        )
        self.create_subscription(
            Bool,
            physical_stability_topic,
            self.physical_stability_callback,
            retained_qos,
        )

        self.start_srv = self.create_service(
            Trigger,
            start_service,
            self.start_callback,
        )

        self.latest_scan: Optional[LaserScan] = None
        self.latest_scan_wall: Optional[float] = None
        self.latest_odom: Optional[Odometry] = None
        self.latest_odom_wall: Optional[float] = None

        self.localization_state = 'UNKNOWN'
        self.navigation_status = 'UNKNOWN'

        # No reverse motion until the retained supervisor state arrives.
        self.physical_stability_ready = False

        self.active = False
        self.auto_start_pending = False
        self.source = 'none'
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_wall = 0.0
        self.current_reverse_distance = 0.0

        self.timer = self.create_timer(
            1.0 / command_rate_hz,
            self.control_tick,
        )

        self.publish_active(False)
        self.publish_status('IDLE')

        self.get_logger().info(
            'Proximity-only reverse stage ready | '
            f'service={start_service} | '
            f'front_trigger<={self.maximum_front_clearance:.3f}m | '
            f'reverse<={self.max_reverse_distance:.3f}m | '
            f'automatic={self.automatic_mode_enabled}'
        )

    @staticmethod
    def clamp(value: float, minimum: float, maximum: float) -> float:
        return max(minimum, min(maximum, value))

    def scan_callback(self, msg: LaserScan) -> None:
        self.latest_scan = msg
        self.latest_scan_wall = time.monotonic()

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg
        self.latest_odom_wall = time.monotonic()

    def localization_callback(self, msg: String) -> None:
        self.localization_state = str(msg.data).strip().upper()

    def physical_stability_callback(self, msg: Bool) -> None:
        self.physical_stability_ready = bool(msg.data)

        if not self.physical_stability_ready:
            self.auto_start_pending = False

            if self.active:
                self.finish(
                    'ABORTED | physical stability is not ready',
                    warning=True,
                )
            else:
                self.publish_zero()
                self.publish_active(False)

    def navigation_callback(self, msg: String) -> None:
        previous = self.navigation_status
        self.navigation_status = (
            str(msg.data)
            .split('|', 1)[0]
            .strip()
            .upper()
        )

        if (
            self.automatic_mode_enabled
            and self.physical_stability_ready
            and self.navigation_status == 'ESCAPE_CHECK'
            and previous != 'ESCAPE_CHECK'
            and not self.active
        ):
            self.auto_start_pending = True

    def publish_active(self, value: bool) -> None:
        msg = Bool()
        msg.data = bool(value)
        self.active_pub.publish(msg)

    def publish_status(self, value: str) -> None:
        msg = String()
        msg.data = str(value)
        self.status_pub.publish(msg)

    def publish_zero(self) -> None:
        self.command_pub.publish(Twist())

    def inputs_fresh(self) -> tuple[bool, str]:
        now = time.monotonic()

        if self.latest_scan is None or self.latest_scan_wall is None:
            return False, 'No LaserScan has been received.'

        if self.latest_odom is None or self.latest_odom_wall is None:
            return False, 'No odometry has been received.'

        scan_age = now - self.latest_scan_wall
        odom_age = now - self.latest_odom_wall

        if scan_age > self.input_freshness:
            return False, f'LaserScan is stale ({scan_age:.2f}s wall time).'

        if odom_age > self.input_freshness:
            return False, f'Odometry is stale ({odom_age:.2f}s wall time).'

        return True, 'fresh'

    @staticmethod
    def wrapped_angle_difference(
        angle: float,
        reference: float,
    ) -> float:
        return math.atan2(
            math.sin(angle - reference),
            math.cos(angle - reference),
        )

    def sector_clearance(
        self,
        reference_angle: float,
        half_angle: float,
        minimum_beams: int,
    ) -> tuple[Optional[float], int]:
        scan = self.latest_scan
        if scan is None:
            return None, 0

        values = []

        for index, raw_range in enumerate(scan.ranges):
            value = float(raw_range)

            if math.isnan(value):
                continue

            if math.isinf(value):
                if value > 0.0:
                    value = float(scan.range_max)
                else:
                    continue

            if value < float(scan.range_min):
                continue
            if value > float(scan.range_max):
                continue

            angle = (
                float(scan.angle_min)
                + index * float(scan.angle_increment)
            )
            difference = self.wrapped_angle_difference(
                angle,
                reference_angle,
            )

            if abs(difference) <= half_angle:
                values.append(value)

        if len(values) < minimum_beams:
            return None, len(values)

        return min(values), len(values)

    def front_clearance(self) -> tuple[Optional[float], int]:
        return self.sector_clearance(
            0.0,
            self.front_half_angle,
            self.minimum_valid_front_beams,
        )

    def rear_clearance(self) -> tuple[Optional[float], int]:
        return self.sector_clearance(
            math.pi,
            self.rear_half_angle,
            self.minimum_valid_rear_beams,
        )

    def validate_start(self) -> tuple[bool, str, float, float]:
        if not self.physical_stability_ready:
            return (
                False,
                'physical stability is not ready',
                math.nan,
                math.nan,
            )

        if self.localization_state not in self.LOCALIZATION_ALLOWED:
            return (
                False,
                f'localization state is {self.localization_state}',
                math.nan,
                math.nan,
            )

        if self.navigation_status not in self.NAVIGATION_ALLOWED:
            return (
                False,
                f'navigation status is {self.navigation_status}',
                math.nan,
                math.nan,
            )

        fresh, reason = self.inputs_fresh()
        if not fresh:
            return False, reason, math.nan, math.nan

        front, front_beams = self.front_clearance()
        if front is None:
            return (
                False,
                'not enough valid front LaserScan beams '
                f'({front_beams})',
                math.nan,
                math.nan,
            )

        rear, rear_beams = self.rear_clearance()
        if rear is None:
            return (
                False,
                'not enough valid rear LaserScan beams '
                f'({rear_beams})',
                front,
                math.nan,
            )

        if front > self.maximum_front_clearance:
            return (
                False,
                'near-obstacle condition is not present: '
                f'front clearance={front:.3f} m, threshold='
                f'{self.maximum_front_clearance:.3f} m',
                front,
                rear,
            )

        if rear < self.required_start_clearance:
            return (
                False,
                f'rear clearance {rear:.3f} m is below required '
                f'{self.required_start_clearance:.3f} m',
                front,
                rear,
            )

        return True, 'accepted', front, rear

    def begin_escape(
        self,
        front: float,
        rear: float,
        source: str,
    ) -> None:
        rear_limited_distance = rear - self.stop_clearance - 0.05
        self.current_reverse_distance = min(
            self.max_reverse_distance,
            max(0.05, rear_limited_distance),
        )

        odom = self.latest_odom
        assert odom is not None

        self.source = source
        self.start_x = float(odom.pose.pose.position.x)
        self.start_y = float(odom.pose.pose.position.y)
        self.start_wall = time.monotonic()
        self.active = True
        self.auto_start_pending = False

        self.publish_zero()
        self.publish_active(True)
        self.publish_status(
            'ACTIVE | '
            f'source={source} | phase=REVERSE | '
            f'front_clearance={front:.3f}m | '
            f'rear_clearance={rear:.3f}m | '
            f'reverse_target={self.current_reverse_distance:.3f}m'
        )

        self.get_logger().warning(
            'PROXIMITY-ONLY REVERSE STARTED | '
            f'source={source} | '
            f'front={front:.3f}m <= '
            f'{self.maximum_front_clearance:.3f}m | '
            f'rear={rear:.3f}m | '
            f'reverse_target={self.current_reverse_distance:.3f}m'
        )

    def start_callback(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if self.active:
            response.success = False
            response.message = 'Obstacle escape is already active.'
            return response

        accepted, reason, front, rear = self.validate_start()
        if not accepted:
            response.success = False
            response.message = f'Obstacle escape rejected: {reason}.'
            self.publish_status(f'REJECTED | manual | {reason}')
            return response

        self.begin_escape(front, rear, 'manual')
        response.success = True
        response.message = (
            'Proximity-only reverse started. '
            f'Front={front:.3f} m, rear={rear:.3f} m.'
        )
        return response

    def finish(self, status: str, warning: bool = False) -> None:
        self.publish_zero()
        self.active = False
        self.publish_active(False)
        self.publish_status(status)

        if warning:
            self.get_logger().warning(status)
        else:
            self.get_logger().info(status)

    def distance_traveled(self) -> float:
        odom = self.latest_odom
        assert odom is not None
        dx = float(odom.pose.pose.position.x) - self.start_x
        dy = float(odom.pose.pose.position.y) - self.start_y
        return math.hypot(dx, dy)

    def control_tick(self) -> None:
        if not self.active and self.auto_start_pending:
            self.auto_start_pending = False
            accepted, reason, front, rear = self.validate_start()

            if not accepted:
                status = f'REJECTED | automatic | {reason}'
                self.publish_status(status)
                self.get_logger().warning(status)
                return

            self.begin_escape(front, rear, 'automatic')

        if not self.active:
            return

        if not self.physical_stability_ready:
            self.finish(
                'ABORTED | physical stability is not ready',
                warning=True,
            )
            return

        if self.localization_state not in self.LOCALIZATION_ALLOWED:
            self.finish(
                'ABORTED | localization changed to '
                f'{self.localization_state}',
                warning=True,
            )
            return

        if self.navigation_status not in self.NAVIGATION_ALLOWED:
            self.finish(
                'ABORTED | navigation changed to '
                f'{self.navigation_status}',
                warning=True,
            )
            return

        fresh, reason = self.inputs_fresh()
        if not fresh:
            self.finish(f'ABORTED | {reason}', warning=True)
            return

        if time.monotonic() - self.start_wall > self.timeout_wall:
            self.finish(
                'ABORTED | reverse wall-clock timeout',
                warning=True,
            )
            return

        rear, beam_count = self.rear_clearance()
        if rear is None:
            self.finish(
                'ABORTED | insufficient valid rear LaserScan '
                f'beams ({beam_count})',
                warning=True,
            )
            return

        if rear <= self.stop_clearance:
            self.finish(
                'BLOCKED | rear clearance fell to '
                f'{rear:.3f} m',
                warning=True,
            )
            return

        distance = self.distance_traveled()
        if distance >= self.current_reverse_distance:
            self.finish(
                'REVERSED | proximity-only reverse complete | '
                f'distance={distance:.3f}m | '
                f'final_rear_clearance={rear:.3f}m'
            )
            return

        command = Twist()
        command.linear.x = self.reverse_speed
        self.command_pub.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafeShelfEscape()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_zero()
            node.publish_active(False)
        except Exception:
            pass

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
