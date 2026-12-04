#!/usr/bin/env python3

import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String


class EntryPaceProxy(Node):
    def __init__(self):
        super().__init__('entry_pace_proxy')
        self.declare_parameter('robot_id', 'robot_1')
        self.declare_parameter('raw_topic', '/robot_1/cmd_vel_collision_checked')
        self.declare_parameter('output_topic', '/robot_1/cmd_vel_entry_paced')
        self.declare_parameter('scale_topic', '/omokai/fleet/formation/leader_entry_pace_scale')
        self.declare_parameter(
            'selected_leader_topic',
            '/omokai/fleet/formation/selected_leader',
        )
        self.declare_parameter('scale_timeout_sec', 0.60)
        self.declare_parameter('scale_down_per_sec', 0.80)
        self.declare_parameter('scale_up_per_sec', 0.30)

        self.robot_id = str(self.get_parameter('robot_id').value).strip()
        self.raw_topic = str(self.get_parameter('raw_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.scale_topic = str(self.get_parameter('scale_topic').value)
        self.selected_leader_topic = str(
            self.get_parameter('selected_leader_topic').value
        )
        self.timeout = float(self.get_parameter('scale_timeout_sec').value)
        self.down = float(self.get_parameter('scale_down_per_sec').value)
        self.up = float(self.get_parameter('scale_up_per_sec').value)

        self.target = 1.0
        self.applied = 1.0
        self.scale_wall = 0.0
        self.have_scale = False
        self.last_cmd_wall = 0.0
        self.last_log_wall = 0.0

        # Safe compatibility default. Until a retained selected-leader sample
        # arrives, only robot_1 may consume leader pacing. This matches the
        # still-active coordinator R1-only safety restriction.
        self.selected_leader = 'robot_1'

        self.pub = self.create_publisher(Twist, self.output_topic, 20)
        self.create_subscription(Float64, self.scale_topic, self._scale_cb, 20)
        self.create_subscription(Twist, self.raw_topic, self._raw_cb, 20)

        selected_leader_qos = QoSProfile(depth=1)
        selected_leader_qos.reliability = ReliabilityPolicy.RELIABLE
        selected_leader_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.create_subscription(
            String,
            self.selected_leader_topic,
            self._selected_leader_cb,
            selected_leader_qos,
        )

        self.get_logger().warning(
            'OMOKAI ENTRY PACE PROXY V1 STAGE2FB1 READY | '
            f'robot={self.robot_id} | '
            f'raw={self.raw_topic} | output={self.output_topic} | '
            f'scale={self.scale_topic} | '
            f'selected_leader={self.selected_leader_topic} | '
            'nonleader_scale=1.0 | stale_scale=1.0 | '
            'position=AFTER_COLLISION_MONITOR_BEFORE_RECOVERY_GATE | '
            'shelf_escape=BYPASS'
        )

    @staticmethod
    def clamp(v, lo, hi):
        return min(hi, max(lo, v))

    def _selected_leader_cb(self, msg: String):
        leader = str(msg.data).strip()

        if leader not in ('robot_1', 'robot_2', 'robot_3'):
            self.get_logger().warning(
                'OMOKAI ENTRY PACE PROXY INVALID SELECTED LEADER IGNORED | '
                f'robot={self.robot_id} | requested={leader!r}'
            )
            return

        previous = self.selected_leader
        self.selected_leader = leader

        if previous != leader:
            # Switching away from leader authority changes the effective
            # target to 1.0. Preserve the existing scale-up slew so command
            # magnitude returns smoothly instead of jumping instantaneously.
            if self.robot_id != leader:
                self.target = 1.0
                self.have_scale = False
                self.scale_wall = 0.0

            self.get_logger().warning(
                'OMOKAI ENTRY PACE PROXY LEADER ROLE | '
                f'robot={self.robot_id} | selected_leader={leader} | '
                f'is_leader={self.robot_id == leader}'
            )

    def _scale_cb(self, msg: Float64):
        self.target = self.clamp(float(msg.data), 0.0, 1.0)
        self.scale_wall = time.monotonic()
        self.have_scale = True

    def _raw_cb(self, msg: Twist):
        now = time.monotonic()
        is_selected_leader = self.robot_id == self.selected_leader

        target = (
            self.target
            if (
                is_selected_leader
                and self.have_scale
                and now - self.scale_wall <= self.timeout
            )
            else 1.0
        )
        dt = 0.05 if self.last_cmd_wall <= 0.0 else self.clamp(now - self.last_cmd_wall, 0.001, 0.20)
        self.last_cmd_wall = now
        rate = self.down if target < self.applied else self.up
        delta = max(0.0, rate) * dt
        self.applied = self.clamp(target, self.applied - delta, self.applied + delta)

        out = Twist()
        out.linear.x = msg.linear.x * self.applied
        out.linear.y = msg.linear.y * self.applied
        out.linear.z = msg.linear.z * self.applied
        out.angular.x = msg.angular.x * self.applied
        out.angular.y = msg.angular.y * self.applied
        out.angular.z = msg.angular.z * self.applied
        self.pub.publish(out)

        if now - self.last_log_wall >= 1.0:
            self.last_log_wall = now
            fresh = self.have_scale and now - self.scale_wall <= self.timeout
            self.get_logger().info(
                'OMOKAI ENTRY PACE PROXY V1 STAGE2FB1 | '
                f'robot={self.robot_id} | '
                f'selected_leader={self.selected_leader} | '
                f'is_leader={is_selected_leader} | '
                f'fresh={fresh} | target={target:.2f} | applied={self.applied:.2f} | '
                f'raw=({msg.linear.x:.3f},{msg.angular.z:.3f}) | '
                f'out=({out.linear.x:.3f},{out.angular.z:.3f})'
            )


def main(args=None):
    rclpy.init(args=args)
    node = EntryPaceProxy()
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
