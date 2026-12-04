#!/usr/bin/env python3
from __future__ import annotations

import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class FormationCmdStatusMux(Node):
    def __init__(self) -> None:
        super().__init__('formation_cmd_status_mux')
        self.declare_parameter('robot_id', 'robot_2')
        self.declare_parameter('nav2_input_topic', '/omokai_tb3_rgbd1/cmd_vel_nav2_raw')
        self.declare_parameter('formation_input_topic', '/omokai/robot_2/formation/cmd_vel_raw')
        self.declare_parameter('output_topic', '/omokai_tb3_rgbd1/cmd_vel_nav')
        self.declare_parameter('owner_topic', '/omokai/fleet/formation/robot_2/owner')
        self.declare_parameter('router_status_topic', '/omokai/navigation/robot_2/router_status')
        self.declare_parameter('canonical_status_topic', '/omokai/navigation/robot_2/status')
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('nav2_timeout_sec', 0.35)
        self.declare_parameter('formation_timeout_sec', 0.25)

        self.robot_id = str(self.get_parameter('robot_id').value)
        nav2_topic = str(self.get_parameter('nav2_input_topic').value)
        formation_topic = str(self.get_parameter('formation_input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        owner_topic = str(self.get_parameter('owner_topic').value)
        router_status_topic = str(self.get_parameter('router_status_topic').value)
        canonical_status_topic = str(self.get_parameter('canonical_status_topic').value)
        hz = max(10.0, float(self.get_parameter('publish_rate_hz').value))
        self.nav2_timeout = max(0.10, float(self.get_parameter('nav2_timeout_sec').value))
        self.formation_timeout = max(0.10, float(self.get_parameter('formation_timeout_sec').value))

        retained = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Twist, nav2_topic, self.nav2_cb, 10)
        self.create_subscription(Twist, formation_topic, self.formation_cb, 10)
        self.create_subscription(String, owner_topic, self.owner_cb, retained)
        self.create_subscription(String, router_status_topic, self.router_status_cb, retained)
        self.cmd_pub = self.create_publisher(Twist, output_topic, 10)
        self.status_pub = self.create_publisher(String, canonical_status_topic, retained)

        self.owner = 'NAV2'
        self.router_status = 'IDLE'
        self.nav2_cmd: Optional[Twist] = None
        self.nav2_wall: Optional[float] = None
        self.formation_cmd: Optional[Twist] = None
        self.formation_wall: Optional[float] = None
        self.last_status = ''
        self.create_timer(1.0 / hz, self.tick)
        self.publish_status('IDLE')
        self.get_logger().info(f'FormationCmdStatusMux V7.1 ready | robot={self.robot_id} | nav2={nav2_topic} | formation={formation_topic} | out={output_topic}')

    @staticmethod
    def copy_twist(msg: Twist) -> Twist:
        out = Twist(); out.linear.x = float(msg.linear.x); out.linear.y = float(msg.linear.y); out.linear.z = float(msg.linear.z); out.angular.x = float(msg.angular.x); out.angular.y = float(msg.angular.y); out.angular.z = float(msg.angular.z); return out

    def nav2_cb(self, msg: Twist) -> None:
        self.nav2_cmd = self.copy_twist(msg); self.nav2_wall = time.monotonic()

    def formation_cb(self, msg: Twist) -> None:
        self.formation_cmd = self.copy_twist(msg); self.formation_wall = time.monotonic()

    def router_status_cb(self, msg: String) -> None:
        self.router_status = str(msg.data).strip() or 'IDLE'
        if self.owner == 'NAV2':
            self.publish_status(self.router_status)

    def owner_cb(self, msg: String) -> None:
        requested = str(msg.data).strip().upper() or 'NAV2'
        if requested not in {'NAV2', 'SENDING', 'FORMATION', 'PAUSED', 'CANCELED', 'STOPPED'}:
            requested = 'STOPPED'
        if requested != self.owner:
            self.cmd_pub.publish(Twist())
            self.nav2_cmd = None; self.nav2_wall = None
            self.formation_cmd = None; self.formation_wall = None
            self.get_logger().warning(f'COMMAND OWNER CHANGE | robot={self.robot_id} | {self.owner}->{requested}')
        self.owner = requested
        self.publish_effective_status()

    def publish_status(self, status: str) -> None:
        if status != self.last_status:
            self.last_status = status
            self.get_logger().info(f'EFFECTIVE NAV STATUS | robot={self.robot_id} | {status}')
        self.status_pub.publish(String(data=status))

    def publish_effective_status(self) -> None:
        if self.owner == 'NAV2': self.publish_status(self.router_status)
        # Keep canonical status tokens byte-simple. Existing recovery gate, MotionLock,
        # Fleet State and recovery logic already understand these exact tokens.
        elif self.owner == 'SENDING': self.publish_status('SENDING')
        elif self.owner == 'FORMATION': self.publish_status('NAVIGATING')
        elif self.owner == 'PAUSED': self.publish_status('PAUSED')
        elif self.owner == 'CANCELED': self.publish_status('CANCELED')
        else: self.publish_status('IDLE')

    def tick(self) -> None:
        now = time.monotonic()
        cmd = Twist()
        if self.owner == 'NAV2':
            if self.nav2_cmd is not None and self.nav2_wall is not None and now - self.nav2_wall <= self.nav2_timeout:
                cmd = self.copy_twist(self.nav2_cmd)
        elif self.owner == 'FORMATION':
            if self.formation_cmd is not None and self.formation_wall is not None and now - self.formation_wall <= self.formation_timeout:
                cmd = self.copy_twist(self.formation_cmd)
        self.cmd_pub.publish(cmd)
        self.publish_effective_status()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FormationCmdStatusMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try: node.cmd_pub.publish(Twist())
        except Exception: pass
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
