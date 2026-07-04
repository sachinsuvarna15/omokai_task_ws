#!/usr/bin/env python3

import re
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node

from visualization_msgs.msg import Marker, MarkerArray


FLOAT_RE = r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?'


class BookstoreDynamicObjectTracker(Node):

    def __init__(self):
        super().__init__('bookstore_dynamic_object_tracker')

        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('gz_pose_topic', '/world/default/pose/info')

        self.frame_id = self.get_parameter('frame_id').value
        self.gz_pose_topic = self.get_parameter('gz_pose_topic').value

        self.targets = {
            'water_bottle_1': {
                'id': 1,
                'type': Marker.CYLINDER,
                'scale': (0.18, 0.18, 0.45),
                'center_z_offset': 0.22,
                'color': (0.0, 0.5, 1.0, 0.85),
                'label_id': 101,
            },
            'lunch_bag_1': {
                'id': 2,
                'type': Marker.CUBE,
                'scale': (0.55, 0.35, 0.35),
                'center_z_offset': 0.17,
                'color': (1.0, 0.6, 0.0, 0.85),
                'label_id': 102,
            },
            'dry_bag_1': {
                'id': 3,
                'type': Marker.CUBE,
                'scale': (0.50, 0.35, 0.35),
                'center_z_offset': 0.17,
                'color': (0.8, 0.2, 1.0, 0.85),
                'label_id': 103,
            },
        }

        self.latest_poses = {}
        self.lock = threading.Lock()

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/bookstore/object_markers',
            10
        )

        self.timer = self.create_timer(0.2, self.publish_markers)

        self.listener_thread = threading.Thread(
            target=self.gz_pose_listener,
            daemon=True
        )
        self.listener_thread.start()

        self.get_logger().info('Dynamic Bookstore Object Tracker Started')
        self.get_logger().info(f'Reading Gazebo poses from: {self.gz_pose_topic}')
        self.get_logger().info('Publishing RViz markers on: /bookstore/object_markers')

    def gz_pose_listener(self):
        while rclpy.ok():
            try:
                process = subprocess.Popen(
                    ['gz', 'topic', '-e', '-t', self.gz_pose_topic],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1
                )

                in_pose_block = False
                brace_depth = 0
                block_lines = []

                for line in process.stdout:
                    stripped = line.strip()

                    if stripped == 'pose {':
                        in_pose_block = True
                        brace_depth = 1
                        block_lines = [line]
                        continue

                    if in_pose_block:
                        block_lines.append(line)
                        brace_depth += line.count('{')
                        brace_depth -= line.count('}')

                        if brace_depth <= 0:
                            self.parse_pose_block(''.join(block_lines))
                            in_pose_block = False
                            block_lines = []

            except Exception as exc:
                self.get_logger().warn(f'Gazebo pose listener error: {exc}')

            time.sleep(1.0)

    def parse_pose_block(self, text):
        name_match = re.search(r'name:\s*"([^"]+)"', text)
        if not name_match:
            return

        name = name_match.group(1)

        if name not in self.targets:
            return

        pos_match = re.search(
            rf'position\s*\{{.*?x:\s*({FLOAT_RE}).*?y:\s*({FLOAT_RE}).*?z:\s*({FLOAT_RE})',
            text,
            re.DOTALL
        )

        if not pos_match:
            return

        ori_match = re.search(
            rf'orientation\s*\{{.*?x:\s*({FLOAT_RE}).*?y:\s*({FLOAT_RE}).*?z:\s*({FLOAT_RE}).*?w:\s*({FLOAT_RE})',
            text,
            re.DOTALL
        )

        pose_data = {
            'x': float(pos_match.group(1)),
            'y': float(pos_match.group(2)),
            'z': float(pos_match.group(3)),
            'qx': 0.0,
            'qy': 0.0,
            'qz': 0.0,
            'qw': 1.0,
        }

        if ori_match:
            pose_data['qx'] = float(ori_match.group(1))
            pose_data['qy'] = float(ori_match.group(2))
            pose_data['qz'] = float(ori_match.group(3))
            pose_data['qw'] = float(ori_match.group(4))

        with self.lock:
            self.latest_poses[name] = pose_data

    def create_object_marker(self, name, pose_data, cfg):
        marker = Marker()

        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self.frame_id

        marker.ns = 'bookstore_dynamic_objects'
        marker.id = cfg['id']
        marker.type = cfg['type']
        marker.action = Marker.ADD

        marker.pose.position.x = pose_data['x']
        marker.pose.position.y = pose_data['y']
        marker.pose.position.z = pose_data['z'] + cfg['center_z_offset']

        marker.pose.orientation.x = pose_data['qx']
        marker.pose.orientation.y = pose_data['qy']
        marker.pose.orientation.z = pose_data['qz']
        marker.pose.orientation.w = pose_data['qw']

        marker.scale.x = cfg['scale'][0]
        marker.scale.y = cfg['scale'][1]
        marker.scale.z = cfg['scale'][2]

        marker.color.r = cfg['color'][0]
        marker.color.g = cfg['color'][1]
        marker.color.b = cfg['color'][2]
        marker.color.a = cfg['color'][3]

        marker.lifetime.sec = 0

        return marker

    def create_text_marker(self, name, pose_data, cfg):
        marker = Marker()

        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self.frame_id

        marker.ns = 'bookstore_dynamic_object_labels'
        marker.id = cfg['label_id']
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = pose_data['x']
        marker.pose.position.y = pose_data['y']
        marker.pose.position.z = pose_data['z'] + cfg['center_z_offset'] + 0.45

        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.35

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.text = name
        marker.lifetime.sec = 0

        return marker

    def publish_markers(self):
        marker_array = MarkerArray()

        with self.lock:
            poses_copy = dict(self.latest_poses)

        for name, cfg in self.targets.items():
            if name not in poses_copy:
                continue

            pose_data = poses_copy[name]

            marker_array.markers.append(
                self.create_object_marker(name, pose_data, cfg)
            )

            marker_array.markers.append(
                self.create_text_marker(name, pose_data, cfg)
            )

        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = BookstoreDynamicObjectTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
