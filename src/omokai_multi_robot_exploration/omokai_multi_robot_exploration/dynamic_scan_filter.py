#!/usr/bin/env python3

from __future__ import annotations

import copy
import math
from typing import List, Tuple

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


class DynamicScanFilter(Node):
    """Remove known moving agents only from the SLAM laser stream.

    Nav2 must continue to use the original raw scan so that it can avoid
    people and the other robots. SLAM Toolbox receives this filtered scan.
    Removed beams are written as NaN, which means "invalid measurement";
    they are not changed to infinity, because infinity can be interpreted as
    a clear ray extending to the sensor maximum range.
    """

    def __init__(self) -> None:
        super().__init__('dynamic_scan_filter')

        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_slam')
        self.declare_parameter(
            'dynamic_frames',
            Parameter.Type.STRING_ARRAY,
        )
        self.declare_parameter(
            'dynamic_radii',
            Parameter.Type.DOUBLE_ARRAY,
        )
        self.declare_parameter('tf_timeout', 0.05)
        self.declare_parameter('fallback_to_latest_tf', True)
        self.declare_parameter('publish_debug_every_n_scans', 100)

        self.input_topic = str(self.get_parameter('input_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.dynamic_frames = [
            str(value)
            for value in self.get_parameter('dynamic_frames').value
        ]
        radii = [
            float(value)
            for value in self.get_parameter('dynamic_radii').value
        ]

        if not radii:
            radii = [0.45] * len(self.dynamic_frames)
        if len(radii) != len(self.dynamic_frames):
            raise ValueError(
                'dynamic_frames and dynamic_radii must have equal lengths'
            )

        self.dynamic_agents: List[Tuple[str, float]] = list(
            zip(self.dynamic_frames, radii)
        )
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)
        self.fallback_to_latest_tf = bool(
            self.get_parameter('fallback_to_latest_tf').value
        )
        self.debug_every = max(
            1,
            int(
                self.get_parameter(
                    'publish_debug_every_n_scans'
                ).value
            ),
        )

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

        # Laser callbacks run in a separate callback group. This prevents the
        # first scan callback from blocking TF and /clock reception.
        self.scan_callback_group = MutuallyExclusiveCallbackGroup()

        self.publisher = self.create_publisher(
            LaserScan,
            self.output_topic,
            qos_profile_sensor_data,
        )
        self.subscription = self.create_subscription(
            LaserScan,
            self.input_topic,
            self._scan_callback,
            qos_profile_sensor_data,
            callback_group=self.scan_callback_group,
        )

        self.scan_count = 0
        self.total_filtered = 0

        self.get_logger().info(
            f'DynamicScanFilter: {self.input_topic} -> '
            f'{self.output_topic}; agents={self.dynamic_agents}'
        )

    def _lookup_agent_in_scan_frame(
        self,
        scan_frame: str,
        agent_frame: str,
        scan_time: Time,
    ) -> Tuple[float, float] | None:
        # Never block inside the scan callback. With use_sim_time enabled,
        # a blocking TF timeout can wait for simulated time while preventing
        # this same node from processing /clock and /tf callbacks.
        no_wait = Duration(seconds=0.0)

        try:
            transform = self.tf_buffer.lookup_transform(
                scan_frame,
                agent_frame,
                scan_time,
                timeout=no_wait,
            )
        except TransformException:
            if not self.fallback_to_latest_tf:
                return None
            try:
                transform = self.tf_buffer.lookup_transform(
                    scan_frame,
                    agent_frame,
                    Time(),
                    timeout=no_wait,
                )
            except TransformException:
                return None

        return (
            float(transform.transform.translation.x),
            float(transform.transform.translation.y),
        )

    def _scan_callback(self, msg: LaserScan) -> None:
        filtered = copy.deepcopy(msg)
        scan_time = Time.from_msg(msg.header.stamp)

        agent_positions: List[Tuple[float, float, float]] = []
        for frame, radius in self.dynamic_agents:
            position = self._lookup_agent_in_scan_frame(
                msg.header.frame_id,
                frame,
                scan_time,
            )
            if position is not None:
                agent_positions.append(
                    (position[0], position[1], radius)
                )

        new_ranges = list(msg.ranges)
        filtered_count = 0

        if agent_positions:
            angle = float(msg.angle_min)

            for index, measured_range in enumerate(msg.ranges):
                if (
                    math.isfinite(measured_range)
                    and msg.range_min
                    <= measured_range
                    <= msg.range_max
                ):
                    endpoint_x = measured_range * math.cos(angle)
                    endpoint_y = measured_range * math.sin(angle)

                    for center_x, center_y, radius in agent_positions:
                        delta_x = endpoint_x - center_x
                        delta_y = endpoint_y - center_y
                        if (
                            delta_x * delta_x + delta_y * delta_y
                            <= radius * radius
                        ):
                            new_ranges[index] = float('nan')
                            filtered_count += 1
                            break

                angle += float(msg.angle_increment)

        filtered.ranges = new_ranges
        self.publisher.publish(filtered)

        self.scan_count += 1
        self.total_filtered += filtered_count

        if self.scan_count % self.debug_every == 0:
            self.get_logger().info(
                f'{self.output_topic}: filtered {filtered_count} '
                f'endpoints this scan; active TFs='
                f'{len(agent_positions)}/{len(self.dynamic_agents)}; '
                f'total={self.total_filtered}'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DynamicScanFilter()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

