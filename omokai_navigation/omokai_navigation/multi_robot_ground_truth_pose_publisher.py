#!/usr/bin/env python3

import threading
import time
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node as RosNode

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboTransportNode
from gz.transport13 import SubscribeOptions


PoseTuple = Tuple[
    float,
    float,
    float,
    float,
    float,
    float,
    float,
]


class MultiRobotGroundTruthPosePublisher(RosNode):
    """
    Read Gazebo Pose_V directly through Gazebo Transport.

    We intentionally do not use ros_gz_bridge Pose_V -> TFMessage here,
    because that conversion does not preserve the Gazebo entity names
    needed to distinguish multiple robots.
    """

    def __init__(self) -> None:
        super().__init__(
            'multi_robot_ground_truth_pose_publisher'
        )

        self.declare_parameter(
            'pose_info_topic',
            '/world/default/pose/info',
        )

        self.declare_parameter(
            'model_names',
            [
                'omokai_tb3_rgbd',
                'omokai_tb3_rgbd1',
                'omokai_tb3_rgbd2',
            ],
        )

        self.declare_parameter(
            'output_topics',
            [
                '/omokai/robot_1/ground_truth_pose',
                '/omokai/robot_2/ground_truth_pose',
                '/omokai/robot_3/ground_truth_pose',
            ],
        )

        # Reading and publishing at 20 Hz is sufficient for localization
        # validation and avoids processing the full Gazebo pose rate.
        self.declare_parameter(
            'max_input_rate_hz',
            10,
        )

        self.declare_parameter(
            'publish_rate_hz',
            10.0,
        )

        pose_info_topic = str(
            self.get_parameter(
                'pose_info_topic'
            ).value
        )

        model_names = [
            str(value)
            for value in self.get_parameter(
                'model_names'
            ).value
        ]

        output_topics = [
            str(value)
            for value in self.get_parameter(
                'output_topics'
            ).value
        ]

        max_input_rate_hz = int(
            self.get_parameter(
                'max_input_rate_hz'
            ).value
        )

        publish_rate_hz = float(
            self.get_parameter(
                'publish_rate_hz'
            ).value
        )

        if not model_names:
            raise RuntimeError(
                'model_names cannot be empty.'
            )

        if len(model_names) != len(output_topics):
            raise RuntimeError(
                'model_names and output_topics must have '
                'the same number of entries.'
            )

        if max_input_rate_hz <= 0:
            raise RuntimeError(
                'max_input_rate_hz must be greater than zero.'
            )

        if publish_rate_hz <= 0.0:
            raise RuntimeError(
                'publish_rate_hz must be greater than zero.'
            )

        self.model_topics: Dict[str, str] = dict(
            zip(
                model_names,
                output_topics,
            )
        )
        # CPU_OPT_PHASE1_GT_POSE_FILTER
        self.target_model_names = set(self.model_topics)

        # Do not name this attribute "publishers"; rclpy already has
        # a read-only property with that name.
        self.pose_publishers = {
            model_name: self.create_publisher(
                Pose,
                output_topic,
                10,
            )
            for model_name, output_topic
            in self.model_topics.items()
        }

        self.data_lock = threading.Lock()

        self.latest_poses: Dict[
            str,
            PoseTuple,
        ] = {}

        self.seen_models: Set[str] = set()
        self.sample_gazebo_names: List[str] = []

        self.received_pose_v = False
        self.last_pose_v_wall_time: Optional[float] = None
        self.last_missing_warning_wall_time = 0.0

        self.gz_node = GazeboTransportNode()

        subscribe_options = SubscribeOptions()
        subscribe_options.msgs_per_sec = max_input_rate_hz

        subscribed = self.gz_node.subscribe(
            Pose_V,
            pose_info_topic,
            self.gazebo_pose_callback,
            subscribe_options,
        )

        if not subscribed:
            raise RuntimeError(
                'Failed to subscribe directly to Gazebo topic '
                f'{pose_info_topic}'
            )

        self.publish_timer = self.create_timer(
            1.0 / publish_rate_hz,
            self.publish_latest_poses,
        )

        self.status_timer = self.create_timer(
            3.0,
            self.publish_status,
        )

        self.get_logger().info(
            'Multi-Robot Ground Truth Pose Publisher Started'
        )

        self.get_logger().info(
            'Input mode: direct Gazebo Transport Pose_V'
        )

        self.get_logger().info(
            f'Gazebo source: {pose_info_topic}'
        )

        self.get_logger().info(
            f'Maximum Gazebo input rate: '
            f'{max_input_rate_hz} Hz'
        )

        self.get_logger().info(
            f'ROS output rate: {publish_rate_hz:.1f} Hz'
        )

        for model_name, output_topic in self.model_topics.items():
            self.get_logger().info(
                f'{model_name} -> {output_topic}'
            )

    def gazebo_pose_callback(
        self,
        message: Pose_V,
    ) -> None:
        """
        Runs from a Gazebo Transport thread.

        Only copy primitive data under the lock. ROS publishing is
        performed by the ROS timer thread.
        """

        updates: Dict[str, PoseTuple] = {}
        sample_names: List[str] = []
        collect_samples = not self.sample_gazebo_names

        for gazebo_pose in message.pose:
            entity_name = str(
                gazebo_pose.name
            ).strip()

            if (
                collect_samples
                and entity_name
                and len(sample_names) < 30
            ):
                sample_names.append(entity_name)

            # /world/default/pose/info includes model poses as entries
            # whose name exactly equals the Gazebo model name.
            if entity_name not in self.target_model_names:
                continue

            updates[entity_name] = (
                float(gazebo_pose.position.x),
                float(gazebo_pose.position.y),
                float(gazebo_pose.position.z),
                float(gazebo_pose.orientation.x),
                float(gazebo_pose.orientation.y),
                float(gazebo_pose.orientation.z),
                float(gazebo_pose.orientation.w),
            )

            # The world Pose_V can contain hundreds of links and visuals. Stop
            # as soon as all three model-level target entries are collected.
            if len(updates) == len(self.target_model_names):
                break

        with self.data_lock:
            self.received_pose_v = True
            self.last_pose_v_wall_time = time.monotonic()

            if sample_names and not self.sample_gazebo_names:
                self.sample_gazebo_names = sample_names

            for model_name, pose_tuple in updates.items():
                self.latest_poses[model_name] = pose_tuple

    def publish_latest_poses(self) -> None:
        with self.data_lock:
            pose_snapshot = dict(
                self.latest_poses
            )

        for model_name, values in pose_snapshot.items():
            message = Pose()

            (
                message.position.x,
                message.position.y,
                message.position.z,
                message.orientation.x,
                message.orientation.y,
                message.orientation.z,
                message.orientation.w,
            ) = values

            self.pose_publishers[
                model_name
            ].publish(message)

            if model_name not in self.seen_models:
                self.seen_models.add(model_name)

                self.get_logger().info(
                    'Receiving direct Gazebo ground truth for '
                    f'{model_name}.'
                )

    def publish_status(self) -> None:
        now = time.monotonic()

        with self.data_lock:
            received_pose_v = self.received_pose_v
            last_receive = self.last_pose_v_wall_time
            sample_names = list(
                self.sample_gazebo_names
            )

        if not received_pose_v:
            self.get_logger().warn(
                'Waiting for direct Gazebo Pose_V input.'
            )
            return

        if (
            last_receive is None
            or now - last_receive > 2.0
        ):
            self.get_logger().warn(
                'Direct Gazebo Pose_V input became stale.'
            )
            return

        missing_models = [
            model_name
            for model_name in self.model_topics
            if model_name not in self.seen_models
        ]

        if not missing_models:
            return

        if (
            now - self.last_missing_warning_wall_time
            < 6.0
        ):
            return

        self.last_missing_warning_wall_time = now

        self.get_logger().warn(
            'Pose_V is being received, but these model names '
            f'have not been found: {missing_models}'
        )

        if sample_names:
            self.get_logger().warn(
                'Sample Gazebo entity names: '
                + ', '.join(sample_names[:30])
            )


def main(args=None) -> None:
    rclpy.init(args=args)

    node = MultiRobotGroundTruthPosePublisher()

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
