#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from geometry_msgs.msg import Pose

from visualization_msgs.msg import (
    Marker,
    MarkerArray,
)


class HumanMarkerPublisher(Node):

    def __init__(self):
        super().__init__('human_marker_publisher')

        # ==================================================
        # PUBLISH RATE
        # ==================================================

        self.publish_rate_hz = 10.0

        self.publish_period = (
            1.0 / self.publish_rate_hz
        )

        # ==================================================
        # LATEST POSES
        # ==================================================

        self.latest_human_pose = None

        self.latest_water_bottle_pose = None

        self.latest_dry_bag_pose = None

        self.latest_lunch_bag_pose = None

        # ==================================================
        # QoS
        # ==================================================

        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ==================================================
        # PUBLISHERS
        # ==================================================

        # Keep existing human marker topic.
        self.human_marker_pub = self.create_publisher(
            Marker,
            '/human/marker',
            10,
        )

        # New MarkerArray containing:
        #   human
        #   water bottle
        #   dry bag
        #   lunch bag
        self.marker_array_pub = self.create_publisher(
            MarkerArray,
            '/human/marker_array',
            10,
        )

        # ==================================================
        # SUBSCRIBERS
        # ==================================================

        # ---------------- HUMAN ----------------

        self.human_pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.human_pose_callback,
            pose_qos,
        )

        # ---------------- WATER BOTTLE ----------------

        self.water_bottle_pose_sub = self.create_subscription(
            Pose,
            '/bookstore/water_bottle_1/pose',
            self.water_bottle_pose_callback,
            pose_qos,
        )

        # ---------------- DRY BAG ----------------

        self.dry_bag_pose_sub = self.create_subscription(
            Pose,
            '/bookstore/dry_bag_1/pose',
            self.dry_bag_pose_callback,
            pose_qos,
        )

        # ---------------- LUNCH BAG ----------------

        self.lunch_bag_pose_sub = self.create_subscription(
            Pose,
            '/bookstore/lunch_bag_1/pose',
            self.lunch_bag_pose_callback,
            pose_qos,
        )

        # ==================================================
        # TIMER
        # ==================================================

        self.publish_timer = self.create_timer(
            self.publish_period,
            self.publish_markers,
        )

        # ==================================================
        # LOGGING
        # ==================================================

        self.get_logger().info(
            'Human + Bookstore Object Marker Publisher Started'
        )

        self.get_logger().info(
            f'Marker publish rate: '
            f'{self.publish_rate_hz:.1f} Hz '
            '(simulation time)'
        )

        self.get_logger().info(
            'Tracking: '
            'walking_person_1, '
            'water_bottle_1, '
            'dry_bag_1, '
            'lunch_bag_1'
        )

        self.get_logger().info(
            'Publishing single human Marker on: '
            '/human/marker'
        )

        self.get_logger().info(
            'Publishing combined MarkerArray on: '
            '/human/marker_array'
        )

    # ==================================================
    # POSE CALLBACKS
    # ==================================================

    def human_pose_callback(
        self,
        pose_msg: Pose,
    ):
        self.latest_human_pose = pose_msg

    def water_bottle_pose_callback(
        self,
        pose_msg: Pose,
    ):
        self.latest_water_bottle_pose = pose_msg

    def dry_bag_pose_callback(
        self,
        pose_msg: Pose,
    ):
        self.latest_dry_bag_pose = pose_msg

    def lunch_bag_pose_callback(
        self,
        pose_msg: Pose,
    ):
        self.latest_lunch_bag_pose = pose_msg

    # ==================================================
    # GENERIC MARKER CREATOR
    # ==================================================

    def create_marker(
        self,
        *,
        pose_msg: Pose,
        frame_id: str,
        namespace: str,
        marker_id: int,
        marker_type: int,
        scale_x: float,
        scale_y: float,
        scale_z: float,
        color_r: float,
        color_g: float,
        color_b: float,
        color_a: float,
        z_override=None,
    ) -> Marker:

        marker = Marker()

        marker.header.frame_id = frame_id

        marker.header.stamp = (
            self.get_clock().now().to_msg()
        )

        marker.ns = namespace

        marker.id = marker_id

        marker.type = marker_type

        marker.action = Marker.ADD

        # ==================================================
        # POSITION
        # ==================================================

        marker.pose.position.x = float(
            pose_msg.position.x
        )

        marker.pose.position.y = float(
            pose_msg.position.y
        )

        if z_override is None:

            marker.pose.position.z = float(
                pose_msg.position.z
            )

        else:

            marker.pose.position.z = float(
                z_override
            )

        # ==================================================
        # ORIENTATION
        # ==================================================

        marker.pose.orientation.x = float(
            pose_msg.orientation.x
        )

        marker.pose.orientation.y = float(
            pose_msg.orientation.y
        )

        marker.pose.orientation.z = float(
            pose_msg.orientation.z
        )

        marker.pose.orientation.w = float(
            pose_msg.orientation.w
        )

        # Protect against invalid zero quaternion.
        quaternion_is_zero = (
            marker.pose.orientation.x == 0.0
            and marker.pose.orientation.y == 0.0
            and marker.pose.orientation.z == 0.0
            and marker.pose.orientation.w == 0.0
        )

        if quaternion_is_zero:
            marker.pose.orientation.w = 1.0

        # ==================================================
        # SCALE
        # ==================================================

        marker.scale.x = scale_x

        marker.scale.y = scale_y

        marker.scale.z = scale_z

        # ==================================================
        # COLOR
        # ==================================================

        marker.color.r = color_r

        marker.color.g = color_g

        marker.color.b = color_b

        marker.color.a = color_a

        # ==================================================
        # LIFETIME
        # ==================================================

        # 0.5 second lifetime.
        # Publishing happens at 10 Hz, so there is enough margin.
        marker.lifetime.sec = 0

        marker.lifetime.nanosec = 500_000_000

        return marker

    # ==================================================
    # HUMAN MARKER
    # ==================================================

    def create_human_marker(
        self,
        pose_msg: Pose,
    ) -> Marker:

        return self.create_marker(

            pose_msg=pose_msg,

            frame_id='actor_odom',

            namespace='walking_person_1',

            marker_id=0,

            marker_type=Marker.CYLINDER,

            scale_x=0.45,

            scale_y=0.45,

            scale_z=1.70,

            color_r=0.0,

            color_g=1.0,

            color_b=0.0,

            color_a=0.35,

            z_override=0.85,
        )

    # ==================================================
    # WATER BOTTLE MARKER
    # ==================================================

    def create_water_bottle_marker(
        self,
        pose_msg: Pose,
    ) -> Marker:

        return self.create_marker(

            pose_msg=pose_msg,

            frame_id='map',

            namespace='water_bottle_1',

            marker_id=1,

            marker_type=Marker.CYLINDER,

            scale_x=0.15,

            scale_y=0.15,

            scale_z=0.35,

            color_r=0.0,

            color_g=0.4,

            color_b=1.0,

            color_a=0.8,

            z_override=0.175,
        )

    # ==================================================
    # DRY BAG MARKER
    # ==================================================

    def create_dry_bag_marker(
        self,
        pose_msg: Pose,
    ) -> Marker:

        return self.create_marker(

            pose_msg=pose_msg,

            frame_id='map',

            namespace='dry_bag_1',

            marker_id=2,

            marker_type=Marker.CUBE,

            scale_x=0.45,

            scale_y=0.30,

            scale_z=0.40,

            color_r=1.0,

            color_g=0.5,

            color_b=0.0,

            color_a=0.8,

            z_override=0.20,
        )

    # ==================================================
    # LUNCH BAG MARKER
    # ==================================================

    def create_lunch_bag_marker(
        self,
        pose_msg: Pose,
    ) -> Marker:

        return self.create_marker(

            pose_msg=pose_msg,

            frame_id='map',

            namespace='lunch_bag_1',

            marker_id=3,

            marker_type=Marker.CUBE,

            scale_x=0.35,

            scale_y=0.25,

            scale_z=0.35,

            color_r=1.0,

            color_g=0.0,

            color_b=1.0,

            color_a=0.8,

            z_override=0.175,
        )

    # ==================================================
    # PUBLISH ALL MARKERS
    # ==================================================

    def publish_markers(self):

        marker_array = MarkerArray()

        # ==================================================
        # HUMAN
        # ==================================================

        if self.latest_human_pose is not None:

            human_marker = (
                self.create_human_marker(
                    self.latest_human_pose
                )
            )

            # Keep old single marker topic working.
            self.human_marker_pub.publish(
                human_marker
            )

            marker_array.markers.append(
                human_marker
            )

        # ==================================================
        # WATER BOTTLE
        # ==================================================

        if (
            self.latest_water_bottle_pose
            is not None
        ):

            marker_array.markers.append(

                self.create_water_bottle_marker(
                    self.latest_water_bottle_pose
                )
            )

        # ==================================================
        # DRY BAG
        # ==================================================

        if self.latest_dry_bag_pose is not None:

            marker_array.markers.append(

                self.create_dry_bag_marker(
                    self.latest_dry_bag_pose
                )
            )

        # ==================================================
        # LUNCH BAG
        # ==================================================

        if (
            self.latest_lunch_bag_pose
            is not None
        ):

            marker_array.markers.append(

                self.create_lunch_bag_marker(
                    self.latest_lunch_bag_pose
                )
            )

        # ==================================================
        # PUBLISH ARRAY
        # ==================================================

        if marker_array.markers:

            self.marker_array_pub.publish(
                marker_array
            )


def main(args=None):

    rclpy.init(args=args)

    node = HumanMarkerPublisher()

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
