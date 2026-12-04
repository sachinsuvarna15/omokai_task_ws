#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener


class HumanOccupancyGrid(Node):
    """
    Builds a human-navigation occupancy grid by combining:

      1. The original static /map.
      2. Dynamic obstacles detected by the human 3D LiDAR.

    Performance design:
      - Processes only every Nth point from each 3D cloud.
      - Uses BEST_EFFORT / KEEP_LAST(1) for sensor data so stale clouds
        do not queue up.
      - Publishes the local filtered cloud on every processed cloud for
        responsive local obstacle avoidance.
      - Publishes the full global occupancy grid at a lower fixed period
        to reduce CPU and DDS traffic.
      - Global debug PointCloud2 output is disabled by default.
    """

    def __init__(self):
        super().__init__('human_occupancy_grid')

        # ==================================================
        # FRAME SETTINGS
        # ==================================================

        # Global output used by the human global costmap.
        self.target_frame = 'map'

        # Actor frame used for self-filtering and local voxel-layer input.
        self.actor_frame = 'walking_person_1'

        # ==================================================
        # GRID SETTINGS
        # ==================================================

        self.min_x = -12.0
        self.max_x = 12.0
        self.min_y = -12.0
        self.max_y = 12.0

        # Keep 0.10 m for performance. Test 0.05 m only after RTF improves.
        self.resolution = 0.10

        self.width = int(
            math.ceil((self.max_x - self.min_x) / self.resolution)
        )
        self.height = int(
            math.ceil((self.max_y - self.min_y) / self.resolution)
        )

        # ==================================================
        # MAIN ACTOR BODY SELF-FILTER
        # ==================================================

        self.self_filter_radius = 0.32
        self.self_filter_z_min = -1.10
        self.self_filter_z_max = 0.80

        # ==================================================
        # ANIMATED FOOT / LOWER-BODY SELF-FILTER
        # ==================================================

        self.foot_filter_x_min = -0.55
        self.foot_filter_x_max = 0.65
        self.foot_filter_y_half_width = 0.32

        self.foot_filter_z_min = -1.15
        self.foot_filter_z_max = -0.45

        # ==================================================
        # ANIMATED ARM / HAND SELF-FILTER
        # ==================================================

        self.arm_filter_x_min = -0.45
        self.arm_filter_x_max = 0.50
        self.arm_filter_y_half_width = 0.32

        self.arm_filter_z_min = -0.55
        self.arm_filter_z_max = 0.30

        # ==================================================
        # HUMAN NAVIGATION HEIGHT FILTER
        # ==================================================

        self.min_obstacle_z = 0.05
        self.max_obstacle_z = 1.70

        # ==================================================
        # OCCUPANCY GRID INFLATION
        # ==================================================
        #
        # Keep this at zero because Nav2 already has an InflationLayer.
        # This prevents double inflation.
        # ==================================================

        self.inflation_radius = 0.0

        # ==================================================
        # DYNAMIC OBSTACLE MEMORY
        # ==================================================

        # Dynamic cells stay occupied for this many seconds of simulation time.
        self.dynamic_cell_ttl = 3.0

        # cell -> last_seen_sim_time_seconds
        self.dynamic_last_seen = {}

        self.last_dynamic_time_sec = None

        # ==================================================
        # STATIC MAP SETTINGS
        # ==================================================

        self.occupied_threshold = 50

        self.latest_map = None
        self.static_inflated_cells = set()
        self.static_map_ready = False
        self.map_wait_counter = 0

        # ==================================================
        # POINT CLOUD PERFORMANCE SETTINGS
        # ==================================================

        # CPU_OPT_PHASE1_HUMAN_ADAPTIVE_CLOUD
        # CPU_SAFE_HUMAN_ACTIVE_RESPONSIVENESS
        # Active navigation: 10 Hz, stride 3.
        # Idle background mode remains 1 Hz, stride 8.
        # Full responsiveness while the human has an active Nav2 action; low
        # background cost while the human stack is idle.
        self.declare_parameter('active_cloud_rate_hz', 10.0)
        self.declare_parameter('idle_cloud_rate_hz', 1.0)
        self.declare_parameter('active_point_stride', 3)
        self.declare_parameter('idle_point_stride', 8)
        self.declare_parameter('active_grid_publish_period_sec', 0.50)
        self.declare_parameter('idle_grid_publish_period_sec', 2.0)

        self.active_cloud_rate_hz = max(
            1.0, float(self.get_parameter('active_cloud_rate_hz').value)
        )
        self.idle_cloud_rate_hz = max(
            0.2, float(self.get_parameter('idle_cloud_rate_hz').value)
        )
        self.active_point_stride = max(
            1, int(self.get_parameter('active_point_stride').value)
        )
        self.idle_point_stride = max(
            self.active_point_stride,
            int(self.get_parameter('idle_point_stride').value),
        )
        self.active_grid_publish_period = max(
            0.1,
            float(self.get_parameter('active_grid_publish_period_sec').value),
        )
        self.idle_grid_publish_period = max(
            self.active_grid_publish_period,
            float(self.get_parameter('idle_grid_publish_period_sec').value),
        )
        self.human_navigation_active = False
        self.last_processed_cloud_wall_time = None
        self.last_grid_publish_time_sec = None

        # Global PointCloud2 is only for visualization/debugging and is costly.
        # Leave False during normal navigation.
        self.publish_global_debug_cloud = False

        self.cloud_count = 0
        self.tf_warning_shown = False

        # ==================================================
        # PRECOMPUTE INFLATION OFFSETS
        # ==================================================

        self.inflation_offsets = self.build_inflation_offsets()

        # ==================================================
        # TF
        # ==================================================

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
        )

        # ==================================================
        # QoS
        # ==================================================

        # Static maps must be transient-local so late subscribers receive them.
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Combined grid acts like a map source for Nav2.
        grid_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Sensor QoS: do not accumulate stale point clouds.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ==================================================
        # SUBSCRIBERS
        # ==================================================

        self.cloud_sub = self.create_subscription(
            PointCloud2,
            '/human/scan/points',
            self.pointcloud_callback,
            sensor_qos,
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos,
        )

        action_status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.human_nav_status_sub = self.create_subscription(
            GoalStatusArray,
            '/human_nav2/navigate_to_pose/_action/status',
            self.human_navigation_status_callback,
            action_status_qos,
        )

        # ==================================================
        # PUBLISHERS
        # ==================================================

        # Optional global debug cloud in map frame.
        self.filtered_cloud_pub = self.create_publisher(
            PointCloud2,
            '/human/points_filtered',
            sensor_qos,
        )

        # Required by the human local Nav2 voxel layer.
        self.filtered_local_cloud_pub = self.create_publisher(
            PointCloud2,
            '/human/points_filtered_local',
            sensor_qos,
        )

        # Combined static + dynamic occupancy grid for the human global costmap.
        self.grid_pub = self.create_publisher(
            OccupancyGrid,
            '/human/occupancy_grid',
            grid_qos,
        )

        # Retry static-map conversion if TF or /map was not ready yet.
        self.map_retry_timer = self.create_timer(
            1.0,
            self.try_build_static_map,
        )

        # ==================================================
        # STARTUP LOGGING
        # ==================================================

        self.get_logger().info('Human 3D Occupancy Grid Started')
        self.get_logger().info('3D input: /human/scan/points')
        self.get_logger().info(
            'Local filtered cloud: /human/points_filtered_local'
        )
        self.get_logger().info(
            'Global debug cloud: /human/points_filtered '
            f'(enabled={self.publish_global_debug_cloud})'
        )
        self.get_logger().info('Static input: /map')
        self.get_logger().info('Output grid: /human/occupancy_grid')
        self.get_logger().info(f'Target frame: {self.target_frame}')
        self.get_logger().info(
            f'Actor self-filter frame: {self.actor_frame}'
        )
        self.get_logger().info(
            f'Grid: {self.width} x {self.height} at '
            f'{self.resolution:.2f} m/cell'
        )
        self.get_logger().info(
            f'Point stride active/idle: {self.active_point_stride}/{self.idle_point_stride}'
        )
        self.get_logger().info(
            f'Global grid publish period: '
            f'{self.active_grid_publish_period:.2f}/{self.idle_grid_publish_period:.2f} s active/idle '
            '(simulation time)'
        )
        self.get_logger().info(
            f'Dynamic obstacle persistence: '
            f'{self.dynamic_cell_ttl:.1f} s'
        )
        self.get_logger().info(
            'Sensor QoS: BEST_EFFORT, KEEP_LAST, depth=1'
        )

    # ==================================================
    # STATIC MAP CALLBACK
    # ==================================================

    def map_callback(self, msg: OccupancyGrid):
        self.latest_map = msg
        self.static_map_ready = False

        self.get_logger().info('Received static /map message')

        self.try_build_static_map()

    # ==================================================
    # BUILD STATIC MAP
    # ==================================================

    def try_build_static_map(self):
        if self.latest_map is None:
            self.map_wait_counter += 1

            if self.map_wait_counter % 5 == 0:
                self.get_logger().warn(
                    'Still waiting for /map message'
                )

            return

        if self.static_map_ready:
            return

        msg = self.latest_map
        source_frame = msg.header.frame_id or 'map'

        try:
            # ==============================================
            # TRANSFORM STATIC MAP INTO TARGET FRAME
            # ==============================================

            if source_frame == self.target_frame:
                tf_x = 0.0
                tf_y = 0.0
                tf_yaw = 0.0
            else:
                transform = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    source_frame,
                    Time(),
                    timeout=Duration(seconds=0.20),
                )

                tf_x = transform.transform.translation.x
                tf_y = transform.transform.translation.y
                tf_yaw = self.yaw_from_quaternion(
                    transform.transform.rotation
                )

            # ==============================================
            # MAP INFORMATION
            # ==============================================

            static_cells = set()

            map_width = msg.info.width
            map_height = msg.info.height
            map_resolution = msg.info.resolution

            origin_x = msg.info.origin.position.x
            origin_y = msg.info.origin.position.y
            origin_yaw = self.yaw_from_quaternion(
                msg.info.origin.orientation
            )

            cos_origin = math.cos(origin_yaw)
            sin_origin = math.sin(origin_yaw)

            cos_tf = math.cos(tf_yaw)
            sin_tf = math.sin(tf_yaw)

            # ==============================================
            # CONVERT OCCUPIED /map CELLS
            # ==============================================

            for my in range(map_height):
                row_offset = my * map_width

                for mx in range(map_width):
                    value = msg.data[row_offset + mx]

                    if value < self.occupied_threshold:
                        continue

                    local_x = (mx + 0.5) * map_resolution
                    local_y = (my + 0.5) * map_resolution

                    source_x = (
                        cos_origin * local_x
                        - sin_origin * local_y
                        + origin_x
                    )

                    source_y = (
                        sin_origin * local_x
                        + cos_origin * local_y
                        + origin_y
                    )

                    world_x = (
                        cos_tf * source_x
                        - sin_tf * source_y
                        + tf_x
                    )

                    world_y = (
                        sin_tf * source_x
                        + cos_tf * source_y
                        + tf_y
                    )

                    cell = self.world_to_grid(world_x, world_y)

                    if cell is not None:
                        static_cells.add(cell)

            # Since custom inflation is zero, this stores actual cells only.
            self.static_inflated_cells = self.inflate_cells(
                static_cells
            )

            self.static_map_ready = True

            self.get_logger().info(
                'Static /map ready: '
                f'{len(static_cells)} raw occupied cells, '
                f'{len(self.static_inflated_cells)} stored occupied cells'
            )

        except Exception as exc:
            self.get_logger().warn(
                'Waiting to build static /map layer: '
                f'{exc}'
            )

    def human_navigation_status_callback(self, msg: GoalStatusArray):
        active_statuses = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }
        active = any(
            status.status in active_statuses
            for status in msg.status_list
        )
        if active and not self.human_navigation_active:
            # Process the next cloud immediately when a goal starts.
            self.last_processed_cloud_wall_time = None
        self.human_navigation_active = active

    # ==================================================
    # 3D POINT CLOUD CALLBACK
    # ==================================================

    def pointcloud_callback(self, msg: PointCloud2):
        wall_now = time.monotonic()
        cloud_rate_hz = (
            self.active_cloud_rate_hz
            if self.human_navigation_active
            else self.idle_cloud_rate_hz
        )
        if (
            self.last_processed_cloud_wall_time is not None
            and wall_now - self.last_processed_cloud_wall_time
            < 1.0 / cloud_rate_hz
        ):
            return
        self.last_processed_cloud_wall_time = wall_now

        point_stride = (
            self.active_point_stride
            if self.human_navigation_active
            else self.idle_point_stride
        )
        grid_publish_period = (
            self.active_grid_publish_period
            if self.human_navigation_active
            else self.idle_grid_publish_period
        )

        if not msg.header.frame_id:
            self.get_logger().warn(
                '/human/scan/points has empty frame_id'
            )
            return

        cloud_time = Time.from_msg(msg.header.stamp)

        try:
            actor_transform = self.tf_buffer.lookup_transform(
                self.actor_frame,
                msg.header.frame_id,
                cloud_time,
                timeout=Duration(seconds=0.10),
            )

            target_transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                msg.header.frame_id,
                cloud_time,
                timeout=Duration(seconds=0.10),
            )

            self.tf_warning_shown = False

        except Exception as exc:
            if not self.tf_warning_shown:
                self.get_logger().debug(
                    'Could not transform 3D LiDAR at cloud timestamp | '
                    f'source={msg.header.frame_id} | '
                    f'actor_target={self.actor_frame} | '
                    f'global_target={self.target_frame} | '
                    f'error={exc}'
                )
                self.tf_warning_shown = True

            return

        actor_tf = self.prepare_transform(actor_transform)
        target_tf = self.prepare_transform(target_transform)

        dynamic_cells = set()
        filtered_local_points = []

        # Only allocate / fill this expensive list when debugging is enabled.
        filtered_world_points = (
            [] if self.publish_global_debug_cloud else None
        )

        raw_count = 0
        processed_count = 0
        self_filtered_count = 0
        body_filtered_count = 0
        foot_filtered_count = 0
        arm_filtered_count = 0
        height_filtered_count = 0
        outside_grid_count = 0
        kept_count = 0

        points = point_cloud2.read_points(
            msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True,
        )

        for point_index, point in enumerate(points):
            raw_count += 1

            if (
                point_stride > 1
                and point_index % point_stride != 0
            ):
                continue

            processed_count += 1

            sensor_x = float(point[0])
            sensor_y = float(point[1])
            sensor_z = float(point[2])

            if not (
                math.isfinite(sensor_x)
                and math.isfinite(sensor_y)
                and math.isfinite(sensor_z)
            ):
                continue

            # ==============================================
            # SENSOR FRAME -> ACTOR FRAME
            # ==============================================

            actor_x, actor_y, actor_z = self.apply_transform(
                sensor_x,
                sensor_y,
                sensor_z,
                actor_tf,
            )

            # ==============================================
            # ACTOR SELF-FILTERS
            # ==============================================

            distance_from_actor_center = math.hypot(
                actor_x,
                actor_y,
            )

            point_inside_actor_body = (
                distance_from_actor_center <= self.self_filter_radius
                and self.self_filter_z_min
                <= actor_z
                <= self.self_filter_z_max
            )

            point_inside_foot_region = (
                self.foot_filter_x_min
                <= actor_x
                <= self.foot_filter_x_max
                and abs(actor_y)
                <= self.foot_filter_y_half_width
                and self.foot_filter_z_min
                <= actor_z
                <= self.foot_filter_z_max
            )

            point_inside_arm_region = (
                self.arm_filter_x_min
                <= actor_x
                <= self.arm_filter_x_max
                and abs(actor_y)
                <= self.arm_filter_y_half_width
                and self.arm_filter_z_min
                <= actor_z
                <= self.arm_filter_z_max
            )

            if point_inside_actor_body:
                self_filtered_count += 1
                body_filtered_count += 1
                continue

            if point_inside_foot_region:
                self_filtered_count += 1
                foot_filtered_count += 1
                continue

            if point_inside_arm_region:
                self_filtered_count += 1
                arm_filtered_count += 1
                continue

            # ==============================================
            # SENSOR FRAME -> MAP
            # ==============================================

            world_x, world_y, world_z = self.apply_transform(
                sensor_x,
                sensor_y,
                sensor_z,
                target_tf,
            )

            # ==============================================
            # HEIGHT FILTER
            # ==============================================

            if (
                world_z < self.min_obstacle_z
                or world_z > self.max_obstacle_z
            ):
                height_filtered_count += 1
                continue

            # ==============================================
            # KEEP LOCAL FILTERED POINT
            # ==============================================

            filtered_local_points.append(
                (actor_x, actor_y, actor_z)
            )

            # Optional debug output only.
            if filtered_world_points is not None:
                filtered_world_points.append(
                    (world_x, world_y, world_z)
                )

            kept_count += 1

            # ==============================================
            # XYZ -> XY OCCUPANCY CELL
            # ==============================================

            cell = self.world_to_grid(world_x, world_y)

            if cell is None:
                outside_grid_count += 1
                continue

            dynamic_cells.add(cell)

        # ==================================================
        # PUBLISH FAST LOCAL CLOUD
        # ==================================================

        self.publish_filtered_clouds(
            original_msg=msg,
            world_points=filtered_world_points,
            local_points=filtered_local_points,
        )

        # ==================================================
        # UPDATE DYNAMIC OBSTACLE MEMORY
        # ==================================================

        now_sec = cloud_time.nanoseconds * 1e-9

        # Simulation reset / backwards jump.
        if (
            self.last_dynamic_time_sec is not None
            and now_sec < self.last_dynamic_time_sec
        ):
            self.dynamic_last_seen.clear()
            self.last_grid_publish_time_sec = None

            self.get_logger().warn(
                'Simulation time moved backwards; '
                'cleared dynamic obstacle memory'
            )

        self.last_dynamic_time_sec = now_sec

        for cell in dynamic_cells:
            self.dynamic_last_seen[cell] = now_sec

        expired_cells = [
            cell
            for cell, last_seen in self.dynamic_last_seen.items()
            if now_sec - last_seen > self.dynamic_cell_ttl
        ]

        for cell in expired_cells:
            del self.dynamic_last_seen[cell]

        persistent_dynamic_cells = set(
            self.dynamic_last_seen.keys()
        )

        # ==================================================
        # THROTTLED GLOBAL GRID PUBLICATION
        # ==================================================

        should_publish_grid = (
            self.last_grid_publish_time_sec is None
            or now_sec < self.last_grid_publish_time_sec
            or (
                now_sec - self.last_grid_publish_time_sec
                >= grid_publish_period
            )
        )

        if should_publish_grid:
            self.publish_occupancy_grid(
                persistent_dynamic_cells
            )
            self.last_grid_publish_time_sec = now_sec

        # ==================================================
        # PERIODIC DIAGNOSTICS
        # ==================================================

        self.cloud_count += 1

        if self.cloud_count % 50 == 0:
            self.get_logger().debug(
                '3D cloud processed | '
                f'raw: {raw_count} | '
                f'processed after stride: {processed_count} | '
                f'self-filtered total: {self_filtered_count} | '
                f'body: {body_filtered_count} | '
                f'foot: {foot_filtered_count} | '
                f'arm: {arm_filtered_count} | '
                f'height-filtered: {height_filtered_count} | '
                f'outside grid: {outside_grid_count} | '
                f'kept points: {kept_count} | '
                f'current dynamic cells: {len(dynamic_cells)} | '
                f'persistent dynamic cells: '
                f'{len(persistent_dynamic_cells)} | '
                f'static map ready: {self.static_map_ready}'
            )

    # ==================================================
    # PUBLISH GLOBAL + LOCAL FILTERED CLOUDS
    # ==================================================

    def publish_filtered_clouds(
        self,
        original_msg: PointCloud2,
        world_points,
        local_points,
    ):
        # Required local cloud for the human local Nav2 voxel layer.
        local_header = Header()
        local_header.stamp = original_msg.header.stamp
        local_header.frame_id = self.actor_frame

        local_cloud = point_cloud2.create_cloud_xyz32(
            local_header,
            local_points,
        )

        self.filtered_local_cloud_pub.publish(local_cloud)

        # Optional global debug cloud.
        if (
            self.publish_global_debug_cloud
            and world_points is not None
        ):
            global_header = Header()
            global_header.stamp = original_msg.header.stamp
            global_header.frame_id = self.target_frame

            global_cloud = point_cloud2.create_cloud_xyz32(
                global_header,
                world_points,
            )

            self.filtered_cloud_pub.publish(global_cloud)

    # ==================================================
    # PUBLISH OCCUPANCY GRID
    # ==================================================

    def publish_occupancy_grid(self, dynamic_cells):
        dynamic_inflated_cells = self.inflate_cells(
            dynamic_cells
        )

        combined_cells = set(self.static_inflated_cells)
        combined_cells.update(dynamic_inflated_cells)

        data = [0] * (self.width * self.height)

        for gx, gy in combined_cells:
            if (
                0 <= gx < self.width
                and 0 <= gy < self.height
            ):
                index = gy * self.width + gx
                data[index] = 100

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.target_frame

        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height

        msg.info.origin.position.x = self.min_x
        msg.info.origin.position.y = self.min_y
        msg.info.origin.position.z = 0.0

        msg.info.origin.orientation.x = 0.0
        msg.info.origin.orientation.y = 0.0
        msg.info.origin.orientation.z = 0.0
        msg.info.origin.orientation.w = 1.0

        msg.data = data

        self.grid_pub.publish(msg)

    # ==================================================
    # PREPARE TRANSFORM
    # ==================================================

    def prepare_transform(self, transform_stamped):
        t = transform_stamped.transform.translation
        q = transform_stamped.transform.rotation

        qx = q.x
        qy = q.y
        qz = q.z
        qw = q.w

        r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
        r01 = 2.0 * (qx * qy - qz * qw)
        r02 = 2.0 * (qx * qz + qy * qw)

        r10 = 2.0 * (qx * qy + qz * qw)
        r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
        r12 = 2.0 * (qy * qz - qx * qw)

        r20 = 2.0 * (qx * qz - qy * qw)
        r21 = 2.0 * (qy * qz + qx * qw)
        r22 = 1.0 - 2.0 * (qx * qx + qy * qy)

        return (
            r00,
            r01,
            r02,
            r10,
            r11,
            r12,
            r20,
            r21,
            r22,
            t.x,
            t.y,
            t.z,
        )

    # ==================================================
    # APPLY PRECOMPUTED TRANSFORM
    # ==================================================

    def apply_transform(self, x, y, z, tf_data):
        (
            r00,
            r01,
            r02,
            r10,
            r11,
            r12,
            r20,
            r21,
            r22,
            tx,
            ty,
            tz,
        ) = tf_data

        target_x = r00 * x + r01 * y + r02 * z + tx
        target_y = r10 * x + r11 * y + r12 * z + ty
        target_z = r20 * x + r21 * y + r22 * z + tz

        return target_x, target_y, target_z

    # ==================================================
    # BUILD INFLATION OFFSETS
    # ==================================================

    def build_inflation_offsets(self):
        if self.inflation_radius <= 0.0:
            return [(0, 0)]

        offsets = []

        max_cells = int(
            math.ceil(
                self.inflation_radius / self.resolution
            )
        )

        for dx in range(-max_cells, max_cells + 1):
            for dy in range(-max_cells, max_cells + 1):
                distance = math.hypot(
                    dx * self.resolution,
                    dy * self.resolution,
                )

                if distance <= self.inflation_radius:
                    offsets.append((dx, dy))

        return offsets

    # ==================================================
    # INFLATE CELLS
    # ==================================================

    def inflate_cells(self, cells):
        # Fast path for the current configuration.
        if self.inflation_offsets == [(0, 0)]:
            return set(cells)

        inflated = set()

        for gx, gy in cells:
            for dx, dy in self.inflation_offsets:
                nx = gx + dx
                ny = gy + dy

                if nx < 0 or nx >= self.width:
                    continue

                if ny < 0 or ny >= self.height:
                    continue

                inflated.add((nx, ny))

        return inflated

    # ==================================================
    # WORLD -> GRID
    # ==================================================

    def world_to_grid(self, x, y):
        if x < self.min_x or x >= self.max_x:
            return None

        if y < self.min_y or y >= self.max_y:
            return None

        gx = int(
            math.floor(
                (x - self.min_x) / self.resolution
            )
        )

        gy = int(
            math.floor(
                (y - self.min_y) / self.resolution
            )
        )

        return gx, gy

    # ==================================================
    # QUATERNION -> YAW
    # ==================================================

    def yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        return math.atan2(
            siny_cosp,
            cosy_cosp,
        )


def main(args=None):
    rclpy.init(args=args)

    node = HumanOccupancyGrid()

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


