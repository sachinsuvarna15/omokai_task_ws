#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PointStamped, Pose, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class HumanPurePursuitController(Node):

    def __init__(self):
        super().__init__('human_pure_pursuit_controller')

        # ==================================================
        # CURRENT STATE
        # ==================================================
        self.actor_pose = None
        self.path = []
        self.current_index = 0

        # ==================================================
        # PURE PURSUIT
        # ==================================================
        self.lookahead_distance = 0.25
        self.goal_tolerance = 0.30
        self.waypoint_tolerance = 0.25

        # ==================================================
        # MOTION
        # ==================================================
        self.linear_speed = 1.50
        self.max_angular_speed = 2.50
        self.k_angular = 2.50

        # For a large heading error, rotate first instead of
        # moving forward into the obstacle while turning.
        self.rotate_in_place_angle = 0.90

        # ==================================================
        # HUMAN BODY
        # ==================================================
        self.human_body_radius = 0.38

        # ==================================================
        # LOCAL 3D SAFETY STATE
        # ==================================================
        self.nearest_front_obstacle = float('inf')
        self.nearest_left_obstacle = float('inf')
        self.nearest_right_obstacle = float('inf')

        self.nearest_front_point = None
        self.nearest_left_point = None
        self.nearest_right_point = None

        self.last_cloud_time = None
        self.cloud_timeout = 1.0

        # ==================================================
        # SAFETY THRESHOLDS
        # ==================================================
        self.stop_distance = 0.52
        self.strong_slowdown_distance = 0.70
        self.slowdown_distance = 0.95

        # ==================================================
        # FRONT SAFETY REGION
        # ==================================================
        self.forward_corridor_half_width = 0.50
        self.forward_safety_range = 1.20

        # A point at forward=0.26, lateral=0.45 is about 60 deg.
        # Keep that side-edge point out of the FRONT region.
        self.front_sector_half_angle = math.radians(55.0)

        # ==================================================
        # TURNING SIDE SAFETY
        # ==================================================
        self.turning_angle_threshold = 0.25
        self.side_safety_radius = 0.75
        self.side_region_back_limit = -0.20
        self.side_region_front_limit = 0.90

        # ==================================================
        # BLOCKER-AWARE REPLANNING
        # ==================================================
        self.last_replan_request_time = None
        self.replan_request_cooldown = 0.80

        # ==================================================
        # ACTIVE LOCAL AVOIDANCE
        # ==================================================
        #
        # Important:
        # We do NOT remain stopped waiting forever for A*.
        #
        # Emergency flow:
        #
        #   close blocker
        #       -> publish blocker position
        #       -> rotate away from blocker
        #       -> creep around blocker
        #       -> resume latest A* path when local region clears
        #
        self.avoidance_active = False
        self.avoidance_turn_sign = 0.0
        self.avoidance_start_time = None

        self.avoidance_min_turn_time = 0.70
        self.avoidance_resume_distance = 0.85

        self.avoidance_rotate_speed = 2.20
        self.avoidance_curve_turn_speed = 1.40
        self.avoidance_forward_speed = 0.35

        self.last_avoidance_region = 'FRONT'
        self.last_avoidance_point = None

        # ==================================================
        # DIAGNOSTICS
        # ==================================================
        self.last_safety_state = None

        # ==================================================
        # SUBSCRIBERS
        # ==================================================
        self.actor_pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.actor_pose_callback,
            10
        )

        self.path_sub = self.create_subscription(
            Path,
            '/human/path',
            self.path_callback,
            10
        )

        self.filtered_cloud_sub = self.create_subscription(
            PointCloud2,
            '/human/points_filtered_local',
            self.filtered_cloud_callback,
            10
        )

        # ==================================================
        # PUBLISHERS
        # ==================================================
        self.cmd_pub = self.create_publisher(
            Twist,
            '/human_actor/cmd_vel',
            10
        )

        # IMPORTANT:
        # Replan request now carries the exact blocker position
        # in actor_odom. A* uses it as a temporary keepout.
        self.replan_pub = self.create_publisher(
            PointStamped,
            '/human/replan_request',
            10
        )

        # ==================================================
        # TIMER
        # ==================================================
        self.control_timer = self.create_timer(
            0.05,
            self.control_loop
        )

        # ==================================================
        # STARTUP LOGS
        # ==================================================
        self.get_logger().info(
            'Human Pure Pursuit Controller Started'
        )
        self.get_logger().info(
            'Path input: /human/path'
        )
        self.get_logger().info(
            'Actor pose: /walking_person_1/pose'
        )
        self.get_logger().info(
            'Local 3D safety input: /human/points_filtered_local'
        )
        self.get_logger().info(
            'Blocker-aware replan output: /human/replan_request '
            '[geometry_msgs/msg/PointStamped]'
        )
        self.get_logger().info(
            'Velocity output: /human_actor/cmd_vel'
        )
        self.get_logger().info(
            'Behavior: detect -> replan -> rotate away -> curve around -> resume'
        )
        self.get_logger().info(
            f'Linear speed: {self.linear_speed:.2f} m/s'
        )
        self.get_logger().info(
            f'Max angular speed: {self.max_angular_speed:.2f} rad/s'
        )
        self.get_logger().info(
            f'Front sector half-angle: '
            f'{math.degrees(self.front_sector_half_angle):.1f} deg'
        )
        self.get_logger().info(
            f'Stop distance: {self.stop_distance:.2f} m'
        )
        self.get_logger().info(
            f'Strong slowdown distance: '
            f'{self.strong_slowdown_distance:.2f} m'
        )
        self.get_logger().info(
            f'Slowdown distance: {self.slowdown_distance:.2f} m'
        )

    # ==================================================
    # CALLBACKS
    # ==================================================

    def actor_pose_callback(self, msg: Pose):
        self.actor_pose = msg

    def path_callback(self, msg: Path):
        new_path = [
            (
                pose_stamped.pose.position.x,
                pose_stamped.pose.position.y
            )
            for pose_stamped in msg.poses
        ]

        if not new_path:
            self.get_logger().warn(
                'Received empty human path'
            )
            return

        self.path = new_path
        self.current_index = 0

        if self.avoidance_active:
            self.get_logger().info(
                'New replanned path received and stored. '
                'Local avoidance remains active until the nearby blocker clears.'
            )
        else:
            self.get_logger().info(
                f'Received new human path with {len(self.path)} waypoints'
            )

    def filtered_cloud_callback(self, msg: PointCloud2):
        if msg.header.frame_id != 'walking_person_1':
            self.get_logger().warn(
                'Unexpected safety cloud frame: '
                f'{msg.header.frame_id}'
            )
            return

        cloud_time = Time.from_msg(msg.header.stamp)
        if cloud_time.nanoseconds == 0:
            self.last_cloud_time = self.get_clock().now()
        else:
            self.last_cloud_time = cloud_time

        nearest_front = float('inf')
        nearest_left = float('inf')
        nearest_right = float('inf')

        nearest_front_point = None
        nearest_left_point = None
        nearest_right_point = None

        points = point_cloud2.read_points(
            msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        )

        for point in points:
            local_forward = float(point[0])
            local_lateral = float(point[1])
            local_z = float(point[2])

            if not (
                math.isfinite(local_forward)
                and math.isfinite(local_lateral)
                and math.isfinite(local_z)
            ):
                continue

            radial_distance = math.hypot(
                local_forward,
                local_lateral
            )

            point_bearing = abs(
                math.atan2(
                    local_lateral,
                    local_forward
                )
            )

            # ==============================================
            # FRONT REGION
            # ==============================================
            inside_front = (
                local_forward > 0.0
                and local_forward <= self.forward_safety_range
                and point_bearing <= self.front_sector_half_angle
                and abs(local_lateral)
                <= self.forward_corridor_half_width
            )

            if inside_front and radial_distance < nearest_front:
                nearest_front = radial_distance
                nearest_front_point = (
                    local_forward,
                    local_lateral,
                    local_z
                )

            # ==============================================
            # LEFT REGION
            # ==============================================
            inside_left = (
                local_lateral > 0.0
                and radial_distance <= self.side_safety_radius
                and local_forward >= self.side_region_back_limit
                and local_forward <= self.side_region_front_limit
            )

            if inside_left and radial_distance < nearest_left:
                nearest_left = radial_distance
                nearest_left_point = (
                    local_forward,
                    local_lateral,
                    local_z
                )

            # ==============================================
            # RIGHT REGION
            # ==============================================
            inside_right = (
                local_lateral < 0.0
                and radial_distance <= self.side_safety_radius
                and local_forward >= self.side_region_back_limit
                and local_forward <= self.side_region_front_limit
            )

            if inside_right and radial_distance < nearest_right:
                nearest_right = radial_distance
                nearest_right_point = (
                    local_forward,
                    local_lateral,
                    local_z
                )

        self.nearest_front_obstacle = nearest_front
        self.nearest_left_obstacle = nearest_left
        self.nearest_right_obstacle = nearest_right

        self.nearest_front_point = nearest_front_point
        self.nearest_left_point = nearest_left_point
        self.nearest_right_point = nearest_right_point

    # ==================================================
    # MAIN CONTROL LOOP
    # ==================================================

    def control_loop(self):
        if self.actor_pose is None:
            return

        if not self.cloud_is_fresh():
            self.log_safety_state(
                'STALE_CLOUD',
                'Local 3D safety cloud unavailable or stale. '
                'Stopping actor.'
            )
            self.stop_actor()
            return

        # Emergency avoidance has priority over path following.
        if self.avoidance_active:
            self.run_local_avoidance()
            return

        if not self.path:
            self.stop_actor()
            return

        actor_x = self.actor_pose.position.x
        actor_y = self.actor_pose.position.y
        actor_yaw = self.yaw_from_quaternion(
            self.actor_pose.orientation
        )

        # ==================================================
        # GOAL CHECK
        # ==================================================
        goal_x, goal_y = self.path[-1]
        goal_distance = math.hypot(
            goal_x - actor_x,
            goal_y - actor_y
        )

        if goal_distance <= self.goal_tolerance:
            self.get_logger().info(
                'Human reached final goal'
            )
            self.path = []
            self.current_index = 0
            self.stop_actor()
            return

        # ==================================================
        # ADVANCE WAYPOINT
        # ==================================================
        while self.current_index < len(self.path) - 1:
            waypoint_x, waypoint_y = self.path[self.current_index]
            waypoint_distance = math.hypot(
                waypoint_x - actor_x,
                waypoint_y - actor_y
            )

            if waypoint_distance > self.waypoint_tolerance:
                break

            self.current_index += 1

        # ==================================================
        # LOOKAHEAD TARGET
        # ==================================================
        target_index = self.current_index

        for index in range(
            self.current_index,
            len(self.path)
        ):
            point_x, point_y = self.path[index]

            distance = math.hypot(
                point_x - actor_x,
                point_y - actor_y
            )

            target_index = index

            if distance >= self.lookahead_distance:
                break

        target_x, target_y = self.path[target_index]

        target_angle = math.atan2(
            target_y - actor_y,
            target_x - actor_x
        )

        angle_error = self.normalize_angle(
            target_angle - actor_yaw
        )

        angular_velocity = max(
            -self.max_angular_speed,
            min(
                self.max_angular_speed,
                self.k_angular * angle_error
            )
        )

        abs_error = abs(angle_error)

        # Robot-like behavior: align first on sharp path changes.
        if abs_error > self.rotate_in_place_angle:
            linear_velocity = 0.0
        elif abs_error > 0.60:
            linear_velocity = self.linear_speed * 0.45
        elif abs_error > 0.30:
            linear_velocity = self.linear_speed * 0.75
        else:
            linear_velocity = self.linear_speed

        # ==================================================
        # SELECT SAFETY REGION RELEVANT TO CURRENT TURN
        # ==================================================
        nearest = self.nearest_front_obstacle
        nearest_point = self.nearest_front_point
        active_region = 'FRONT'

        if angle_error > self.turning_angle_threshold:
            if self.nearest_left_obstacle < nearest:
                nearest = self.nearest_left_obstacle
                nearest_point = self.nearest_left_point
                active_region = 'LEFT'

        elif angle_error < -self.turning_angle_threshold:
            if self.nearest_right_obstacle < nearest:
                nearest = self.nearest_right_obstacle
                nearest_point = self.nearest_right_point
                active_region = 'RIGHT'

        # ==================================================
        # EMERGENCY: REPLAN + ACTIVE AVOIDANCE
        # ==================================================
        if nearest <= self.stop_distance:
            message = self.build_obstacle_message(
                prefix='Emergency avoidance',
                region=active_region,
                distance=nearest,
                nearest_point=nearest_point
            )

            self.log_safety_state(
                f'AVOID_{active_region}',
                message
            )

            self.start_local_avoidance(
                active_region,
                nearest_point
            )

            self.request_replan(
                reason=(
                    f'emergency {active_region.lower()} '
                    f'blocker at {nearest:.2f} m'
                ),
                nearest_point=nearest_point,
                force=True
            )

            self.run_local_avoidance()
            return

        # ==================================================
        # STRONG SLOWDOWN + EARLY BLOCKER-AWARE REPLAN
        # ==================================================
        if nearest <= self.strong_slowdown_distance:
            linear_velocity = min(
                linear_velocity,
                self.linear_speed * 0.20
            )

            message = self.build_obstacle_message(
                prefix='Very close obstacle',
                region=active_region,
                distance=nearest,
                nearest_point=nearest_point
            )

            self.log_safety_state(
                f'STRONG_SLOWDOWN_{active_region}',
                message
            )

            self.request_replan(
                reason=(
                    f'early {active_region.lower()} '
                    f'blocker at {nearest:.2f} m'
                ),
                nearest_point=nearest_point,
                force=False
            )

        # ==================================================
        # MODERATE SLOWDOWN
        # ==================================================
        elif nearest <= self.slowdown_distance:
            linear_velocity = min(
                linear_velocity,
                self.linear_speed * 0.50
            )

            message = self.build_obstacle_message(
                prefix='Obstacle detected',
                region=active_region,
                distance=nearest,
                nearest_point=nearest_point
            )

            self.log_safety_state(
                f'SLOWDOWN_{active_region}',
                message
            )

        else:
            self.log_safety_state(
                'CLEAR',
                'Local 3D safety region clear'
            )

        cmd = Twist()
        cmd.linear.x = linear_velocity
        cmd.angular.z = angular_velocity
        self.cmd_pub.publish(cmd)

    # ==================================================
    # LOCAL AVOIDANCE
    # ==================================================

    def start_local_avoidance(
        self,
        region,
        nearest_point
    ):
        if self.avoidance_active:
            return

        self.avoidance_active = True
        self.avoidance_start_time = self.get_clock().now()
        self.last_avoidance_region = region
        self.last_avoidance_point = nearest_point

        self.avoidance_turn_sign = self.choose_avoidance_turn_sign(
            nearest_point
        )

        direction = (
            'LEFT'
            if self.avoidance_turn_sign > 0.0
            else 'RIGHT'
        )

        self.get_logger().warn(
            'Local avoidance started: '
            f'turning {direction} around blocker'
        )

    def choose_avoidance_turn_sign(
        self,
        nearest_point
    ):
        # Prefer the side with more free distance.
        left_clearance = self.nearest_left_obstacle
        right_clearance = self.nearest_right_obstacle

        if math.isinf(left_clearance) and not math.isinf(right_clearance):
            return 1.0

        if math.isinf(right_clearance) and not math.isinf(left_clearance):
            return -1.0

        if (
            math.isfinite(left_clearance)
            and math.isfinite(right_clearance)
            and abs(left_clearance - right_clearance) > 0.08
        ):
            return (
                1.0
                if left_clearance > right_clearance
                else -1.0
            )

        # Otherwise turn away from the blocker itself.
        if nearest_point is not None:
            local_lateral = nearest_point[1]

            if local_lateral > 0.05:
                # Blocker on left -> turn right.
                return -1.0

            if local_lateral < -0.05:
                # Blocker on right -> turn left.
                return 1.0

        # Deterministic fallback.
        return 1.0

    def run_local_avoidance(self):
        if not self.avoidance_active:
            return

        if not self.cloud_is_fresh():
            self.stop_actor()
            return

        now = self.get_clock().now()

        if self.avoidance_start_time is None:
            elapsed = 0.0
        else:
            elapsed = (
                now
                - self.avoidance_start_time
            ).nanoseconds / 1e9

        if self.avoidance_turn_sign > 0.0:
            chosen_side_distance = self.nearest_left_obstacle
        else:
            chosen_side_distance = self.nearest_right_obstacle

        # Exit only after we have turned enough and both the
        # front and chosen side have usable clearance.
        front_clear = (
            self.nearest_front_obstacle
            > self.avoidance_resume_distance
        )

        side_clear = (
            math.isinf(chosen_side_distance)
            or chosen_side_distance
            > self.strong_slowdown_distance
        )

        if (
            elapsed >= self.avoidance_min_turn_time
            and front_clear
            and side_clear
        ):
            self.avoidance_active = False
            self.last_safety_state = None

            self.get_logger().info(
                'Local avoidance clear. '
                'Resuming latest A* path.'
            )

            return

        cmd = Twist()

        # Very close or initial escape phase:
        # rotate in place away from blocker.
        if (
            elapsed < self.avoidance_min_turn_time
            or self.nearest_front_obstacle
            <= self.stop_distance + 0.10
        ):
            cmd.linear.x = 0.0
            cmd.angular.z = (
                self.avoidance_turn_sign
                * self.avoidance_rotate_speed
            )

        # Once a little clearance exists, curve around it.
        else:
            cmd.linear.x = self.avoidance_forward_speed
            cmd.angular.z = (
                self.avoidance_turn_sign
                * self.avoidance_curve_turn_speed
            )

        self.cmd_pub.publish(cmd)

    # ==================================================
    # BLOCKER-AWARE REPLAN REQUEST
    # ==================================================

    def request_replan(
        self,
        reason,
        nearest_point,
        force=False
    ):
        if self.actor_pose is None:
            return False

        if nearest_point is None:
            return False

        now = self.get_clock().now()

        if (
            not force
            and self.last_replan_request_time is not None
        ):
            elapsed = (
                now
                - self.last_replan_request_time
            ).nanoseconds / 1e9

            if elapsed < self.replan_request_cooldown:
                return False

        local_forward = nearest_point[0]
        local_lateral = nearest_point[1]

        actor_x = self.actor_pose.position.x
        actor_y = self.actor_pose.position.y
        actor_yaw = self.yaw_from_quaternion(
            self.actor_pose.orientation
        )

        cos_yaw = math.cos(actor_yaw)
        sin_yaw = math.sin(actor_yaw)

        blocker_x = (
            actor_x
            + cos_yaw * local_forward
            - sin_yaw * local_lateral
        )

        blocker_y = (
            actor_y
            + sin_yaw * local_forward
            + cos_yaw * local_lateral
        )

        msg = PointStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'actor_odom'
        msg.point.x = blocker_x
        msg.point.y = blocker_y
        msg.point.z = 0.0

        self.replan_pub.publish(msg)
        self.last_replan_request_time = now

        self.get_logger().warn(
            'Blocker-aware human replan requested: '
            f'{reason} | '
            f'blocker=({blocker_x:.2f}, {blocker_y:.2f})'
        )

        return True

    # ==================================================
    # DIAGNOSTICS / HELPERS
    # ==================================================

    def build_obstacle_message(
        self,
        prefix,
        region,
        distance,
        nearest_point
    ):
        if nearest_point is None:
            return (
                f'{prefix}: '
                f'{region.lower()} obstacle at '
                f'{distance:.2f} m'
            )

        return (
            f'{prefix}: '
            f'{region.lower()} obstacle at '
            f'{distance:.2f} m | '
            f'local_forward={nearest_point[0]:.2f} m | '
            f'local_lateral={nearest_point[1]:.2f} m | '
            f'local_z={nearest_point[2]:.2f} m'
        )

    def cloud_is_fresh(self):
        if self.last_cloud_time is None:
            return False

        age = (
            self.get_clock().now()
            - self.last_cloud_time
        ).nanoseconds / 1e9

        return -0.20 <= age <= self.cloud_timeout

    def log_safety_state(
        self,
        state,
        message
    ):
        if state == self.last_safety_state:
            return

        self.last_safety_state = state

        if state.startswith('AVOID'):
            self.get_logger().error(message)

        elif (
            state.startswith('STRONG_SLOWDOWN')
            or state.startswith('SLOWDOWN')
            or state == 'STALE_CLOUD'
        ):
            self.get_logger().warn(message)

        else:
            self.get_logger().info(message)

    def stop_actor(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

    def yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (
            q.w * q.z
            + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y
            + q.z * q.z
        )

        return math.atan2(
            siny_cosp,
            cosy_cosp
        )

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi

        while angle < -math.pi:
            angle += 2.0 * math.pi

        return angle


def main(args=None):
    rclpy.init(args=args)
    node = HumanPurePursuitController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()


