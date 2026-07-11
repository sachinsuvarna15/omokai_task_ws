#!/usr/bin/env python3

import heapq
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from geometry_msgs.msg import PointStamped, Pose, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker


class HumanAStarPlanner(Node):

    def __init__(self):
        super().__init__('human_astar_planner')

        # ==================================================
        # FRAME / STATE
        # ==================================================
        self.planner_frame = 'actor_odom'

        self.actor_pose = None
        self.goal_pose = None
        self.grid = None

        self.current_path = []
        self.base_blocked_cells = set()
        self.blocked_cells = set()

        # ==================================================
        # OCCUPANCY SETTINGS
        # ==================================================
        self.occupied_threshold = 50

        # The occupancy grid itself stays at 0.10 m inflation.
        # A* gets a small extra planning clearance only internally.
        self.planning_clearance = 0.25

        # ==================================================
        # BLOCKER-AWARE KEEP OUT
        # ==================================================
        #
        # The local controller publishes the exact blocker position.
        # Around that point, A* creates a temporary keepout so that a
        # replan cannot simply return the same path again.
        #
        self.local_keepout_radius = 0.70
        self.local_keepout_ttl = 8.0
        self.keepout_merge_distance = 0.30
        self.max_keepouts = 12

        # Each entry:
        # {
        #   'x': float,
        #   'y': float,
        #   'expires_ns': int
        # }
        self.dynamic_keepouts = []

        # ==================================================
        # REPLANNING SETTINGS
        # ==================================================
        self.replan_cooldown = 0.50
        self.path_check_period = 0.50
        self.last_plan_time = None

        # ==================================================
        # QOS
        # ==================================================
        grid_qos = QoSProfile(depth=1)
        grid_qos.reliability = ReliabilityPolicy.RELIABLE
        grid_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        # ==================================================
        # SUBSCRIBERS
        # ==================================================
        self.actor_pose_sub = self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.actor_pose_callback,
            10
        )

        # Launch remapping already changes this to:
        # /human/goal_pose_actor_odom
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/human/goal_pose',
            self.goal_callback,
            10
        )

        self.grid_sub = self.create_subscription(
            OccupancyGrid,
            '/human/occupancy_grid',
            self.grid_callback,
            grid_qos
        )

        # IMPORTANT:
        # This is no longer std_msgs/Empty.
        # It now carries the exact blocker position in actor_odom.
        self.replan_sub = self.create_subscription(
            PointStamped,
            '/human/replan_request',
            self.replan_request_callback,
            10
        )

        # ==================================================
        # PUBLISHERS
        # ==================================================
        self.path_pub = self.create_publisher(
            Path,
            '/human/path',
            10
        )

        self.goal_marker_pub = self.create_publisher(
            Marker,
            '/human/goal_marker',
            10
        )

        # ==================================================
        # TIMERS
        # ==================================================
        self.path_check_timer = self.create_timer(
            self.path_check_period,
            self.path_blockage_timer_callback
        )

        # ==================================================
        # STARTUP LOGS
        # ==================================================
        self.get_logger().info(
            'Human A* Planner Started'
        )
        self.get_logger().info(
            'Actor pose: /walking_person_1/pose'
        )
        self.get_logger().info(
            'Goal: /human/goal_pose'
        )
        self.get_logger().info(
            'Occupancy grid: /human/occupancy_grid'
        )
        self.get_logger().info(
            'Blocker-aware replan input: /human/replan_request '
            '[geometry_msgs/msg/PointStamped]'
        )
        self.get_logger().info(
            'Path output: /human/path'
        )
        self.get_logger().info(
            f'Planner frame: {self.planner_frame}'
        )
        self.get_logger().info(
            f'Planner-side clearance: {self.planning_clearance:.2f} m'
        )
        self.get_logger().info(
            f'Local blocker keepout radius: '
            f'{self.local_keepout_radius:.2f} m'
        )
        self.get_logger().info(
            'Dynamic path blockage + blocker-aware replanning enabled'
        )

    # ==================================================
    # CALLBACKS
    # ==================================================

    def actor_pose_callback(self, msg: Pose):
        self.actor_pose = msg

    def grid_callback(self, msg: OccupancyGrid):
        self.grid = msg
        self.build_blocked_cells()

    def goal_callback(self, msg: PoseStamped):
        self.goal_pose = msg.pose
        self.publish_goal_marker()

        self.get_logger().info(
            'Human goal received: '
            f'x={self.goal_pose.position.x:.2f}, '
            f'y={self.goal_pose.position.y:.2f}'
        )

        self.plan_and_publish(
            reason='new goal',
            force=True
        )

    def replan_request_callback(
        self,
        msg: PointStamped
    ):
        if msg.header.frame_id not in (
            '',
            self.planner_frame,
            'map'
        ):
            self.get_logger().warn(
                'Ignoring blocker replan request in unexpected frame: '
                f'{msg.header.frame_id}'
            )
            return

        blocker_x = msg.point.x
        blocker_y = msg.point.y

        self.add_or_refresh_keepout(
            blocker_x,
            blocker_y
        )

        self.build_blocked_cells()

        self.get_logger().warn(
            'Blocker-aware replan requested: '
            f'blocker=({blocker_x:.2f}, {blocker_y:.2f}) | '
            f'active keepouts={len(self.dynamic_keepouts)}'
        )

        # Explicit local safety replans bypass normal cooldown.
        self.plan_and_publish(
            reason='local blocker keepout',
            force=True
        )

    # ==================================================
    # KEEP OUT MANAGEMENT
    # ==================================================

    def add_or_refresh_keepout(
        self,
        x,
        y
    ):
        now = self.get_clock().now()
        expires_ns = (
            now.nanoseconds
            + int(self.local_keepout_ttl * 1e9)
        )

        self.prune_expired_keepouts()

        for keepout in self.dynamic_keepouts:
            distance = math.hypot(
                keepout['x'] - x,
                keepout['y'] - y
            )

            if distance <= self.keepout_merge_distance:
                keepout['x'] = x
                keepout['y'] = y
                keepout['expires_ns'] = expires_ns
                return

        self.dynamic_keepouts.append(
            {
                'x': x,
                'y': y,
                'expires_ns': expires_ns,
            }
        )

        if len(self.dynamic_keepouts) > self.max_keepouts:
            self.dynamic_keepouts.sort(
                key=lambda item: item['expires_ns']
            )
            self.dynamic_keepouts = (
                self.dynamic_keepouts[-self.max_keepouts:]
            )

    def prune_expired_keepouts(self):
        now_ns = self.get_clock().now().nanoseconds

        self.dynamic_keepouts = [
            keepout
            for keepout in self.dynamic_keepouts
            if keepout['expires_ns'] > now_ns
        ]

    # ==================================================
    # AUTOMATIC PATH BLOCKAGE CHECK
    # ==================================================

    def path_blockage_timer_callback(self):
        if self.actor_pose is None:
            return

        if self.goal_pose is None:
            return

        if self.grid is None:
            return

        if not self.current_path:
            return

        self.prune_expired_keepouts()
        self.build_blocked_cells()

        if not self.replan_cooldown_elapsed():
            return

        if self.current_path_is_blocked():
            self.get_logger().warn(
                'Current human path became blocked. '
                'Automatic replanning started.'
            )

            self.plan_and_publish(
                reason='current path blocked',
                force=False
            )

    # ==================================================
    # BUILD BLOCKED CELLS
    # ==================================================

    def build_blocked_cells(self):
        if self.grid is None:
            return

        width = self.grid.info.width
        height = self.grid.info.height
        resolution = self.grid.info.resolution

        clearance_offsets = self.build_offsets(
            radius=self.planning_clearance,
            resolution=resolution
        )

        base_blocked = set()

        for index, value in enumerate(self.grid.data):
            if value < self.occupied_threshold:
                continue

            gx = index % width
            gy = index // width

            for dx, dy in clearance_offsets:
                nx = gx + dx
                ny = gy + dy

                if 0 <= nx < width and 0 <= ny < height:
                    base_blocked.add((nx, ny))

        self.base_blocked_cells = base_blocked

        blocked = set(base_blocked)

        # Add temporary blocker keepouts.
        self.prune_expired_keepouts()

        keepout_offsets = self.build_offsets(
            radius=self.local_keepout_radius,
            resolution=resolution
        )

        for keepout in self.dynamic_keepouts:
            keepout_cell = self.world_to_grid_raw(
                keepout['x'],
                keepout['y']
            )

            if keepout_cell is None:
                continue

            kx, ky = keepout_cell

            for dx, dy in keepout_offsets:
                nx = kx + dx
                ny = ky + dy

                if 0 <= nx < width and 0 <= ny < height:
                    blocked.add((nx, ny))

        self.blocked_cells = blocked

    def build_offsets(
        self,
        radius,
        resolution
    ):
        offsets = []

        max_cells = int(
            math.ceil(
                radius / resolution
            )
        )

        for dx in range(
            -max_cells,
            max_cells + 1
        ):
            for dy in range(
                -max_cells,
                max_cells + 1
            ):
                distance = math.hypot(
                    dx * resolution,
                    dy * resolution
                )

                if distance <= radius:
                    offsets.append((dx, dy))

        return offsets

    # ==================================================
    # MAIN PLAN + PUBLISH
    # ==================================================

    def plan_and_publish(
        self,
        reason,
        force=False
    ):
        if self.actor_pose is None:
            self.get_logger().warn(
                'Cannot plan: actor pose unavailable'
            )
            return False

        if self.goal_pose is None:
            self.get_logger().warn(
                'Cannot plan: no stored human goal'
            )
            return False

        if self.grid is None:
            self.get_logger().warn(
                'Cannot plan: /human/occupancy_grid not received'
            )
            return False

        if (
            not force
            and not self.replan_cooldown_elapsed()
        ):
            return False

        self.last_plan_time = self.get_clock().now()

        # Rebuild to include the freshest occupancy and keepouts.
        self.build_blocked_cells()

        start_world = (
            self.actor_pose.position.x,
            self.actor_pose.position.y
        )

        goal_world = (
            self.goal_pose.position.x,
            self.goal_pose.position.y
        )

        start_cell = self.world_to_grid(
            start_world[0],
            start_world[1]
        )

        goal_cell = self.world_to_grid(
            goal_world[0],
            goal_world[1]
        )

        if start_cell is None:
            self.get_logger().warn(
                'Actor is outside occupancy-grid bounds'
            )
            return False

        if goal_cell is None:
            self.get_logger().warn(
                'Goal is outside occupancy-grid bounds'
            )
            return False

        # The actor can be inside the new keepout because it is already
        # close to the obstacle. Search farther for a valid escape start.
        free_start = self.find_nearest_free_cell(
            start_cell,
            max_radius_m=1.20
        )

        free_goal = self.find_nearest_free_cell(
            goal_cell,
            max_radius_m=1.00
        )

        if free_start is None:
            self.get_logger().error(
                'Replan failed: no free start cell found'
            )
            return False

        if free_goal is None:
            self.get_logger().error(
                'Replan failed: no free goal cell found'
            )
            return False

        result = self.run_astar(
            free_start,
            free_goal
        )

        if result is None:
            self.get_logger().warn(
                'No valid alternate human path found '
                f'({reason})'
            )
            return False

        raw_cell_path, visited_count = result

        simplified_cell_path = self.simplify_path(
            raw_cell_path
        )

        world_path = [
            self.grid_to_world(cell)
            for cell in simplified_cell_path
        ]

        if not world_path:
            self.get_logger().warn(
                'A* returned an empty path'
            )
            return False

        self.current_path = world_path
        self.publish_path(world_path)

        self.get_logger().info(
            f'A* visited {visited_count} cells | '
            f'raw path: {len(raw_cell_path)} cells | '
            f'simplified: {len(world_path)} waypoints | '
            f'keepouts: {len(self.dynamic_keepouts)}'
        )

        self.get_logger().info(
            'Human path published with '
            f'{len(world_path)} waypoints '
            f'({reason})'
        )

        return True

    # ==================================================
    # A*
    # ==================================================

    def run_astar(
        self,
        start,
        goal
    ):
        open_heap = []
        counter = 0

        heapq.heappush(
            open_heap,
            (
                self.heuristic(start, goal),
                counter,
                start
            )
        )

        came_from = {}
        g_score = {start: 0.0}
        closed = set()

        while open_heap:
            _, _, current = heapq.heappop(
                open_heap
            )

            if current in closed:
                continue

            closed.add(current)

            if current == goal:
                path = self.reconstruct_cell_path(
                    came_from,
                    current
                )
                return path, len(closed)

            for neighbor, move_cost in self.get_neighbors(
                current
            ):
                if neighbor in closed:
                    continue

                tentative_g = (
                    g_score[current]
                    + move_cost
                )

                if (
                    neighbor not in g_score
                    or tentative_g < g_score[neighbor]
                ):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    counter += 1

                    f_score = (
                        tentative_g
                        + self.heuristic(
                            neighbor,
                            goal
                        )
                    )

                    heapq.heappush(
                        open_heap,
                        (
                            f_score,
                            counter,
                            neighbor
                        )
                    )

        return None

    def get_neighbors(self, cell):
        gx, gy = cell

        directions = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (-1, -1, math.sqrt(2.0)),
        ]

        neighbors = []

        for dx, dy, cost in directions:
            neighbor = (
                gx + dx,
                gy + dy
            )

            if not self.cell_inside_grid(neighbor):
                continue

            if self.cell_is_blocked(neighbor):
                continue

            # Prevent diagonal corner cutting.
            if dx != 0 and dy != 0:
                side_a = (
                    gx + dx,
                    gy
                )
                side_b = (
                    gx,
                    gy + dy
                )

                if self.cell_is_blocked(side_a):
                    continue

                if self.cell_is_blocked(side_b):
                    continue

            neighbors.append(
                (
                    neighbor,
                    cost
                )
            )

        return neighbors

    def reconstruct_cell_path(
        self,
        came_from,
        current
    ):
        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()
        return path

    # ==================================================
    # PATH SIMPLIFICATION
    # ==================================================

    def simplify_path(self, path):
        if len(path) <= 2:
            return path

        simplified = [path[0]]
        anchor_index = 0

        while anchor_index < len(path) - 1:
            chosen_index = anchor_index + 1

            for candidate_index in range(
                len(path) - 1,
                anchor_index,
                -1
            ):
                if self.line_is_free(
                    path[anchor_index],
                    path[candidate_index]
                ):
                    chosen_index = candidate_index
                    break

            simplified.append(
                path[chosen_index]
            )

            anchor_index = chosen_index

        return simplified

    def line_is_free(
        self,
        start,
        end
    ):
        for cell in self.bresenham_cells(
            start,
            end
        ):
            if self.cell_is_blocked(cell):
                return False

        return True

    def bresenham_cells(
        self,
        start,
        end
    ):
        x0, y0 = start
        x1, y1 = end

        cells = []

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)

        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1

        error = dx - dy

        while True:
            cells.append((x0, y0))

            if x0 == x1 and y0 == y1:
                break

            e2 = 2 * error

            if e2 > -dy:
                error -= dy
                x0 += sx

            if e2 < dx:
                error += dx
                y0 += sy

        return cells

    # ==================================================
    # CURRENT PATH BLOCKAGE
    # ==================================================

    def current_path_is_blocked(self):
        if not self.current_path:
            return False

        if self.actor_pose is None:
            return False

        actor_x = self.actor_pose.position.x
        actor_y = self.actor_pose.position.y

        nearest_index = min(
            range(len(self.current_path)),
            key=lambda i: math.hypot(
                self.current_path[i][0] - actor_x,
                self.current_path[i][1] - actor_y
            )
        )

        if len(self.current_path) == 1:
            cell = self.world_to_grid(
                self.current_path[0][0],
                self.current_path[0][1]
            )

            return (
                cell is not None
                and self.cell_is_blocked(cell)
            )

        start_segment = min(
            nearest_index,
            len(self.current_path) - 2
        )

        for i in range(
            start_segment,
            len(self.current_path) - 1
        ):
            cell_a = self.world_to_grid(
                self.current_path[i][0],
                self.current_path[i][1]
            )

            cell_b = self.world_to_grid(
                self.current_path[i + 1][0],
                self.current_path[i + 1][1]
            )

            if cell_a is None or cell_b is None:
                return True

            for cell in self.bresenham_cells(
                cell_a,
                cell_b
            ):
                wx, wy = self.grid_to_world(cell)

                distance_from_actor = math.hypot(
                    wx - actor_x,
                    wy - actor_y
                )

                # Ignore actor's immediate occupied vicinity.
                if distance_from_actor < 0.35:
                    continue

                if self.cell_is_blocked(cell):
                    return True

        return False

    # ==================================================
    # FREE CELL SEARCH
    # ==================================================

    def find_nearest_free_cell(
        self,
        start_cell,
        max_radius_m
    ):
        if not self.cell_is_blocked(start_cell):
            return start_cell

        resolution = self.grid.info.resolution

        max_radius_cells = int(
            math.ceil(
                max_radius_m / resolution
            )
        )

        sx, sy = start_cell

        for radius in range(
            1,
            max_radius_cells + 1
        ):
            candidates = []

            for dx in range(
                -radius,
                radius + 1
            ):
                for dy in range(
                    -radius,
                    radius + 1
                ):
                    if max(
                        abs(dx),
                        abs(dy)
                    ) != radius:
                        continue

                    candidate = (
                        sx + dx,
                        sy + dy
                    )

                    if not self.cell_inside_grid(candidate):
                        continue

                    if self.cell_is_blocked(candidate):
                        continue

                    distance = math.hypot(dx, dy)

                    candidates.append(
                        (
                            distance,
                            candidate
                        )
                    )

            if candidates:
                candidates.sort(
                    key=lambda item: item[0]
                )
                return candidates[0][1]

        return None

    # ==================================================
    # GRID HELPERS
    # ==================================================

    def cell_is_blocked(self, cell):
        return cell in self.blocked_cells

    def cell_inside_grid(self, cell):
        if self.grid is None:
            return False

        gx, gy = cell

        return (
            0 <= gx < self.grid.info.width
            and 0 <= gy < self.grid.info.height
        )

    def world_to_grid_raw(
        self,
        x,
        y
    ):
        if self.grid is None:
            return None

        origin_x = self.grid.info.origin.position.x
        origin_y = self.grid.info.origin.position.y
        resolution = self.grid.info.resolution

        gx = int(
            math.floor(
                (x - origin_x) / resolution
            )
        )

        gy = int(
            math.floor(
                (y - origin_y) / resolution
            )
        )

        cell = (gx, gy)

        if not self.cell_inside_grid(cell):
            return None

        return cell

    def world_to_grid(
        self,
        x,
        y
    ):
        return self.world_to_grid_raw(
            x,
            y
        )

    def grid_to_world(self, cell):
        gx, gy = cell

        resolution = self.grid.info.resolution
        origin_x = self.grid.info.origin.position.x
        origin_y = self.grid.info.origin.position.y

        x = (
            origin_x
            + (gx + 0.5) * resolution
        )

        y = (
            origin_y
            + (gy + 0.5) * resolution
        )

        return x, y

    def heuristic(self, a, b):
        return math.hypot(
            a[0] - b[0],
            a[1] - b[1]
        )

    def replan_cooldown_elapsed(self):
        if self.last_plan_time is None:
            return True

        elapsed = (
            self.get_clock().now()
            - self.last_plan_time
        ).nanoseconds / 1e9

        return elapsed >= self.replan_cooldown

    # ==================================================
    # PUBLISHERS
    # ==================================================

    def publish_path(self, path_points):
        msg = Path()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.planner_frame

        for x, y in path_points:
            pose = PoseStamped()

            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.05
            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)

    def publish_goal_marker(self):
        if self.goal_pose is None:
            return

        marker = Marker()

        marker.header.frame_id = self.planner_frame
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'human_goal'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = self.goal_pose.position.x
        marker.pose.position.y = self.goal_pose.position.y
        marker.pose.position.z = 0.15
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.30
        marker.scale.y = 0.30
        marker.scale.z = 0.30

        marker.color.r = 1.0
        marker.color.g = 0.1
        marker.color.b = 0.1
        marker.color.a = 1.0

        self.goal_marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = HumanAStarPlanner()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()


