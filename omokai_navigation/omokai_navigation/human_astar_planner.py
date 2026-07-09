#!/usr/bin/env python3

import math
import heapq

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Path, Odometry
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker


class HumanAStarPlanner(Node):

    def __init__(self):
        super().__init__('human_astar_planner')

        # Planner bounds for bookstore world
        self.min_x = -12.0
        self.max_x = 12.0
        self.min_y = -12.0
        self.max_y = 12.0
        self.resolution = 0.25

        self.width = int((self.max_x - self.min_x) / self.resolution)
        self.height = int((self.max_y - self.min_y) / self.resolution)

        self.inflation_radius = 0.45

        self.actor_pose = None
        self.goal_pose = None
        self.robot_pose = None

        self.world_obstacles = {}

        self.create_subscription(
            Pose,
            '/walking_person_1/pose',
            self.actor_pose_callback,
            10
        )

        self.create_subscription(
            PoseStamped,
            '/human/goal_pose',
            self.goal_callback,
            10
        )

        self.create_subscription(
            TFMessage,
            '/world/default/pose/info',
            self.world_pose_callback,
            10
        )

        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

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

        self.get_logger().info('Human A* Planner Started')
        self.get_logger().info('Goal topic: /human/goal_pose')
        self.get_logger().info('Path topic: /human/path')

    def actor_pose_callback(self, msg):
        self.actor_pose = msg

    def odom_callback(self, msg):
        self.robot_pose = msg.pose.pose

    def goal_callback(self, msg):
        self.goal_pose = msg.pose
        self.publish_goal_marker()

        if self.actor_pose is None:
            self.get_logger().warn(
                'Actor pose not received yet from /walking_person_1/pose. '
                'Wait until actor is spawned.'
            )
            return

        self.get_logger().info(
            f'Human goal received: x={self.goal_pose.position.x:.2f}, '
            f'y={self.goal_pose.position.y:.2f}'
        )

        self.get_logger().info(
            f'Known obstacle points: {len(self.world_obstacles)}'
        )

        path = self.plan_path()

        if path:
            self.publish_path(path)
            self.get_logger().info(
                f'Published human path with {len(path)} waypoints'
            )
        else:
            self.get_logger().warn('No valid human path found')

    def world_pose_callback(self, msg):
        for transform in msg.transforms:
            name = transform.child_frame_id

            if not name:
                continue

            if self.should_skip_entity(name):
                continue

            if not self.should_use_as_obstacle(name):
                continue

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            if x < self.min_x or x > self.max_x:
                continue

            if y < self.min_y or y > self.max_y:
                continue

            radius = self.obstacle_radius(name)

            self.world_obstacles[name] = (x, y, radius)

    def should_skip_entity(self, name):
        skip_keywords = [
            'walking_person_1',
            'walking_person_collision_1',
            'omokai_tb3_rgbd',
            'base_link',
            'base_footprint',
            'base_scan',
            'camera_link',
            'camera_optical_frame',
            'wheel_left_link',
            'wheel_right_link',
            'imu_link',
            'ground_plane',
            'floor'
        ]

        name_lower = name.lower()

        for keyword in skip_keywords:
            if keyword in name_lower:
                return True

        return False

    def should_use_as_obstacle(self, name):
        obstacle_keywords = [
            'shelf',
            'bookshelf',
            'bookcase',
            'table',
            'desk',
            'counter',
            'wall',
            'rack',
            'stand',
            'display',
            'cabinet',
            'door',
            'pillar',
            'column',
            'cart',
            'water_bottle_1',
            'lunch_bag_1',
            'dry_bag_1',
        ]

        name_lower = name.lower()

        for keyword in obstacle_keywords:
            if keyword in name_lower:
                return True

        return False

    def obstacle_radius(self, name):
        name_lower = name.lower()

        if 'water_bottle_1' in name_lower:
            return 0.35

        if 'lunch_bag_1' in name_lower:
            return 0.45

        if 'dry_bag_1' in name_lower:
            return 0.45

        if 'wall' in name_lower:
            return 0.75

        if 'shelf' in name_lower or 'bookcase' in name_lower or 'bookshelf' in name_lower:
            return 0.85

        if 'table' in name_lower or 'desk' in name_lower:
            return 0.80

        if 'counter' in name_lower or 'cabinet' in name_lower:
            return 0.80

        return 0.60

    def plan_path(self):
        start = (
            self.actor_pose.position.x,
            self.actor_pose.position.y
        )

        goal = (
            self.goal_pose.position.x,
            self.goal_pose.position.y
        )

        start_idx = self.world_to_grid(start[0], start[1])
        goal_idx = self.world_to_grid(goal[0], goal[1])

        if start_idx is None or goal_idx is None:
            self.get_logger().warn('Start or goal is outside human planner bounds')
            return None

        obstacles = self.get_obstacles()

        open_set = []
        heapq.heappush(open_set, (0.0, start_idx))

        came_from = {}
        g_score = {start_idx: 0.0}
        visited = set()

        while open_set:
            _, current = heapq.heappop(open_set)

            if current in visited:
                continue

            visited.add(current)

            if current == goal_idx:
                return self.reconstruct_path(came_from, current)

            for neighbor, move_cost in self.get_neighbors(current):
                if neighbor in visited:
                    continue

                if self.is_occupied(
                    neighbor,
                    obstacles,
                    start_idx=start_idx,
                    goal_idx=goal_idx
                ):
                    continue

                tentative_g = g_score[current] + move_cost

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    f_score = tentative_g + self.heuristic(neighbor, goal_idx)
                    heapq.heappush(open_set, (f_score, neighbor))

        return None

    def get_obstacles(self):
        obstacles = list(self.world_obstacles.values())

        # Add robot as dynamic obstacle.
        if self.robot_pose is not None:
            obstacles.append((
                self.robot_pose.position.x,
                self.robot_pose.position.y,
                0.70
            ))

        return obstacles

    def is_occupied(self, idx, obstacles, start_idx=None, goal_idx=None):
        if idx == start_idx or idx == goal_idx:
            return False

        wx, wy = self.grid_to_world(idx)

        for ox, oy, radius in obstacles:
            total_radius = radius + self.inflation_radius

            dx = wx - ox
            dy = wy - oy

            if dx * dx + dy * dy <= total_radius * total_radius:
                return True

        return False

    def get_neighbors(self, idx):
        x, y = idx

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
            nx = x + dx
            ny = y + dy

            if nx < 0 or nx >= self.width:
                continue

            if ny < 0 or ny >= self.height:
                continue

            neighbors.append(((nx, ny), cost))

        return neighbors

    def heuristic(self, a, b):
        return math.hypot(
            a[0] - b[0],
            a[1] - b[1]
        )

    def reconstruct_path(self, came_from, current):
        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()

        world_path = []

        for idx in path:
            world_path.append(self.grid_to_world(idx))

        return self.downsample_path(world_path)

    def downsample_path(self, path):
        if len(path) <= 2:
            return path

        result = [path[0]]

        for i in range(1, len(path) - 1):
            if i % 2 == 0:
                result.append(path[i])

        result.append(path[-1])

        return result

    def world_to_grid(self, x, y):
        if x < self.min_x or x > self.max_x:
            return None

        if y < self.min_y or y > self.max_y:
            return None

        gx = int((x - self.min_x) / self.resolution)
        gy = int((y - self.min_y) / self.resolution)

        return (gx, gy)

    def grid_to_world(self, idx):
        gx, gy = idx

        x = self.min_x + gx * self.resolution + self.resolution / 2.0
        y = self.min_y + gy * self.resolution + self.resolution / 2.0

        return (x, y)

    def publish_path(self, path_points):
        path_msg = Path()

        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'actor_odom'

        for x, y in path_points:
            pose = PoseStamped()

            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.05
            pose.pose.orientation.w = 1.0

            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)

    def publish_goal_marker(self):
        if self.goal_pose is None:
            return

        marker = Marker()

        marker.header.frame_id = 'actor_odom'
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
