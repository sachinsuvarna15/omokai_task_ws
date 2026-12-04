from __future__ import annotations

import copy
import math
import threading
import time
from typing import Dict, List, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .github_algorithms import (
    DEAD_ZONE,
    INTERNAL_ROBOT_IDS,
    X,
    Y,
    YAW,
    LEADER_ID,
    LaserFive,
    get_combined_velocities,
    wrap,
)
from .github_rrt import OccupancyGrid, get_path, get_velocity, rrt


RAW_SCAN_TOPICS = {
    'robot_1': '/scan',
    'robot_2': '/omokai_tb3_rgbd1/scan',
    'robot_3': '/omokai_tb3_rgbd2/scan',
}
GT_POSE_TOPICS = {
    'robot_1': '/omokai/robot_1/ground_truth_pose',
    'robot_2': '/omokai/robot_2/ground_truth_pose',
    'robot_3': '/omokai/robot_3/ground_truth_pose',
}
ENV_SCAN_TOPICS = {
    rid: f'/omokai/fleet/environment_scan/{rid}' for rid in ('robot_1', 'robot_2', 'robot_3')
}


class SimpleLaser:
    def __init__(self):
        self.angles = [0.0, math.pi / 4.0, -math.pi / 4.0, math.pi / 2.0, -math.pi / 2.0]
        self.width = math.pi / 180.0 * 10.0
        self.measurements = [float('inf')] * len(self.angles)
        self.indices: Optional[List[List[int]]] = None
        self.ready = False

    @staticmethod
    def _within(x: float, a: float, b: float) -> bool:
        pi2 = 2.0 * math.pi
        x %= pi2
        a %= pi2
        b %= pi2
        if a < b:
            return a <= x <= b
        return a <= x or x <= b

    def update(self, msg: LaserScan) -> None:
        if self.indices is None:
            self.indices = [[] for _ in self.angles]
            for i in range(len(msg.ranges)):
                angle = float(msg.angle_min) + i * float(msg.angle_increment)
                for j, center in enumerate(self.angles):
                    if self._within(angle, center - self.width / 2.0, center + self.width / 2.0):
                        self.indices[j].append(i)
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        result = []
        for idx in self.indices:
            if not idx:
                result.append(float('inf'))
                continue
            # Preserve the upstream SimpleLaser operation: percentile is taken
            # over the cone exactly as received, including +inf values.
            result.append(float(np.percentile(ranges[idx], 10)))
        self.measurements = result
        self.ready = not np.isnan(self.measurements[0])


class GitHubF2Trial(Node):
    def __init__(self):
        super().__init__('omokai_github_f2_trial')
        self.declare_parameter('control_hz', 50.0)
        self.declare_parameter('rrt_iterations', 1500)
        self.declare_parameter('goal_topic', '/omokai/github_f2/goal')
        self.declare_parameter('also_listen_rviz_goal_pose', True)
        self.declare_parameter('peer_filter_radius_m', 0.18)
        self.declare_parameter('peer_filter_range_tolerance_m', 0.12)
        self.declare_parameter('peer_filter_angle_padding_rad', 0.035)
        self.declare_parameter('completion_follower_tolerance_m', DEAD_ZONE * 3.0)
        self.declare_parameter('completion_stable_sec', 1.0)
        self.declare_parameter('diagnostic_period_sec', 0.75)

        self.control_hz = float(self.get_parameter('control_hz').value)
        self.rrt_iterations = int(self.get_parameter('rrt_iterations').value)
        self.peer_filter_radius = float(self.get_parameter('peer_filter_radius_m').value)
        self.peer_filter_tolerance = float(self.get_parameter('peer_filter_range_tolerance_m').value)
        self.peer_filter_padding = float(self.get_parameter('peer_filter_angle_padding_rad').value)
        self.completion_tol = float(self.get_parameter('completion_follower_tolerance_m').value)
        self.completion_stable_sec = float(self.get_parameter('completion_stable_sec').value)
        self.diag_period = float(self.get_parameter('diagnostic_period_sec').value)

        self.lock = threading.RLock()
        self.poses: Dict[str, Optional[Pose]] = {rid: None for rid in RAW_SCAN_TOPICS}
        self.lasers: Dict[str, SimpleLaser] = {rid: SimpleLaser() for rid in RAW_SCAN_TOPICS}
        self.last_raw_scan: Dict[str, Optional[LaserScan]] = {rid: None for rid in RAW_SCAN_TOPICS}
        self.map_grid: Optional[OccupancyGrid] = None
        self.active = False
        self.planning = False
        self.stop_requested = False
        self.current_path: List[np.ndarray] = []
        self.goal_xy: Optional[np.ndarray] = None
        self.plan_generation = 0
        self.completion_since: Optional[float] = None
        self.last_diag = 0.0
        self.masked_counts = {rid: 0 for rid in RAW_SCAN_TOPICS}

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.env_pubs = {
            rid: self.create_publisher(LaserScan, ENV_SCAN_TOPICS[rid], sensor_qos)
            for rid in RAW_SCAN_TOPICS
        }
        for rid in RAW_SCAN_TOPICS:
            self.create_subscription(
                LaserScan,
                RAW_SCAN_TOPICS[rid],
                lambda msg, robot_id=rid: self._scan_cb(robot_id, msg),
                sensor_qos,
            )
            self.create_subscription(
                Pose,
                GT_POSE_TOPICS[rid],
                lambda msg, robot_id=rid: self._pose_cb(robot_id, msg),
                10,
            )
        self.create_subscription(OccupancyGridMsg, '/map', self._map_cb, map_qos)
        goal_topic = str(self.get_parameter('goal_topic').value)
        self.create_subscription(PoseStamped, goal_topic, self._goal_cb, 10)
        if bool(self.get_parameter('also_listen_rviz_goal_pose').value) and goal_topic != '/goal_pose':
            self.create_subscription(PoseStamped, '/goal_pose', self._goal_cb, 10)

        # STRICT F2 COMMAND OWNERSHIP:
        # The GitHub controller publishes all three robots directly into the
        # existing downstream cmd_vel_nav safety entry points. No normal
        # navigation/action controller or Omokai formation mux is
        # used in the F2 motion-generation path.
        self.cmd_pubs = {
            'robot_1': self.create_publisher(Twist, '/robot_1/cmd_vel_nav', 10),
            'robot_2': self.create_publisher(Twist, '/omokai_tb3_rgbd1/cmd_vel_nav', 10),
            'robot_3': self.create_publisher(Twist, '/omokai_tb3_rgbd2/cmd_vel_nav', 10),
        }
        # The recovery gates still require the Omokai navigation-status safety
        # interface. These status publications do not calculate motion.
        self.status_pubs = {
            'robot_1': self.create_publisher(String, '/omokai/navigation/robot_1/status', 10),
            'robot_2': self.create_publisher(String, '/omokai/navigation/robot_2/status', 10),
            'robot_3': self.create_publisher(String, '/omokai/navigation/robot_3/status', 10),
        }

        self.create_service(Trigger, '/omokai/github_f2/stop', self._stop_srv)
        self.create_timer(1.0 / max(1.0, self.control_hz), self._control_tick)
        self.create_timer(0.1, self._ownership_tick)

        self.get_logger().warning(
            'GITHUB ROS2 F2 STRICT UPSTREAM TRIAL V2 READY | '
            'algorithm=CENTRALIZED_GITHUB_STRICT_PORT | '
            'leader=robot_1 | robots_internal=[robot_2,robot_1,robot_3] | '
            'column_spacing=0.50m_OMOKAI_ADAPTATION | RRT=GITHUB_LEADER_ONLY | '
            'followers=GITHUB_FORMATION_ONLY | obstacle=GITHUB_BRAITENBERG | '
            'velocity_blend=GITHUB_WEIGHTS | command_owner=GITHUB_DIRECT_ALL_3 | '
            'nav2_controller=INACTIVE_REQUIRED | formation_mux=NOT_USED | loop=50Hz'
        )

    @staticmethod
    def _yaw(pose: Pose) -> float:
        q = pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @staticmethod
    def _copy_pose(pose: Pose) -> Pose:
        return copy.deepcopy(pose)

    def _pose_cb(self, rid: str, msg: Pose) -> None:
        with self.lock:
            self.poses[rid] = self._copy_pose(msg)

    def _map_cb(self, msg: OccupancyGridMsg) -> None:
        # ROS OccupancyGrid is x-fast row-major. Transpose to [x,y], matching the
        # coordinate convention used by the source project's OccupancyGrid.
        width = int(msg.info.width)
        height = int(msg.info.height)
        raw = np.asarray(msg.data, dtype=np.int16).reshape((height, width))
        values = np.full((width, height), 1, dtype=np.int8)  # UNKNOWN
        vals_xy = raw.T
        values[vals_xy == 0] = 0
        values[vals_xy >= 65] = 2
        origin = [float(msg.info.origin.position.x), float(msg.info.origin.position.y)]
        grid = OccupancyGrid(values, origin, float(msg.info.resolution))
        with self.lock:
            self.map_grid = grid

    def _scan_cb(self, rid: str, msg: LaserScan) -> None:
        with self.lock:
            self.last_raw_scan[rid] = msg
            self.lasers[rid].update(msg)
            active_or_planning = self.active or self.planning
            poses = {key: self._copy_pose(value) if value is not None else None for key, value in self.poses.items()}
        if not active_or_planning:
            self.env_pubs[rid].publish(msg)
            self.masked_counts[rid] = 0
            return
        filtered, masked = self._filter_peer_beams(rid, msg, poses)
        self.masked_counts[rid] = masked
        self.env_pubs[rid].publish(filtered)

    def _filter_peer_beams(self, rid: str, msg: LaserScan, poses) -> tuple[LaserScan, int]:
        own = poses.get(rid)
        if own is None:
            return msg, 0
        peers = [pose for peer_id, pose in poses.items() if peer_id != rid and pose is not None]
        if not peers:
            return msg, 0
        filtered = copy.deepcopy(msg)
        ranges = list(filtered.ranges)
        yaw = self._yaw(own)
        cy, sy = math.cos(yaw), math.sin(yaw)
        geometry = []
        for peer in peers:
            dx = peer.position.x - own.position.x
            dy = peer.position.y - own.position.y
            lx = cy * dx + sy * dy
            ly = -sy * dx + cy * dy
            distance = math.hypot(lx, ly)
            if distance <= 1e-6:
                continue
            half_width = math.asin(min(1.0, self.peer_filter_radius / distance)) + self.peer_filter_padding
            geometry.append((lx, ly, half_width))
        masked = 0
        for i, raw_range in enumerate(ranges):
            value = float(raw_range)
            if not math.isfinite(value) or value < msg.range_min or value > msg.range_max:
                continue
            beam = float(msg.angle_min) + i * float(msg.angle_increment)
            cb, sb = math.cos(beam), math.sin(beam)
            for lx, ly, half_width in geometry:
                bearing = math.atan2(ly, lx)
                if abs(wrap(beam - bearing)) > half_width:
                    continue
                projection = lx * cb + ly * sb
                if projection <= 0.0:
                    continue
                center_sq = lx * lx + ly * ly
                perp_sq = max(0.0, center_sq - projection * projection)
                if perp_sq > self.peer_filter_radius * self.peer_filter_radius:
                    continue
                near = projection - math.sqrt(max(0.0, self.peer_filter_radius ** 2 - perp_sq))
                if abs(value - near) <= self.peer_filter_tolerance:
                    ranges[i] = math.inf
                    masked += 1
                    break
        filtered.ranges = ranges
        return filtered, masked

    def _goal_cb(self, msg: PoseStamped) -> None:
        if msg.header.frame_id and msg.header.frame_id != 'map':
            self.get_logger().error(f'REFUSE GOAL: expected map frame, got {msg.header.frame_id!r}')
            return
        goal = np.array([float(msg.pose.position.x), float(msg.pose.position.y)], dtype=np.float64)
        with self.lock:
            if self.planning or self.active:
                self.get_logger().error('REFUSE GOAL: a GitHub F2 trial is already planning/running. Stop it first.')
                return
            if self.map_grid is None or any(self.poses[rid] is None for rid in RAW_SCAN_TOPICS) or any(not self.lasers[rid].ready for rid in RAW_SCAN_TOPICS):
                self.get_logger().error('REFUSE GOAL: /map, all three GT poses and all three LaserScans must be ready.')
                return
            self.goal_xy = goal
            self.planning = True
            self.stop_requested = False
            self.current_path = []
            self.plan_generation += 1
            generation = self.plan_generation
        self.get_logger().warning(
            f'GITHUB ROS2 F2 GOAL RECEIVED | goal=({goal[0]:.3f},{goal[1]:.3f}) | '
            'planning=ORIGINAL_STYLE_LEADER_RRT | followers=NO_GLOBAL_PATH'
        )
        threading.Thread(target=self._plan_worker, args=(generation,), daemon=True).start()

    def _plan_worker(self, generation: int) -> None:
        attempt = 0
        while rclpy.ok():
            with self.lock:
                if self.stop_requested or generation != self.plan_generation:
                    return
                grid = self.map_grid
                leader = self.poses['robot_1']
                goal = None if self.goal_xy is None else self.goal_xy.copy()
            if grid is None or leader is None or goal is None:
                time.sleep(0.1)
                continue
            attempt += 1
            start = np.array([leader.position.x, leader.position.y, self._yaw(leader)], dtype=np.float64)
            wall = time.monotonic()
            try:
                _, final_node = rrt(start, goal, grid, self.rrt_iterations)
                path = get_path(final_node)
            except Exception as exc:
                self.get_logger().error(f'RRT attempt {attempt} raised {type(exc).__name__}: {exc}')
                path = []
            elapsed = time.monotonic() - wall
            if path:
                with self.lock:
                    if self.stop_requested or generation != self.plan_generation:
                        return
                    self.current_path = path
                    self.planning = False
                    self.active = True
                    self.completion_since = None
                self.get_logger().warning(
                    f'GITHUB ROS2 F2 RRT PATH READY | attempt={attempt} | wall={elapsed:.3f}s | '
                    f'points={len(path)} | leader_only=True | ACTIVE=TRUE'
                )
                return
            self.get_logger().warning(
                f'GITHUB ROS2 F2 RRT RETRY | attempt={attempt} | wall={elapsed:.3f}s | '
                f'iterations={self.rrt_iterations} | no_solution=True'
            )
            time.sleep(0.05)

    def _ownership_tick(self) -> None:
        with self.lock:
            planning, active = self.planning, self.active
        if active:
            status = 'NAVIGATING'
        elif planning:
            status = 'SENDING'
        else:
            status = 'IDLE'
        for pub in self.status_pubs.values():
            pub.publish(String(data=status))

    def _zero_commands(self) -> None:
        zero = Twist()
        for pub in self.cmd_pubs.values():
            pub.publish(zero)

    def _control_tick(self) -> None:
        with self.lock:
            active = self.active
            path = list(self.current_path)
            poses = {rid: self._copy_pose(self.poses[rid]) if self.poses[rid] is not None else None for rid in RAW_SCAN_TOPICS}
            laser_values = {rid: list(self.lasers[rid].measurements) for rid in RAW_SCAN_TOPICS}
            goal = None if self.goal_xy is None else self.goal_xy.copy()
        if not active:
            if self.planning:
                self._zero_commands()
            return
        if any(poses[rid] is None for rid in poses) or not path or goal is None:
            self._stop_internal('runtime input lost')
            return

        # Original algorithm's internal ordering [R2,R1,R3].
        robot_poses = []
        lasers = []
        for rid in INTERNAL_ROBOT_IDS:
            p = poses[rid]
            robot_poses.append(np.array([p.position.x, p.position.y, self._yaw(p)], dtype=np.float64))
            lasers.append(LaserFive(laser_values[rid]))
        robot_poses = np.asarray(robot_poses)

        leader = robot_poses[LEADER_ID]
        control_point = np.array([
            leader[X] + 0.2 * math.cos(leader[YAW]),
            leader[Y] + 0.2 * math.sin(leader[YAW]),
        ])
        rrt_velocity = get_velocity(control_point, path)
        us, ws, desired_positions, in_dead_zone, peer_weights = get_combined_velocities(
            robot_poses, rrt_velocity, lasers
        )

        commands = {}
        for idx, rid in enumerate(INTERNAL_ROBOT_IDS):
            msg = Twist()
            if math.isfinite(us[idx]) and math.isfinite(ws[idx]):
                msg.linear.x = float(us[idx])
                msg.angular.z = float(ws[idx])
            commands[rid] = msg
        for rid in ('robot_1', 'robot_2', 'robot_3'):
            self.cmd_pubs[rid].publish(commands[rid])

        follower_ids = [rid for rid in INTERNAL_ROBOT_IDS if rid != 'robot_1']
        follower_positions = np.asarray([robot_poses[i][:2] for i in range(len(robot_poses)) if i != LEADER_ID])
        errors = [float(np.linalg.norm(follower_positions[i] - desired_positions[i])) for i in range(2)]
        gap12 = math.hypot(poses['robot_1'].position.x - poses['robot_2'].position.x, poses['robot_1'].position.y - poses['robot_2'].position.y)
        gap23 = math.hypot(poses['robot_2'].position.x - poses['robot_3'].position.x, poses['robot_2'].position.y - poses['robot_3'].position.y)
        leader_goal_error = float(np.linalg.norm(leader[:2] - goal))

        now = time.monotonic()
        if now - self.last_diag >= self.diag_period:
            self.last_diag = now
            self.get_logger().info(
                'GITHUB ROS2 F2 TRACKING | '
                f'leader_goal_error={leader_goal_error:.3f}m | '
                f'robot_2_slot_error={errors[0]:.3f}m | robot_3_slot_error={errors[1]:.3f}m | '
                f'gaps=R1-R2:{gap12:.3f},R2-R3:{gap23:.3f} | '
                f'in_dead_zone={list(bool(v) for v in in_dead_zone)} | '
                f'peer_weights={peer_weights} | masked={self.masked_counts} | '
                f'cmd_r1=({us[LEADER_ID]:.3f},{ws[LEADER_ID]:.3f})'
            )

        leader_done = leader_goal_error < 0.22 and float(np.linalg.norm(rrt_velocity)) < 1e-3
        followers_done = all(error <= self.completion_tol for error in errors)
        if leader_done and followers_done:
            if self.completion_since is None:
                self.completion_since = now
            elif now - self.completion_since >= self.completion_stable_sec:
                self._stop_internal(
                    f'SUCCESS leader_error={leader_goal_error:.3f}m '
                    f'R2_error={errors[0]:.3f}m R3_error={errors[1]:.3f}m',
                    success=True,
                )
        else:
            self.completion_since = None

    def _stop_srv(self, request, response):
        del request
        self._stop_internal('operator stop service', success=False)
        response.success = True
        response.message = 'Strict GitHub F2 standalone trial stopped; relaunch the unified system to restore normal navigation.'
        return response

    def _stop_internal(self, reason: str, success: bool = False) -> None:
        with self.lock:
            self.stop_requested = True
            self.active = False
            self.planning = False
            self.current_path = []
            self.goal_xy = None
            self.plan_generation += 1
            self.completion_since = None
        for _ in range(5):
            self._zero_commands()
        for pub in self.status_pubs.values():
            pub.publish(String(data='IDLE'))
        if success:
            self.get_logger().warning('GITHUB ROS2 F2 TRIAL SUCCEEDED | ' + reason)
        else:
            self.get_logger().warning('GITHUB ROS2 F2 TRIAL STOPPED | ' + reason)

    def destroy_node(self):
        try:
            self._stop_internal('node shutdown', success=False)
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GitHubF2Trial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
