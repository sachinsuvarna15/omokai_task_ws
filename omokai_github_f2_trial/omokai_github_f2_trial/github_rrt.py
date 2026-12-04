from __future__ import annotations

import math
from typing import List, Optional

import numpy as np
from scipy import signal

X = 0
Y = 1
YAW = 2
FREE = 0
UNKNOWN = 1
OCCUPIED = 2
ROBOT_RADIUS = 0.105 / 2.0
SPEED = 0.5


class OccupancyGrid:
    def __init__(self, values: np.ndarray, origin, resolution: float):
        self._original_values = np.asarray(values, dtype=np.int8).copy()
        self._values = self._original_values.copy()
        inflated_grid = np.zeros_like(self._values)
        inflated_grid[self._values == OCCUPIED] = 1.0
        w = 2 * int(ROBOT_RADIUS / resolution) + 1
        inflated_grid = signal.convolve2d(inflated_grid, np.ones((w, w)), mode='same')
        self._values[inflated_grid > 0.0] = OCCUPIED
        self._origin = np.array(origin[:2], dtype=np.float64)
        # Preserve the upstream grid-centre convention.
        self._origin -= resolution / 2.0
        self._resolution = float(resolution)

    @property
    def values(self):
        return self._values

    @property
    def resolution(self):
        return self._resolution

    @property
    def origin(self):
        return self._origin

    @property
    def bounds(self):
        # OMOKAI ADAPTATION: upstream bounds came from a selected Cambridge demo
        # map. For Bookstore, derive the same rectangular sampling bounds from
        # the loaded ROS OccupancyGrid.
        return [
            [float(self._origin[X]), float(self._origin[X] + self._values.shape[X] * self._resolution)],
            [float(self._origin[Y]), float(self._origin[Y] + self._values.shape[Y] * self._resolution)],
        ]

    def get_index(self, position):
        idx = ((np.asarray(position) - self._origin) / self._resolution).astype(np.int32)
        if len(idx.shape) == 2:
            idx[:, 0] = np.clip(idx[:, 0], 0, self._values.shape[0] - 1)
            idx[:, 1] = np.clip(idx[:, 1], 0, self._values.shape[1] - 1)
            return (idx[:, 0], idx[:, 1])
        idx[0] = np.clip(idx[0], 0, self._values.shape[0] - 1)
        idx[1] = np.clip(idx[1], 0, self._values.shape[1] - 1)
        return tuple(idx)

    def get_position(self, i, j):
        return np.array([i, j], dtype=np.float64) * self._resolution + self._origin

    def is_occupied(self, position):
        return self._values[self.get_index(position)] == OCCUPIED

    def is_free(self, position):
        return self._values[self.get_index(position)] == FREE


class Node:
    def __init__(self, pose):
        self._pose = np.asarray(pose, dtype=np.float64).copy()
        self._neighbors = []
        self._parent = None
        self._cost = 0.0

    @property
    def pose(self):
        return self._pose

    def add_neighbor(self, node):
        self._neighbors.append(node)

    def remove_neighbour(self, node):
        self._neighbors.remove(node)

    @property
    def parent(self):
        return self._parent

    @parent.setter
    def parent(self, node):
        self._parent = node

    @property
    def neighbors(self):
        return self._neighbors

    @property
    def position(self):
        return self._pose[:2]

    @property
    def yaw(self):
        return self._pose[YAW]

    @property
    def direction(self):
        return np.array([np.cos(self._pose[YAW]), np.sin(self._pose[YAW])], dtype=np.float64)

    @property
    def cost(self):
        return self._cost

    @cost.setter
    def cost(self, c):
        self._cost = c

    @yaw.setter
    def yaw(self, y):
        self._pose[YAW] = y


def sample_random_position(occupancy_grid: OccupancyGrid, bounds):
    position = np.zeros(2, dtype=np.float64)
    sample_pos = lambda: np.array(
        [
            np.random.uniform(low=bounds[X][0], high=bounds[X][1]),
            np.random.uniform(low=bounds[Y][0], high=bounds[Y][1]),
        ]
    )
    position = sample_pos()
    while not is_valid(position, occupancy_grid):
        position = sample_pos()
    return position


def is_valid(position, occupancy_grid: OccupancyGrid):
    pos_is_valid = lambda pos: occupancy_grid.is_free(pos) and not occupancy_grid.is_occupied(pos)
    r = ROBOT_RADIUS
    rob_radius_points = [[0, 0], [0, r], [0, -r], [r, 0], [-r, 0]]
    for radius_marker in rob_radius_points:
        radius_pos = np.asarray(position) + radius_marker
        if not pos_is_valid(radius_pos):
            return False
    return True


def get_angle_of_vector(vector):
    # Preserve the upstream arctan(y/x) semantics rather than replacing it by
    # atan2. NumPy's divide/invalid behavior is intentionally retained.
    with np.errstate(divide='ignore', invalid='ignore'):
        angle = np.arctan(vector[Y] / vector[X])
    if vector[X] < 0:
        angle = np.pi + angle
    angle = (angle + (np.pi * 2.0)) % (np.pi * 2.0)
    return angle


def get_new_circle_centre(pose_a, pose_b):
    # Preserve the upstream tangent-gradient equations. Do not substitute a
    # stabilised linear-system solution in this strict trial.
    with np.errstate(divide='ignore', invalid='ignore', over='ignore'):
        m_a = np.tan(pose_a[YAW] + (np.pi / 2.0))
        m_b = np.tan(pose_b[YAW] + (np.pi / 2.0))
        c_a = pose_a[Y] - m_a * pose_a[X]
        c_b = pose_b[Y] - m_b * pose_b[X]
        centre = np.array(
            [
                (c_b - c_a) / (m_a - m_b),
                (c_a - m_a * c_b / m_b) / (1.0 - m_a / m_b),
            ]
        )
    return centre


def adjust_pose(node: Node, final_position, occupancy_grid: OccupancyGrid):
    node._pose[YAW] = (node._pose[YAW] + (2.0 * np.pi)) % (2.0 * np.pi)
    final_pose = node.pose.copy()
    final_pose[:2] = final_position
    final_node = Node(final_pose)
    centre, radius = find_circle(node, final_node)
    theta_robot = node.pose[YAW]
    radius_vec = -node.pose[:2] + centre
    theta_rad = get_angle_of_vector(radius_vec)
    pi_div2 = np.pi / 2.0

    if theta_rad - pi_div2 <= theta_robot <= theta_rad + pi_div2:
        final_pose[YAW] = (2.0 * theta_rad) - theta_robot
        centre = get_new_circle_centre(node.pose, final_pose)

        dist_between_points = lambda a, b: np.sqrt(np.square(a[X] - b[X]) + np.square(a[Y] - b[Y]))
        # Preserve the one-sided upstream assertion. If the compatibility math
        # yields non-finite geometry, this connection is rejected below.
        if not np.all(np.isfinite(centre)):
            return None, float('inf')
        if not (dist_between_points(centre, final_position) - dist_between_points(node.position, centre) < 0.001):
            return None, float('inf')

        opp = dist_between_points(final_position, node.position) / 2.0
        hyp = dist_between_points(final_position, centre)
        with np.errstate(divide='ignore', invalid='ignore'):
            phi = np.arcsin(opp / hyp) * 2.0

        step_size = 0.1
        straight_tolerance = 0.01
        if abs(theta_rad - theta_robot) < straight_tolerance:
            distance = opp * 2.0
            vector = np.asarray(final_position) - node.position
            steps = distance / step_size
            for step in range(0, int(round(steps + 1))):
                # Intentionally preserves the source expression (vector is not
                # normalised here).
                step_position = node.position + step * step_size * vector
                if not is_valid(step_position, occupancy_grid):
                    return None, float('inf')
            arc_length = np.sqrt(
                np.square(final_position[X] - node.position[X])
                + np.square(final_position[Y] - node.position[Y])
            )
        elif dist_between_points(final_position, node.position) < 2.0 * ROBOT_RADIUS:
            if not is_valid(final_position, occupancy_grid):
                return None, float('inf')
            arc_length = dist_between_points(final_position, node.position)
        else:
            new_radius_length = hyp
            arc_length = new_radius_length * phi
            if not np.isfinite(arc_length):
                return None, float('inf')
            steps = arc_length / step_size
            if steps == 0:
                step_angle = 0.0
            else:
                step_angle = phi / steps
            offset = -np.pi / 2.0 if (theta_rad - theta_robot) > 0 else +np.pi / 2.0
            direction = 1 if (theta_rad - theta_robot) > 0 else -1
            if np.isnan(steps):
                steps = 0
            for step in range(0, int(round(steps + 1))):
                angle = node.pose[YAW] + offset + (step * step_angle * direction)
                x = centre[X] + new_radius_length * np.cos(angle)
                y = centre[Y] + new_radius_length * np.sin(angle)
                if not is_valid(np.array([x, y]), occupancy_grid):
                    return None, float('inf')
            if not is_valid(final_position, occupancy_grid):
                return None, float('inf')
    else:
        return None, float('inf')

    final_node = Node(final_pose)
    return final_node, arc_length


def rrt(start_pose, goal_position, occupancy_grid: OccupancyGrid, max_iterations: int = 1500):
    bounds = occupancy_grid.bounds
    graph = []
    start_node = Node(start_pose)
    start_node.cost = 0
    final_node = None
    if not occupancy_grid.is_free(goal_position):
        return start_node, final_node
    graph.append(start_node)
    for _ in range(int(max_iterations)):
        position = sample_random_position(occupancy_grid, bounds)
        if np.random.rand() < 0.05:
            position = np.asarray(goal_position, dtype=np.float64)
        potential_parent = sorted(
            ((n, np.linalg.norm(position - n.position)) for n in graph),
            key=lambda x: x[1],
        )
        potentials_in_radius = []
        search_radius = 1.5
        for n, d in potential_parent:
            if d > 0.2 and d < search_radius and n.direction.dot(position - n.position) / d > 0.70710678118:
                potentials_in_radius.append(n)
        if len(potentials_in_radius) == 0:
            continue

        u = potentials_in_radius[0]
        v, arc_length = adjust_pose(u, position, occupancy_grid)
        cost = u.cost + arc_length
        for i in range(1, len(potentials_in_radius)):
            potential_u = potentials_in_radius[i]
            potential_v, arc_length = adjust_pose(potential_u, position, occupancy_grid)
            potential_cost = potential_u.cost + arc_length
            if potential_cost < cost and potential_v is not None:
                u = potential_u
                v = potential_v
                cost = potential_cost
        if v is None:
            continue
        u.add_neighbor(v)
        v.parent = u
        v.cost = cost
        graph.append(v)

        for w in potentials_in_radius:
            w_new, arc_length = adjust_pose(v, w.position, occupancy_grid)
            old_cost = w.cost
            new_cost = v.cost + arc_length
            if new_cost < old_cost and w_new is not None:
                old_parent = w.parent
                w.parent = v
                v.add_neighbor(w)
                w.cost = new_cost
                w.yaw = w_new.yaw
                # Compatibility guard only: Python should not throw if the
                # start node is considered in rewiring.
                if old_parent is not None:
                    old_parent.remove_neighbour(w)
        if np.linalg.norm(v.position - goal_position) < 0.2:
            final_node = v
            break
    return start_node, final_node


def find_circle(node_a: Node, node_b: Node):
    def perpendicular(v):
        w = np.empty_like(v)
        w[X] = -v[Y]
        w[Y] = v[X]
        return w

    db = perpendicular(node_b.direction)
    dp = node_a.position - node_b.position
    t = np.dot(node_a.direction, db)
    if np.abs(t) < 1e-3:
        center = (node_b.position + node_a.position) / 2.0
        radius = np.linalg.norm(center - node_b.position)
    else:
        radius = np.dot(node_a.direction, dp) / t
        center = radius * db + node_b.position
    return center, np.abs(radius)


def get_path(final_node: Optional[Node]) -> List[np.ndarray]:
    if final_node is None:
        return []
    path_reversed = []
    path_reversed.append(final_node)
    while path_reversed[-1].parent is not None:
        path_reversed.append(path_reversed[-1].parent)
    path = list(reversed(path_reversed))

    distance = 0.05
    offset = 0.0
    points_x = []
    points_y = []
    for u, v in zip(path, path[1:]):
        center, radius = find_circle(u, v)
        du = u.position - center
        theta1 = np.arctan2(du[1], du[0])
        dv = v.position - center
        theta2 = np.arctan2(dv[1], dv[0])
        clockwise = np.cross(u.direction, du).item() > 0.0
        da = distance / radius
        offset_a = offset / radius
        if clockwise:
            da = -da
            offset_a = -offset_a
        if theta2 > theta1:
            theta2 -= 2.0 * np.pi
        else:
            if theta2 < theta1:
                theta2 += 2.0 * np.pi
        angles = np.arange(theta1 + offset_a, theta2, da)
        if len(angles) == 0:
            continue
        offset = distance - abs(theta2 - angles[-1]) * radius
        points_x.extend(center[X] + np.cos(angles) * radius)
        points_y.extend(center[Y] + np.sin(angles) * radius)
    return [np.array([x, y], dtype=np.float64) for x, y in zip(points_x, points_y)]


def get_velocity(position, path_points) -> np.ndarray:
    position = np.asarray(position, dtype=np.float64)
    path_points = np.asarray(path_points, dtype=np.float64)
    v = np.zeros_like(position)
    if len(path_points) == 0:
        return v
    if np.linalg.norm(position - path_points[-1]) < 0.2:
        return v
    # RRT output should be densified to more than one point. Keep a tiny
    # compatibility guard so the ROS2 node fails safe rather than indexing out.
    if len(path_points) == 1:
        return v
    minp = path_points[0]
    mind = np.linalg.norm(path_points[0] - position)
    nextp = path_points[1]
    for u, vv in zip(path_points[1:], path_points[2:]):
        if np.linalg.norm(u - position) < mind:
            minp = u
            mind = np.linalg.norm(u - position)
            nextp = vv
    vec = nextp - position
    norm = np.linalg.norm(vec)
    if norm < 1e-12:
        return v
    vec = vec / norm
    return SPEED * vec
