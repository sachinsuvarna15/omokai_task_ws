from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np

# Strict clean-room ROS 2 port of the centralized controller behavior in
# sumaiyah/Multi-Robot-Formation-Control.
# Allowed Omokai adaptations are deliberately isolated to robot count/order,
# column geometry, ROS 2 I/O and downstream safety plumbing.

X = 0
Y = 1
YAW = 2

ROBOT_RADIUS = 0.105 / 2.0

# OMOKAI ADAPTATION: F2 contract uses 0.50 m column spacing instead of the
# upstream demo's SPACING_DIST = 0.3 + ROBOT_RADIUS.
SPACING_DIST = 0.50
DEAD_ZONE = 1.5 * ROBOT_RADIUS
CONTROLLED_ZONE = DEAD_ZONE + SPACING_DIST

SENSOR_ROBOT_TOLERANCE = 0.08
ROBOT_DETECTION_THRESHOLD = 3.5
MAX_DISTANCE = 3.5

EPSILON = 0.2
ROBOT_DISTANCE = 0.15
ROBOT_EXTRA_DISTANCE = 0.21

GOAL_WEIGHT = 0.35
FORMATION_WEIGHT = 0.20
STATIC_OBSTACLE_WEIGHT = 0.22
NOISE_WEIGHT = 0.05
OVERALL_WEIGHT = 1.5
LEADER_SLOW_FACTOR = 0.30

# OMOKAI ADAPTATION: 5 robots -> 3 robots. Keeping the leader at the middle
# internal index preserves the upstream left/right and leader-index semantics.
INTERNAL_ROBOT_IDS = ('robot_2', 'robot_1', 'robot_3')
LEADER_ID = 1

# OMOKAI spawn heading adaptation. At the nominal -pi/2 heading, +world-Y is
# behind robot_1, so the two follower slots are 0.50 m and 1.00 m behind it.
INITIAL_YAW = -math.pi / 2.0
ALLOW_FORMATION_ROTATION = True
FORMATION_YAW = 0.0
FORMATION = np.array(
    [[0.0, SPACING_DIST], [0.0, 2.0 * SPACING_DIST]],
    dtype=np.float64,
)
# F2 is already a column, so corridor switching retains the same 3-robot
# column rather than inventing a new Omokai-specific formation controller.
SWITCHED_CORRIDOR_FORMATION = FORMATION.copy()


@dataclass
class LaserFive:
    measurements: Sequence[float]


def get_desired_positions(formation: np.ndarray, formation_pose: np.ndarray) -> np.ndarray:
    if ALLOW_FORMATION_ROTATION:
        theta = formation_pose[YAW]
    else:
        theta = FORMATION_YAW - INITIAL_YAW
    desired_positions = np.zeros_like(formation)
    for i in range(len(formation)):
        desired_positions[i] = np.matmul(
            [[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]],
            formation[i],
        )
        desired_positions[i] = formation_pose[:2] + desired_positions[i]
    return desired_positions


def detect_corridor(robot_poses: np.ndarray, lasers: Sequence[LaserFive]) -> np.ndarray:
    believe_in_corridor = []
    for i in range(len(robot_poses)):
        sens_inp = np.tanh(lasers[i].measurements)
        if sens_inp[0] > np.tanh(1.0) and sens_inp[3] < np.tanh(0.8) and sens_inp[4] < np.tanh(0.8):
            believe_in_corridor.append(1.0)
        else:
            believe_in_corridor.append(0.0)
    total_in_corridor = np.sum(np.array(believe_in_corridor))
    if believe_in_corridor[LEADER_ID] == 1.0 or total_in_corridor > len(robot_poses) / 2.0:
        return SWITCHED_CORRIDOR_FORMATION
    return FORMATION


def maintain_formation(
    leader_pose: np.ndarray,
    follower_poses: np.ndarray,
    leader_rrt_velocity: np.ndarray,
    lasers: Sequence[LaserFive],
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    # leader_rrt_velocity is intentionally unused here, exactly as in the
    # upstream maintain_formation relationship.
    formation_orientation = leader_pose[YAW] - INITIAL_YAW
    formation_pose = np.concatenate((leader_pose[:2], [formation_orientation]))
    robot_poses = np.insert(arr=follower_poses, obj=LEADER_ID, values=leader_pose, axis=0)
    formation = detect_corridor(robot_poses, lasers)
    desired_positions = get_desired_positions(formation=formation, formation_pose=formation_pose)
    follower_positions = np.array([pose[:2] for pose in follower_poses])
    velocities = desired_positions - follower_positions
    distances = []
    for i in range(len(velocities)):
        distance = np.linalg.norm(velocities[i])
        distances.append(distance)
        if distance < DEAD_ZONE:
            velocities[i] = np.zeros_like(velocities[i])
        elif distance < CONTROLLED_ZONE:
            pass
        else:
            velocities[i] = velocities[i] / distance
            velocities[i] = velocities[i] * CONTROLLED_ZONE
    velocities = velocities / CONTROLLED_ZONE
    distances = np.array(distances)
    in_dead_zone = distances < DEAD_ZONE * 3.0
    return velocities, desired_positions, in_dead_zone


def robot_infront_of_sensor(
    sensor_angle: float,
    raw_sensor_value: float,
    robot_poses: np.ndarray,
    robot_distances: Sequence[float],
    robot_displacement_vectors: Sequence[np.ndarray],
    robot_id: int,
) -> bool:
    # Deliberately preserves the upstream angle comparison semantics: no
    # wrap/normalisation is added here.
    robot_pose = robot_poses[robot_id]
    found_robot = False
    for i in range(len(robot_poses)):
        if i != robot_id:
            if robot_distances[i] < ROBOT_DETECTION_THRESHOLD and abs(raw_sensor_value - robot_distances[i]) < SENSOR_ROBOT_TOLERANCE:
                angle_to_robot = np.arctan2(robot_displacement_vectors[i][Y], robot_displacement_vectors[i][X])
                angle_to_robot -= robot_pose[YAW]
                if abs(angle_to_robot - sensor_angle) < np.pi / 8.0:
                    found_robot = True
                    break
    return found_robot


def detect_robot_presence(robot_poses: np.ndarray, raw_sensor_input: np.ndarray, robot_id: int) -> np.ndarray:
    # Deliberately preserves the upstream full-pose norm (including yaw) used
    # for the sensor/known-robot comparison. This is not "corrected" here.
    robot_pose = robot_poses[robot_id]
    distances = [np.linalg.norm(robot_pose - r_p) for r_p in robot_poses]
    vectors = [r_p[:2] - robot_pose[:2] for r_p in robot_poses]
    sensor_angles = [-np.pi / 2.0, -np.pi / 4.0, 0.0, np.pi / 4.0, np.pi / 2.0]
    for i in range(len(sensor_angles)):
        if robot_infront_of_sensor(
            sensor_angles[i], raw_sensor_input[i], robot_poses, distances, vectors, robot_id
        ):
            raw_sensor_input[i] = MAX_DISTANCE
    return raw_sensor_input


def braitenberg(
    robot_poses: np.ndarray,
    robot_id: int,
    front: float,
    front_left: float,
    front_right: float,
    left: float,
    right: float,
) -> Tuple[float, float]:
    u = 0.1
    w = 0.0
    sens_inp = np.array([right, front_right, front, front_left, left])
    sens_inp = detect_robot_presence(robot_poses, sens_inp, robot_id)
    sens_inp = 1.0 / (1.0 + 3.0 * (sens_inp ** 2.0))
    RIGHT, FRONT_RIGHT, FRONT, FRONT_LEFT, LEFT = 0, 1, 2, 3, 4
    sens_inp = np.array(
        [sens_inp[FRONT], sens_inp[FRONT_LEFT], sens_inp[FRONT_RIGHT], sens_inp[LEFT], sens_inp[RIGHT]]
    )
    if robot_id < len(robot_poses) // 2:
        direction = 1.0
    else:
        direction = -1.0
    weights = np.array(
        [[-0.3, -0.2, -0.2, 0.0, 0.0], [0.5 * direction, -5.0, 5.0, 0.3, 0.3]]
    )
    params = np.matmul(weights, sens_inp)
    if front < 0.5 and front_left > 0.2 and front_right > 0.2:
        w = w + (40.0 * (1.0 / (1.0 + 100.0 * (front ** 2.0))) * direction)
    u, w = u + params[0], w + params[1]
    if np.tanh(front) < 0.14 and np.tanh(front_left) < 0.869 and np.tanh(front_right) < 0.869:
        w = -0.5 * (1.0 - sens_inp[1]) + 0.5 * (1.0 - sens_inp[2])
        u = 0.1
    return float(u), float(w)


def get_obstacle_avoidance_velocities(robot_poses: np.ndarray, lasers: Sequence[LaserFive]) -> np.ndarray:
    xyoa_velocities = []
    for i in range(len(robot_poses)):
        u, w = braitenberg(robot_poses, i, *(lasers[i].measurements))
        x = u * np.cos(robot_poses[i][YAW]) - EPSILON * w * np.sin(robot_poses[i][YAW])
        y = u * np.sin(robot_poses[i][YAW]) + EPSILON * w * np.cos(robot_poses[i][YAW])
        xyoa_velocities.append(np.array([x, y]))
    return np.array(xyoa_velocities)


def normalise_velocities(velocities: np.ndarray) -> np.ndarray:
    for i in range(len(velocities)):
        n = np.linalg.norm(velocities[i])
        if n < 1e-2:
            velocities[i] = np.zeros_like(velocities[i])
        else:
            velocities[i] = velocities[i] / n
    return velocities


def get_noise(count: int) -> np.ndarray:
    # OMOKAI ADAPTATION: upstream hard-coded [5,2]; the exact same operation is
    # applied to the active three-robot set.
    noise = np.random.uniform(low=-1.0, high=1.0, size=[count, 2])
    return normalise_velocities(noise)


def robot_avoidance_weights(robot_poses: np.ndarray) -> List[float]:
    v = []
    for i in range(len(robot_poses)):
        v.append(1.0)
        for j in range(len(robot_poses)):
            if j != i:
                vector_to_robot = robot_poses[j] - robot_poses[i]
                distance = np.linalg.norm(vector_to_robot[:2])
                angle_to_robot = np.arctan2(vector_to_robot[Y], vector_to_robot[X]) - robot_poses[i][YAW]
                if -np.pi / 2.0 < angle_to_robot < np.pi / 2.0 and distance < ROBOT_EXTRA_DISTANCE:
                    if abs(angle_to_robot) > np.pi / 3.0 and i > j:
                        continue
                    elif distance < ROBOT_DISTANCE or abs(angle_to_robot) > np.pi / 3.0:
                        v[i] = 0.0
                        break
    return v


def weighting(velocities: np.ndarray, weight: float) -> np.ndarray:
    wv = np.array(velocities)
    for i in range(len(velocities)):
        wv[i] = velocities[i] * weight
    return wv


def weight_velocities(
    goal_velocities: np.ndarray,
    formation_velocities: np.ndarray,
    obstacle_velocities: np.ndarray,
    robot_avoidance_weights_: Sequence[float],
    noise_velocities: np.ndarray,
    in_dead_zone: np.ndarray,
) -> np.ndarray:
    goal = weighting(goal_velocities, GOAL_WEIGHT)
    formation = weighting(formation_velocities, FORMATION_WEIGHT)
    static_obstacle_avoidance = weighting(obstacle_velocities, STATIC_OBSTACLE_WEIGHT)
    noise = weighting(noise_velocities, NOISE_WEIGHT)
    objective = goal + formation
    weighted_sum = objective + static_obstacle_avoidance + noise
    for i in range(len(objective)):
        if robot_avoidance_weights_[i] == 0.0:
            weighted_sum[i] = np.zeros_like(weighted_sum[i])
    for i in range(len(objective)):
        if np.linalg.norm(objective[i]) == 0.0:
            weighted_sum[i] = np.zeros_like(weighted_sum[i])
    not_in_dead_zone = len(in_dead_zone) - sum(in_dead_zone)
    if not_in_dead_zone > 0:
        weighted_sum[LEADER_ID] = weighted_sum[LEADER_ID] * LEADER_SLOW_FACTOR
    return weighted_sum * OVERALL_WEIGHT


def feedback_linearized(pose: np.ndarray, velocity: np.ndarray, epsilon: float = EPSILON) -> Tuple[float, float]:
    u = 0.0
    w = 0.0
    if np.linalg.norm(velocity) < 0.01:
        return u, w
    theta = pose[YAW]
    u = velocity[X] * np.cos(theta) + velocity[Y] * np.sin(theta)
    w = (velocity[Y] * np.cos(theta) - velocity[X] * np.sin(theta)) / epsilon
    return float(u), float(w)


def get_combined_velocities(
    robot_poses: np.ndarray,
    leader_rrt_velocity: np.ndarray,
    lasers: Sequence[LaserFive],
) -> Tuple[List[float], List[float], np.ndarray, np.ndarray, List[float]]:
    leader_pose = robot_poses[LEADER_ID]
    follower_poses = np.array([robot_poses[i] for i in range(len(robot_poses)) if i != LEADER_ID])
    follower_formation_velocities, desired_positions, in_dead_zone = maintain_formation(
        leader_pose, follower_poses, leader_rrt_velocity, lasers
    )
    obstacle_avoidance_velocities = get_obstacle_avoidance_velocities(robot_poses, lasers)
    formation_velocities = np.insert(
        arr=follower_formation_velocities,
        obj=LEADER_ID,
        values=np.array([0.0, 0.0]),
        axis=0,
    )
    rrt_velocities = np.insert(
        arr=np.zeros_like(follower_formation_velocities),
        obj=LEADER_ID,
        values=leader_rrt_velocity,
        axis=0,
    )
    noise_velocities = get_noise(len(robot_poses))
    rrt_velocities = normalise_velocities(rrt_velocities)
    peer_weights = robot_avoidance_weights(robot_poses)
    combined_velocities = weight_velocities(
        rrt_velocities,
        formation_velocities,
        obstacle_avoidance_velocities,
        peer_weights,
        noise_velocities,
        in_dead_zone,
    )
    us = []
    ws = []
    for i in range(len(combined_velocities)):
        u, w = feedback_linearized(pose=robot_poses[i], velocity=combined_velocities[i], epsilon=EPSILON)
        us.append(u)
        ws.append(w)
    # Diagnostics are an ROS2 wrapper addition; they do not alter commands.
    return us, ws, desired_positions, in_dead_zone, peer_weights
