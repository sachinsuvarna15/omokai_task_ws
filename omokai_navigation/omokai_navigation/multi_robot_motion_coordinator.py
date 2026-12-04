#!/usr/bin/env python3

import math
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, String


@dataclass
class RobotMotionState:
    navigation_status: str = 'UNKNOWN'
    localization_state: str = 'UNKNOWN'

    ground_truth_pose: Optional[Pose] = None
    ground_truth_wall_time: Optional[float] = None

    gazebo_lock_active: Optional[bool] = None
    gazebo_lock_wall_time: Optional[float] = None

    last_sample: Optional[Tuple[float, float, float, float]] = None
    last_processed_ground_truth_wall_time: Optional[float] = None
    settled_since_wall: Optional[float] = None

    motion_allowed: bool = False
    pose_lock_allowed: bool = False
    coordinator_state: str = 'STARTING'

    resume_phase: str = 'HOLDING'
    resume_requested_wall: Optional[float] = None
    unlock_request_wall: Optional[float] = None
    unlock_ack_wall: Optional[float] = None


class MultiRobotMotionCoordinator(Node):
    """Single owner of final motion permission and grounded pose locking.

    Stage 2A deliberately preserves the existing working navigation and
    localization decisions. It consumes the same router navigation status and
    localization state that the old velocity gate consumed, then publishes one
    authoritative motion-permission Boolean per robot.

    When motion is held, a second output permits the Gazebo Motion Lock only
    after ground truth proves that the robot is fresh, grounded, upright and
    settled. The coordinator never changes a goal, path, planner, smoother,
    controller, Behavior Tree or LaserScan-alignment calculation.
    """

    LOCALIZATION_MOTION_ALLOWED = {
        'IDLE',
        'LOCALIZATION_READY',
    }

    # Keep exact parity with the working clean-baseline velocity gate.
    NAVIGATION_MOTION_ALLOWED = {
        'SENDING',
        'REPLACING',
        'PLANNING',
        'REPLANNING',
        'RESUMING',
        'ESCAPE_RETRY',
        'NAVIGATING',
        'ESCAPE_ALIGNING',
    }

    def __init__(self) -> None:
        super().__init__('multi_robot_motion_coordinator')

        self.declare_parameter(
            'robot_ids',
            ['robot_1', 'robot_2', 'robot_3'],
        )
        self.declare_parameter(
            'navigation_status_topics',
            [
                '/omokai/navigation/robot_1/status',
                '/omokai/navigation/robot_2/status',
                '/omokai/navigation/robot_3/status',
            ],
        )
        self.declare_parameter(
            'localization_state_topics',
            [
                '/omokai/robot_1/localization/state',
                '/omokai/robot_2/localization/state',
                '/omokai/robot_3/localization/state',
            ],
        )
        self.declare_parameter(
            'ground_truth_topics',
            [
                '/omokai/robot_1/ground_truth_pose',
                '/omokai/robot_2/ground_truth_pose',
                '/omokai/robot_3/ground_truth_pose',
            ],
        )
        self.declare_parameter(
            'gazebo_lock_active_topics',
            [
                '/omokai/robot_1/gazebo_motion_lock/active',
                '/omokai/robot_2/gazebo_motion_lock/active',
                '/omokai/robot_3/gazebo_motion_lock/active',
            ],
        )
        self.declare_parameter(
            'motion_allowed_topics',
            [
                '/omokai/robot_1/motion/allowed',
                '/omokai/robot_2/motion/allowed',
                '/omokai/robot_3/motion/allowed',
            ],
        )
        self.declare_parameter(
            'pose_lock_allowed_topics',
            [
                '/omokai/robot_1/motion/pose_lock_allowed',
                '/omokai/robot_2/motion/pose_lock_allowed',
                '/omokai/robot_3/motion/pose_lock_allowed',
            ],
        )
        self.declare_parameter(
            'coordinator_state_topics',
            [
                '/omokai/robot_1/motion/state',
                '/omokai/robot_2/motion/state',
                '/omokai/robot_3/motion/state',
            ],
        )

        self.declare_parameter('evaluation_rate_hz', 20.0)
        self.declare_parameter('ground_truth_timeout_sec', 0.60)
        self.declare_parameter('maximum_ground_z_m', 0.035)
        self.declare_parameter('maximum_roll_pitch_deg', 8.0)
        self.declare_parameter('settle_duration_sec', 0.30)
        self.declare_parameter('settle_xy_delta_m', 0.0025)
        self.declare_parameter('settle_z_delta_m', 0.0030)
        self.declare_parameter('settle_yaw_delta_rad', 0.0100)

        # STAGE2B_SAFE_UNLOCK
        # Never release wheel motion in the same instant that Gazebo removes
        # the owned world-pose constraint. The plugin must acknowledge its
        # protected unlock first, then the coordinator waits for a short
        # physics-settling window. A per-robot stagger prevents three models
        # from releasing contact constraints in the same simulation update.
        self.declare_parameter('lock_state_timeout_sec', 1.00)
        self.declare_parameter('resume_unlock_ack_timeout_sec', 5.00)
        self.declare_parameter('resume_post_unlock_settle_sec', 0.35)
        self.declare_parameter('resume_unlock_stagger_sec', 0.60)

        robot_ids = self._string_list_parameter('robot_ids')
        navigation_topics = self._string_list_parameter(
            'navigation_status_topics'
        )
        localization_topics = self._string_list_parameter(
            'localization_state_topics'
        )
        ground_truth_topics = self._string_list_parameter(
            'ground_truth_topics'
        )
        gazebo_lock_active_topics = self._string_list_parameter(
            'gazebo_lock_active_topics'
        )
        motion_allowed_topics = self._string_list_parameter(
            'motion_allowed_topics'
        )
        pose_lock_allowed_topics = self._string_list_parameter(
            'pose_lock_allowed_topics'
        )
        coordinator_state_topics = self._string_list_parameter(
            'coordinator_state_topics'
        )

        topic_lists = {
            'navigation_status_topics': navigation_topics,
            'localization_state_topics': localization_topics,
            'ground_truth_topics': ground_truth_topics,
            'gazebo_lock_active_topics': gazebo_lock_active_topics,
            'motion_allowed_topics': motion_allowed_topics,
            'pose_lock_allowed_topics': pose_lock_allowed_topics,
            'coordinator_state_topics': coordinator_state_topics,
        }

        if not robot_ids:
            raise RuntimeError('robot_ids cannot be empty.')

        for name, values in topic_lists.items():
            if len(values) != len(robot_ids):
                raise RuntimeError(
                    f'{name} must contain exactly {len(robot_ids)} entries.'
                )

        self.ground_truth_timeout_sec = max(
            0.10,
            float(self.get_parameter('ground_truth_timeout_sec').value),
        )
        self.maximum_ground_z_m = float(
            self.get_parameter('maximum_ground_z_m').value
        )
        self.maximum_roll_pitch_rad = math.radians(
            max(
                0.1,
                float(
                    self.get_parameter(
                        'maximum_roll_pitch_deg'
                    ).value
                ),
            )
        )
        self.settle_duration_sec = max(
            0.0,
            float(self.get_parameter('settle_duration_sec').value),
        )
        self.settle_xy_delta_m = max(
            0.0,
            float(self.get_parameter('settle_xy_delta_m').value),
        )
        self.settle_z_delta_m = max(
            0.0,
            float(self.get_parameter('settle_z_delta_m').value),
        )
        self.settle_yaw_delta_rad = max(
            0.0,
            float(
                self.get_parameter('settle_yaw_delta_rad').value
            ),
        )
        evaluation_rate_hz = max(
            5.0,
            float(self.get_parameter('evaluation_rate_hz').value),
        )
        self.lock_state_timeout_sec = max(
            0.25,
            float(self.get_parameter('lock_state_timeout_sec').value),
        )
        self.resume_unlock_ack_timeout_sec = max(
            0.50,
            float(
                self.get_parameter(
                    'resume_unlock_ack_timeout_sec'
                ).value
            ),
        )
        self.resume_post_unlock_settle_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'resume_post_unlock_settle_sec'
                ).value
            ),
        )
        self.resume_unlock_stagger_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'resume_unlock_stagger_sec'
                ).value
            ),
        )

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        lock_state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.robot_ids = robot_ids
        self.robot_index = {
            robot_id: index
            for index, robot_id in enumerate(robot_ids)
        }
        self.states: Dict[str, RobotMotionState] = {
            robot_id: RobotMotionState()
            for robot_id in robot_ids
        }

        self.motion_publishers = {}
        self.pose_lock_publishers = {}
        self.state_publishers = {}
        self._subscription_handles = []

        for index, robot_id in enumerate(robot_ids):
            self.motion_publishers[robot_id] = self.create_publisher(
                Bool,
                motion_allowed_topics[index],
                retained_qos,
            )
            self.pose_lock_publishers[robot_id] = self.create_publisher(
                Bool,
                pose_lock_allowed_topics[index],
                retained_qos,
            )
            self.state_publishers[robot_id] = self.create_publisher(
                String,
                coordinator_state_topics[index],
                retained_qos,
            )

            self._subscription_handles.append(
                self.create_subscription(
                    String,
                    navigation_topics[index],
                    lambda message, rid=robot_id:
                    self.navigation_status_callback(rid, message),
                    retained_qos,
                )
            )
            self._subscription_handles.append(
                self.create_subscription(
                    String,
                    localization_topics[index],
                    lambda message, rid=robot_id:
                    self.localization_state_callback(rid, message),
                    retained_qos,
                )
            )
            self._subscription_handles.append(
                self.create_subscription(
                    Pose,
                    ground_truth_topics[index],
                    lambda message, rid=robot_id:
                    self.ground_truth_callback(rid, message),
                    10,
                )
            )
            self._subscription_handles.append(
                self.create_subscription(
                    Bool,
                    gazebo_lock_active_topics[index],
                    lambda message, rid=robot_id:
                    self.gazebo_lock_active_callback(rid, message),
                    lock_state_qos,
                )
            )

        self.timer = self.create_timer(
            1.0 / evaluation_rate_hz,
            self.evaluate_all,
        )

        # Publish fail-safe retained values immediately.
        self.evaluate_all()

        self.get_logger().info(
            'Multi-Robot Motion Coordinator started | '
            'stage=2B acknowledged safe unlock | '
            f'robots={robot_ids} | '
            f'ground_z<={self.maximum_ground_z_m:.3f}m | '
            f'hold_settle={self.settle_duration_sec:.2f}s | '
            'unlock='
            f'ack+{self.resume_post_unlock_settle_sec:.2f}s | '
            f'stagger={self.resume_unlock_stagger_sec:.2f}s'
        )

    def _string_list_parameter(self, name: str) -> list[str]:
        return [
            str(value).strip()
            for value in self.get_parameter(name).value
        ]

    @staticmethod
    def normalize_state(value: str) -> str:
        return str(value).split('|', 1)[0].strip().upper()

    @staticmethod
    def orientation_rpy(pose: Pose) -> Tuple[float, float, float]:
        q = pose.orientation

        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.copysign(
            math.pi / 2.0,
            sinp,
        ) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    @staticmethod
    def wrapped_angle_difference(first: float, second: float) -> float:
        return math.atan2(
            math.sin(first - second),
            math.cos(first - second),
        )

    def navigation_status_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        self.states[robot_id].navigation_status = self.normalize_state(
            message.data
        )
        self.evaluate_robot(robot_id, time.monotonic())

    def localization_state_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        self.states[robot_id].localization_state = self.normalize_state(
            message.data
        )
        self.evaluate_robot(robot_id, time.monotonic())

    def ground_truth_callback(
        self,
        robot_id: str,
        message: Pose,
    ) -> None:
        state = self.states[robot_id]
        state.ground_truth_pose = message
        state.ground_truth_wall_time = time.monotonic()

    def gazebo_lock_active_callback(
        self,
        robot_id: str,
        message: Bool,
    ) -> None:
        state = self.states[robot_id]
        state.gazebo_lock_active = bool(message.data)
        state.gazebo_lock_wall_time = time.monotonic()
        self.evaluate_robot(robot_id, state.gazebo_lock_wall_time)

    def evaluate_all(self) -> None:
        now = time.monotonic()

        for robot_id in self.robot_ids:
            self.evaluate_robot(robot_id, now)

    def evaluate_robot(self, robot_id: str, now: float) -> None:
        state = self.states[robot_id]

        localization_allows_motion = (
            state.localization_state
            in self.LOCALIZATION_MOTION_ALLOWED
        )
        navigation_allows_motion = (
            state.navigation_status
            in self.NAVIGATION_MOTION_ALLOWED
        )

        desired_motion_allowed = (
            localization_allows_motion
            and navigation_allows_motion
        )

        if desired_motion_allowed:
            (
                motion_allowed,
                pose_lock_allowed,
                coordinator_state,
            ) = self.evaluate_safe_resume(robot_id, state, now)
        else:
            self.reset_resume_handshake(state)

            (
                pose_lock_allowed,
                lock_state,
            ) = self.evaluate_pose_lock_readiness(state, now)

            motion_allowed = False

            if not localization_allows_motion:
                coordinator_state = f'LOCALIZATION_HOLD:{lock_state}'
            else:
                coordinator_state = f'ROUTE_HOLD:{lock_state}'

        changed = (
            motion_allowed != state.motion_allowed
            or pose_lock_allowed != state.pose_lock_allowed
            or coordinator_state != state.coordinator_state
        )

        state.motion_allowed = motion_allowed
        state.pose_lock_allowed = pose_lock_allowed
        state.coordinator_state = coordinator_state

        # SINGLE_RELEASE_EXPRESSION_STAGE2B
        # Publish the pose-lock request before the final wheel-motion
        # permission. During every resume phase motion_allowed remains false.
        lock_message = Bool()
        lock_message.data = pose_lock_allowed
        self.pose_lock_publishers[robot_id].publish(lock_message)

        motion_message = Bool()
        motion_message.data = motion_allowed
        self.motion_publishers[robot_id].publish(motion_message)

        state_message = String()
        state_message.data = coordinator_state
        self.state_publishers[robot_id].publish(state_message)

        if changed:
            log_message = (
                f'{robot_id} coordinator state -> {coordinator_state} | '
                f'motion_allowed={motion_allowed} | '
                f'pose_lock_allowed={pose_lock_allowed} | '
                f'gazebo_lock_active={state.gazebo_lock_active} | '
                f'localization={state.localization_state} | '
                f'navigation={state.navigation_status}'
            )

            if motion_allowed:
                self.get_logger().info(log_message)
            else:
                self.get_logger().warning(log_message)

    @staticmethod
    def reset_resume_handshake(state: RobotMotionState) -> None:
        state.resume_phase = 'HOLDING'
        state.resume_requested_wall = None
        state.unlock_request_wall = None
        state.unlock_ack_wall = None

    def lock_state_is_fresh(
        self,
        state: RobotMotionState,
        now: float,
    ) -> bool:
        return (
            state.gazebo_lock_wall_time is not None
            and now - state.gazebo_lock_wall_time
            <= self.lock_state_timeout_sec
        )

    def evaluate_safe_resume(
        self,
        robot_id: str,
        state: RobotMotionState,
        now: float,
    ) -> Tuple[bool, bool, str]:
        # A new navigation request never releases motion directly. First keep
        # the current grounded lock for this robot's deterministic stagger,
        # then request a protected Gazebo unlock and wait for a fresh false
        # acknowledgement from the plugin.
        if state.resume_phase == 'HOLDING':
            state.resume_phase = 'STAGGER_WAIT'
            state.resume_requested_wall = now
            state.unlock_request_wall = None
            state.unlock_ack_wall = None

        if state.resume_phase == 'STAGGER_WAIT':
            requested_wall = (
                state.resume_requested_wall
                if state.resume_requested_wall is not None
                else now
            )
            stagger = (
                self.robot_index[robot_id]
                * self.resume_unlock_stagger_sec
            )
            elapsed = now - requested_wall

            if elapsed < stagger:
                remaining = max(0.0, stagger - elapsed)
                keep_existing_lock = (
                    state.pose_lock_allowed
                    or state.gazebo_lock_active is True
                )
                return (
                    False,
                    keep_existing_lock,
                    f'RESUME_STAGGER_WAIT:{remaining:.2f}s',
                )

            state.resume_phase = 'WAITING_UNLOCK_ACK'
            state.unlock_request_wall = now
            return False, False, 'RESUME_UNLOCK_REQUESTED'

        if state.resume_phase == 'WAITING_UNLOCK_ACK':
            unlock_request_wall = (
                state.unlock_request_wall
                if state.unlock_request_wall is not None
                else now
            )

            fresh_lock_state = self.lock_state_is_fresh(state, now)
            fresh_after_request = (
                fresh_lock_state
                and state.gazebo_lock_wall_time is not None
                and state.gazebo_lock_wall_time >= unlock_request_wall
            )

            if (
                fresh_after_request
                and state.gazebo_lock_active is False
            ):
                state.resume_phase = 'POST_UNLOCK_SETTLE'
                state.unlock_ack_wall = now
                return (
                    False,
                    False,
                    'RESUME_POST_UNLOCK_SETTLING',
                )

            waited = now - unlock_request_wall

            if waited > self.resume_unlock_ack_timeout_sec:
                return (
                    False,
                    False,
                    'RESUME_UNLOCK_ACK_TIMEOUT',
                )

            if not fresh_lock_state:
                return False, False, 'RESUME_WAITING_LOCK_STATE'

            if not fresh_after_request:
                return False, False, 'RESUME_WAITING_FRESH_UNLOCK_ACK'

            return False, False, 'RESUME_GAZEBO_ZEROING'

        if state.resume_phase == 'POST_UNLOCK_SETTLE':
            if (
                self.lock_state_is_fresh(state, now)
                and state.gazebo_lock_active is True
            ):
                # The plugin re-asserted protection. Restart the acknowledgement
                # handshake and keep wheel motion blocked.
                state.resume_phase = 'WAITING_UNLOCK_ACK'
                state.unlock_request_wall = now
                state.unlock_ack_wall = None
                return False, False, 'RESUME_LOCK_REASSERTED'

            if state.unlock_ack_wall is None:
                state.unlock_ack_wall = now

            settled_for = now - state.unlock_ack_wall

            if settled_for < self.resume_post_unlock_settle_sec:
                remaining = max(
                    0.0,
                    self.resume_post_unlock_settle_sec - settled_for,
                )
                return (
                    False,
                    False,
                    f'RESUME_POST_UNLOCK_SETTLING:{remaining:.2f}s',
                )

            state.resume_phase = 'RELEASED'
            state.settled_since_wall = None
            state.last_sample = None
            state.last_processed_ground_truth_wall_time = None
            return True, False, 'NAVIGATING'

        # RELEASED: retain normal navigation permission. If Gazebo ever reports
        # that its lock became active unexpectedly, stop wheel motion and repeat
        # the acknowledged unlock rather than driving against a pose constraint.
        if state.gazebo_lock_active is True:
            state.resume_phase = 'WAITING_UNLOCK_ACK'
            state.unlock_request_wall = now
            state.unlock_ack_wall = None
            return False, False, 'RESUME_UNEXPECTED_LOCK_ACTIVE'

        return True, False, 'NAVIGATING'

    def evaluate_pose_lock_readiness(
        self,
        state: RobotMotionState,
        now: float,
    ) -> Tuple[bool, str]:
        pose = state.ground_truth_pose
        pose_wall_time = state.ground_truth_wall_time

        if pose is None or pose_wall_time is None:
            state.settled_since_wall = None
            state.last_sample = None
            state.last_processed_ground_truth_wall_time = None
            return False, 'WAITING_GT'

        if now - pose_wall_time > self.ground_truth_timeout_sec:
            state.settled_since_wall = None
            state.last_sample = None
            state.last_processed_ground_truth_wall_time = None
            return False, 'GT_STALE'

        roll, pitch, yaw = self.orientation_rpy(pose)
        grounded = pose.position.z <= self.maximum_ground_z_m
        upright = (
            abs(roll) <= self.maximum_roll_pitch_rad
            and abs(pitch) <= self.maximum_roll_pitch_rad
        )

        current_sample = (
            float(pose.position.x),
            float(pose.position.y),
            float(pose.position.z),
            float(yaw),
        )

        if not grounded:
            state.settled_since_wall = None
            state.last_sample = current_sample
            state.last_processed_ground_truth_wall_time = pose_wall_time
            return False, 'NOT_GROUNDED'

        if not upright:
            state.settled_since_wall = None
            state.last_sample = current_sample
            state.last_processed_ground_truth_wall_time = pose_wall_time
            return False, 'NOT_UPRIGHT'

        new_ground_truth_sample = (
            state.last_processed_ground_truth_wall_time is None
            or pose_wall_time
            > state.last_processed_ground_truth_wall_time
        )

        if new_ground_truth_sample:
            previous_sample = state.last_sample
            previous_sample_wall_time = (
                state.last_processed_ground_truth_wall_time
            )
            state.last_sample = current_sample
            state.last_processed_ground_truth_wall_time = pose_wall_time

            if previous_sample is None:
                state.settled_since_wall = None
                return False, 'SETTLING'

            x0, y0, z0, yaw0 = previous_sample
            x1, y1, z1, yaw1 = current_sample

            xy_delta = math.hypot(x1 - x0, y1 - y0)
            z_delta = abs(z1 - z0)
            yaw_delta = abs(
                self.wrapped_angle_difference(yaw1, yaw0)
            )

            sample_settled = (
                xy_delta <= self.settle_xy_delta_m
                and z_delta <= self.settle_z_delta_m
                and yaw_delta <= self.settle_yaw_delta_rad
            )

            if not sample_settled:
                state.settled_since_wall = None
                return False, 'SETTLING'

            if state.settled_since_wall is None:
                state.settled_since_wall = (
                    previous_sample_wall_time
                    if previous_sample_wall_time is not None
                    else now
                )

        if state.settled_since_wall is None:
            return False, 'SETTLING'

        settled_for = now - state.settled_since_wall

        if settled_for < self.settle_duration_sec:
            return False, 'SETTLING'

        return True, 'GROUNDED_LOCK_ALLOWED'


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MultiRobotMotionCoordinator()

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
