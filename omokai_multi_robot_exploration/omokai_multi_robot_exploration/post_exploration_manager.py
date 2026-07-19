#!/usr/bin/env python3

from __future__ import annotations

# OMOKAI_PAUSE_SLAM_BEFORE_DOCKING_V1
from slam_toolbox.srv import Pause

# OMOKAI_IMMEDIATE_FINAL_MAP_FREEZE_V1

# OMOKAI_CONCURRENT_DOCKING_NO_RESULT_TIMEOUT_V1

import json
import math
import os
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from omokai_interfaces.action import DockAgent
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


class MissionCancelRequested(RuntimeError):
    """Raised inside the normal completion pipeline when cancel is requested."""


class PostExplorationManager(Node):
    """Guarded post-exploration mission pipeline for three Omokai robots."""

    TERMINAL_SUCCESS = GoalStatus.STATUS_SUCCEEDED

    def __init__(self) -> None:
        super().__init__('post_exploration_manager')

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.stop_event = threading.Event()

        # --------------------------------------------------------------
        # General mission settings
        # --------------------------------------------------------------
        self.declare_parameter('enabled', True)
        self.declare_parameter('auto_start', True)
        self.declare_parameter(
            'coordinator_status_topic',
            '/multi_robot_exploration/status',
        )
        self.declare_parameter(
            'coordinator_resume_topic',
            '/multi_robot_exploration/resume',
        )
        self.declare_parameter(
            'mapping_status_topic',
            '/global_mapping/status',
        )
        self.declare_parameter(
            'alignment_control_topic',
            '/global_mapping/alignment_control',
        )
        self.declare_parameter(
            'freeze_control_topic',
            '/global_mapping/freeze_control',
        )
        self.declare_parameter(
            'freeze_ack_timeout_sec',
            6.0,
        )
        self.declare_parameter(
            'freeze_map_before_docking',
            True,
        )
        self.declare_parameter(
            'status_topic',
            '/multi_robot_exploration/post_exploration/status',
        )
        self.declare_parameter(
            'mission_complete_topic',
            '/multi_robot_exploration/mission_complete',
        )
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('poll_hz', 5.0)
        self.declare_parameter('action_server_timeout_sec', 15.0)
        self.declare_parameter('navigation_timeout_sec', 180.0)
        self.declare_parameter('spin_timeout_sec', 45.0)
        # Compatibility-only parameter. Accepted DockAgent goals do not use it.
        self.declare_parameter('dock_timeout_sec', 0.0)
        self.declare_parameter('map_settle_sec', 4.0)
        self.declare_parameter('continue_on_scan_failure', True)
        self.declare_parameter('continue_on_dock_failure', False)
        self.declare_parameter('zero_frontier_fallback_confirmations', 10)

        # User / LLM cancellation interface. Cancelling exploration does not
        # kill mapping, TF, or Nav2. Those remain alive until every robot is
        # safely docked and the partial map is saved.
        self.declare_parameter(
            'cancel_service_name',
            '/omokai/slam/cancel',
        )
        self.declare_parameter(
            'stop_and_dock_service_name',
            '/omokai/slam/stop_and_dock',
        )
        self.declare_parameter(
            'command_topic',
            '/omokai/slam/command',
        )
        self.declare_parameter(
            'mission_canceled_topic',
            '/multi_robot_exploration/mission_canceled',
        )
        self.declare_parameter('cancel_navigation_timeout_sec', 8.0)
        self.declare_parameter('save_partial_map_on_cancel', True)

        # --------------------------------------------------------------
        # Robot topology
        # --------------------------------------------------------------
        self.declare_parameter(
            'robot_names',
            [
                'robot_1',
                'omokai_tb3_rgbd1',
                'omokai_tb3_rgbd2',
            ],
        )
        self.declare_parameter(
            'base_frames',
            [
                'base_footprint',
                'omokai_tb3_rgbd1/base_footprint',
                'omokai_tb3_rgbd2/base_footprint',
            ],
        )
        self.declare_parameter(
            'navigate_actions',
            [
                '/robot_1/navigate_to_pose',
                '/omokai_tb3_rgbd1/navigate_to_pose',
                '/omokai_tb3_rgbd2/navigate_to_pose',
            ],
        )
        self.declare_parameter(
            'compute_path_actions',
            [
                '/robot_1/compute_path_to_pose',
                '/omokai_tb3_rgbd1/compute_path_to_pose',
                '/omokai_tb3_rgbd2/compute_path_to_pose',
            ],
        )
        self.declare_parameter(
            'spin_actions',
            [
                '/robot_1/spin',
                '/omokai_tb3_rgbd1/spin',
                '/omokai_tb3_rgbd2/spin',
            ],
        )
        self.declare_parameter(
            'local_map_topics',
            [
                '/robot_1/map',
                '/omokai_tb3_rgbd1/map',
                '/omokai_tb3_rgbd2/map',
            ],
        )
        self.declare_parameter(
            'dock_sequence',
            [
                'robot_1',
                'omokai_tb3_rgbd2',
                'omokai_tb3_rgbd1',
            ],
        )
        self.declare_parameter('dock_action_name', '/omokai/dock_agent')

        # --------------------------------------------------------------
        # Circular-desk verification
        #
        # Viewpoints are known-free poses on the open side of the circular
        # reception desk. The manager still verifies each path through Nav2
        # before moving a robot.
        # --------------------------------------------------------------
        self.declare_parameter('circular_desk_verification_enabled', False)
        self.declare_parameter('circular_desk_center_x', 1.60)
        self.declare_parameter('circular_desk_center_y', 3.70)
        self.declare_parameter('circular_desk_check_radius_m', 2.20)
        self.declare_parameter(
            'circular_desk_viewpoints',
            [
                2.95, 3.70, 3.142,
                2.55, 2.75, 2.356,
                1.60, 2.35, 1.571,
                0.65, 2.75, 0.785,
                0.25, 3.70, 0.000,
                0.65, 4.65, -0.785,
                1.60, 5.05, -1.571,
                2.55, 4.65, -2.356,
            ],
        )
        self.declare_parameter('circular_desk_max_viewpoints', 6)
        self.declare_parameter('circular_desk_min_successful_viewpoints', 3)
        self.declare_parameter('circular_desk_stagnation_limit', 2)
        self.declare_parameter('circular_desk_spin_yaw_rad', 6.10)
        self.declare_parameter(
            'circular_desk_min_unknown_reduction_cells',
            10,
        )

        # --------------------------------------------------------------
        # Final scan
        # --------------------------------------------------------------
        self.declare_parameter('final_scan_enabled', False)
        self.declare_parameter('final_scan_yaw_rad', 6.10)

        # --------------------------------------------------------------
        # Guarded gradual alignment
        # --------------------------------------------------------------
        self.declare_parameter('alignment_gradual_apply_enabled', True)
        self.declare_parameter('alignment_min_overlap_samples', 1000)
        self.declare_parameter('alignment_min_score', 0.80)
        self.declare_parameter('alignment_min_improvement', 0.04)
        self.declare_parameter('alignment_min_agreement_count', 4)
        self.declare_parameter('alignment_max_translation_m', 0.15)
        self.declare_parameter('alignment_max_yaw_rad', 0.01745329252)
        self.declare_parameter('alignment_boundary_margin_m', 0.025)
        self.declare_parameter(
            'alignment_boundary_margin_yaw_rad',
            0.00218166156,
        )
        self.declare_parameter('alignment_max_steps_per_robot', 4)
        self.declare_parameter('alignment_evaluation_wait_sec', 24.0)
        self.declare_parameter('alignment_score_rollback_tolerance', 0.02)

        # --------------------------------------------------------------
        # Automatic map save
        # --------------------------------------------------------------
        self.declare_parameter('global_map_topic', '/global_map')
        self.declare_parameter(
            'map_output_root',
            '~/omokai_ws/maps/automatic_missions',
        )
        self.declare_parameter('save_local_maps', True)
        self.declare_parameter('free_threshold', 25)
        self.declare_parameter('occupied_threshold', 65)

        self.enabled = bool(self.get_parameter('enabled').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.poll_period = 1.0 / max(
            0.5,
            float(self.get_parameter('poll_hz').value),
        )
        self.action_server_timeout = max(
            1.0,
            float(self.get_parameter('action_server_timeout_sec').value),
        )
        self.navigation_timeout = max(
            5.0,
            float(self.get_parameter('navigation_timeout_sec').value),
        )
        self.spin_timeout = max(
            5.0,
            float(self.get_parameter('spin_timeout_sec').value),
        )
        # dock_timeout_sec is retained only for compatibility with older
        # configuration files. Accepted DockAgent goals have no elapsed-time
        # deadline and are never canceled because this value expires.
        self.map_settle_sec = max(
            0.0,
            float(self.get_parameter('map_settle_sec').value),
        )
        self.continue_on_scan_failure = bool(
            self.get_parameter('continue_on_scan_failure').value
        )
        self.continue_on_dock_failure = bool(
            self.get_parameter('continue_on_dock_failure').value
        )
        self.cancel_navigation_timeout = max(
            1.0,
            float(
                self.get_parameter(
                    'cancel_navigation_timeout_sec'
                ).value
            ),
        )
        self.save_partial_map_on_cancel = bool(
            self.get_parameter('save_partial_map_on_cancel').value
        )
        self.zero_frontier_fallback_confirmations = max(
            1,
            int(
                self.get_parameter(
                    'zero_frontier_fallback_confirmations'
                ).value
            ),
        )

        self.robot_names = list(
            self.get_parameter('robot_names').value
        )
        self.base_frames = list(
            self.get_parameter('base_frames').value
        )
        self.navigate_actions = list(
            self.get_parameter('navigate_actions').value
        )
        self.compute_path_actions = list(
            self.get_parameter('compute_path_actions').value
        )
        self.spin_actions = list(
            self.get_parameter('spin_actions').value
        )
        self.local_map_topics = list(
            self.get_parameter('local_map_topics').value
        )
        self.dock_sequence = list(
            self.get_parameter('dock_sequence').value
        )
        self.dock_action_name = str(
            self.get_parameter('dock_action_name').value
        )

        lengths = {
            len(self.robot_names),
            len(self.base_frames),
            len(self.navigate_actions),
            len(self.compute_path_actions),
            len(self.spin_actions),
            len(self.local_map_topics),
        }
        if lengths != {len(self.robot_names)}:
            raise RuntimeError(
                'robot_names/base_frames/action/map topic arrays must '
                'have identical lengths'
            )

        self.robot_index = {
            name: index
            for index, name in enumerate(self.robot_names)
        }

        self.desk_enabled = bool(
            self.get_parameter(
                'circular_desk_verification_enabled'
            ).value
        )
        self.desk_center = (
            float(
                self.get_parameter(
                    'circular_desk_center_x'
                ).value
            ),
            float(
                self.get_parameter(
                    'circular_desk_center_y'
                ).value
            ),
        )
        self.desk_check_radius = max(
            0.2,
            float(
                self.get_parameter(
                    'circular_desk_check_radius_m'
                ).value
            ),
        )
        self.desk_viewpoints = self.parse_pose_triples(
            list(
                self.get_parameter(
                    'circular_desk_viewpoints'
                ).value
            )
        )
        self.desk_max_viewpoints = max(
            1,
            int(
                self.get_parameter(
                    'circular_desk_max_viewpoints'
                ).value
            ),
        )
        self.desk_min_successful_viewpoints = max(
            1,
            int(
                self.get_parameter(
                    'circular_desk_min_successful_viewpoints'
                ).value
            ),
        )
        self.desk_stagnation_limit = max(
            1,
            int(
                self.get_parameter(
                    'circular_desk_stagnation_limit'
                ).value
            ),
        )
        self.desk_spin_yaw = float(
            self.get_parameter(
                'circular_desk_spin_yaw_rad'
            ).value
        )
        self.desk_min_unknown_reduction = max(
            0,
            int(
                self.get_parameter(
                    'circular_desk_min_unknown_reduction_cells'
                ).value
            ),
        )

        self.final_scan_enabled = bool(
            self.get_parameter('final_scan_enabled').value
        )
        self.final_scan_yaw = float(
            self.get_parameter('final_scan_yaw_rad').value
        )

        self.alignment_gradual_apply_enabled = bool(
            self.get_parameter(
                'alignment_gradual_apply_enabled'
            ).value
        )
        self.alignment_min_overlap = max(
            1,
            int(
                self.get_parameter(
                    'alignment_min_overlap_samples'
                ).value
            ),
        )
        self.alignment_min_score = float(
            self.get_parameter('alignment_min_score').value
        )
        self.alignment_min_improvement = max(
            0.0,
            float(
                self.get_parameter(
                    'alignment_min_improvement'
                ).value
            ),
        )
        self.alignment_min_agreement = max(
            1,
            int(
                self.get_parameter(
                    'alignment_min_agreement_count'
                ).value
            ),
        )
        self.alignment_max_translation = max(
            0.0,
            float(
                self.get_parameter(
                    'alignment_max_translation_m'
                ).value
            ),
        )
        self.alignment_max_yaw = max(
            0.0,
            float(
                self.get_parameter(
                    'alignment_max_yaw_rad'
                ).value
            ),
        )
        self.alignment_boundary_margin = max(
            0.0,
            float(
                self.get_parameter(
                    'alignment_boundary_margin_m'
                ).value
            ),
        )
        self.alignment_boundary_margin_yaw = max(
            0.0,
            float(
                self.get_parameter(
                    'alignment_boundary_margin_yaw_rad'
                ).value
            ),
        )
        self.alignment_max_steps = max(
            1,
            int(
                self.get_parameter(
                    'alignment_max_steps_per_robot'
                ).value
            ),
        )
        self.alignment_evaluation_wait = max(
            2.0,
            float(
                self.get_parameter(
                    'alignment_evaluation_wait_sec'
                ).value
            ),
        )
        self.alignment_rollback_tolerance = max(
            0.0,
            float(
                self.get_parameter(
                    'alignment_score_rollback_tolerance'
                ).value
            ),
        )

        self.global_map_topic = str(
            self.get_parameter('global_map_topic').value
        )
        self.map_output_root = os.path.expanduser(
            str(self.get_parameter('map_output_root').value)
        )
        self.save_local_maps = bool(
            self.get_parameter('save_local_maps').value
        )
        self.free_threshold = int(
            self.get_parameter('free_threshold').value
        )
        self.occupied_threshold = int(
            self.get_parameter('occupied_threshold').value
        )

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        action_status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.coordinator_status_topic = str(
            self.get_parameter('coordinator_status_topic').value
        )
        self.coordinator_resume_topic = str(
            self.get_parameter('coordinator_resume_topic').value
        )
        self.mapping_status_topic = str(
            self.get_parameter('mapping_status_topic').value
        )
        self.alignment_control_topic = str(
            self.get_parameter('alignment_control_topic').value
        )
        self.freeze_control_topic = str(
            self.get_parameter('freeze_control_topic').value
        )
        self.freeze_ack_timeout = max(
            1.0,
            float(
                self.get_parameter(
                    'freeze_ack_timeout_sec'
                ).value
            ),
        )
        self.freeze_map_before_docking = bool(
            self.get_parameter(
                'freeze_map_before_docking'
            ).value
        )
        self.status_topic = str(
            self.get_parameter('status_topic').value
        )
        self.mission_complete_topic = str(
            self.get_parameter('mission_complete_topic').value
        )
        self.cancel_service_name = str(
            self.get_parameter('cancel_service_name').value
        )
        self.stop_and_dock_service_name = str(
            self.get_parameter('stop_and_dock_service_name').value
        )
        self.command_topic = str(
            self.get_parameter('command_topic').value
        )
        self.mission_canceled_topic = str(
            self.get_parameter('mission_canceled_topic').value
        )

        self.coordinator_status_sub = self.create_subscription(
            String,
            self.coordinator_status_topic,
            self.coordinator_status_callback,
            status_qos,
            callback_group=self.callback_group,
        )
        self.mapping_status_sub = self.create_subscription(
            String,
            self.mapping_status_topic,
            self.mapping_status_callback,
            status_qos,
            callback_group=self.callback_group,
        )
        self.command_sub = self.create_subscription(
            String,
            self.command_topic,
            self.command_callback,
            10,
            callback_group=self.callback_group,
        )
        self.global_map_sub = self.create_subscription(
            OccupancyGrid,
            self.global_map_topic,
            lambda msg: self.map_callback('global', msg),
            retained_qos,
            callback_group=self.callback_group,
        )

        self.local_map_subscriptions = []
        for robot, topic in zip(
            self.robot_names,
            self.local_map_topics,
        ):
            subscription = self.create_subscription(
                OccupancyGrid,
                topic,
                lambda msg, current_robot=robot:
                    self.map_callback(current_robot, msg),
                retained_qos,
                callback_group=self.callback_group,
            )
            self.local_map_subscriptions.append(subscription)

        self.resume_pub = self.create_publisher(
            Bool,
            self.coordinator_resume_topic,
            10,
        )
        self.alignment_control_pub = self.create_publisher(
            String,
            self.alignment_control_topic,
            10,
        )
        self.freeze_control_pub = self.create_publisher(
            String,
            self.freeze_control_topic,
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            self.status_topic,
            retained_qos,
        )
        self.mission_complete_pub = self.create_publisher(
            Bool,
            self.mission_complete_topic,
            retained_qos,
        )
        self.mission_canceled_pub = self.create_publisher(
            Bool,
            self.mission_canceled_topic,
            retained_qos,
        )

        self.cancel_service = self.create_service(
            Trigger,
            self.cancel_service_name,
            self.cancel_service_callback,
            callback_group=self.callback_group,
        )
        self.stop_and_dock_service = self.create_service(
            Trigger,
            self.stop_and_dock_service_name,
            self.cancel_service_callback,
            callback_group=self.callback_group,
        )

        self.navigate_clients: Dict[str, ActionClient] = {}
        self.path_clients: Dict[str, ActionClient] = {}
        self.spin_clients: Dict[str, ActionClient] = {}
        self.cancel_navigation_clients: Dict[str, Any] = {}
        self.navigation_statuses: Dict[str, Dict[str, int]] = {
            robot: {} for robot in self.robot_names
        }
        self.navigation_status_received: Dict[str, bool] = {
            robot: False for robot in self.robot_names
        }
        self.navigation_status_subscriptions = []

        for index, robot in enumerate(self.robot_names):
            self.navigate_clients[robot] = ActionClient(
                self,
                NavigateToPose,
                self.navigate_actions[index],
                callback_group=self.callback_group,
            )
            self.path_clients[robot] = ActionClient(
                self,
                ComputePathToPose,
                self.compute_path_actions[index],
                callback_group=self.callback_group,
            )
            self.spin_clients[robot] = ActionClient(
                self,
                Spin,
                self.spin_actions[index],
                callback_group=self.callback_group,
            )
            cancel_service = (
                self.navigate_actions[index].rstrip('/')
                + '/_action/cancel_goal'
            )
            self.cancel_navigation_clients[robot] = self.create_client(
                CancelGoal,
                cancel_service,
                callback_group=self.callback_group,
            )
            status_topic = (
                self.navigate_actions[index].rstrip('/')
                + '/_action/status'
            )
            subscription = self.create_subscription(
                GoalStatusArray,
                status_topic,
                lambda message, current_robot=robot:
                    self.navigation_status_callback(
                        current_robot,
                        message,
                    ),
                action_status_qos,
                callback_group=self.callback_group,
            )
            self.navigation_status_subscriptions.append(subscription)

        self.dock_client = ActionClient(
            self,
            DockAgent,
            self.dock_action_name,
            callback_group=self.callback_group,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

        self.coordinator_status: Dict[str, Any] = {}
        self.mapping_status: Dict[str, Any] = {}
        self.latest_maps: Dict[str, OccupancyGrid] = {}
        self.frozen_map_snapshots: Dict[str, OccupancyGrid] = {}
        self.maps_locked_for_final_save = False
        self.map_freeze_requested = False
        self.map_freeze_confirmed = False
        self.map_freeze_reason: Optional[str] = None
        self.map_freeze_sequence: Optional[int] = None
        self.map_frozen_at: Optional[str] = None

        self.state = 'WAITING_FOR_EXPLORATION_COMPLETION'
        self.state_detail = ''
        self.pipeline_started = False
        self.pipeline_finished = False
        self.desk_scan_robot: Optional[str] = None
        self.desk_unknown_before: Optional[int] = None
        self.desk_unknown_after: Optional[int] = None
        self.dock_results: Dict[str, Dict[str, Any]] = {}
        self.alignment_results: Dict[str, Dict[str, Any]] = {}
        self.final_map_directory: Optional[str] = None
        self.failure_message: Optional[str] = None
        self.current_action_robot: Optional[str] = None
        self.current_dock_feedback: Optional[str] = None
        self.dock_feedback_by_robot: Dict[str, Dict[str, Any]] = {}
        self._last_dock_feedback_publish_time = 0.0
        self.last_status_publish = 0.0

        self.mission_mode = 'NORMAL'
        self.cancel_requested = False
        self.cancel_reason: Optional[str] = None
        self.cancel_requested_at: Optional[str] = None
        self.docking_started = False
        self.docking_completed = False

        self.status_timer = self.create_timer(
            1.0,
            self.publish_status,
            callback_group=self.callback_group,
        )

        self.worker = threading.Thread(
            target=self.worker_loop,
            name='post_exploration_pipeline',
            daemon=True,
        )
        self.worker.start()

        self.get_logger().info('==========================================')
        self.get_logger().info('Post Exploration Manager started')
        self.get_logger().info(
            f'Circular desk verification: {self.desk_enabled}'
        )
        self.get_logger().info(
            f'Guarded alignment application: '
            f'{self.alignment_gradual_apply_enabled}'
        )
        self.get_logger().info(
            f'Simultaneous docking agents: {self.dock_sequence}; result timeout disabled'
        )
        self.get_logger().info(
            f'Cancel services: {self.cancel_service_name} | '
            f'{self.stop_and_dock_service_name}'
        )
        self.get_logger().info(
            f'LLM/user command topic: {self.command_topic}'
        )
        self.get_logger().info('==========================================')

    @staticmethod
    def parse_pose_triples(
        flat: Sequence[float],
    ) -> List[Tuple[float, float, float]]:
        if len(flat) % 3 != 0:
            raise RuntimeError(
                'circular_desk_viewpoints must contain x/y/yaw triples'
            )
        return [
            (
                float(flat[index]),
                float(flat[index + 1]),
                float(flat[index + 2]),
            )
            for index in range(0, len(flat), 3)
        ]

    # ------------------------------------------------------------------
    # User / LLM cancellation
    # ------------------------------------------------------------------

    @staticmethod
    def normalize_command(value: str) -> str:
        return '_'.join(
            str(value).strip().lower().replace('-', ' ').split()
        )

    def command_callback(self, message: String) -> None:
        raw = str(message.data).strip()
        if not raw:
            return

        command = raw
        reason = 'LLM/user command topic'
        try:
            payload = json.loads(raw)
        except json.JSONDecodeError:
            payload = None

        if isinstance(payload, dict):
            command = str(
                payload.get('command')
                or payload.get('action')
                or payload.get('intent')
                or ''
            )
            reason = str(
                payload.get('reason')
                or payload.get('source')
                or reason
            )

        normalized = self.normalize_command(command)
        accepted = {
            'cancel_slam',
            'stop_slam',
            'cancel_mapping',
            'stop_mapping',
            'stop_and_dock',
            'dock_all',
            'return_all_robots',
        }
        if normalized not in accepted:
            self.get_logger().warning(
                f'Ignoring unsupported SLAM command: {command!r}'
            )
            return

        self.request_cancel(
            f'{reason}: command={normalized}',
        )

    def cancel_service_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        accepted, message = self.request_cancel(
            'user/LLM requested stop mapping and dock all robots',
        )
        response.success = accepted
        response.message = message
        return response

    def request_cancel(self, reason: str) -> Tuple[bool, str]:
        with self.lock:
            if self.pipeline_finished:
                return False, (
                    f'Mission is already terminal in state={self.state}.'
                )

            first_request = not self.cancel_requested
            self.cancel_requested = True
            self.cancel_reason = str(reason)
            self.cancel_requested_at = datetime.now().isoformat()
            current_state = self.state

        if first_request:
            self.get_logger().error(
                'SLAM CANCELLATION REQUESTED: stop exploration, skip final '
                'scan/alignment, dock all robots, then save a partial map.'
            )
        else:
            self.get_logger().warning(
                'SLAM cancellation was already requested; keeping the '
                'existing cancel-and-dock pipeline active.'
            )

        self.publish_pause_signal()

        # Do not cancel a docking goal already in progress. Once returning
        # home has begun, completing that safe motion is exactly the requested
        # behavior. Before docking begins, cancel every frontier/direct Nav2
        # goal immediately.
        if current_state not in {'RETURNING_HOME', 'DOCKING'}:
            self.cancel_all_navigation_goals_async()

        self.publish_status()
        return True, (
            'SLAM cancellation accepted. Exploration is being stopped; '
            'all robots will dock, then the partial map will be saved.'
        )

    def publish_pause_signal(self) -> None:
        message = Bool()
        message.data = False
        for _ in range(6):
            self.resume_pub.publish(message)

    def cancel_all_navigation_goals_async(self) -> None:
        request = CancelGoal.Request()
        for robot, client in self.cancel_navigation_clients.items():
            if not client.service_is_ready():
                client.wait_for_service(timeout_sec=0.25)
            if not client.service_is_ready():
                self.get_logger().warning(
                    f'Cancel service is not ready for {robot}: '
                    f'{self.navigate_actions[self.robot_index[robot]]}'
                )
                continue
            try:
                client.call_async(request)
            except Exception as error:
                self.get_logger().warning(
                    f'Could not request navigation cancellation for '
                    f'{robot}: {error}'
                )

    def navigation_status_callback(
        self,
        robot: str,
        message: GoalStatusArray,
    ) -> None:
        statuses: Dict[str, int] = {}
        for entry in message.status_list:
            try:
                goal_id = ''.join(
                    f'{int(value):02x}'
                    for value in entry.goal_info.goal_id.uuid
                )
            except Exception:
                goal_id = str(len(statuses))
            statuses[goal_id] = int(entry.status)

        with self.lock:
            self.navigation_statuses[robot] = statuses
            self.navigation_status_received[robot] = True

    def robot_has_active_navigation_goal(self, robot: str) -> bool:
        active_statuses = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }
        with self.lock:
            statuses = dict(self.navigation_statuses.get(robot, {}))
        return any(status in active_statuses for status in statuses.values())

    def cancel_all_navigation_goals_and_wait(self) -> None:
        """Stop every robot before simultaneous docking goals are sent."""
        self.set_state(
            'STOPPING_ALL_ROBOTS',
            'Canceling all active exploration goals and waiting until every '
            'robot is stationary before simultaneous docking starts.',
        )

        request = CancelGoal.Request()
        futures: Dict[str, Any] = {}
        unavailable: List[str] = []

        for robot, client in self.cancel_navigation_clients.items():
            if not client.service_is_ready():
                client.wait_for_service(timeout_sec=1.0)
            if not client.service_is_ready():
                unavailable.append(robot)
                continue
            try:
                futures[robot] = client.call_async(request)
            except Exception as error:
                raise RuntimeError(
                    f'Could not request navigation cancellation for '
                    f'{robot}: {error}'
                ) from error

        if unavailable:
            raise RuntimeError(
                'Cannot guarantee that every robot is stopped because the '
                'NavigateToPose cancel service is unavailable for: '
                + ', '.join(unavailable)
            )

        deadline = time.monotonic() + self.cancel_navigation_timeout

        for robot, future in futures.items():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not self.wait_future(
                future,
                remaining,
                interrupt_on_cancel=False,
            ):
                raise RuntimeError(
                    f'Timed out waiting for navigation cancellation '
                    f'response from {robot}.'
                )
            try:
                response = future.result()
                count = len(response.goals_canceling)
            except Exception as error:
                raise RuntimeError(
                    f'Navigation cancellation failed for {robot}: {error}'
                ) from error
            self.get_logger().warning(
                f'Cancel-all accepted for {robot}: '
                f'goals_canceling={count}'
            )

        while rclpy.ok() and time.monotonic() < deadline:
            with self.lock:
                unseen = [
                    robot
                    for robot in self.robot_names
                    if not self.navigation_status_received.get(robot, False)
                ]
            active = [
                robot
                for robot in self.robot_names
                if self.robot_has_active_navigation_goal(robot)
            ]

            if not unseen and not active:
                # Each velocity smoother uses a one-second command timeout.
                # This extra settling barrier drains residual commands before
                # robot_1 receives the first docking goal.
                time.sleep(1.25)
                self.get_logger().warning(
                    'ALL ROBOTS STOPPED. Starting simultaneous docking for: '
                    + ', '.join(self.dock_sequence)
                )
                return

            self.set_state(
                'STOPPING_ALL_ROBOTS',
                'Waiting for canceled navigation goals to become inactive. '
                f'active={active}, status_not_seen={unseen}',
            )
            time.sleep(self.poll_period)

        with self.lock:
            unseen = [
                robot
                for robot in self.robot_names
                if not self.navigation_status_received.get(robot, False)
            ]
        active = [
            robot
            for robot in self.robot_names
            if self.robot_has_active_navigation_goal(robot)
        ]
        raise RuntimeError(
            'Refusing to start docking because all robots were not confirmed '
            f'stopped. active={active}, status_not_seen={unseen}'
        )

    def raise_if_cancel_requested(self) -> None:
        with self.lock:
            requested = self.cancel_requested
            mode = self.mission_mode
            reason = self.cancel_reason
        if requested and mode != 'CANCEL':
            raise MissionCancelRequested(
                reason or 'SLAM cancellation requested'
            )

    def sleep_interruptibly(self, duration: float) -> None:
        deadline = time.monotonic() + max(0.0, duration)
        while rclpy.ok() and time.monotonic() < deadline:
            self.raise_if_cancel_requested()
            time.sleep(min(self.poll_period, deadline - time.monotonic()))

    def coordinator_status_callback(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return

        if isinstance(payload, dict):
            with self.lock:
                self.coordinator_status = payload

    def mapping_status_callback(self, message: String) -> None:
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return

        if isinstance(payload, dict):
            with self.lock:
                self.mapping_status = payload

    def map_callback(
        self,
        key: str,
        message: OccupancyGrid,
    ) -> None:
        with self.lock:
            if self.maps_locked_for_final_save:
                return
            self.latest_maps[key] = message

    def set_state(
        self,
        state: str,
        detail: str = '',
    ) -> None:
        with self.lock:
            self.state = state
            self.state_detail = detail
        self.get_logger().warning(
            f'POST EXPLORATION STATE -> {state}: {detail}'
        )
        self.publish_status()

    def publish_status(self) -> None:
        with self.lock:
            coordinator = dict(self.coordinator_status)
            mapping = dict(self.mapping_status)
            payload = {
                'state': self.state,
                'detail': self.state_detail or None,
                'enabled': self.enabled,
                'auto_start': self.auto_start,
                'pipeline_started': self.pipeline_started,
                'pipeline_finished': self.pipeline_finished,
                'mission_mode': self.mission_mode,
                'cancel_requested': self.cancel_requested,
                'cancel_reason': self.cancel_reason,
                'cancel_requested_at': self.cancel_requested_at,
                'alignment_skipped_due_to_cancel': (
                    self.mission_mode == 'CANCEL'
                ),
                'docking_started': self.docking_started,
                'docking_completed': self.docking_completed,
                'completion_latched': bool(
                    coordinator.get('completion_latched', False)
                ),
                'zero_frontier_fallback_ready': (
                    self.zero_frontier_fallback_ready(coordinator)
                ),
                'coordinator_state': coordinator.get('state'),
                'alignment_mode': mapping.get('alignment_mode'),
                'map_freeze_requested': self.map_freeze_requested,
                'map_freeze_confirmed': self.map_freeze_confirmed,
                'map_freeze_reason': self.map_freeze_reason,
                'map_freeze_sequence': self.map_freeze_sequence,
                'map_frozen_at': self.map_frozen_at,
                'maps_locked_for_final_save': (
                    self.maps_locked_for_final_save
                ),
                'frozen_snapshot_keys': sorted(
                    self.frozen_map_snapshots
                ),
                'desk_scan_robot': self.desk_scan_robot,
                'desk_unknown_before': self.desk_unknown_before,
                'desk_unknown_after': self.desk_unknown_after,
                'alignment_results': self.alignment_results,
                'dock_results': self.dock_results,
                'final_map_directory': self.final_map_directory,
                'current_action_robot': self.current_action_robot,
                'current_dock_feedback': self.current_dock_feedback,
                'dock_feedback_by_robot': dict(
                    self.dock_feedback_by_robot
                ),
                'failure_message': self.failure_message,
            }

        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_pub.publish(message)

        complete = Bool()
        complete.data = self.state == 'MISSION_COMPLETE'
        self.mission_complete_pub.publish(complete)

        canceled = Bool()
        canceled.data = self.state == 'MISSION_CANCELED_DOCKED'
        self.mission_canceled_pub.publish(canceled)

    def zero_frontier_fallback_ready(
        self,
        coordinator: Dict[str, Any],
    ) -> bool:
        return bool(
            coordinator.get('state') == 'COMPLETE_MONITORING'
            and int(coordinator.get('frontiers', -1)) == 0
            and int(
                coordinator.get('no_frontier_confirmations', 0)
            ) >= self.zero_frontier_fallback_confirmations
        )

    def worker_loop(self) -> None:
        while rclpy.ok() and not self.stop_event.is_set():
            with self.lock:
                coordinator = dict(self.coordinator_status)
                cancel_requested = self.cancel_requested
                completion = bool(
                    coordinator.get(
                        'completion_latched',
                        False,
                    )
                    or self.zero_frontier_fallback_ready(coordinator)
                )
                started = self.pipeline_started

            should_start = cancel_requested or (
                self.enabled and self.auto_start and completion
            )

            if should_start and not started:
                with self.lock:
                    self.pipeline_started = True
                try:
                    if cancel_requested:
                        self.execute_cancel_pipeline()
                    else:
                        self.execute_pipeline()
                except MissionCancelRequested:
                    self.execute_cancel_pipeline()
                except Exception as error:
                    with self.lock:
                        cancellation_now = self.cancel_requested
                    if cancellation_now:
                        self.get_logger().warning(
                            'Normal completion pipeline was interrupted by '
                            'a cancellation request; switching to safe '
                            'cancel-and-dock mode.'
                        )
                        try:
                            self.execute_cancel_pipeline()
                        except Exception as cancel_error:
                            self.handle_pipeline_failure(cancel_error)
                    else:
                        self.handle_pipeline_failure(error)
                return

            time.sleep(self.poll_period)

    def handle_pipeline_failure(self, error: Exception) -> None:
        message = str(error)

        with self.lock:
            mission_mode = self.mission_mode
            self.failure_message = message

        docking_failure = (
            'Concurrent docking failed for:' in message
        )

        if docking_failure:
            if mission_mode == 'CANCEL':
                terminal_state = (
                    'MISSION_CANCEL_DOCKING_FAILED'
                )
                suffix = 'canceled_docking_failed'
            else:
                terminal_state = 'MISSION_DOCKING_FAILED'
                suffix = 'docking_failed'
        else:
            terminal_state = 'MISSION_FAILED'
            suffix = 'failed'

        self.get_logger().error(
            f'Post-exploration pipeline failed: {message}'
        )

        directory = None

        try:
            directory = self.save_maps_and_status(
                suffix=suffix,
                allow_missing=True,
            )
        except Exception as save_error:
            self.get_logger().error(
                f'Could not save maps after pipeline failure: '
                f'{save_error}'
            )

        detail = message

        if directory:
            detail += f' Maps saved to {directory}'

        with self.lock:
            self.pipeline_finished = True

        self.set_state(
            terminal_state,
            detail,
        )


    def _wait_for_service_future(
        self,
        future: Any,
        timeout_sec: float,
    ) -> Any:
        deadline = (
            time.monotonic()
            + max(0.1, float(timeout_sec))
        )

        while (
            rclpy.ok()
            and not future.done()
            and time.monotonic() < deadline
        ):
            time.sleep(0.05)

        if not future.done():
            raise RuntimeError(
                'Timed out waiting for SLAM pause-service response.'
            )

        result = future.result()

        if result is None:
            raise RuntimeError(
                'SLAM pause service returned no response.'
            )

        return result

    def pause_all_slam_measurements_for_final_map(
        self,
    ) -> None:
        """
        End every SlamToolbox instance in the paused state.

        slam_toolbox/srv/Pause is a toggle service. Therefore, after the
        first call, the returned status is checked. If status is False,
        the service is called once more so the final state is guaranteed
        to be paused rather than accidentally unpaused.
        """

        if not hasattr(
            self,
            '_final_slam_pause_clients',
        ):
            self._final_slam_pause_clients = {}

        failures = []

        for robot in self.robot_names:
            service_name = (
                f'/{robot}/slam_toolbox/'
                'pause_new_measurements'
            )

            client = self._final_slam_pause_clients.get(
                robot
            )

            if client is None:
                client = self.create_client(
                    Pause,
                    service_name,
                )

                self._final_slam_pause_clients[
                    robot
                ] = client

            if not client.wait_for_service(
                timeout_sec=5.0
            ):
                failures.append(
                    f'{robot}: service unavailable '
                    f'({service_name})'
                )
                continue

            try:
                response = (
                    self._wait_for_service_future(
                        client.call_async(
                            Pause.Request()
                        ),
                        5.0,
                    )
                )

                paused = bool(response.status)

                # Pause is a toggle. Guarantee the final state is True.
                if not paused:
                    response = (
                        self._wait_for_service_future(
                            client.call_async(
                                Pause.Request()
                            ),
                            5.0,
                        )
                    )

                    paused = bool(response.status)

                if not paused:
                    failures.append(
                        f'{robot}: pause service did not '
                        'enter paused state'
                    )
                    continue

                self.get_logger().warning(
                    f'FINAL MAP FREEZE: '
                    f'{robot} SlamToolbox measurements paused.'
                )

            except Exception as error:
                failures.append(
                    f'{robot}: {error}'
                )

        if failures:
            raise RuntimeError(
                'Could not freeze every SlamToolbox instance: '
                + '; '.join(failures)
            )

    def execute_pipeline(self) -> None:
        """
        Normal autonomous-completion pipeline.

        Order is deliberate:

          completion_latched
          -> stop new frontier assignments
          -> pause all three SlamToolbox scan streams
          -> cancel remaining exploration navigation
          -> allow queued map updates to drain
          -> save the completion-time frozen maps
          -> start simultaneous docking
          -> save the same frozen maps with final docking results
        """

        with self.lock:
            self.mission_mode = 'NORMAL'

        self.pause_coordinator(
            state='COMPLETE_MONITORING',
            detail=(
                'Exploration completion latched. '
                'No additional frontier goals will be assigned.'
            ),
        )

        self.raise_if_cancel_requested()

        self.set_state(
            'FREEZING_FINAL_MAP',
            (
                'Pausing all SlamToolbox measurement streams '
                'before any robot starts its return-to-dock journey.'
            ),
        )

        # This is the operation that prevents docking scans from being
        # inserted into the final map.
        self.pause_all_slam_measurements_for_final_map()

        self.raise_if_cancel_requested()

        # Stop all old frontier goals after the map input has been frozen.
        self.cancel_all_navigation_goals_and_wait()

        self.raise_if_cancel_requested()

        # Allow the already queued map/fuser messages to complete. No new
        # scans can enter SlamToolbox during this settling interval.
        self.sleep_interruptibly(2.0)

        self.set_state(
            'FINAL_MAP_FROZEN',
            (
                'All three SlamToolbox measurement streams are paused. '
                'The map will no longer accept docking-journey scans.'
            ),
        )

        # Do not run circular-desk verification, final spin scans, or final
        # alignment here. The user requested immediate map freeze and return
        # to dock once exploration completion is confirmed.
        self.alignment_results = {
            robot: {
                'applied': False,
                'steps': 0,
                'message': (
                    'Skipped after final-map freeze to preserve '
                    'the completion-time occupancy map.'
                ),
            }
            for robot in self.robot_names
        }

        frozen_directory = self.save_maps_and_status(
            suffix='frozen_before_docking',
            allow_missing=False,
        )

        if frozen_directory is None:
            raise RuntimeError(
                'Could not save the frozen completion-time map.'
            )

        self.set_state(
            'FINAL_MAP_FROZEN',
            (
                'Completion-time map saved to '
                f'{frozen_directory}. '
                'Starting simultaneous docking.'
            ),
        )

        # The currently installed return_and_dock_all() must already send
        # all configured DockAgent goals simultaneously and must not use an
        # elapsed docking-result timeout.
        self.return_and_dock_all()

        with self.lock:
            canceled_after_docking = (
                self.cancel_requested
            )

        if canceled_after_docking:
            self.finish_canceled_mission_after_docking()
            return

        # SlamToolbox is still paused, so this second save cannot include
        # return-to-dock scans. It records the terminal docking results while
        # preserving the same frozen occupancy data.
        final_directory = self.save_maps_and_status(
            suffix='complete',
            allow_missing=False,
        )

        if final_directory is None:
            raise RuntimeError(
                'Automatic final frozen-map save failed.'
            )

        with self.lock:
            self.pipeline_finished = True

        self.set_state(
            'MISSION_COMPLETE',
            (
                'Exploration completed, all SlamToolbox measurement '
                'streams remained frozen during docking, and all robots '
                'passed simultaneous docking verification. '
                f'Final maps saved to {final_directory}'
            ),
        )

    def execute_cancel_pipeline(self) -> None:
        with self.lock:
            self.mission_mode = 'CANCEL'

        self.set_state(
            'CANCELING_SLAM',
            (
                'Mapping canceled. Freezing the current map immediately, '
                'then docking all robots simultaneously.'
            ),
        )
        self.publish_pause_signal()

        self.freeze_final_map_now(
            reason='user or LLM canceled mapping',
        )

        self.cancel_all_navigation_goals_and_wait()

        self.alignment_results = self.final_freeze_alignment_results()

        if not self.docking_completed:
            self.return_and_dock_all()

        self.finish_canceled_mission_after_docking()

    def finish_canceled_mission_after_docking(self) -> None:
        directory: Optional[str] = None
        if self.save_partial_map_on_cancel:
            directory = self.save_maps_and_status(
                suffix='canceled_partial',
                allow_missing=True,
            )

        with self.lock:
            self.pipeline_finished = True

        detail = 'All robots docked after SLAM cancellation.'
        if directory:
            detail += f' Partial maps saved to {directory}'
        elif not self.save_partial_map_on_cancel:
            detail += ' Partial-map saving was disabled.'

        self.set_state('MISSION_CANCELED_DOCKED', detail)


    def publish_freeze_command(
        self,
        command: str,
        reason: str,
    ) -> None:
        message = String()
        message.data = json.dumps(
            {
                'command': command,
                'reason': reason,
                'requester': 'post_exploration_manager',
            },
            sort_keys=True,
        )

        # Repeat a few times because this is a mission-state transition and
        # must not be lost if the fuser has only just started.
        for _ in range(4):
            self.freeze_control_pub.publish(message)
            time.sleep(0.05)

    @staticmethod
    def occupancy_grid_stamp_tuple(
        message: Optional[OccupancyGrid],
    ) -> Optional[Tuple[int, int]]:
        if message is None:
            return None
        stamp = message.header.stamp
        return int(stamp.sec), int(stamp.nanosec)

    def freeze_final_map_now(
        self,
        reason: str,
    ) -> None:
        if not self.freeze_map_before_docking:
            self.get_logger().warning(
                'Final-map freeze is disabled by configuration.'
            )
            return

        with self.lock:
            if self.map_freeze_confirmed:
                return

            previous_global_stamp = self.occupancy_grid_stamp_tuple(
                self.latest_maps.get('global')
            )
            self.map_freeze_requested = True
            self.map_freeze_reason = str(reason)

        self.set_state(
            'FREEZING_FINAL_MAP',
            (
                'Locking the last covered fused/local maps. '
                'All later docking scans will be ignored.'
            ),
        )

        self.publish_freeze_command(
            command='freeze_final_map',
            reason=reason,
        )

        deadline = time.monotonic() + self.freeze_ack_timeout
        frozen_sequence: Optional[int] = None

        while rclpy.ok() and time.monotonic() < deadline:
            with self.lock:
                status = dict(self.mapping_status)

            if bool(status.get('final_map_frozen', False)):
                frozen_sequence = int(
                    status.get('frozen_sequence', 0)
                )
                break

            time.sleep(self.poll_period)

        if frozen_sequence is None:
            raise RuntimeError(
                'Replaceable-layer fuser did not acknowledge the '
                'final-map freeze.'
            )

        # The fuser publishes the frozen /global_map before publishing its
        # acknowledgement. Wait briefly for that retained map sample.
        republish_deadline = time.monotonic() + 1.0
        while rclpy.ok() and time.monotonic() < republish_deadline:
            with self.lock:
                current_stamp = self.occupancy_grid_stamp_tuple(
                    self.latest_maps.get('global')
                )

            if (
                current_stamp is not None
                and current_stamp != previous_global_stamp
            ):
                break

            time.sleep(min(0.05, self.poll_period))

        with self.lock:
            required = ['global']
            if self.save_local_maps:
                required.extend(self.robot_names)

            missing = [
                key
                for key in required
                if key not in self.latest_maps
            ]
            if missing:
                raise RuntimeError(
                    'Cannot lock the final map snapshot; missing maps for: '
                    + ', '.join(missing)
                )

            self.frozen_map_snapshots = {
                key: self.latest_maps[key]
                for key in required
            }
            self.maps_locked_for_final_save = True
            self.map_freeze_confirmed = True
            self.map_freeze_sequence = frozen_sequence
            self.map_frozen_at = datetime.now().isoformat()

        self.set_state(
            'FINAL_MAP_FROZEN',
            (
                f'Final map frozen at fuser sequence '
                f'{frozen_sequence}. Starting simultaneous docking; '
                'mapping updates are now blocked.'
            ),
        )

    def final_freeze_alignment_results(
        self,
    ) -> Dict[str, Dict[str, Any]]:
        results: Dict[str, Dict[str, Any]] = {}

        with self.lock:
            mapping = dict(self.mapping_status)

        sources = mapping.get('sources', {}) or {}

        for source in sources.values():
            robot = str(source.get('robot', ''))
            if not robot or robot == 'robot_1':
                continue

            command_result = str(
                source.get(
                    'alignment_last_command_result',
                    '',
                )
            )

            results[robot] = {
                'applied_during_final_freeze': (
                    command_result.startswith(
                        'APPLIED_FINAL_FREEZE'
                    )
                ),
                'command_result': command_result or None,
                'baseline_score': source.get(
                    'alignment_baseline_score'
                ),
                'candidate_score': source.get(
                    'alignment_candidate_score'
                ),
                'score_improvement': source.get(
                    'alignment_score_improvement'
                ),
                'agreement_count': source.get(
                    'alignment_agreement_count'
                ),
                'stable_candidate': source.get(
                    'alignment_stable_candidate'
                ),
            }

        return results

    def pause_coordinator(
        self,
        state: str,
        detail: str,
    ) -> None:
        self.set_state(state, detail)
        self.publish_pause_signal()
        time.sleep(0.6)

    def verify_circular_desk(self) -> bool:
        self.set_state(
            'VERIFYING_CIRCULAR_DESK',
            'Visiting multiple path-checked viewpoints around the circular '
            'desk so lidar can observe it from different sides.',
        )

        self.desk_unknown_before = self.count_desk_unknown_cells()
        best_unknown = self.desk_unknown_before
        previous_unknown = self.desk_unknown_before

        attempts = 0
        successful_scans = 0
        stagnant_scans = 0

        for viewpoint in self.desk_viewpoints:
            if attempts >= self.desk_max_viewpoints:
                break

            selection = self.select_robot_for_viewpoint(viewpoint)
            if selection is None:
                self.get_logger().warning(
                    'No robot has a valid Nav2 path to circular-desk '
                    f'viewpoint {viewpoint}.'
                )
                continue

            robot, path_length = selection
            attempts += 1
            self.desk_scan_robot = robot
            self.current_action_robot = robot

            self.set_state(
                'VERIFYING_CIRCULAR_DESK',
                f'{robot} navigating to desk viewpoint '
                f'({viewpoint[0]:.2f}, {viewpoint[1]:.2f}); '
                f'path length={path_length:.2f}m; '
                f'successful viewpoints={successful_scans}/'
                f'{self.desk_min_successful_viewpoints}.',
            )

            if not self.navigate_robot(robot, viewpoint):
                self.get_logger().warning(
                    f'{robot} failed to reach desk viewpoint {viewpoint}.'
                )
                continue

            self.set_state(
                'FINAL_SCAN',
                f'{robot} scanning the circular desk from viewpoint '
                f'{successful_scans + 1}.',
            )
            if not self.spin_robot(robot, self.desk_spin_yaw):
                self.get_logger().warning(
                    f'{robot} could not complete the desk spin scan.'
                )
                continue

            successful_scans += 1
            self.sleep_interruptibly(self.map_settle_sec)

            current_unknown = self.count_desk_unknown_cells()
            self.desk_unknown_after = current_unknown

            if current_unknown is not None:
                if best_unknown is None or current_unknown < best_unknown:
                    best_unknown = current_unknown

                if (
                    previous_unknown is not None
                    and current_unknown
                    >= previous_unknown
                    - self.desk_min_unknown_reduction
                ):
                    stagnant_scans += 1
                else:
                    stagnant_scans = 0

                previous_unknown = current_unknown

                reduction = (
                    None
                    if self.desk_unknown_before is None
                    else self.desk_unknown_before - current_unknown
                )
                self.get_logger().info(
                    'Circular-desk coverage update: '
                    f'before={self.desk_unknown_before}, '
                    f'current={current_unknown}, '
                    f'best={best_unknown}, '
                    f'total_reduction={reduction}, '
                    f'successful_viewpoints={successful_scans}, '
                    f'stagnant_scans={stagnant_scans}.'
                )

            if (
                successful_scans
                >= self.desk_min_successful_viewpoints
                and stagnant_scans >= self.desk_stagnation_limit
            ):
                self.get_logger().info(
                    'Circular-desk multi-view scan reached the configured '
                    'minimum viewpoints and additional views are no longer '
                    'reducing unknown cells.'
                )
                break

        self.current_action_robot = None

        if best_unknown is not None:
            self.desk_unknown_after = best_unknown
        elif self.desk_unknown_after is None:
            self.desk_unknown_after = self.count_desk_unknown_cells()

        return (
            successful_scans
            >= self.desk_min_successful_viewpoints
        )

    def select_robot_for_viewpoint(
        self,
        viewpoint: Tuple[float, float, float],
    ) -> Optional[Tuple[str, float]]:
        robot_poses = self.coordinator_robot_poses()

        ordered = sorted(
            self.robot_names,
            key=lambda name: self.euclidean_to_viewpoint(
                robot_poses.get(name),
                viewpoint,
            ),
        )

        best: Optional[Tuple[str, float]] = None

        for robot in ordered:
            length = self.compute_path_length(robot, viewpoint)
            if length is None:
                continue
            if best is None or length < best[1]:
                best = (robot, length)

        return best

    def coordinator_robot_poses(
        self,
    ) -> Dict[str, Tuple[float, float]]:
        poses: Dict[str, Tuple[float, float]] = {}
        with self.lock:
            robots = (
                self.coordinator_status.get('robots', {}) or {}
            )

        for name, state in robots.items():
            pose = state.get('pose')
            if (
                isinstance(pose, list)
                and len(pose) >= 2
            ):
                poses[name] = (
                    float(pose[0]),
                    float(pose[1]),
                )
        return poses

    @staticmethod
    def euclidean_to_viewpoint(
        pose: Optional[Tuple[float, float]],
        viewpoint: Tuple[float, float, float],
    ) -> float:
        if pose is None:
            return float('inf')
        return math.hypot(
            pose[0] - viewpoint[0],
            pose[1] - viewpoint[1],
        )

    def compute_path_length(
        self,
        robot: str,
        viewpoint: Tuple[float, float, float],
    ) -> Optional[float]:
        client = self.path_clients[robot]
        if not client.wait_for_server(
            timeout_sec=self.action_server_timeout
        ):
            return None

        goal = ComputePathToPose.Goal()
        goal.goal = self.build_pose(*viewpoint)
        goal.use_start = False
        goal.planner_id = ''

        send_future = client.send_goal_async(goal)
        if not self.wait_future(
            send_future,
            self.action_server_timeout,
        ):
            return None

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return None

        result_future = goal_handle.get_result_async()
        if not self.wait_future(
            result_future,
            min(30.0, self.navigation_timeout),
        ):
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            return None

        wrapped = result_future.result()
        if (
            wrapped is None
            or int(wrapped.status) != self.TERMINAL_SUCCESS
        ):
            return None

        path = wrapped.result.path
        if not path.poses:
            return None

        length = 0.0
        previous = path.poses[0].pose.position
        for stamped in path.poses[1:]:
            current = stamped.pose.position
            length += math.hypot(
                current.x - previous.x,
                current.y - previous.y,
            )
            previous = current
        return length

    def navigate_robot(
        self,
        robot: str,
        target: Tuple[float, float, float],
    ) -> bool:
        client = self.navigate_clients[robot]
        if not client.wait_for_server(
            timeout_sec=self.action_server_timeout
        ):
            return False

        goal = NavigateToPose.Goal()
        goal.pose = self.build_pose(*target)

        send_future = client.send_goal_async(goal)
        if not self.wait_future(
            send_future,
            self.action_server_timeout,
        ):
            return False

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False

        result_future = goal_handle.get_result_async()
        if not self.wait_future(
            result_future,
            self.navigation_timeout,
        ):
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            return False

        wrapped = result_future.result()
        return (
            wrapped is not None
            and int(wrapped.status) == self.TERMINAL_SUCCESS
        )

    def spin_robot(
        self,
        robot: str,
        yaw: float,
    ) -> bool:
        client = self.spin_clients[robot]
        if not client.wait_for_server(
            timeout_sec=self.action_server_timeout
        ):
            return False

        goal = Spin.Goal()
        goal.target_yaw = float(yaw)
        goal.time_allowance = Duration(
            seconds=self.spin_timeout
        ).to_msg()

        send_future = client.send_goal_async(goal)
        if not self.wait_future(
            send_future,
            self.action_server_timeout,
        ):
            return False

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False

        result_future = goal_handle.get_result_async()
        if not self.wait_future(
            result_future,
            self.spin_timeout + 10.0,
        ):
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            return False

        wrapped = result_future.result()
        return (
            wrapped is not None
            and int(wrapped.status) == self.TERMINAL_SUCCESS
        )

    def perform_final_scan(self) -> None:
        self.set_state(
            'FINAL_SCAN',
            'Sequential stationary scans from all healthy robot poses.',
        )

        for robot in self.robot_names:
            self.current_action_robot = robot
            success = self.spin_robot(robot, self.final_scan_yaw)
            if not success:
                self.get_logger().warning(
                    f'Final spin scan did not complete for {robot}; '
                    'continuing with remaining robots.'
                )
            self.sleep_interruptibly(0.5)

        self.current_action_robot = None
        self.sleep_interruptibly(self.map_settle_sec)

    def perform_guarded_alignment(self) -> None:
        self.set_state(
            'GUARDED_ALIGNMENT',
            'Reviewing stable alignment candidates before any map change.',
        )

        if not self.alignment_gradual_apply_enabled:
            self.get_logger().info(
                'Gradual alignment application is disabled.'
            )
            return

        for robot in self.robot_names:
            if robot == 'robot_1':
                continue
            self.alignment_results[robot] = self.align_robot(robot)

    def align_robot(self, robot: str) -> Dict[str, Any]:
        result: Dict[str, Any] = {
            'applied_steps': 0,
            'rolled_back': False,
            'message': 'No stable correction required.',
        }

        for _ in range(self.alignment_max_steps):
            source = self.mapping_source_for_robot(robot)
            if source is None:
                result['message'] = 'No mapping status for robot.'
                return result

            eligibility = self.alignment_eligibility(source)
            if eligibility is not None:
                result['message'] = eligibility
                return result

            previous_count = int(
                source.get('alignment_application_count', 0)
            )
            previous_candidate_score = float(
                source.get('alignment_candidate_score', 0.0)
            )

            self.publish_alignment_command(
                command='apply_step',
                robot=robot,
            )

            updated = self.wait_for_alignment_application(
                robot=robot,
                previous_count=previous_count,
                timeout=10.0,
            )
            if updated is None:
                result['message'] = (
                    'Fuser did not acknowledge gradual alignment step.'
                )
                return result

            command_result = str(
                updated.get('alignment_last_command_result', '')
            )
            if not command_result.startswith('APPLIED_STEP'):
                result['message'] = command_result or (
                    'Fuser rejected gradual alignment step.'
                )
                return result

            result['applied_steps'] += 1
            self.sleep_interruptibly(self.alignment_evaluation_wait)

            evaluated = self.mapping_source_for_robot(robot)
            if evaluated is None:
                result['message'] = (
                    'Mapping status unavailable after alignment step.'
                )
                return result

            new_baseline = float(
                evaluated.get('alignment_baseline_score', -1.0)
            )
            if (
                new_baseline
                + self.alignment_rollback_tolerance
                < previous_candidate_score
            ):
                self.publish_alignment_command(
                    command='rollback_last',
                    robot=robot,
                )
                result['rolled_back'] = True
                result['message'] = (
                    'Alignment step rolled back because the new baseline '
                    'score degraded.'
                )
                return result

        result['message'] = (
            'Maximum guarded alignment steps reached.'
        )
        return result

    def alignment_eligibility(
        self,
        source: Dict[str, Any],
    ) -> Optional[str]:
        if not bool(source.get('alignment_stable_candidate', False)):
            return 'No stable alignment candidate; correction skipped.'

        overlap = int(source.get('alignment_overlap_samples', 0))
        candidate_score = float(
            source.get('alignment_candidate_score', -1.0)
        )
        improvement = float(
            source.get('alignment_score_improvement', 0.0)
        )
        agreement = int(
            source.get('alignment_agreement_count', 0)
        )

        if overlap < self.alignment_min_overlap:
            return 'Insufficient map overlap; correction skipped.'
        if candidate_score < self.alignment_min_score:
            return 'Candidate score below safety threshold.'
        if improvement < self.alignment_min_improvement:
            return 'Candidate improvement below safety threshold.'
        if agreement < self.alignment_min_agreement:
            return 'Candidate agreement count below safety threshold.'

        dx = float(source.get('alignment_candidate_dx_m', 0.0))
        dy = float(source.get('alignment_candidate_dy_m', 0.0))
        yaw = float(
            source.get('alignment_candidate_yaw_rad', 0.0)
        )

        translation_limit = max(
            0.0,
            self.alignment_max_translation
            - self.alignment_boundary_margin,
        )
        yaw_limit = max(
            0.0,
            self.alignment_max_yaw
            - self.alignment_boundary_margin_yaw,
        )

        if (
            abs(dx) >= translation_limit
            or abs(dy) >= translation_limit
            or abs(yaw) >= yaw_limit
        ):
            return (
                'Candidate lies on/near the bounded search edge; '
                'correction skipped.'
            )

        return None

    def mapping_source_for_robot(
        self,
        robot: str,
    ) -> Optional[Dict[str, Any]]:
        with self.lock:
            status = dict(self.mapping_status)

        sources = status.get('sources', {}) or {}
        for source in sources.values():
            if source.get('robot') == robot:
                return dict(source)
        return None

    def publish_alignment_command(
        self,
        command: str,
        robot: str,
    ) -> None:
        message = String()
        message.data = json.dumps(
            {
                'command': command,
                'robot': robot,
                'requester': 'post_exploration_manager',
            },
            sort_keys=True,
        )
        self.alignment_control_pub.publish(message)

    def wait_for_alignment_application(
        self,
        robot: str,
        previous_count: int,
        timeout: float,
    ) -> Optional[Dict[str, Any]]:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            self.raise_if_cancel_requested()
            source = self.mapping_source_for_robot(robot)
            if source is not None:
                count = int(
                    source.get('alignment_application_count', 0)
                )
                command_result = str(
                    source.get('alignment_last_command_result', '')
                )
                if (
                    count > previous_count
                    or command_result.startswith('REJECTED')
                    or command_result.startswith('ROLLED_BACK')
                ):
                    return source
            time.sleep(self.poll_period)
        return None

    def return_and_dock_all(self) -> None:
        """
        Send DockAgent goals to every configured robot simultaneously.

        A short server and goal-request handshake timeout is retained so
        a missing DockAgent action server can be reported.

        After a docking goal is accepted, there is no elapsed-time
        deadline. An accepted docking action will not be canceled after
        240, 300, 600, or any other number of seconds.
        """

        with self.lock:
            self.docking_started = True
            self.docking_completed = False
            self.dock_results = {}
            self.dock_feedback_by_robot = {}
            self._last_dock_feedback_publish_time = 0.0

        # This checks only whether the action server is available.
        # It is not a timeout on the robot's return-home journey.
        if not self.dock_client.wait_for_server(
            timeout_sec=self.action_server_timeout
        ):
            raise RuntimeError(
                f'DockAgent server unavailable: '
                f'{self.dock_action_name}'
            )

        robots: List[str] = []

        for robot in self.dock_sequence:
            if robot not in self.robot_index:
                raise RuntimeError(
                    f'Dock sequence contains unknown robot: '
                    f'{robot}'
                )

            robots.append(robot)

        self.current_action_robot = 'ALL_ROBOTS'
        self.current_dock_feedback = (
            'SENDING_SIMULTANEOUS_DOCK_GOALS'
        )

        self.set_state(
            'RETURNING_HOME',
            (
                'Sending simultaneous docking goals to: '
                + ', '.join(robots)
                + '. Accepted goals have no elapsed-time timeout.'
            ),
        )

        # Send every docking goal before waiting for any individual robot
        # to finish.
        send_futures: Dict[str, Any] = {}

        for robot in robots:
            goal = DockAgent.Goal()
            goal.agent_id = robot

            try:
                send_futures[robot] = (
                    self.dock_client.send_goal_async(
                        goal,
                        feedback_callback=(
                            lambda feedback,
                            current_robot=robot:
                            self.dock_feedback_callback(
                                current_robot,
                                feedback,
                            )
                        ),
                    )
                )

            except Exception as error:
                self.dock_results[robot] = {
                    'success': False,
                    'message': (
                        f'Could not send dock goal: {error}'
                    ),
                }

        accepted_goals: Dict[
            str,
            Tuple[Any, Any],
        ] = {}

        # Retain only the short goal-request handshake timeout.
        # This does not limit how long an accepted robot may travel.
        for robot, send_future in send_futures.items():

            if not self.wait_future(
                send_future,
                self.action_server_timeout,
                interrupt_on_cancel=False,
            ):
                self.dock_results[robot] = {
                    'success': False,
                    'message': (
                        'Dock goal request handshake timed out.'
                    ),
                }
                continue

            try:
                goal_handle = send_future.result()

            except Exception as error:
                self.dock_results[robot] = {
                    'success': False,
                    'message': (
                        f'Dock goal request failed: {error}'
                    ),
                }
                continue

            if (
                goal_handle is None
                or not goal_handle.accepted
            ):
                self.dock_results[robot] = {
                    'success': False,
                    'message': 'Dock goal was rejected.',
                }
                continue

            accepted_goals[robot] = (
                goal_handle,
                goal_handle.get_result_async(),
            )

        pending = dict(accepted_goals)
        last_waiting_report = 0.0

        # There is deliberately no result deadline here.
        #
        # Do not add:
        #
        #   result_deadline = (
        #       time.monotonic() + an_absolute_result_deadline
        #   )
        #
        # Accepted docking goals continue until they return an actual
        # terminal action result or ROS is shut down.
        while rclpy.ok() and pending:

            for robot in list(pending):
                _goal_handle, result_future = (
                    pending[robot]
                )

                if not result_future.done():
                    continue

                try:
                    wrapped = result_future.result()

                    success = bool(
                        wrapped is not None
                        and int(wrapped.status)
                        == self.TERMINAL_SUCCESS
                        and bool(
                            wrapped.result.success
                        )
                    )

                    message = (
                        str(wrapped.result.message)
                        if wrapped is not None
                        else 'Dock result unavailable.'
                    )

                except Exception as error:
                    success = False
                    message = (
                        f'Dock result failed: {error}'
                    )

                self.dock_results[robot] = {
                    'success': success,
                    'message': message,
                }

                pending.pop(robot, None)

                if success:
                    self.get_logger().warning(
                        f'Simultaneous docking succeeded '
                        f'for {robot}: {message}'
                    )

                else:
                    self.get_logger().error(
                        f'Simultaneous docking failed '
                        f'for {robot}: {message}'
                    )

            now = time.monotonic()

            if (
                pending
                and now - last_waiting_report >= 2.0
            ):
                self.set_state(
                    'DOCKING',
                    (
                        'Simultaneous docking remains active; '
                        'waiting for: '
                        + ', '.join(sorted(pending))
                        + '. No elapsed-time cancellation '
                        'is active.'
                    ),
                )

                last_waiting_report = now

            if pending:
                time.sleep(self.poll_period)

        # Pending goals can remain here only when ROS is shutting down.
        # This is not an elapsed-time docking failure.
        if pending:
            for robot in pending:
                self.dock_results[robot] = {
                    'success': False,
                    'message': (
                        'ROS shutdown occurred before a '
                        'terminal dock result was received.'
                    ),
                }

        # Robots whose goal requests were rejected or failed are already
        # present in dock_results. Add a defensive result for any missing
        # robot.
        for robot in robots:
            if robot not in self.dock_results:
                self.dock_results[robot] = {
                    'success': False,
                    'message': (
                        'No terminal dock result was received.'
                    ),
                }

        failed = [
            robot
            for robot in robots
            if not bool(
                self.dock_results.get(
                    robot,
                    {},
                ).get(
                    'success',
                    False,
                )
            )
        ]

        self.current_action_robot = None
        self.current_dock_feedback = None

        with self.lock:
            self.docking_completed = not failed

        if failed:
            detail_parts: List[str] = []

            for robot in failed:
                robot_message = (
                    self.dock_results[robot].get(
                        'message',
                        'failed',
                    )
                )

                detail_parts.append(
                    f'{robot}: {robot_message}'
                )

            raise RuntimeError(
                'Concurrent docking failed for: '
                + ', '.join(failed)
                + '. '
                + '; '.join(detail_parts)
            )

        self.set_state(
            'DOCKING',
            (
                'All robots passed simultaneous '
                'docking verification.'
            ),
        )

    def dock_feedback_callback(
        self,
        robot: str,
        feedback_message: Any,
    ) -> None:
        """Combine feedback from all simultaneously docking robots."""

        try:
            state = str(
                feedback_message.feedback.state
            )

            distance = float(
                feedback_message.feedback.distance_remaining
            )

        except Exception:
            return

        precision_states = {
            'SETTLING_AT_DOCK',
            'CORRECTING_DOCK_POSE',
            'VERIFYING_DOCK',
            'DOCKED',
        }

        now = time.monotonic()

        with self.lock:
            previous = (
                self.dock_feedback_by_robot.get(
                    robot,
                    {},
                )
            )

            previous_state = previous.get('state')

            self.dock_feedback_by_robot[robot] = {
                'state': state,
                'distance': distance,
            }

            summary_parts: List[str] = []
            any_precision = False

            for name in self.dock_sequence:
                feedback = (
                    self.dock_feedback_by_robot.get(
                        name
                    )
                )

                if feedback is None:
                    continue

                feedback_state = str(
                    feedback['state']
                )

                feedback_distance = float(
                    feedback['distance']
                )

                if feedback_state in precision_states:
                    any_precision = True

                summary_parts.append(
                    f'{name}={feedback_state}'
                    f'({feedback_distance:.2f}m)'
                )

            summary = ', '.join(summary_parts)

            publish_due_to_state_change = (
                previous_state != state
            )

            publish_due_to_time = (
                now
                - self._last_dock_feedback_publish_time
                >= 1.0
            )

            should_publish = bool(summary) and (
                publish_due_to_state_change
                or publish_due_to_time
            )

            if should_publish:
                self._last_dock_feedback_publish_time = (
                    now
                )

            self.current_action_robot = 'ALL_ROBOTS'
            self.current_dock_feedback = (
                summary or state
            )

        if not should_publish:
            return

        self.set_state(
            (
                'DOCKING'
                if any_precision
                else 'RETURNING_HOME'
            ),
            'Simultaneous docking: ' + summary,
        )

    def count_desk_unknown_cells(self) -> Optional[int]:
        with self.lock:
            message = self.latest_maps.get('global')
        if message is None:
            return None

        width = int(message.info.width)
        height = int(message.info.height)
        resolution = float(message.info.resolution)
        origin_x = float(message.info.origin.position.x)
        origin_y = float(message.info.origin.position.y)

        if (
            width <= 0
            or height <= 0
            or resolution <= 0.0
            or len(message.data) != width * height
        ):
            return None

        center_x, center_y = self.desk_center
        radius_squared = self.desk_check_radius ** 2
        unknown = 0

        for row in range(height):
            y = origin_y + (row + 0.5) * resolution
            if abs(y - center_y) > self.desk_check_radius:
                continue
            for column in range(width):
                x = origin_x + (column + 0.5) * resolution
                if (
                    (x - center_x) ** 2
                    + (y - center_y) ** 2
                    > radius_squared
                ):
                    continue
                index = row * width + column
                if int(message.data[index]) < 0:
                    unknown += 1

        return unknown

    def save_maps_and_status(
        self,
        suffix: str,
        allow_missing: bool,
    ) -> Optional[str]:
        canceled_save = suffix.startswith('canceled')
        self.set_state(
            'SAVE_PARTIAL_MAP' if canceled_save else 'SAVE_FINAL_MAP',
            (
                'Saving the partial fused and local occupancy maps after '
                'SLAM cancellation.'
                if canceled_save
                else 'Saving the final fused and local occupancy maps.'
            ),
        )

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        directory = (
            Path(self.map_output_root)
            / f'bookstore_mission_{timestamp}_{suffix}'
        )
        directory.mkdir(parents=True, exist_ok=True)

        with self.lock:
            maps = dict(
                self.frozen_map_snapshots
                if self.map_freeze_confirmed
                else self.latest_maps
            )

        required = ['global']
        if self.save_local_maps:
            required.extend(self.robot_names)

        missing = [
            key
            for key in required
            if key not in maps
        ]
        if missing and not allow_missing:
            self.get_logger().error(
                f'Cannot save maps; missing latest maps for {missing}.'
            )
            return None

        names = {'global': 'bookstore_global_map'}
        for index, robot in enumerate(self.robot_names, start=1):
            names[robot] = f'robot_{index}_local_map'

        saved: Dict[str, str] = {}
        for key in required:
            message = maps.get(key)
            if message is None:
                continue
            base = directory / names[key]
            self.write_map(message, base)
            saved[key] = str(base.with_suffix('.yaml'))

        status_payload = {
            'state': self.state,
            'state_detail': self.state_detail,
            'mission_mode': self.mission_mode,
            'cancel_requested': self.cancel_requested,
            'cancel_reason': self.cancel_reason,
            'cancel_requested_at': self.cancel_requested_at,
            'alignment_skipped_due_to_cancel': (
                self.mission_mode == 'CANCEL'
            ),
            'desk_scan_robot': self.desk_scan_robot,
            'desk_unknown_before': self.desk_unknown_before,
            'desk_unknown_after': self.desk_unknown_after,
            'alignment_results': self.alignment_results,
            'dock_results': self.dock_results,
            'map_freeze_requested': self.map_freeze_requested,
            'map_freeze_confirmed': self.map_freeze_confirmed,
            'map_freeze_reason': self.map_freeze_reason,
            'map_freeze_sequence': self.map_freeze_sequence,
            'map_frozen_at': self.map_frozen_at,
            'saved_from_frozen_snapshot': (
                self.map_freeze_confirmed
            ),
            'saved_maps': saved,
            'coordinator_status': self.coordinator_status,
            'global_mapping_status': self.mapping_status,
            'created_at': datetime.now().isoformat(),
        }

        status_path = directory / 'mission_status.json'
        status_path.write_text(
            json.dumps(status_payload, indent=2, sort_keys=True),
            encoding='utf-8',
        )

        self.final_map_directory = str(directory)
        self.get_logger().warning(
            f'Automatic final map save complete: {directory}'
        )
        return str(directory)

    def write_map(
        self,
        message: OccupancyGrid,
        base_path: Path,
    ) -> None:
        width = int(message.info.width)
        height = int(message.info.height)
        if (
            width <= 0
            or height <= 0
            or len(message.data) != width * height
        ):
            raise RuntimeError(
                f'Invalid OccupancyGrid for {base_path.name}'
            )

        pgm_path = base_path.with_suffix('.pgm')
        yaml_path = base_path.with_suffix('.yaml')

        pixels = bytearray(width * height)
        target = 0

        # PGM rows are written from top to bottom; OccupancyGrid rows start
        # at the map origin (bottom-left), so reverse the row order.
        for output_row in range(height):
            source_row = height - 1 - output_row
            for column in range(width):
                value = int(
                    message.data[source_row * width + column]
                )
                if value < 0:
                    pixel = 205
                elif value >= self.occupied_threshold:
                    pixel = 0
                elif value <= self.free_threshold:
                    pixel = 254
                else:
                    pixel = 205
                pixels[target] = pixel
                target += 1

        with pgm_path.open('wb') as stream:
            stream.write(
                f'P5\n# Omokai final occupancy map\n'
                f'{width} {height}\n255\n'.encode('ascii')
            )
            stream.write(pixels)

        origin = message.info.origin
        yaw = self.yaw_from_quaternion(
            origin.orientation.x,
            origin.orientation.y,
            origin.orientation.z,
            origin.orientation.w,
        )

        yaml_text = (
            f'image: {pgm_path.name}\n'
            f'mode: trinary\n'
            f'resolution: {float(message.info.resolution):.9f}\n'
            f'origin: [{origin.position.x:.9f}, '
            f'{origin.position.y:.9f}, {yaw:.9f}]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n'
        )
        yaml_path.write_text(yaml_text, encoding='utf-8')

    def build_pose(
        self,
        x: float,
        y: float,
        yaw: float,
    ) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self.map_frame
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def wait_future(
        self,
        future: Any,
        timeout: float,
        interrupt_on_cancel: bool = True,
    ) -> bool:
        deadline = time.monotonic() + timeout
        while (
            rclpy.ok()
            and not self.stop_event.is_set()
            and time.monotonic() < deadline
        ):
            if future.done():
                return True
            if interrupt_on_cancel:
                self.raise_if_cancel_requested()
            time.sleep(self.poll_period)
        return future.done()

    @staticmethod
    def yaw_from_quaternion(
        x: float,
        y: float,
        z: float,
        w: float,
    ) -> float:
        return math.atan2(
            2.0 * (w * z + x * y),
            1.0 - 2.0 * (y * y + z * z),
        )

    def destroy_node(self) -> bool:
        self.stop_event.set()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PostExplorationManager()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
