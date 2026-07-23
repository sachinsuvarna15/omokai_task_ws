#!/usr/bin/env python3

import copy
import math
import threading
from pathlib import Path
import time
from typing import Dict, Optional, Set, Tuple

import rclpy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import (
    ComputePathToPose,
    NavigateToPose,
    Spin,
)
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path as NavPath

from rclpy.action import (
    ActionClient,
    ActionServer,
    CancelResponse,
    GoalResponse,
)
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.task import Future

from std_msgs.msg import Bool, String


ROBOT_ROUTE_PREFIX = '__omokai_selected_robot__:'


class MultiRobotNav2GoalRouter(Node):
    """Route RViz Nav2 goals independently to three robot action servers.

    A new goal for a robot replaces that robot's previous goal. Goals belonging
    to the other robots are untouched and continue in parallel.

    During GT localization recovery, the current front goal stays alive. The
    backend Nav2 goal is resent after that robot reports localization-ready.

    Replacement backends are started only after the previous backend is fully
    terminal. Canceled robots remain hard-stopped until a new goal is accepted,
    and normal open-space failures receive bounded fresh-plan retries.
    """

    def __init__(self) -> None:
        super().__init__('multi_robot_nav2_goal_router')

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        # RECOVERY_RESUME_FRESH_PLAN_BT
        self.recovery_resume_bt_xml = str(
            Path.home()
            / 'omokai_ws'
            / 'src'
            / 'omokai_navigation'
            / 'behavior_trees'
            / 'robot_recovery_resume_fresh_plan.xml'
        )

        if not Path(self.recovery_resume_bt_xml).is_file():
            raise RuntimeError(
                'Recovery-resume behavior tree is missing: '
                f'{self.recovery_resume_bt_xml}'
            )

        self.declare_parameter(
            'robot_ids',
            ['robot_1', 'robot_2', 'robot_3'],
        )
        self.declare_parameter(
            'navigate_actions',
            [
                '/robot_1/navigate_to_pose',
                '/omokai_tb3_rgbd1/navigate_to_pose',
                '/omokai_tb3_rgbd2/navigate_to_pose',
            ],
        )
        self.declare_parameter('default_robot', 'robot_1')
        # CPU_OPT_PHASE1_FEEDBACK_THROTTLE
        self.declare_parameter('feedback_forward_rate_hz', 5.0)

        # CPU_PHASE3_OPTIONAL_BACKEND_FEEDBACK
        self.declare_parameter('receive_backend_feedback', False)

        # AUTOMATIC_SAFE_SHELF_ESCAPE
        self.declare_parameter('auto_shelf_escape_enabled', True)
        self.declare_parameter('auto_shelf_escape_max_attempts', 1)
        self.declare_parameter(
            'auto_shelf_escape_timeout_wall_sec',
            20.0,
        )
        self.declare_parameter(
            'auto_shelf_escape_clear_timeout_wall_sec',
            2.0,
        )

        # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
        self.declare_parameter(
            'auto_shelf_escape_plan_timeout_wall_sec',
            6.0,
        )
        # PATH_HEADING_SPIN_WITHOUT_TIMEOUT
        # The Spin action ends only when the requested path-heading rotation
        # succeeds, collision checking rejects it, localization/TF fails, or
        # the selected robot is explicitly canceled/replaced. There is no
        # simulation-time or wall-time limit for the active spin.
        self.declare_parameter(
            'auto_shelf_escape_path_heading_lookahead_m',
            0.35,
        )
        self.declare_parameter(
            'auto_shelf_escape_spin_yaw_tolerance_rad',
            0.12,
        )
        self.declare_parameter(
            'auto_shelf_escape_pose_freshness_wall_sec',
            2.0,
        )
        self.declare_parameter(
            'auto_shelf_escape_planner_id',
            'GridBased',
        )

        # STORED_CURRENT_GOAL_PATH_FIRST
        # Keep the complete raw and smoothed paths for the exact active goal.
        # After a bounded reverse, use this path geometry first to determine
        # a non-random forward heading. Fresh planning is only the fallback
        # when the stored path cannot be used or its collision-checked Spin
        # fails.
        self.declare_parameter(
            'auto_shelf_escape_stored_path_goal_tolerance_m',
            0.75,
        )
        self.declare_parameter(
            'auto_shelf_escape_stored_path_max_distance_m',
            1.25,
        )

        # NORMAL_INITIAL_PLAN_ABORT_RETRY
        # A newly accepted goal may abort almost immediately because the
        # start/goal cell or costmap is temporarily stale. Do not classify
        # that first pathless abort as a shelf trap. Clear costmaps and retry
        # a bounded number of times before considering the shelf escape.
        self.declare_parameter(
            'normal_initial_plan_abort_max_retries',
            2,
        )
        self.declare_parameter(
            'normal_initial_plan_abort_window_wall_sec',
            2.0,
        )
        self.declare_parameter(
            'normal_initial_plan_abort_retry_delay_wall_sec',
            0.60,
        )

        # SEAMLESS_REPLACEMENT_AND_OPEN_SPACE_RETRY
        # Wait for the previous backend action to become terminal before the
        # replacement backend is sent. This prevents the previous BT halt from
        # canceling the newly accepted backend goal.
        self.declare_parameter(
            'replacement_cancel_timeout_wall_sec',
            3.0,
        )
        # A real controller/planner abort in open space gets bounded fresh-plan
        # retries instead of becoming ABORTED after the first failure.
        self.declare_parameter(
            'normal_navigation_abort_max_retries',
            3,
        )
        self.declare_parameter(
            'normal_navigation_abort_retry_delay_wall_sec',
            0.75,
        )

        robot_ids = [
            str(value).strip()
            for value in self.get_parameter('robot_ids').value
        ]
        action_names = [
            str(value).strip()
            for value in self.get_parameter('navigate_actions').value
        ]
        self.feedback_forward_rate_hz = max(
            1.0,
            float(self.get_parameter('feedback_forward_rate_hz').value),
        )

        # CPU_PHASE3_OPTIONAL_BACKEND_FEEDBACK
        self.receive_backend_feedback = bool(
            self.get_parameter('receive_backend_feedback').value
        )

        # AUTOMATIC_SAFE_SHELF_ESCAPE
        self.auto_shelf_escape_enabled = bool(
            self.get_parameter('auto_shelf_escape_enabled').value
        )
        self.auto_shelf_escape_max_attempts = max(
            0,
            int(
                self.get_parameter(
                    'auto_shelf_escape_max_attempts'
                ).value
            ),
        )
        self.auto_shelf_escape_timeout_wall_sec = max(
            2.0,
            float(
                self.get_parameter(
                    'auto_shelf_escape_timeout_wall_sec'
                ).value
            ),
        )
        self.auto_shelf_escape_clear_timeout_wall_sec = max(
            0.25,
            float(
                self.get_parameter(
                    'auto_shelf_escape_clear_timeout_wall_sec'
                ).value
            ),
        )

        # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
        self.auto_shelf_escape_plan_timeout_wall_sec = max(
            1.0,
            float(
                self.get_parameter(
                    'auto_shelf_escape_plan_timeout_wall_sec'
                ).value
            ),
        )
        self.auto_shelf_escape_path_heading_lookahead_m = max(
            0.10,
            float(
                self.get_parameter(
                    'auto_shelf_escape_path_heading_lookahead_m'
                ).value
            ),
        )
        self.auto_shelf_escape_spin_yaw_tolerance_rad = max(
            0.03,
            float(
                self.get_parameter(
                    'auto_shelf_escape_spin_yaw_tolerance_rad'
                ).value
            ),
        )
        self.auto_shelf_escape_pose_freshness_wall_sec = max(
            0.25,
            float(
                self.get_parameter(
                    'auto_shelf_escape_pose_freshness_wall_sec'
                ).value
            ),
        )
        self.auto_shelf_escape_planner_id = str(
            self.get_parameter('auto_shelf_escape_planner_id').value
        ).strip() or 'GridBased'
        self.auto_shelf_escape_stored_path_goal_tolerance_m = max(
            0.05,
            float(
                self.get_parameter(
                    'auto_shelf_escape_stored_path_goal_tolerance_m'
                ).value
            ),
        )
        self.auto_shelf_escape_stored_path_max_distance_m = max(
            0.10,
            float(
                self.get_parameter(
                    'auto_shelf_escape_stored_path_max_distance_m'
                ).value
            ),
        )

        self.normal_initial_plan_abort_max_retries = max(
            0,
            int(
                self.get_parameter(
                    'normal_initial_plan_abort_max_retries'
                ).value
            ),
        )
        self.normal_initial_plan_abort_window_wall_sec = max(
            0.25,
            float(
                self.get_parameter(
                    'normal_initial_plan_abort_window_wall_sec'
                ).value
            ),
        )
        self.normal_initial_plan_abort_retry_delay_wall_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'normal_initial_plan_abort_retry_delay_wall_sec'
                ).value
            ),
        )

        self.replacement_cancel_timeout_wall_sec = max(
            0.50,
            float(
                self.get_parameter(
                    'replacement_cancel_timeout_wall_sec'
                ).value
            ),
        )
        self.normal_navigation_abort_max_retries = max(
            0,
            int(
                self.get_parameter(
                    'normal_navigation_abort_max_retries'
                ).value
            ),
        )
        self.normal_navigation_abort_retry_delay_wall_sec = max(
            0.0,
            float(
                self.get_parameter(
                    'normal_navigation_abort_retry_delay_wall_sec'
                ).value
            ),
        )

        if not robot_ids:
            raise RuntimeError('At least one robot must be configured.')
        if len(robot_ids) != len(action_names):
            raise RuntimeError(
                'robot_ids and navigate_actions must have the same length.'
            )

        self.robot_actions: Dict[str, str] = dict(
            zip(robot_ids, action_names)
        )

        self.aliases = {
            'robot_1': 'robot_1',
            'omokai_tb3_rgbd': 'robot_1',
            'robot_2': 'robot_2',
            'omokai_tb3_rgbd1': 'robot_2',
            'robot_3': 'robot_3',
            'omokai_tb3_rgbd2': 'robot_3',
        }

        requested_default = str(
            self.get_parameter('default_robot').value
        ).strip()
        self.selected_robot = self.canonical_robot(requested_default)

        if self.selected_robot not in self.robot_actions:
            raise RuntimeError(
                f'Invalid or unconfigured default_robot: {requested_default}'
            )

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.selected_robot_publisher = self.create_publisher(
            String,
            '/omokai/navigation/active_robot',
            retained_qos,
        )
        self.active_robots_publisher = self.create_publisher(
            String,
            '/omokai/navigation/active_robots',
            retained_qos,
        )
        self.status_publisher = self.create_publisher(
            String,
            '/omokai/navigation/status',
            retained_qos,
        )
        self.robot_statuses_publisher = self.create_publisher(
            String,
            '/omokai/navigation/robot_statuses',
            retained_qos,
        )
        self.robot_status_publishers = {
            robot_id: self.create_publisher(
                String,
                f'/omokai/navigation/{robot_id}/status',
                retained_qos,
            )
            for robot_id in self.robot_actions
        }

        self.selection_subscription = self.create_subscription(
            String,
            '/omokai/navigation/selected_robot',
            self.selection_callback,
            retained_qos,
            callback_group=self.callback_group,
        )
        self.cancel_subscription = self.create_subscription(
            String,
            '/omokai/navigation/cancel_request',
            self.cancel_request_callback,
            10,
            callback_group=self.callback_group,
        )

        # USER_NAV_PAUSE_RESUME_V2
        self.pause_subscription = self.create_subscription(
            String,
            '/omokai/navigation/pause_request',
            self.pause_request_callback,
            10,
            callback_group=self.callback_group,
        )

        self.resume_subscription = self.create_subscription(
            String,
            '/omokai/navigation/resume_request',
            self.resume_request_callback,
            10,
            callback_group=self.callback_group,
        )

        # SYNCHRONIZED_RECOVERY_COHORT_BARRIER
        self.group_recovery_trigger_subscription = self.create_subscription(
            String,
            '/omokai/localization/group_recovery_trigger',
            self.group_recovery_trigger_callback,
            10,
            callback_group=self.callback_group,
        )

        localization_ready_topics = {
            'robot_1': '/omokai/robot_1/localization/ready',
            'robot_2': '/omokai/robot_2/localization/ready',
            'robot_3': '/omokai/robot_3/localization/ready',
        }
        localization_state_topics = {
            'robot_1': '/omokai/robot_1/localization/state',
            'robot_2': '/omokai/robot_2/localization/state',
            'robot_3': '/omokai/robot_3/localization/state',
        }

        self.localization_ready: Dict[str, bool] = {
            robot_id: True for robot_id in self.robot_actions
        }
        self.localization_state: Dict[str, str] = {
            robot_id: 'UNKNOWN' for robot_id in self.robot_actions
        }
        self.localization_subscriptions = []

        for robot_id in self.robot_actions:
            self.localization_subscriptions.append(
                self.create_subscription(
                    Bool,
                    localization_ready_topics[robot_id],
                    lambda message, rid=robot_id:
                    self.localization_ready_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                )
            )
            self.localization_subscriptions.append(
                self.create_subscription(
                    String,
                    localization_state_topics[robot_id],
                    lambda message, rid=robot_id:
                    self.localization_state_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                )
            )

        # UNIVERSAL_PHYSICAL_RECOVERY_RESUME_V1
        # Physical recovery is independent of mission source. The exact
        # front NavigateToPose action remains alive while only the backend
        # Nav2 action is canceled and later resent.
        physical_stability_ready_topics = {
            'robot_1':
                '/omokai/robot_1/physical_stability/ready',
            'robot_2':
                '/omokai/robot_2/physical_stability/ready',
            'robot_3':
                '/omokai/robot_3/physical_stability/ready',
        }

        self.physical_stability_ready = {
            robot_id: False
            for robot_id in self.robot_actions
        }

        self.physical_stability_subscriptions = []

        for robot_id in self.robot_actions:
            self.physical_stability_subscriptions.append(
                self.create_subscription(
                    Bool,
                    physical_stability_ready_topics[robot_id],
                    lambda message, rid=robot_id:
                    self.physical_stability_ready_callback(
                        rid,
                        message,
                    ),
                    retained_qos,
                    callback_group=self.callback_group,
                )
            )

        # AUTOMATIC_SAFE_SHELF_ESCAPE
        shelf_escape_status_topics = {
            'robot_1': '/omokai/robot_1/shelf_escape/status',
            'robot_2': '/omokai/robot_2/shelf_escape/status',
            'robot_3': '/omokai/robot_3/shelf_escape/status',
        }
        local_costmap_clear_services = {
            'robot_1':
                '/robot_1/local_costmap/clear_entirely_local_costmap',
            'robot_2':
                '/omokai_tb3_rgbd1/local_costmap/'
                'clear_entirely_local_costmap',
            'robot_3':
                '/omokai_tb3_rgbd2/local_costmap/'
                'clear_entirely_local_costmap',
        }
        global_costmap_clear_services = {
            'robot_1':
                '/robot_1/global_costmap/clear_entirely_global_costmap',
            'robot_2':
                '/omokai_tb3_rgbd1/global_costmap/'
                'clear_entirely_global_costmap',
            'robot_3':
                '/omokai_tb3_rgbd2/global_costmap/'
                'clear_entirely_global_costmap',
        }

        # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
        compute_path_actions = {
            'robot_1': '/robot_1/compute_path_to_pose',
            'robot_2': '/omokai_tb3_rgbd1/compute_path_to_pose',
            'robot_3': '/omokai_tb3_rgbd2/compute_path_to_pose',
        }
        spin_actions = {
            'robot_1': '/robot_1/spin',
            'robot_2': '/omokai_tb3_rgbd1/spin',
            'robot_3': '/omokai_tb3_rgbd2/spin',
        }
        amcl_pose_topics = {
            'robot_1': '/robot_1/amcl_pose',
            'robot_2': '/omokai_tb3_rgbd1/amcl_pose',
            'robot_3': '/omokai_tb3_rgbd2/amcl_pose',
        }
        raw_plan_topics = {
            'robot_1': '/robot_1/plan',
            'robot_2': '/omokai_tb3_rgbd1/plan',
            'robot_3': '/omokai_tb3_rgbd2/plan',
        }
        smoothed_plan_topics = {
            'robot_1': '/robot_1/plan_smoothed',
            'robot_2': '/omokai_tb3_rgbd1/plan_smoothed',
            'robot_3': '/omokai_tb3_rgbd2/plan_smoothed',
        }

        self.shelf_escape_status: Dict[str, str] = {
            robot_id: 'IDLE'
            for robot_id in self.robot_actions
        }
        self.shelf_escape_subscriptions = []

        for robot_id in self.robot_actions:
            self.shelf_escape_subscriptions.append(
                self.create_subscription(
                    String,
                    shelf_escape_status_topics[robot_id],
                    lambda message, rid=robot_id:
                    self.shelf_escape_status_callback(rid, message),
                    retained_qos,
                    callback_group=self.callback_group,
                )
            )

        self.local_costmap_clear_clients = {
            robot_id: self.create_client(
                ClearEntireCostmap,
                local_costmap_clear_services[robot_id],
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_actions
        }
        self.global_costmap_clear_clients = {
            robot_id: self.create_client(
                ClearEntireCostmap,
                global_costmap_clear_services[robot_id],
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_actions
        }

        self.action_clients = {
            robot_id: ActionClient(
                self,
                NavigateToPose,
                action_name,
                callback_group=self.callback_group,
            )
            for robot_id, action_name in self.robot_actions.items()
        }

        # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
        self.compute_path_clients = {
            robot_id: ActionClient(
                self,
                ComputePathToPose,
                compute_path_actions[robot_id],
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_actions
        }
        self.spin_clients = {
            robot_id: ActionClient(
                self,
                Spin,
                spin_actions[robot_id],
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_actions
        }
        self.latest_amcl_pose = {
            robot_id: None for robot_id in self.robot_actions
        }
        self.latest_amcl_pose_wall = {
            robot_id: None for robot_id in self.robot_actions
        }
        self.amcl_pose_subscriptions = [
            self.create_subscription(
                PoseWithCovarianceStamped,
                amcl_pose_topics[robot_id],
                lambda message, rid=robot_id:
                self.amcl_pose_callback(rid, message),
                10,
                callback_group=self.callback_group,
            )
            for robot_id in self.robot_actions
        ]

        # Store both path variants for the exact active goal. The smoothed
        # path is preferred only when it was actually published; otherwise
        # the raw planner path remains available.
        self.plan_subscriptions = []
        for robot_id in self.robot_actions:
            self.plan_subscriptions.append(
                self.create_subscription(
                    NavPath,
                    raw_plan_topics[robot_id],
                    lambda message, rid=robot_id:
                    self.current_goal_path_callback(
                        rid,
                        'raw',
                        message,
                    ),
                    10,
                    callback_group=self.callback_group,
                )
            )
            self.plan_subscriptions.append(
                self.create_subscription(
                    NavPath,
                    smoothed_plan_topics[robot_id],
                    lambda message, rid=robot_id:
                    self.current_goal_path_callback(
                        rid,
                        'smoothed',
                        message,
                    ),
                    10,
                    callback_group=self.callback_group,
                )
            )

        self.reserved_robots: Set[str] = set()
        self.cancel_pending_robots: Set[str] = set()
        self.pause_pending_robots: Set[str] = set()
        self.active_goals: Dict[str, dict] = {}
        self.goal_generation: Dict[str, int] = {
            robot_id: 0 for robot_id in self.robot_actions
        }
        self.last_feedback_status_ns: Dict[str, int] = {
            robot_id: 0 for robot_id in self.robot_actions
        }
        self.last_feedback_forward_wall: Dict[str, float] = {
            robot_id: 0.0 for robot_id in self.robot_actions
        }
        self.last_published_per_robot_status: Dict[str, str] = {}
        self.last_published_active_robots = ''
        self.last_published_statuses_text = ''
        self.last_published_aggregate_status = ''

        # Robots entering one group GT recovery are held behind one barrier.
        # They may finish scan matching at slightly different callback times,
        # but all preserved goals are released in one reconciliation pass.
        self.recovery_cohort_members: Set[str] = set()
        self.recovery_cohort_candidates: Set[str] = set()
        self.recovery_cohort_started_wall: Optional[float] = None
        self.recovery_cohort_join_deadline_wall: Optional[float] = None
        self.recovery_cohort_join_window_sec = 1.0

        self.robot_status: Dict[str, str] = {
            robot_id: 'IDLE' for robot_id in self.robot_actions
        }
        self.robot_status_detail: Dict[str, str] = {
            robot_id: 'Waiting for a Nav2 goal.'
            for robot_id in self.robot_actions
        }

        # RECOVERY_WAITER_RECONCILIATION_TIMER
        self.recovery_reconcile_timer = self.create_timer(
            0.25,
            self.reconcile_recovery_waiters,
            callback_group=self.callback_group,
        )

        self.action_server = ActionServer(
            self,
            NavigateToPose,
            '/omokai/navigation/navigate_to_pose',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        self.publish_selection()
        self.publish_active_robots()
        self.publish_all_robot_statuses(
            event='STARTED',
            description=(
                'New goals replace the previous goal only for the same robot.'
            ),
        )

        self.get_logger().info(
            'Multi-Robot Nav2 Goal Router started in replace-goal mode.'
        )
        for robot_id, action_name in self.robot_actions.items():
            self.get_logger().info(f'{robot_id} -> {action_name}')

    def canonical_robot(self, requested: str) -> Optional[str]:
        return self.aliases.get(str(requested).strip())

    def robot_from_request(
        self,
        request: NavigateToPose.Goal,
    ) -> Optional[str]:
        metadata = str(request.behavior_tree or '').strip()

        if metadata.startswith(ROBOT_ROUTE_PREFIX):
            requested = metadata[len(ROBOT_ROUTE_PREFIX):].strip()
            return self.canonical_robot(requested)

        with self.lock:
            return self.selected_robot

    @staticmethod
    def backend_behavior_tree(
        request: NavigateToPose.Goal,
    ) -> str:
        behavior_tree = str(request.behavior_tree or '')
        if behavior_tree.startswith(ROBOT_ROUTE_PREFIX):
            return ''
        return behavior_tree

    def state_is_current(self, robot_id: str, state: dict) -> bool:
        with self.lock:
            return self.active_goals.get(robot_id) is state

    def localization_blocks_navigation(self, robot_id: str) -> bool:
        with self.lock:
            localization_ready = self.localization_ready.get(
                robot_id,
                True,
            )
            localization_state = self.localization_state.get(
                robot_id,
                'UNKNOWN',
            )
            physical_ready = self.physical_stability_ready.get(
                robot_id,
                False,
            )

        if not physical_ready:
            return True

        if localization_ready:
            return False

        return localization_state not in {
            'IDLE',
            'UNKNOWN',
            'LOCALIZATION_FAILED',
        }

    # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
    def amcl_pose_callback(
        self,
        robot_id: str,
        message: PoseWithCovarianceStamped,
    ) -> None:
        with self.lock:
            self.latest_amcl_pose[robot_id] = message
            self.latest_amcl_pose_wall[robot_id] = time.monotonic()

    def current_goal_path_callback(
        self,
        robot_id: str,
        path_kind: str,
        message: NavPath,
    ) -> None:
        if len(message.poses) < 2:
            return

        with self.lock:
            state = self.active_goals.get(robot_id)
            if state is None:
                return
            goal_pose = state.get('goal_pose')

        if goal_pose is None:
            return

        path_frame = str(message.header.frame_id or '').strip()
        goal_frame = str(goal_pose.header.frame_id or '').strip()
        if path_frame and goal_frame and path_frame != goal_frame:
            return

        endpoint = message.poses[-1].pose.position
        goal_position = goal_pose.pose.position
        endpoint_error = math.hypot(
            float(endpoint.x) - float(goal_position.x),
            float(endpoint.y) - float(goal_position.y),
        )
        if (
            endpoint_error
            > self.auto_shelf_escape_stored_path_goal_tolerance_m
        ):
            return

        key = (
            'stored_smoothed_path'
            if path_kind == 'smoothed'
            else 'stored_raw_path'
        )
        wall_key = f'{key}_wall'

        with self.lock:
            if self.active_goals.get(robot_id) is not state:
                return
            first_path_of_kind = state.get(key) is None
            state[key] = copy.deepcopy(message)
            state[wall_key] = time.monotonic()

        if first_path_of_kind:
            self.get_logger().info(
                'STORED CURRENT-GOAL PATH | '
                f'robot={robot_id} | source={path_kind} | '
                f'poses={len(message.poses)} | '
                f'endpoint_error={endpoint_error:.3f} m'
            )

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def yaw_from_orientation(orientation) -> float:
        siny_cosp = 2.0 * (
            float(orientation.w) * float(orientation.z)
            + float(orientation.x) * float(orientation.y)
        )
        cosy_cosp = 1.0 - 2.0 * (
            float(orientation.y) * float(orientation.y)
            + float(orientation.z) * float(orientation.z)
        )
        return math.atan2(siny_cosp, cosy_cosp)

    def current_map_pose(
        self,
        robot_id: str,
    ) -> Optional[Tuple[float, float, float]]:
        with self.lock:
            pose = self.latest_amcl_pose.get(robot_id)
            received_wall = self.latest_amcl_pose_wall.get(robot_id)

        if pose is None or received_wall is None:
            return None

        if (
            time.monotonic() - received_wall
            > self.auto_shelf_escape_pose_freshness_wall_sec
        ):
            return None

        position = pose.pose.pose.position
        return (
            float(position.x),
            float(position.y),
            self.yaw_from_orientation(pose.pose.pose.orientation),
        )

    def current_map_yaw(self, robot_id: str) -> Optional[float]:
        current_pose = self.current_map_pose(robot_id)
        if current_pose is None:
            return None
        return current_pose[2]

    def initial_path_heading(self, path: NavPath) -> Optional[float]:
        poses = list(path.poses)
        if len(poses) < 2:
            return None

        start = poses[0].pose.position
        selected = None

        for pose_stamped in poses[1:]:
            position = pose_stamped.pose.position
            distance = math.hypot(
                float(position.x) - float(start.x),
                float(position.y) - float(start.y),
            )
            if distance >= self.auto_shelf_escape_path_heading_lookahead_m:
                selected = position
                break

        if selected is None:
            selected = poses[-1].pose.position

        dx = float(selected.x) - float(start.x)
        dy = float(selected.y) - float(start.y)
        if math.hypot(dx, dy) < 0.05:
            return None

        return math.atan2(dy, dx)

    def stored_path_heading_near_robot(
        self,
        robot_id: str,
        path: NavPath,
    ) -> Tuple[Optional[float], str]:
        current_pose = self.current_map_pose(robot_id)
        if current_pose is None:
            return None, 'no fresh AMCL map-frame pose'

        poses = list(path.poses)
        if len(poses) < 2:
            return None, 'stored path has fewer than two poses'

        path_frame = str(path.header.frame_id or '').strip()
        if path_frame and path_frame != 'map':
            return None, f'stored path frame is {path_frame!r}, not map'

        current_x, current_y, _ = current_pose
        nearest_index = min(
            range(len(poses)),
            key=lambda index: math.hypot(
                float(poses[index].pose.position.x) - current_x,
                float(poses[index].pose.position.y) - current_y,
            ),
        )
        nearest_position = poses[nearest_index].pose.position
        nearest_distance = math.hypot(
            float(nearest_position.x) - current_x,
            float(nearest_position.y) - current_y,
        )

        if (
            nearest_distance
            > self.auto_shelf_escape_stored_path_max_distance_m
        ):
            return (
                None,
                (
                    'stored path is too far from the post-escape pose '
                    f'({nearest_distance:.3f} m > '
                    f'{self.auto_shelf_escape_stored_path_max_distance_m:.3f} m)'
                ),
            )

        target_index = nearest_index
        accumulated = 0.0
        previous = nearest_position
        for index in range(nearest_index + 1, len(poses)):
            position = poses[index].pose.position
            accumulated += math.hypot(
                float(position.x) - float(previous.x),
                float(position.y) - float(previous.y),
            )
            target_index = index
            previous = position
            if (
                accumulated
                >= self.auto_shelf_escape_path_heading_lookahead_m
            ):
                break

        if target_index == nearest_index:
            return None, 'stored path has no forward segment near the robot'

        target_position = poses[target_index].pose.position
        dx = float(target_position.x) - current_x
        dy = float(target_position.y) - current_y

        if math.hypot(dx, dy) < 0.05:
            dx = float(target_position.x) - float(nearest_position.x)
            dy = float(target_position.y) - float(nearest_position.y)

        if math.hypot(dx, dy) < 0.05:
            return None, 'stored path forward heading is degenerate'

        heading = math.atan2(dy, dx)
        detail = (
            f'nearest_index={nearest_index}, target_index={target_index}, '
            f'nearest_distance={nearest_distance:.3f} m, '
            f'lookahead={accumulated:.3f} m'
        )
        return heading, detail

    def preferred_stored_path(
        self,
        robot_id: str,
        state: dict,
    ) -> Tuple[Optional[NavPath], str]:
        del robot_id
        with self.lock:
            smoothed = state.get('stored_smoothed_path')
            smoothed_wall = state.get('stored_smoothed_path_wall')
            raw = state.get('stored_raw_path')
            raw_wall = state.get('stored_raw_path_wall')

        candidates = []
        if smoothed is not None and len(smoothed.poses) >= 2:
            candidates.append((
                float(smoothed_wall or 0.0),
                1,
                smoothed,
                'stored_smoothed_path',
            ))
        if raw is not None and len(raw.poses) >= 2:
            candidates.append((
                float(raw_wall or 0.0),
                0,
                raw,
                'stored_raw_path',
            ))

        if not candidates:
            return None, 'no stored current-goal path'

        # Choose the newest path. If raw and smoothed arrive at the same time,
        # prefer the successfully published smoothed path. This also prevents
        # an older smoothed path from hiding a newer raw replan when smoothing
        # subsequently failed.
        _, _, selected_path, selected_source = max(candidates)
        return copy.deepcopy(selected_path), selected_source

    # CANCEL_HARD_STOP_AND_PATH_HEADING_SPIN
    def escape_state_invalidated(self, state: dict) -> bool:
        with self.lock:
            return bool(
                state.get('user_cancel_requested', False)
                or state.get('superseded', False)
                or state.get('operator_paused', False)
                or state.get(
                    'operator_pause_cancel_expected',
                    False,
                )
            )

    def set_escape_failure(
        self,
        robot_id: str,
        state: dict,
        description: str,
    ) -> None:
        with self.lock:
            state['escape_failure_detail'] = str(description)

        self.set_robot_status(
            robot_id,
            'ESCAPE_BLOCKED',
            str(description),
            state=state,
        )

    async def align_to_path_heading(
        self,
        robot_id: str,
        state: dict,
        path: NavPath,
        path_source: str,
        use_nearest_forward_segment: bool,
    ) -> Tuple[bool, str]:
        if use_nearest_forward_segment:
            target_yaw, heading_detail = (
                self.stored_path_heading_near_robot(robot_id, path)
            )
        else:
            target_yaw = self.initial_path_heading(path)
            heading_detail = 'fresh path initial segment'

        if target_yaw is None:
            return False, heading_detail

        current_yaw = self.current_map_yaw(robot_id)
        if current_yaw is None:
            return False, 'no fresh AMCL map-frame yaw for alignment'

        yaw_error = self.normalize_angle(target_yaw - current_yaw)
        if abs(yaw_error) <= self.auto_shelf_escape_spin_yaw_tolerance_rad:
            with self.lock:
                state['escape_alignment_source'] = path_source
            self.get_logger().info(
                'PATH-ALIGNED ESCAPE | spin not needed | '
                f'robot={robot_id} | source={path_source} | '
                f'yaw_error={yaw_error:.3f} rad | {heading_detail}'
            )
            return True, ''

        spin_client = self.spin_clients[robot_id]
        if not spin_client.server_is_ready():
            return False, 'Spin action server is unavailable'

        self.set_robot_status(
            robot_id,
            'ESCAPE_ALIGNING',
            (
                f'{robot_id} is collision-checking an in-place rotation by '
                f'{yaw_error:.3f} rad toward {path_source}.'
            ),
            state=state,
        )

        self.get_logger().warning(
            'PATH-ALIGNED ESCAPE | no-timeout Spin started | '
            f'robot={robot_id} | source={path_source} | '
            f'angle={yaw_error:.3f} rad | {heading_detail} | '
            'completion is controlled by path heading, collision checking, '
            'TF/localization validity, or user cancel.'
        )

        spin_goal = Spin.Goal()
        spin_goal.target_yaw = float(yaw_error)
        spin_goal.time_allowance.sec = 0
        spin_goal.time_allowance.nanosec = 0

        spin_handle = await spin_client.send_goal_async(spin_goal)
        if spin_handle is None or not spin_handle.accepted:
            if self.escape_state_invalidated(state):
                return False, 'escape state was canceled or superseded'
            return False, 'path-alignment Spin goal was rejected'

        with self.lock:
            state['escape_spin_handle'] = spin_handle
            cancel_now = self.escape_state_invalidated(state)

        if cancel_now:
            spin_handle.cancel_goal_async()

        wrapped_spin = await spin_handle.get_result_async()

        with self.lock:
            if state.get('escape_spin_handle') is spin_handle:
                state['escape_spin_handle'] = None

        if self.escape_state_invalidated(state):
            return False, 'escape state was canceled or superseded'

        if wrapped_spin.status != GoalStatus.STATUS_SUCCEEDED:
            result = wrapped_spin.result
            code = int(getattr(result, 'error_code', 0))
            detail = str(getattr(result, 'error_msg', '')).strip()
            return (
                False,
                (
                    f'collision-checked Spin failed (spin_error={code}'
                    + (f', {detail}' if detail else '')
                    + ')'
                ),
            )

        with self.lock:
            state['escape_alignment_source'] = path_source

        self.get_logger().info(
            'PATH-ALIGNED ESCAPE | collision-checked in-place spin '
            f'succeeded | robot={robot_id} | source={path_source} | '
            f'yaw_error={yaw_error:.3f} rad'
        )
        return True, ''

    async def compute_fresh_post_escape_path(
        self,
        robot_id: str,
        state: dict,
    ) -> Tuple[Optional[NavPath], str]:
        goal_pose = state.get('goal_pose')
        if goal_pose is None:
            return None, 'no preserved goal for fresh escape planning'

        planner_client = self.compute_path_clients[robot_id]
        if not planner_client.server_is_ready():
            return None, 'ComputePathToPose server is unavailable'

        self.set_robot_status(
            robot_id,
            'ESCAPE_PLANNING',
            (
                f'{robot_id} could not use the stored current-goal path; '
                'requesting a fresh post-escape path.'
            ),
            state=state,
        )

        plan_goal = ComputePathToPose.Goal()
        plan_goal.goal = goal_pose
        plan_goal.planner_id = self.auto_shelf_escape_planner_id
        plan_goal.use_start = False

        plan_handle = await self.await_future_with_wall_timeout(
            planner_client.send_goal_async(plan_goal),
            self.auto_shelf_escape_plan_timeout_wall_sec,
            None,
        )

        if plan_handle is None or not plan_handle.accepted:
            return None, 'could not start fresh post-escape planning'

        with self.lock:
            state['escape_plan_handle'] = plan_handle

        wrapped_plan = await self.await_future_with_wall_timeout(
            plan_handle.get_result_async(),
            self.auto_shelf_escape_plan_timeout_wall_sec,
            None,
        )

        with self.lock:
            if state.get('escape_plan_handle') is plan_handle:
                state['escape_plan_handle'] = None

        if wrapped_plan is None:
            plan_handle.cancel_goal_async()
            return None, 'fresh post-escape planning timed out'

        if self.escape_state_invalidated(state):
            return None, 'escape state was canceled or superseded'

        plan_result = wrapped_plan.result
        if wrapped_plan.status != GoalStatus.STATUS_SUCCEEDED:
            detail = str(getattr(plan_result, 'error_msg', '')).strip()
            code = int(getattr(plan_result, 'error_code', 0))
            return (
                None,
                (
                    f'fresh planner failed (planner_error={code}'
                    + (f', {detail}' if detail else '')
                    + ')'
                ),
            )

        path = copy.deepcopy(plan_result.path)
        if len(path.poses) < 2:
            return None, 'fresh planner returned fewer than two poses'

        with self.lock:
            if self.active_goals.get(robot_id) is state:
                state['stored_raw_path'] = copy.deepcopy(path)
                state['stored_raw_path_wall'] = time.monotonic()

        return path, ''

    async def compute_path_and_align_after_escape(
        self,
        robot_id: str,
        state: dict,
    ) -> bool:
        if not self.state_is_current(robot_id, state):
            return False

        # STORED PATH FIRST: this is the complete path belonging to the exact
        # active goal that was visible before Nav2 aborted. Use its forward
        # segment near the robot to determine the first collision-checked
        # in-place rotation. Do not demand a new plan before this attempt.
        stored_path, stored_source = self.preferred_stored_path(
            robot_id,
            state,
        )

        if stored_path is not None:
            self.set_robot_status(
                robot_id,
                'ESCAPE_PLANNING',
                (
                    f'{robot_id} completed the safe reverse; using the '
                    f'complete {stored_source} from the same active goal '
                    'before asking for any replacement path.'
                ),
                state=state,
            )

            aligned, stored_failure = await self.align_to_path_heading(
                robot_id,
                state,
                stored_path,
                stored_source,
                True,
            )
            if aligned:
                return True
            if self.escape_state_invalidated(state):
                return False

            self.get_logger().warning(
                'STORED-PATH ALIGNMENT FAILED | falling back to a fresh '
                f'path | robot={robot_id} | source={stored_source} | '
                f'reason={stored_failure}'
            )
        else:
            stored_failure = stored_source
            self.get_logger().warning(
                'NO STORED CURRENT-GOAL PATH AVAILABLE | requesting a fresh '
                f'path | robot={robot_id}'
            )

        # Only after the stored-path attempt is unavailable or fails do we ask
        # the planner for a replacement path and align toward that path.
        fresh_path, fresh_failure = await self.compute_fresh_post_escape_path(
            robot_id,
            state,
        )
        if fresh_path is None:
            if self.escape_state_invalidated(state):
                return False
            self.set_escape_failure(
                robot_id,
                state,
                (
                    f'{robot_id} could not align using the stored path '
                    f'({stored_failure}); fresh-path fallback also failed '
                    f'({fresh_failure}). Robot remains hard-stopped.'
                ),
            )
            return False

        aligned, fresh_alignment_failure = await self.align_to_path_heading(
            robot_id,
            state,
            fresh_path,
            'fresh_post_escape_path',
            False,
        )
        if aligned:
            return True

        if self.escape_state_invalidated(state):
            return False

        self.set_escape_failure(
            robot_id,
            state,
            (
                f'{robot_id} stored-path alignment failed '
                f'({stored_failure}); a fresh path was found, but its '
                'collision-checked alignment also failed '
                f'({fresh_alignment_failure}). Robot remains hard-stopped.'
            ),
        )
        return False

    # AUTOMATIC_SAFE_SHELF_ESCAPE
    @staticmethod
    def shelf_escape_terminal_status(status: str) -> bool:
        prefix = str(status).split('|', 1)[0].strip().upper()
        return prefix in {
            'REVERSED',
            'SUCCEEDED',
            'REJECTED',
            'BLOCKED',
            'ABORTED',
        }

    def shelf_escape_status_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        status = str(message.data).strip()
        prefix = status.split('|', 1)[0].strip().upper()

        with self.lock:
            self.shelf_escape_status[robot_id] = status
            state = self.active_goals.get(robot_id)
            future = (
                state.get('shelf_escape_future')
                if state is not None
                else None
            )

        if (
            prefix == 'ACTIVE'
            and state is not None
            and self.state_is_current(robot_id, state)
            and not state.get(
                'operator_paused',
                False,
            )
            and not state.get(
                'operator_pause_cancel_expected',
                False,
            )
        ):
            self.set_robot_status(
                robot_id,
                'ESCAPING',
                (
                    f'{robot_id} automatically detected a blocked-front '
                    'abort and is performing a bounded rear-scan-guarded '
                    'shelf escape.'
                ),
                state=state,
            )

        if (
            future is not None
            and not future.done()
            and self.shelf_escape_terminal_status(status)
        ):
            future.set_result(status)

    @staticmethod
    def complete_proxy_future(
        proxy: Future,
        value,
    ) -> None:
        if not proxy.done():
            proxy.set_result(value)

    @staticmethod
    def goal_handle_flag(goal_handle, attribute: str) -> bool:
        value = getattr(goal_handle, attribute, False)
        if callable(value):
            value = value()
        return bool(value)

    def finish_front_goal(
        self,
        goal_handle,
        *,
        canceled_only_if_requested: bool,
    ) -> None:
        """Finish a front action goal without illegal state transitions.

        rclpy only permits ``canceled()`` after the client has requested
        cancellation and the goal has entered CANCELING. Internal goal
        replacement is not a client cancellation, so a superseded EXECUTING
        goal must be aborted instead.
        """
        if not self.goal_handle_flag(goal_handle, 'is_active'):
            return

        if (
            canceled_only_if_requested
            and self.goal_handle_flag(
                goal_handle,
                'is_cancel_requested',
            )
        ):
            goal_handle.canceled()
            return

        goal_handle.abort()

    async def wall_sleep(self, seconds: float) -> None:
        delay = max(0.0, float(seconds))
        if delay <= 0.0:
            return

        completion = Future()
        timer = threading.Timer(
            delay,
            lambda: self.complete_proxy_future(completion, True),
        )
        timer.daemon = True
        timer.start()

        try:
            await completion
        finally:
            timer.cancel()

    async def cancel_action_and_wait_terminal(
        self,
        action_handle,
        *,
        label: str,
    ) -> bool:
        if action_handle is None:
            return True

        cancel_response = await self.await_future_with_wall_timeout(
            action_handle.cancel_goal_async(),
            self.replacement_cancel_timeout_wall_sec,
            None,
        )

        if cancel_response is None:
            self.get_logger().warning(
                f'GOAL HANDOFF | cancel response timed out for {label}.'
            )
            return False

        wrapped_result = await self.await_future_with_wall_timeout(
            action_handle.get_result_async(),
            self.replacement_cancel_timeout_wall_sec,
            None,
        )

        if wrapped_result is None:
            self.get_logger().warning(
                f'GOAL HANDOFF | terminal result timed out for {label}.'
            )
            return False

        return True

    async def await_future_with_wall_timeout(
        self,
        source_future,
        timeout_wall_sec: float,
        timeout_value,
    ):
        proxy = Future()

        def source_done(done_future) -> None:
            try:
                value = done_future.result()
            except Exception:
                value = timeout_value

            self.complete_proxy_future(proxy, value)

        source_future.add_done_callback(source_done)

        timer = threading.Timer(
            timeout_wall_sec,
            lambda: self.complete_proxy_future(
                proxy,
                timeout_value,
            ),
        )
        timer.daemon = True
        timer.start()

        try:
            return await proxy
        finally:
            timer.cancel()

    async def clear_costmaps_after_shelf_escape(
        self,
        robot_id: str,
    ) -> None:
        clients = (
            self.local_costmap_clear_clients[robot_id],
            self.global_costmap_clear_clients[robot_id],
        )

        for client in clients:
            if not client.service_is_ready():
                self.get_logger().warning(
                    'AUTO SHELF ESCAPE | costmap clear service is not '
                    f'ready for {robot_id}; continuing with stored-path-first alignment.'
                )
                continue

            future = client.call_async(
                ClearEntireCostmap.Request()
            )

            result = await self.await_future_with_wall_timeout(
                future,
                self.auto_shelf_escape_clear_timeout_wall_sec,
                None,
            )

            if result is None:
                self.get_logger().warning(
                    'AUTO SHELF ESCAPE | costmap clear timed out for '
                    f'{robot_id}; continuing with stored-path-first alignment.'
                )

    async def attempt_auto_shelf_escape(
        self,
        robot_id: str,
        state: dict,
    ) -> bool:
        if not self.auto_shelf_escape_enabled:
            return False

        with self.lock:
            attempts = int(state.get('shelf_escape_attempts', 0))
            localization_ready = self.localization_ready.get(robot_id, True)
            localization_state = self.localization_state.get(
                robot_id,
                'UNKNOWN',
            )

        if attempts >= self.auto_shelf_escape_max_attempts:
            return False

        if (
            not localization_ready
            or localization_state not in {
                'IDLE',
                'LOCALIZATION_READY',
            }
        ):
            self.get_logger().warning(
                'AUTO OBSTACLE ESCAPE SKIPPED | localization is not ready | '
                f'robot={robot_id} | state={localization_state}'
            )
            return False

        completion = Future()

        with self.lock:
            if self.active_goals.get(robot_id) is not state:
                return False

            state['shelf_escape_future'] = completion
            state['shelf_escape_attempts'] = attempts + 1
            state['escape_failure_detail'] = ''

        self.set_robot_status(
            robot_id,
            'ESCAPE_CHECK',
            (
                f'{robot_id} Nav2 aborted; checking for a real close-front '
                'obstacle and a safe bounded reverse '
                f'(attempt {attempts + 1}/'
                f'{self.auto_shelf_escape_max_attempts}).'
            ),
            state=state,
        )

        status = await self.await_future_with_wall_timeout(
            completion,
            self.auto_shelf_escape_timeout_wall_sec,
            'ABORTED | automatic obstacle-escape status timeout',
        )

        with self.lock:
            if state.get('shelf_escape_future') is completion:
                state['shelf_escape_future'] = None

        status_text = str(status)
        prefix = status_text.split('|', 1)[0].strip().upper()

        if prefix != 'REVERSED':
            # NORMAL_NAV_FIRST_EMERGENCY_ABORT_POLICY_V1
            # REJECTED means there is no verified close obstacle.
            # ABORTED normally means a temporary scan, odom, or timing
            # problem. Neither result consumes a future shelf attempt.
            # BLOCKED is retained because it is a real safety boundary.
            if prefix in {'REJECTED', 'ABORTED'}:
                with self.lock:
                    if self.active_goals.get(robot_id) is state:
                        state['shelf_escape_attempts'] = attempts
                        state['escape_failure_detail'] = ''

            self.get_logger().warning(
                'AUTO OBSTACLE ESCAPE NOT USED | '
                f'robot={robot_id} | status={status_text}'
            )
            return False

        self.set_robot_status(
            robot_id,
            'ESCAPE_PLANNING',
            (
                f'{robot_id} completed the safe reverse; clearing costmaps '
                'and aligning toward the stored current-goal path first.'
            ),
            state=state,
        )

        await self.clear_costmaps_after_shelf_escape(robot_id)

        aligned = await self.compute_path_and_align_after_escape(
            robot_id,
            state,
        )
        if not aligned:
            return False

        self.set_robot_status(
            robot_id,
            'ESCAPE_RETRY',
            (
                f'{robot_id} reversed and aligned in place using '
                f"{state.get('escape_alignment_source', 'a valid path')}"
                '; retrying the exact preserved goal.'
            ),
            state=state,
        )

        with self.lock:
            state['shelf_escape_retry_pending'] = True

        return True

    def selection_callback(self, message: String) -> None:
        requested = self.canonical_robot(message.data)

        if requested is None or requested not in self.robot_actions:
            self.get_logger().error(
                f'Rejected invalid robot selection: {message.data!r}'
            )
            self.publish_all_robot_statuses(
                event='SELECTION_REJECTED',
                description='Allowed robots: robot_1, robot_2, robot_3.',
            )
            self.publish_selection()
            return

        with self.lock:
            self.selected_robot = requested

        self.get_logger().info(f'Selected robot: {requested}')
        self.publish_selection()
        self.publish_all_robot_statuses(
            event='SELECTED',
            description=f'{requested} will receive the next RViz Nav2 goal.',
        )

    def goal_callback(
        self,
        goal_request: NavigateToPose.Goal,
    ) -> GoalResponse:
        robot_id = self.robot_from_request(goal_request)

        if robot_id is None or robot_id not in self.robot_actions:
            self.get_logger().error('Goal did not contain a valid robot ID.')
            return GoalResponse.REJECT

        client = self.action_clients[robot_id]
        if not client.server_is_ready():
            self.set_robot_status(
                robot_id,
                'SERVER_UNAVAILABLE',
                f'{robot_id} Nav2 action server is unavailable.',
            )
            return GoalResponse.REJECT

        with self.lock:
            self.reserved_robots.add(robot_id)

        self.get_logger().info(
            f'Accepted front goal for {robot_id}; it will replace any older '
            'goal belonging to the same robot.'
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        robot_id = self.robot_from_request(goal_handle.request)
        if robot_id is None:
            return CancelResponse.REJECT

        self.request_cancel(
            robot_id,
            reason='front action cancellation',
        )
        return CancelResponse.ACCEPT

    def cancel_request_callback(self, message: String) -> None:
        robot_id = self.canonical_robot(message.data)

        if robot_id is None or robot_id not in self.robot_actions:
            self.publish_all_robot_statuses(
                event='CANCEL_REJECTED',
                description=f'Unknown robot in cancel request: {message.data!r}',
            )
            return

        self.get_logger().warning(
            'CANCEL BUTTON REQUEST RECEIVED | '
            f'robot={robot_id} | message_type=std_msgs/String'
        )
        self.request_cancel(
            robot_id,
            reason='RViz selector cancel button',
        )


    def pause_request_callback(
        self,
        message: String,
    ) -> None:
        robot_id = self.canonical_robot(
            message.data
        )

        if (
            robot_id is None
            or robot_id not in self.robot_actions
        ):
            self.publish_all_robot_statuses(
                event='PAUSE_REJECTED',
                description=(
                    'Unknown robot in pause request: '
                    f'{message.data!r}'
                ),
            )
            return

        self.request_operator_pause(
            robot_id,
            reason='RViz selector pause button',
        )

    def resume_request_callback(
        self,
        message: String,
    ) -> None:
        robot_id = self.canonical_robot(
            message.data
        )

        if (
            robot_id is None
            or robot_id not in self.robot_actions
        ):
            self.publish_all_robot_statuses(
                event='RESUME_REJECTED',
                description=(
                    'Unknown robot in resume request: '
                    f'{message.data!r}'
                ),
            )
            return

        self.request_operator_resume(
            robot_id,
            reason='RViz selector resume button',
        )

    def request_operator_pause(
        self,
        robot_id: str,
        reason: str,
    ) -> None:
        state = None
        reserved = False
        already_paused = False

        backend_handle = None
        escape_plan_handle = None
        escape_spin_handle = None
        shelf_escape_future = None

        with self.lock:
            state = self.active_goals.get(
                robot_id
            )

            reserved = (
                robot_id in self.reserved_robots
            )

            if state is None and reserved:
                self.pause_pending_robots.add(
                    robot_id
                )

            elif state is not None:
                if (
                    state.get(
                        'user_cancel_requested',
                        False,
                    )
                    or state.get(
                        'superseded',
                        False,
                    )
                ):
                    state = None

                else:
                    already_paused = bool(
                        state.get(
                            'operator_paused',
                            False,
                        )
                    )

                    if not already_paused:
                        state[
                            'operator_paused'
                        ] = True

                        state[
                            'operator_pause_cancel_expected'
                        ] = True

                        backend_handle = state.get(
                            'backend'
                        )

                        escape_plan_handle = (
                            state.get(
                                'escape_plan_handle'
                            )
                        )

                        escape_spin_handle = (
                            state.get(
                                'escape_spin_handle'
                            )
                        )

                        shelf_escape_future = (
                            state.get(
                                'shelf_escape_future'
                            )
                        )

                        # A paused robot must not block another
                        # robot's synchronized physical recovery.
                        self.recovery_cohort_members.discard(
                            robot_id
                        )

                        self.recovery_cohort_candidates.discard(
                            robot_id
                        )

        if state is None and not reserved:
            self.set_robot_status(
                robot_id,
                'PAUSE_REJECTED',
                (
                    f'{robot_id} has no active '
                    'Nav2 goal to pause.'
                ),
            )
            return

        if state is None and reserved:
            self.set_robot_status(
                robot_id,
                'PAUSING',
                (
                    f'{robot_id} pause is queued '
                    'while the accepted goal starts.'
                ),
            )
            return

        if already_paused:
            self.set_robot_status(
                robot_id,
                'PAUSED',
                (
                    f'{robot_id} exact Nav2 goal '
                    'is already paused.'
                ),
                state=state,
            )
            return

        # PAUSING is outside the velocity-gate
        # allow-list and immediately invalidates
        # the previous cmd_vel.
        self.set_robot_status(
            robot_id,
            'PAUSING',
            (
                f'{robot_id} exact front goal '
                f'is being paused ({reason}).'
            ),
            state=state,
        )

        if (
            shelf_escape_future is not None
            and not shelf_escape_future.done()
        ):
            shelf_escape_future.set_result(
                'ABORTED | operator pause active'
            )

        canceled_any = False

        for action_handle, label in (
            (
                escape_spin_handle,
                'escape Spin',
            ),
            (
                escape_plan_handle,
                'escape ComputePathToPose',
            ),
            (
                backend_handle,
                'NavigateToPose backend',
            ),
        ):
            if action_handle is None:
                continue

            canceled_any = True

            try:
                action_handle.cancel_goal_async()

            except Exception as error:
                self.get_logger().warning(
                    'OPERATOR PAUSE CANCEL FAILED | '
                    f'robot={robot_id} | '
                    f'action={label} | error={error}'
                )

        if not canceled_any:
            self.set_robot_status(
                robot_id,
                'PAUSED',
                (
                    f'{robot_id} exact front goal '
                    'is paused and preserved.'
                ),
                state=state,
            )

    def request_operator_resume(
        self,
        robot_id: str,
        reason: str,
    ) -> None:
        state = None
        resume_future = None
        pending_pause_removed = False

        with self.lock:
            state = self.active_goals.get(
                robot_id
            )

            if (
                state is None
                and robot_id
                in self.pause_pending_robots
            ):
                self.pause_pending_robots.discard(
                    robot_id
                )

                pending_pause_removed = True

            elif state is not None:
                paused = bool(
                    state.get(
                        'operator_paused',
                        False,
                    )
                )

                cancel_expected = bool(
                    state.get(
                        'operator_pause_cancel_expected',
                        False,
                    )
                )

                if not paused and not cancel_expected:
                    state = None

                else:
                    state[
                        'operator_paused'
                    ] = False

                    resume_future = state.get(
                        'operator_resume_future'
                    )

        if pending_pause_removed:
            self.set_robot_status(
                robot_id,
                'RESUMING',
                (
                    f'{robot_id} queued pause '
                    'was removed.'
                ),
            )
            return

        if state is None:
            self.set_robot_status(
                robot_id,
                'RESUME_REJECTED',
                (
                    f'{robot_id} has no paused '
                    'Nav2 goal to resume.'
                ),
            )
            return

        # RESUME_WAIT remains outside the velocity
        # allow-list. The old backend must finish
        # cancellation before RESUMING is published.
        self.set_robot_status(
            robot_id,
            'RESUME_WAIT',
            (
                f'{robot_id} resume requested; '
                'waiting for the paused backend '
                f'to become terminal ({reason}).'
            ),
            state=state,
        )

        if (
            resume_future is not None
            and not resume_future.done()
        ):
            resume_future.set_result(True)

    async def wait_for_operator_resume_if_needed(
        self,
        robot_id: str,
        state: dict,
    ) -> bool:
        with self.lock:
            invalidated = bool(
                state.get(
                    'superseded',
                    False,
                )
                or state.get(
                    'user_cancel_requested',
                    False,
                )
            )

            if invalidated:
                return False

            paused = bool(
                state.get(
                    'operator_paused',
                    False,
                )
            )

            cancel_expected = bool(
                state.get(
                    'operator_pause_cancel_expected',
                    False,
                )
            )

            if not paused:
                if cancel_expected:
                    state[
                        'operator_pause_cancel_expected'
                    ] = False

                    state[
                        'operator_resume_count'
                    ] = (
                        int(
                            state.get(
                                'operator_resume_count',
                                0,
                            )
                        )
                        + 1
                    )

                return True

            resume_future = state.get(
                'operator_resume_future'
            )

            if (
                resume_future is None
                or resume_future.done()
            ):
                resume_future = Future()

                state[
                    'operator_resume_future'
                ] = resume_future

        self.set_robot_status(
            robot_id,
            'PAUSED',
            (
                f'{robot_id} exact front goal '
                'is paused and preserved.'
            ),
            state=state,
        )

        resumed = bool(
            await resume_future
        )

        with self.lock:
            if (
                state.get(
                    'operator_resume_future'
                )
                is resume_future
            ):
                state[
                    'operator_resume_future'
                ] = None

            invalidated = bool(
                state.get(
                    'superseded',
                    False,
                )
                or state.get(
                    'user_cancel_requested',
                    False,
                )
            )

            if resumed and not invalidated:
                state[
                    'operator_paused'
                ] = False

                state[
                    'operator_pause_cancel_expected'
                ] = False

                state[
                    'operator_resume_count'
                ] = (
                    int(
                        state.get(
                            'operator_resume_count',
                            0,
                        )
                    )
                    + 1
                )

        if resumed and not invalidated:
            self.set_robot_status(
                robot_id,
                'RESUMING',
                (
                    f'{robot_id} operator pause '
                    'ended; preparing a fresh plan '
                    'to the preserved goal.'
                ),
                state=state,
            )

        return resumed and not invalidated

    def start_recovery_cohort_locked(self, reason: str) -> None:
        now = time.monotonic()
        if self.recovery_cohort_started_wall is None:
            self.recovery_cohort_started_wall = now
            self.recovery_cohort_join_deadline_wall = (
                now + self.recovery_cohort_join_window_sec
            )
            self.recovery_cohort_candidates = set(
                self.active_goals.keys()
            )
            self.get_logger().warning(
                'SYNCHRONIZED RECOVERY COHORT OPENED | '
                f'candidates={sorted(self.recovery_cohort_candidates)} | '
                f'reason={reason}'
            )
        else:
            self.recovery_cohort_candidates.update(
                self.active_goals.keys()
            )

    def register_recovery_member_locked(self, robot_id: str) -> None:
        active_state = self.active_goals.get(
            robot_id
        )

        if active_state is None:
            return

        if active_state.get(
            'operator_paused',
            False,
        ):
            active_state[
                'recovery_expected'
            ] = True

            return

        self.start_recovery_cohort_locked(
            reason=(
                f'{robot_id} entered '
                'localization recovery'
            )
        )

        if (
            not self.recovery_cohort_candidates
            or robot_id
            in self.recovery_cohort_candidates
        ):
            self.recovery_cohort_members.add(
                robot_id
            )

        active_state[
            'recovery_expected'
        ] = True

    def clear_recovery_cohort_locked(self) -> None:
        self.recovery_cohort_members.clear()
        self.recovery_cohort_candidates.clear()
        self.recovery_cohort_started_wall = None
        self.recovery_cohort_join_deadline_wall = None

    def group_recovery_trigger_callback(self, message: String) -> None:
        with self.lock:
            self.start_recovery_cohort_locked(
                reason=f'group trigger {message.data}'
            )

    def physical_stability_ready_callback(
        self,
        robot_id: str,
        message: Bool,
    ) -> None:
        ready_value = bool(message.data)

        state = None
        backend_goal_handle = None
        escape_plan_handle = None
        escape_spin_handle = None
        shelf_escape_future = None

        with self.lock:
            previous = self.physical_stability_ready.get(
                robot_id,
                False,
            )

            self.physical_stability_ready[robot_id] = ready_value
            state = self.active_goals.get(robot_id)

            if (
                not ready_value
                and state is not None
                and not state.get('superseded', False)
                and not state.get(
                    'user_cancel_requested',
                    False,
                )
            ):
                # Preserve the front action for every mission source.
                # Only the backend Nav2 execution is interrupted.
                state['recovery_expected'] = True
                state['physical_recovery_expected'] = True
                state['shelf_escape_retry_pending'] = False

                backend_goal_handle = state.get('backend')
                escape_plan_handle = state.get(
                    'escape_plan_handle'
                )
                escape_spin_handle = state.get(
                    'escape_spin_handle'
                )
                shelf_escape_future = state.get(
                    'shelf_escape_future'
                )

                self.register_recovery_member_locked(robot_id)

        if previous != ready_value:
            self.get_logger().warning(
                'PHYSICAL STABILITY READINESS | '
                f'robot={robot_id} | ready={ready_value}'
            )

        if ready_value:
            if (
                state is not None
                and state.get(
                    'operator_paused',
                    False,
                )
            ):
                self.set_robot_status(
                    robot_id,
                    'PAUSED',
                    (
                        f'{robot_id} physical '
                        'recovery completed, but '
                        'the user pause remains active.'
                    ),
                    state=state,
                )

            return

        if state is None:
            return

        self.set_robot_status(
            robot_id,
            'PHYSICAL_RECOVERY_HOLD',
            (
                f'{robot_id} front navigation goal is preserved; '
                'backend motion is held for physical recovery.'
            ),
            state=state,
        )

        if (
            shelf_escape_future is not None
            and not shelf_escape_future.done()
        ):
            shelf_escape_future.set_result(
                'ABORTED | physical stability recovery active'
            )

        for action_handle, label in (
            (
                escape_spin_handle,
                'escape Spin',
            ),
            (
                escape_plan_handle,
                'escape ComputePathToPose',
            ),
            (
                backend_goal_handle,
                'NavigateToPose backend',
            ),
        ):
            if action_handle is None:
                continue

            try:
                cancel_future = (
                    action_handle.cancel_goal_async()
                )

                cancel_future.add_done_callback(
                    lambda _future,
                    rid=robot_id,
                    action_label=label:
                    self.get_logger().info(
                        'PHYSICAL RECOVERY BACKEND HOLD | '
                        f'robot={rid} | '
                        f'canceled={action_label} | '
                        'front goal remains alive'
                    )
                )

            except Exception as error:
                self.get_logger().warning(
                    'PHYSICAL RECOVERY HOLD FAILED | '
                    f'robot={robot_id} | '
                    f'action={label} | error={error}'
                )

    def localization_ready_callback(
        self,
        robot_id: str,
        message: Bool,
    ) -> None:
        ready_value = bool(message.data)
        with self.lock:
            previous = self.localization_ready.get(robot_id, True)
            self.localization_ready[robot_id] = ready_value
            if not ready_value:
                self.register_recovery_member_locked(robot_id)

        if previous != ready_value:
            self.get_logger().info(
                f'{robot_id} localization ready={ready_value}.'
            )

    def localization_state_callback(
        self,
        robot_id: str,
        message: String,
    ) -> None:
        # COHORT_STATE_READY_LIVENESS
        state_text = str(message.data).strip()
        terminal_ready = 'LOCALIZATION_READY'
        terminal_failed = 'LOCALIZATION_FAILED'
        non_recovery_states = {
            'IDLE',
            'UNKNOWN',
            terminal_ready,
            terminal_failed,
        }

        with self.lock:
            self.localization_state[robot_id] = state_text

            if state_text == terminal_ready:
                self.localization_ready[robot_id] = True
                active_state = self.active_goals.get(robot_id)
                if (
                    active_state is not None
                    and active_state.get('recovery_expected', False)
                ):
                    self.register_recovery_member_locked(robot_id)
            elif state_text == terminal_failed:
                self.localization_ready[robot_id] = False
                self.register_recovery_member_locked(robot_id)
            elif state_text not in non_recovery_states:
                self.localization_ready[robot_id] = False
                self.register_recovery_member_locked(robot_id)

    def reconcile_recovery_waiters(self) -> None:
        # COHORT_BARRIER_RELEASE
        completions = []
        sync_wait_updates = []
        cohort_snapshot = []

        with self.lock:
            if self.recovery_cohort_started_wall is None:
                return

            # Goals may be canceled or replaced while a cohort is open.
            active_ids = set(self.active_goals.keys())
            self.recovery_cohort_members.intersection_update(active_ids)
            self.recovery_cohort_candidates.intersection_update(active_ids)

            if not self.recovery_cohort_members:
                # Keep the short join window open while callbacks from the
                # simultaneously triggered supervisors are still arriving.
                deadline = self.recovery_cohort_join_deadline_wall
                if deadline is not None and time.monotonic() < deadline:
                    return
                self.clear_recovery_cohort_locked()
                return

            deadline = self.recovery_cohort_join_deadline_wall
            if deadline is not None and time.monotonic() < deadline:
                return

            cohort_snapshot = sorted(self.recovery_cohort_members)
            all_terminal = True
            all_waiters_present = True
            terminal_results = {}

            for robot_id in cohort_snapshot:
                active_state = self.active_goals.get(robot_id)
                if active_state is None:
                    continue

                ready_future = active_state.get('recovery_ready_future')
                if ready_future is None or ready_future.done():
                    all_waiters_present = False

                localization_state = self.localization_state.get(
                    robot_id,
                    'UNKNOWN',
                )
                localization_ready = self.localization_ready.get(
                    robot_id,
                    False,
                )

                physical_ready = (
                    self.physical_stability_ready.get(
                        robot_id,
                        False,
                    )
                )

                is_ready = bool(
                    physical_ready
                    and (
                        localization_ready
                        or localization_state
                        == 'LOCALIZATION_READY'
                    )
                )

                is_failed = (
                    localization_state
                    == 'LOCALIZATION_FAILED'
                )

                if is_ready:
                    terminal_results[robot_id] = True
                    if (
                        ready_future is not None
                        and not ready_future.done()
                        and self.robot_status.get(robot_id) != 'SYNC_WAIT'
                    ):
                        sync_wait_updates.append((robot_id, active_state))
                elif is_failed:
                    terminal_results[robot_id] = False
                else:
                    all_terminal = False

            barrier_ready = all_terminal and all_waiters_present

            if barrier_ready:
                for robot_id in cohort_snapshot:
                    active_state = self.active_goals.get(robot_id)
                    if active_state is None:
                        continue
                    ready_future = active_state.get('recovery_ready_future')
                    if ready_future is not None and not ready_future.done():
                        completions.append(
                            (ready_future, terminal_results.get(robot_id, False))
                        )

                self.clear_recovery_cohort_locked()

        for robot_id, active_state in sync_wait_updates:
            self.set_robot_status(
                robot_id,
                'SYNC_WAIT',
                (
                    f'{robot_id} is aligned and waiting for the other '
                    'robots in the same recovery cohort.'
                ),
                state=active_state,
            )

        if completions:
            self.get_logger().warning(
                'SYNCHRONIZED RECOVERY BARRIER RELEASED | '
                f'robots={cohort_snapshot}'
            )
            # Resolve all Futures in one executor callback. Their action
            # coroutines then resend preserved goals in the same scheduler pass.
            for ready_future, result in completions:
                if not ready_future.done():
                    ready_future.set_result(result)

    def request_cancel(self, robot_id: str, reason: str) -> None:
        backend_goal_handle = None
        escape_plan_handle = None
        escape_spin_handle = None
        recovery_ready_future = None
        operator_resume_future = None
        shelf_escape_future = None
        state = None
        reserved = False

        with self.lock:
            state = self.active_goals.get(robot_id)
            reserved = robot_id in self.reserved_robots

            if state is not None:
                state['user_cancel_requested'] = True
                state['recovery_expected'] = False
                state['shelf_escape_retry_pending'] = False
                backend_goal_handle = state.get('backend')
                escape_plan_handle = state.get('escape_plan_handle')
                escape_spin_handle = state.get('escape_spin_handle')
                recovery_ready_future = state.get('recovery_ready_future')
                operator_resume_future = state.get(
                    'operator_resume_future'
                )
                state['operator_paused'] = False
                state[
                    'operator_pause_cancel_expected'
                ] = False
                shelf_escape_future = state.get('shelf_escape_future')
                self.recovery_cohort_members.discard(robot_id)
                self.recovery_cohort_candidates.discard(robot_id)
            elif reserved:
                self.cancel_pending_robots.add(robot_id)

        if state is None and not reserved:
            # IDLE/CANCELED are hard-stop states. Keep a retained CANCELED
            # latch so stale velocity cannot be replayed.
            self.set_robot_status(
                robot_id,
                'CANCELED',
                (
                    f'{robot_id} has no active action, and remains hard-stopped '
                    'until a new goal is accepted.'
                ),
            )
            return

        self.get_logger().warning(
            'IMMEDIATE USER HARD STOP | '
            f'robot={robot_id} | reason={reason}'
        )

        # CANCELING is outside the velocity allow-list. Publishing it first
        # invalidates the final gate's cached controller command immediately.
        self.set_robot_status(
            robot_id,
            'CANCELING',
            f'Cancel requested for {robot_id} ({reason}); hard stop active.',
            state=state,
        )

        if recovery_ready_future is not None and not recovery_ready_future.done():
            recovery_ready_future.set_result(False)

        if (
            operator_resume_future is not None
            and not operator_resume_future.done()
        ):
            operator_resume_future.set_result(False)

        if shelf_escape_future is not None and not shelf_escape_future.done():
            shelf_escape_future.set_result('ABORTED | canceled by user')

        for action_handle, label in (
            (escape_spin_handle, 'escape Spin'),
            (escape_plan_handle, 'escape ComputePathToPose'),
            (backend_goal_handle, 'NavigateToPose backend'),
        ):
            if action_handle is None:
                continue
            try:
                future = action_handle.cancel_goal_async()
                future.add_done_callback(
                    lambda _done, rid=robot_id, action_label=label:
                    self.get_logger().info(
                        'CANCEL DISPATCHED | '
                        f'robot={rid} | action={action_label}'
                    )
                )
            except Exception as error:
                self.get_logger().warning(
                    'CANCEL DISPATCH FAILED | '
                    f'robot={robot_id} | action={label} | error={error}'
                )

        # Latch the final state now, not after action-result callbacks. The
        # velocity gate keeps publishing zero in CANCELED until a new goal's
        # backend is accepted.
        self.set_robot_status(
            robot_id,
            'CANCELED',
            (
                f'{robot_id} was canceled by the user and is hard-stopped. '
                'Only a newly accepted goal may release motion.'
            ),
            state=state,
        )

    async def wait_for_localization_if_needed(
        self,
        robot_id: str,
        state: dict,
    ) -> bool:
        with self.lock:
            recovery_expected = bool(
                state.get('recovery_expected', False)
            )

        if (
            not self.localization_blocks_navigation(robot_id)
            and not recovery_expected
        ):
            return True

        with self.lock:
            if state['superseded'] or state['user_cancel_requested']:
                return False

            ready_future = Future()
            state['recovery_ready_future'] = ready_future
            state['recovery_expected'] = True
            self.register_recovery_member_locked(robot_id)

        self.set_robot_status(
            robot_id,
            'RECOVERING',
            (
                f'{robot_id} is waiting for localization recovery before '
                'starting the newest goal.'
            ),
            state=state,
        )

        recovered = bool(await ready_future)

        with self.lock:
            state['recovery_ready_future'] = None
            invalidated = (
                state['superseded']
                or state['user_cancel_requested']
            )

        return recovered and not invalidated

    async def execute_callback(
        self,
        goal_handle,
    ) -> NavigateToPose.Result:
        robot_id = self.robot_from_request(goal_handle.request)

        if robot_id is None:
            result = self.failure_result('No valid robot was bound to the goal.')
            goal_handle.abort()
            return result

        with self.lock:
            self.goal_generation[robot_id] += 1
            generation = self.goal_generation[robot_id]

        state = {
            'front': goal_handle,
            'backend': None,
            'user_cancel_requested': False,
            'superseded': False,
            'generation': generation,
            'localization_resume_count': 0,
            'recovery_ready_future': None,
            'backend_send_wall_time': None,
            'resume_fast_abort_retry_count': 0,

            # NORMAL_INITIAL_PLAN_ABORT_RETRY
            'normal_initial_plan_abort_retry_count': 0,

            # OPEN_SPACE_ABORT_REPLAN_RETRY
            'normal_navigation_abort_retry_count': 0,

            'recovery_expected': False,
            'physical_recovery_expected': False,

            # USER_NAV_PAUSE_RESUME_STATE_V2
            'operator_paused': False,
            'operator_pause_cancel_expected': False,
            'operator_resume_future': None,
            'operator_resume_count': 0,

            # AUTOMATIC_SAFE_SHELF_ESCAPE
            'shelf_escape_attempts': 0,
            'shelf_escape_future': None,
            'shelf_escape_retry_pending': False,

            # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
            'goal_pose': copy.deepcopy(goal_handle.request.pose),
            'escape_failure_detail': '',

            # STORED_CURRENT_GOAL_PATH_FIRST
            # These hold complete nav_msgs/Path messages, including every
            # PoseStamped, for this exact goal generation only.
            'stored_raw_path': None,
            'stored_raw_path_wall': None,
            'stored_smoothed_path': None,
            'stored_smoothed_path_wall': None,
            'escape_alignment_source': '',

            # CANCEL_HARD_STOP_AND_PATH_HEADING_SPIN
            'escape_plan_handle': None,
            'escape_spin_handle': None,
        }

        old_state = None
        old_backend = None
        old_escape_plan_handle = None
        old_escape_spin_handle = None
        old_ready_future = None
        old_operator_resume_future = None
        old_shelf_escape_future = None

        with self.lock:
            self.reserved_robots.discard(robot_id)

            if robot_id in self.cancel_pending_robots:
                state['user_cancel_requested'] = True
                self.cancel_pending_robots.discard(robot_id)

            if robot_id in self.pause_pending_robots:
                state['operator_paused'] = True
                state[
                    'operator_pause_cancel_expected'
                ] = True
                self.pause_pending_robots.discard(robot_id)

            old_state = self.active_goals.get(robot_id)
            if old_state is not None:
                old_state['superseded'] = True
                old_backend = old_state.get('backend')
                old_escape_plan_handle = old_state.get(
                    'escape_plan_handle'
                )
                old_escape_spin_handle = old_state.get(
                    'escape_spin_handle'
                )
                old_ready_future = old_state.get('recovery_ready_future')
                old_operator_resume_future = old_state.get(
                    'operator_resume_future'
                )
                old_shelf_escape_future = old_state.get(
                    'shelf_escape_future'
                )

            self.active_goals[robot_id] = state

        if old_ready_future is not None and not old_ready_future.done():
            old_ready_future.set_result(False)

        if (
            old_operator_resume_future is not None
            and not old_operator_resume_future.done()
        ):
            old_operator_resume_future.set_result(False)

        if (
            old_shelf_escape_future is not None
            and not old_shelf_escape_future.done()
        ):
            old_shelf_escape_future.set_result(
                'ABORTED | goal superseded'
            )

        self.publish_active_robots()

        self.set_robot_status(
            robot_id,
            'REPLACING' if old_state is not None else 'SENDING',
            (
                f'{robot_id} received a newer goal; completing an orderly '
                'handoff from the previous goal.'
                if old_state is not None
                else f'Forwarding the RViz goal to {robot_id}.'
            ),
            state=state,
        )

        if old_state is not None:
            # ORDERED_BACKEND_GOAL_HANDOFF
            # Never send the replacement backend while the previous Nav2 BT is
            # still halting; otherwise its FollowPath cancellation can kill the
            # newly accepted goal and create a false ABORTED result.
            for old_handle, label in (
                (old_escape_spin_handle, f'{robot_id} previous escape Spin'),
                (
                    old_escape_plan_handle,
                    f'{robot_id} previous escape ComputePathToPose',
                ),
                (old_backend, f'{robot_id} previous NavigateToPose'),
            ):
                await self.cancel_action_and_wait_terminal(
                    old_handle,
                    label=label,
                )

            self.get_logger().info(
                'SEAMLESS GOAL HANDOFF COMPLETE | '
                f'robot={robot_id} | replacement backend may now start.'
            )

        backend_goal = NavigateToPose.Goal()
        backend_goal.pose = goal_handle.request.pose
        backend_goal.behavior_tree = self.backend_behavior_tree(
            goal_handle.request
        )

        client = self.action_clients[robot_id]

        try:
            while rclpy.ok():
                with self.lock:
                    superseded = bool(state['superseded'])
                    user_cancel_requested = bool(
                        state['user_cancel_requested']
                    )

                if superseded:
                    result = self.failure_result(
                        f'{robot_id} goal was replaced by a newer goal.'
                    )
                    self.finish_front_goal(
                        goal_handle,
                        canceled_only_if_requested=False,
                    )
                    return result

                if user_cancel_requested:
                    result = self.failure_result(
                        f'{robot_id} navigation canceled by the user.'
                    )
                    self.finish_front_goal(
                        goal_handle,
                        canceled_only_if_requested=True,
                    )
                    self.set_robot_status(
                        robot_id,
                        'CANCELED',
                        result.error_msg,
                        state=state,
                    )
                    return result

                if not await self.wait_for_operator_resume_if_needed(
                    robot_id,
                    state,
                ):
                    continue

                if not await self.wait_for_localization_if_needed(
                    robot_id,
                    state,
                ):
                    with self.lock:
                        superseded = bool(state['superseded'])

                    result = self.failure_result(
                        (
                            f'{robot_id} goal was replaced by a newer goal.'
                            if superseded
                            else f'{robot_id} goal was canceled during recovery.'
                        )
                    )
                    self.finish_front_goal(
                        goal_handle,
                        canceled_only_if_requested=not superseded,
                    )

                    if not superseded:
                        self.set_robot_status(
                            robot_id,
                            'CANCELED',
                            result.error_msg,
                            state=state,
                        )
                    return result

                if not client.server_is_ready():
                    result = self.failure_result(
                        f'{robot_id} Nav2 action server became unavailable.'
                    )
                    goal_handle.abort()
                    self.set_robot_status(
                        robot_id,
                        'SERVER_UNAVAILABLE',
                        result.error_msg,
                        state=state,
                    )
                    return result

                # RECOVERY_RESUME_PREPARE_FRESH_PLAN
                with self.lock:
                    resume_send_count = (
                        int(
                            state.get(
                                'localization_resume_count',
                                0,
                            )
                        )
                        + int(
                            state.get(
                                'operator_resume_count',
                                0,
                            )
                        )
                    )
                    shelf_escape_retry_send = bool(
                        state.get('shelf_escape_retry_pending', False)
                    )
                    state['shelf_escape_retry_pending'] = False
                    state['backend_send_wall_time'] = time.monotonic()

                if resume_send_count > 0 or shelf_escape_retry_send:
                    backend_goal.behavior_tree = (
                        self.recovery_resume_bt_xml
                    )
                    backend_goal.pose.header.stamp = (
                        self.get_clock().now().to_msg()
                    )

                    self.get_logger().warning(
                        (
                            'AUTO SHELF ESCAPE RETRY'
                            if shelf_escape_retry_send
                            else 'RECOVERY RESUME'
                        )
                        + ' | forcing fresh planner + smoother path for '
                        f'{robot_id} | bt={self.recovery_resume_bt_xml}'
                    )

                # CPU_PHASE3_OPTIONAL_BACKEND_FEEDBACK
                # Omitting the callback prevents high-rate backend feedback
                # from entering Python at all. Goal acceptance, cancellation,
                # replacement, result handling, recovery resume, automatic
                # shelf escape, and terminal status remain unchanged.
                if self.receive_backend_feedback:
                    backend_goal_handle = await client.send_goal_async(
                        backend_goal,
                        feedback_callback=(
                            lambda feedback_message:
                            self.feedback_callback(
                                goal_handle,
                                robot_id,
                                state,
                                feedback_message,
                            )
                        ),
                    )
                else:
                    backend_goal_handle = await client.send_goal_async(
                        backend_goal
                    )

                if not backend_goal_handle.accepted:
                    result = self.failure_result(
                        f'{robot_id} rejected the Nav2 goal.'
                    )
                    goal_handle.abort()
                    self.set_robot_status(
                        robot_id,
                        'REJECTED',
                        result.error_msg,
                        state=state,
                    )
                    return result

                with self.lock:
                    current = self.active_goals.get(robot_id)
                    operator_hold = False

                    if current is state:
                        state['backend'] = backend_goal_handle

                        operator_hold = bool(
                            state.get(
                                'operator_paused',
                                False,
                            )
                            or state.get(
                                'operator_pause_cancel_expected',
                                False,
                            )
                        )

                        cancel_now = (
                            state['superseded']
                            or state['user_cancel_requested']
                            or operator_hold
                        )
                    else:
                        cancel_now = True

                    resume_count = int(
                        state['localization_resume_count']
                    )

                # RECOVERY_RESUME_PLANNING_STATUS
                # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
                # Backend acceptance is the exact release point for the
                # per-robot hard-stop latch. Stale commands were invalidated
                # while SENDING/RESUMING/ESCAPE_RETRY was held, so the gate
                # waits for a fresh Nav2 command after this transition.
                if cancel_now:
                    backend_goal_handle.cancel_goal_async()

                    if operator_hold:
                        self.set_robot_status(
                            robot_id,
                            'PAUSING',
                            (
                                f'{robot_id} backend '
                                'accepted during a pause '
                                'race; motion remains held.'
                            ),
                            state=state,
                        )
                else:
                    self.set_robot_status(
                        robot_id,
                        'NAVIGATING',
                        (
                            f'{robot_id} backend goal was accepted; '
                            'fresh navigation commands are now permitted.'
                        ),
                        state=state,
                    )

                wrapped_result = await backend_goal_handle.get_result_async()
                backend_status = wrapped_result.status
                result = wrapped_result.result

                with self.lock:
                    state['backend'] = None
                    superseded = bool(state['superseded'])
                    user_cancel_requested = bool(
                        state['user_cancel_requested']
                    )
                    localization_ready = self.localization_ready.get(
                        robot_id,
                        True,
                    )
                    localization_state = self.localization_state.get(
                        robot_id,
                        'UNKNOWN',
                    )
                    recovery_expected = bool(
                        state.get('recovery_expected', False)
                    )

                    operator_paused = bool(
                        state.get(
                            'operator_paused',
                            False,
                        )
                    )

                    pause_cancel_expected = bool(
                        state.get(
                            'operator_pause_cancel_expected',
                            False,
                        )
                    )

                if superseded:
                    self.finish_front_goal(
                        goal_handle,
                        canceled_only_if_requested=False,
                    )
                    return self.failure_result(
                        f'{robot_id} goal was replaced by a newer goal.'
                    )

                if user_cancel_requested:
                    self.finish_front_goal(
                        goal_handle,
                        canceled_only_if_requested=True,
                    )
                    self.set_robot_status(
                        robot_id,
                        'CANCELED',
                        f'{robot_id} navigation was canceled by the user.',
                        state=state,
                    )
                    return result

                if (
                    backend_status
                    != GoalStatus.STATUS_SUCCEEDED
                    and (
                        operator_paused
                        or pause_cancel_expected
                    )
                ):
                    if operator_paused:
                        resumed = bool(
                            await self.wait_for_operator_resume_if_needed(
                                robot_id,
                                state,
                            )
                        )

                        if not resumed:
                            continue

                    else:
                        with self.lock:
                            state[
                                'operator_pause_cancel_expected'
                            ] = False

                            state[
                                'operator_resume_count'
                            ] = (
                                int(
                                    state.get(
                                        'operator_resume_count',
                                        0,
                                    )
                                )
                                + 1
                            )

                    self.set_robot_status(
                        robot_id,
                        'RESUMING',
                        (
                            f'{robot_id} operator pause '
                            'ended; resending the exact '
                            'goal with a fresh plan.'
                        ),
                        state=state,
                    )

                    backend_goal.pose.header.stamp = (
                        self.get_clock().now().to_msg()
                    )

                    continue

                if backend_status == GoalStatus.STATUS_CANCELED:
                    if (
                        recovery_expected
                        or (
                            not localization_ready
                            and localization_state not in {
                                'IDLE',
                                'UNKNOWN',
                                'LOCALIZATION_FAILED',
                            }
                        )
                    ):
                        self.set_robot_status(
                            robot_id,
                            'RECOVERING',
                            (
                                f'{robot_id} goal is preserved while localization '
                                f'is {localization_state}.'
                            ),
                            state=state,
                        )

                        ready_future = Future()
                        with self.lock:
                            state['recovery_ready_future'] = ready_future
                            state['recovery_expected'] = True
                            self.register_recovery_member_locked(robot_id)

                            if (
                                state['superseded']
                                or state['user_cancel_requested']
                            ):
                                ready_future.set_result(False)

                        recovered = bool(await ready_future)

                        with self.lock:
                            state['recovery_ready_future'] = None
                            invalidated = (
                                state['superseded']
                                or state['user_cancel_requested']
                            )

                        if not recovered or invalidated:
                            self.finish_front_goal(
                                goal_handle,
                                canceled_only_if_requested=(
                                    not state['superseded']
                                ),
                            )
                            if not state['superseded']:
                                self.set_robot_status(
                                    robot_id,
                                    'CANCELED',
                                    (
                                        f'{robot_id} preserved goal was canceled '
                                        'during localization recovery.'
                                    ),
                                    state=state,
                                )
                            return result

                        with self.lock:
                            state['localization_resume_count'] += 1
                            state['recovery_expected'] = False
                            state[
                                'physical_recovery_expected'
                            ] = False

                        self.set_robot_status(
                            robot_id,
                            'RESUMING',
                            (
                                f'{robot_id} localization is ready; resending '
                                'the newest preserved goal.'
                            ),
                            state=state,
                        )
                        continue

                    self.finish_front_goal(
                        goal_handle,
                        canceled_only_if_requested=True,
                    )
                    self.set_robot_status(
                        robot_id,
                        'CANCELED',
                        f'{robot_id} navigation was canceled.',
                        state=state,
                    )
                    return result

                # NORMAL_INITIAL_PLAN_ABORT_RETRY
                # A brand-new goal that aborts before publishing any path is
                # normally a transient planner/costmap-start condition, not
                # proof that the robot is trapped at a shelf. Retry a fresh
                # plan a bounded number of times before allowing the shelf
                # escape state machine to take over.
                if (
                    backend_status == GoalStatus.STATUS_ABORTED
                    and resume_count == 0
                    and not shelf_escape_retry_send
                ):
                    with self.lock:
                        send_wall = state.get('backend_send_wall_time')
                        retry_count = int(
                            state.get(
                                'normal_initial_plan_abort_retry_count',
                                0,
                            )
                        )
                        has_current_goal_path = bool(
                            state.get('stored_raw_path') is not None
                            or state.get('stored_smoothed_path') is not None
                        )

                    elapsed_wall = (
                        time.monotonic() - float(send_wall)
                        if send_wall is not None
                        else float('inf')
                    )

                    if (
                        not has_current_goal_path
                        and elapsed_wall
                        <= self.normal_initial_plan_abort_window_wall_sec
                        and retry_count
                        < self.normal_initial_plan_abort_max_retries
                    ):
                        with self.lock:
                            state[
                                'normal_initial_plan_abort_retry_count'
                            ] = retry_count + 1

                        self.get_logger().warning(
                            'NORMAL GOAL FAST-ABORT RETRY | no path was '
                            'published yet; clearing costmaps and requesting '
                            'a fresh plan before any shelf escape | '
                            f'robot={robot_id} | '
                            f'elapsed={elapsed_wall:.3f} wall s | '
                            f'attempt={retry_count + 1}/'
                            f'{self.normal_initial_plan_abort_max_retries}'
                        )

                        self.set_robot_status(
                            robot_id,
                            'REPLANNING',
                            (
                                f'{robot_id} initial planning aborted before '
                                'a usable path was published; retrying a '
                                'fresh plan before considering obstacle escape.'
                            ),
                            state=state,
                        )

                        await self.clear_costmaps_after_shelf_escape(
                            robot_id
                        )
                        await self.wall_sleep(
                            self.normal_initial_plan_abort_retry_delay_wall_sec
                        )

                        backend_goal.behavior_tree = (
                            self.recovery_resume_bt_xml
                        )
                        backend_goal.pose.header.stamp = (
                            self.get_clock().now().to_msg()
                        )
                        continue

                # RECOVERY_RESUME_FAST_EMPTY_PATH_RETRY
                if (
                    backend_status == GoalStatus.STATUS_ABORTED
                    and (
                        resume_count > 0
                        or shelf_escape_retry_send
                    )
                ):
                    with self.lock:
                        send_wall = state.get('backend_send_wall_time')
                        fast_retry_count = int(
                            state.get(
                                'resume_fast_abort_retry_count',
                                0,
                            )
                        )

                    elapsed_wall = (
                        time.monotonic() - float(send_wall)
                        if send_wall is not None
                        else float('inf')
                    )

                    if (
                        elapsed_wall <= 2.0
                        and fast_retry_count < 2
                    ):
                        with self.lock:
                            state[
                                'resume_fast_abort_retry_count'
                            ] = fast_retry_count + 1

                        self.get_logger().warning(
                            'RECOVERY RESUME | backend aborted before a '
                            'usable path was established; retrying with a '
                            'fresh planner/smoother blackboard | '
                            f'robot={robot_id} | '
                            f'elapsed={elapsed_wall:.3f} wall s | '
                            f'attempt={fast_retry_count + 1}/2'
                        )

                        self.set_robot_status(
                            robot_id,
                            'RESUMING',
                            (
                                f'{robot_id} recovery resume produced no '
                                'usable path; retrying a completely fresh '
                                'plan before declaring ABORTED.'
                            ),
                            state=state,
                        )

                        backend_goal.pose.header.stamp = (
                            self.get_clock().now().to_msg()
                        )
                        continue

                if backend_status == GoalStatus.STATUS_ABORTED:
                    # NORMAL_NAV_FIRST_EMERGENCY_ABORT_POLICY_V1
                    # Backend failure is not automatically an emergency.
                    # Let normal Nav2 replan first. Physical shelf recovery
                    # is permitted only after two complete normal failures.
                    with self.lock:
                        completed_normal_failures = int(
                            state.get(
                                'normal_navigation_abort_retry_count',
                                0,
                            )
                        )

                    shelf_check_attempted = (
                        completed_normal_failures >= 2
                    )

                    escaped = False

                    if shelf_check_attempted:
                        escaped = await self.attempt_auto_shelf_escape(
                            robot_id,
                            state,
                        )

                    with self.lock:
                        canceled_during_escape = bool(
                            state.get('user_cancel_requested', False)
                        )
                        superseded_during_escape = bool(
                            state.get('superseded', False)
                        )

                    if superseded_during_escape:
                        self.finish_front_goal(
                            goal_handle,
                            canceled_only_if_requested=False,
                        )
                        return self.failure_result(
                            f'{robot_id} goal was replaced during escape.'
                        )

                    if canceled_during_escape:
                        self.finish_front_goal(
                            goal_handle,
                            canceled_only_if_requested=True,
                        )
                        self.set_robot_status(
                            robot_id,
                            'CANCELED',
                            (
                                f'{robot_id} navigation and active escape '
                                'actions were canceled by the user; hard stop '
                                'remains active until a new goal is accepted.'
                            ),
                            state=state,
                        )
                        return result

                    if escaped:
                        self.get_logger().warning(
                            'CONFIRMED CLOSE-OBSTACLE RECOVERY COMPLETE | '
                            f'robot={robot_id} | '
                            'resuming the exact current goal.'
                        )

                        backend_goal.pose.header.stamp = (
                            self.get_clock().now().to_msg()
                        )
                        continue

                    if shelf_check_attempted:
                        with self.lock:
                            shelf_status_text = str(
                                self.shelf_escape_status.get(
                                    robot_id,
                                    'UNKNOWN',
                                )
                            )

                        shelf_prefix = (
                            shelf_status_text
                            .split('|', 1)[0]
                            .strip()
                            .upper()
                        )

                        if shelf_prefix == 'BLOCKED':
                            emergency_message = (
                                f'{robot_id} emergency stop: '
                                'normal Nav2 could not free the robot, '
                                'a close obstacle was confirmed, and '
                                'rear safety clearance became blocked. '
                                f'escape_status={shelf_status_text}'
                            )

                            emergency_result = self.failure_result(
                                emergency_message
                            )

                            goal_handle.abort()

                            self.set_robot_status(
                                robot_id,
                                'ABORTED',
                                emergency_message,
                                state=state,
                            )

                            return emergency_result

                    # OPEN_SPACE_ABORT_REPLAN_RETRY
                    # NORMAL_NAV_FIRST_EMERGENCY_ABORT_POLICY_V1
                    # Open-space planner/controller failure is not an
                    # emergency. Keep the same front goal alive and request
                    # another completely fresh Nav2 path. This is not capped;
                    # the user may replace or cancel the goal at any time.
                    with self.lock:
                        normal_retry_count = (
                            int(
                                state.get(
                                    'normal_navigation_abort_retry_count',
                                    0,
                                )
                            )
                            + 1
                        )

                        state[
                            'normal_navigation_abort_retry_count'
                        ] = normal_retry_count

                        state['escape_failure_detail'] = ''

                    self.get_logger().warning(
                        'NORMAL NAVIGATION CONTINUES | '
                        'temporary backend failure is not an emergency | '
                        f'robot={robot_id} | '
                        f'normal_failure_count={normal_retry_count}'
                    )

                    self.set_robot_status(
                        robot_id,
                        'REPLANNING',
                        (
                            f'{robot_id} is continuing toward the same '
                            'current goal with a fresh normal Nav2 path. '
                            'Shelf recovery remains inactive unless repeated '
                            'failure and real obstacle proximity are confirmed.'
                        ),
                        state=state,
                    )

                    await self.clear_costmaps_after_shelf_escape(
                        robot_id
                    )

                    await self.wall_sleep(
                        self.normal_navigation_abort_retry_delay_wall_sec
                    )

                    backend_goal.behavior_tree = (
                        self.recovery_resume_bt_xml
                    )

                    backend_goal.pose.header.stamp = (
                        self.get_clock().now().to_msg()
                    )

                    continue

                if backend_status == GoalStatus.STATUS_SUCCEEDED:
                    # PATH_ALIGNED_ESCAPE_AND_REACHED_HARD_STOP
                    # Publish REACHED first so the final velocity gate begins
                    # continuously publishing zero before the front action is
                    # reported successful to RViz or a route manager.
                    self.set_robot_status(
                        robot_id,
                        'REACHED',
                        (
                            f'{robot_id} reached its Nav2 goal and is '
                            'hard-stopped until a new backend goal is accepted.'
                        ),
                        state=state,
                    )
                    goal_handle.succeed()
                    return result

                escape_failure_detail = str(
                    state.get('escape_failure_detail', '')
                ).strip()
                error_message = (
                    escape_failure_detail
                    if escape_failure_detail
                    else (
                        result.error_msg
                        if result.error_msg
                        else (
                            f'{robot_id} navigation aborted with '
                            f'back-end status {backend_status}.'
                        )
                    )
                )
                goal_handle.abort()
                self.set_robot_status(
                    robot_id,
                    'ABORTED',
                    error_message,
                    state=state,
                )
                return result

            result = self.failure_result(
                f'{robot_id} router stopped before navigation completed.'
            )
            goal_handle.abort()
            return result

        except Exception as error:
            message = f'Router exception for {robot_id}: {error}'
            self.get_logger().error(message)
            result = self.failure_result(message)

            try:
                goal_handle.abort()
            except Exception:
                pass

            self.set_robot_status(
                robot_id,
                'ERROR',
                message,
                state=state,
            )
            return result

        finally:
            operator_resume_future = None
            shelf_escape_future = None

            with self.lock:
                operator_resume_future = state.get(
                    'operator_resume_future'
                )

                shelf_escape_future = state.get(
                    'shelf_escape_future'
                )
                current = self.active_goals.get(robot_id)
                if current is state:
                    self.active_goals.pop(robot_id, None)

                self.reserved_robots.discard(robot_id)
                self.cancel_pending_robots.discard(robot_id)
                self.pause_pending_robots.discard(robot_id)
                self.recovery_cohort_members.discard(robot_id)
                self.recovery_cohort_candidates.discard(robot_id)

            if (
                operator_resume_future is not None
                and not operator_resume_future.done()
            ):
                operator_resume_future.set_result(
                    False
                )

            if (
                shelf_escape_future is not None
                and not shelf_escape_future.done()
            ):
                shelf_escape_future.set_result(
                    'ABORTED | router goal finished'
                )

            self.publish_active_robots()
            self.publish_all_robot_statuses(
                event='ACTIVE_SET_UPDATED',
                description='Per-robot active goal set refreshed.',
            )

    def feedback_callback(
        self,
        front_goal_handle,
        robot_id: str,
        state: dict,
        feedback_message,
    ) -> None:
        # Never let delayed feedback from a canceled/replaced backend release
        # the hard-stop latch or overwrite the current replacement status.
        with self.lock:
            if (
                self.active_goals.get(robot_id) is not state
                or state.get('user_cancel_requested', False)
                or state.get('superseded', False)
                or state.get('operator_paused', False)
                or state.get(
                    'operator_pause_cancel_expected',
                    False,
                )
            ):
                return

        feedback = feedback_message.feedback

        wall_now = time.monotonic()
        last_forward = self.last_feedback_forward_wall.get(robot_id, 0.0)
        if wall_now - last_forward >= 1.0 / self.feedback_forward_rate_hz:
            self.last_feedback_forward_wall[robot_id] = wall_now
            try:
                front_goal_handle.publish_feedback(feedback)
            except Exception as error:
                self.get_logger().warning(
                    f'Could not forward {robot_id} feedback: {error}'
                )

        now_ns = self.get_clock().now().nanoseconds
        last_ns = self.last_feedback_status_ns.get(robot_id, 0)

        if now_ns - last_ns < 1_000_000_000:
            return

        self.last_feedback_status_ns[robot_id] = now_ns
        self.set_robot_status(
            robot_id,
            'NAVIGATING',
            (
                f'distance_remaining={feedback.distance_remaining:.3f} m, '
                f'recoveries={feedback.number_of_recoveries}'
            ),
            state=state,
        )

    def publish_selection(self) -> None:
        with self.lock:
            selected = self.selected_robot

        message = String()
        message.data = selected
        self.selected_robot_publisher.publish(message)

    def publish_active_robots(self) -> None:
        with self.lock:
            active = sorted(self.active_goals.keys())
            reserved = sorted(self.reserved_robots)

        combined = sorted(set(active + reserved))
        active_text = ','.join(combined) if combined else 'none'
        if active_text == self.last_published_active_robots:
            return
        self.last_published_active_robots = active_text
        message = String()
        message.data = active_text
        self.active_robots_publisher.publish(message)

    def set_robot_status(
        self,
        robot_id: str,
        status: str,
        description: str,
        state: Optional[dict] = None,
    ) -> None:
        with self.lock:
            if (
                state is not None
                and self.active_goals.get(robot_id) is not state
            ):
                return

            motion_statuses = {
                'SENDING',
                'REPLACING',
                'PLANNING',
                'REPLANNING',
                'RESUMING',
                'ESCAPE_RETRY',
                'NAVIGATING',
                'ESCAPE_ALIGNING',
                'ESCAPE_CHECK',
                'ESCAPING',
                'ESCAPE_PLANNING',
            }

            if (
                state is not None
                and state.get(
                    'operator_paused',
                    False,
                )
                and str(status).upper()
                in motion_statuses
            ):
                status = 'PAUSED'

                description = (
                    f'{robot_id} exact front '
                    'Nav2 goal is paused and preserved.'
                )

            self.robot_status[robot_id] = str(status)
            self.robot_status_detail[robot_id] = str(description)

            per_robot_text = (
                f'{self.robot_status[robot_id]} | '
                f'{self.robot_status_detail[robot_id]}'
            )

        if self.last_published_per_robot_status.get(robot_id) != per_robot_text:
            self.last_published_per_robot_status[robot_id] = per_robot_text
            per_robot_message = String()
            per_robot_message.data = per_robot_text
            self.robot_status_publishers[robot_id].publish(
                per_robot_message
            )

        self.publish_all_robot_statuses(
            event=status,
            description=description,
        )

    def publish_all_robot_statuses(
        self,
        event: str = '',
        description: str = '',
    ) -> None:
        with self.lock:
            selected = self.selected_robot
            active = sorted(self.active_goals.keys())
            reserved = sorted(self.reserved_robots)
            status_copy = dict(self.robot_status)

        combined = sorted(set(active + reserved))
        active_text = ','.join(combined) if combined else 'none'

        statuses_text = ' | '.join(
            f'{robot_id}={status_copy.get(robot_id, "IDLE")}'
            for robot_id in self.robot_actions
        )

        if statuses_text != self.last_published_statuses_text:
            self.last_published_statuses_text = statuses_text
            status_only_message = String()
            status_only_message.data = statuses_text
            self.robot_statuses_publisher.publish(
                status_only_message
            )

        aggregate_text = (
            f'{statuses_text} | selected={selected} | '
            f'active={active_text}'
        )
        if event:
            aggregate_text += f' | event={event}'
        if description:
            aggregate_text += f' | {description}'

        if aggregate_text != self.last_published_aggregate_status:
            self.last_published_aggregate_status = aggregate_text
            aggregate_message = String()
            aggregate_message.data = aggregate_text
            self.status_publisher.publish(aggregate_message)

    @staticmethod
    def failure_result(message: str) -> NavigateToPose.Result:
        result = NavigateToPose.Result()
        result.error_code = 1
        result.error_msg = str(message)
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MultiRobotNav2GoalRouter()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


