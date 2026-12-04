#!/usr/bin/env python3
# OMOKAI_OLD_PAUSE_RESUME_UNIFIED_FLEET_TRACTION_TUNED_V1
# OMOKAI_FLEET_F2_V1_7_FLEET_STATE_EXECUTOR_CPU_TUNING
# OMOKAI_FLEET_F1_2_JAZZY_LIFECYCLE_HOTFIX_V1
# OMOKAI_FLEET_F1_3_CONTINUOUS_TF_POSE_AGGREGATION_V1
"""Fleet ownership, health aggregation, and mission-mode foundation.

F1 is intentionally motion-neutral: it does not send NavigateToPose, FollowPath,
or cmd_vel commands. It creates one authoritative fleet state, rejects competing
movement ownership, and provides the typed API used by later formation, region,
search, and regroup stages.
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped
from omokai_fleet_interfaces.msg import FleetAgentState, FleetState
from omokai_fleet_interfaces.srv import ReportTargetFound, SetFleetMode
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


ACTIVE_MODES = {'FORMATION', 'DISTRIBUTED', 'REGROUP'}
VALID_MODES = {'IDLE', 'FORMATION', 'DISTRIBUTED', 'REGROUP', 'PAUSED'}
VALID_FORMATIONS = {'NONE', 'COLUMN', 'WEDGE', 'SIDE_BY_SIDE'}


@dataclass
class AgentRuntime:
    robot_id: str
    amcl_pose_topic: str
    base_frame: str
    localization_ready_topic: str
    localization_state_topic: str
    navigation_status_topic: str
    route_active_topic: str
    route_status_topic: str

    pose: Optional[Pose] = None
    pose_wall: float = 0.0
    localization_ready: bool = False
    localization_state: str = 'UNKNOWN'
    navigation_state: str = 'UNKNOWN'
    route_active: bool = False
    route_state: str = 'UNKNOWN'
    assigned_mode: str = 'IDLE'
    assigned_task: str = ''
    detail: str = 'waiting_for_inputs'


class FleetStateManager(Node):
    """Central, motion-neutral owner of fleet operating mode and readiness."""

    def __init__(self) -> None:
        super().__init__('omokai_fleet_state_manager')
        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        self.declare_parameter('robot_ids', ['robot_1', 'robot_2', 'robot_3'])
        self.declare_parameter(
            'amcl_pose_topics',
            [
                '/robot_1/amcl_pose',
                '/omokai_tb3_rgbd1/amcl_pose',
                '/omokai_tb3_rgbd2/amcl_pose',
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
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('tf_lookup_timeout_sec', 0.05)
        self.declare_parameter(
            'localization_ready_topics',
            [
                '/omokai/robot_1/localization/ready',
                '/omokai/robot_2/localization/ready',
                '/omokai/robot_3/localization/ready',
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
            'navigation_status_topics',
            [
                '/omokai/navigation/robot_1/status',
                '/omokai/navigation/robot_2/status',
                '/omokai/navigation/robot_3/status',
            ],
        )
        self.declare_parameter(
            'route_active_topics',
            [
                '/omokai/routes/robot_1/active',
                '/omokai/routes/robot_2/active',
                '/omokai/routes/robot_3/active',
            ],
        )
        self.declare_parameter(
            'route_status_topics',
            [
                '/omokai/routes/robot_1/status',
                '/omokai/routes/robot_2/status',
                '/omokai/routes/robot_3/status',
            ],
        )
        self.declare_parameter('pose_stale_sec', 1.50)
        self.declare_parameter('publish_hz', 5.0)
        self.declare_parameter('require_all_localized_for_active_mode', True)
        self.declare_parameter('reject_active_route_ownership', True)

        robot_ids = self._string_list('robot_ids')
        amcl_topics = self._string_list('amcl_pose_topics')
        base_frames = self._string_list('base_frames')
        ready_topics = self._string_list('localization_ready_topics')
        state_topics = self._string_list('localization_state_topics')
        nav_topics = self._string_list('navigation_status_topics')
        route_active_topics = self._string_list('route_active_topics')
        route_status_topics = self._string_list('route_status_topics')

        arrays = {
            'amcl_pose_topics': amcl_topics,
            'base_frames': base_frames,
            'localization_ready_topics': ready_topics,
            'localization_state_topics': state_topics,
            'navigation_status_topics': nav_topics,
            'route_active_topics': route_active_topics,
            'route_status_topics': route_status_topics,
        }
        if not robot_ids:
            raise RuntimeError('robot_ids must not be empty')
        if len(set(robot_ids)) != len(robot_ids):
            raise RuntimeError('robot_ids contains duplicate entries')
        for name, values in arrays.items():
            if len(values) != len(robot_ids):
                raise RuntimeError(
                    f'{name} has {len(values)} values, expected {len(robot_ids)}'
                )

        self.global_frame = str(self.get_parameter('global_frame').value).strip() or 'map'
        self.tf_lookup_timeout_sec = max(
            0.0, float(self.get_parameter('tf_lookup_timeout_sec').value)
        )
        self.pose_stale_sec = max(
            0.20, float(self.get_parameter('pose_stale_sec').value)
        )
        self.require_all_localized = bool(
            self.get_parameter('require_all_localized_for_active_mode').value
        )
        self.reject_active_route_ownership = bool(
            self.get_parameter('reject_active_route_ownership').value
        )
        publish_hz = max(0.5, float(self.get_parameter('publish_hz').value))

        self.agents: Dict[str, AgentRuntime] = {}
        for index, robot_id in enumerate(robot_ids):
            self.agents[robot_id] = AgentRuntime(
                robot_id=robot_id,
                amcl_pose_topic=amcl_topics[index],
                base_frame=base_frames[index],
                localization_ready_topic=ready_topics[index],
                localization_state_topic=state_topics[index],
                navigation_status_topic=nav_topics[index],
                route_active_topic=route_active_topics[index],
                route_status_topic=route_status_topics[index],
            )

        self.mode = 'IDLE'
        self.pre_pause_mode = 'IDLE'
        self.formation = 'NONE'
        self.pre_pause_formation = 'NONE'
        self.phase = 'FOUNDATION_READY'
        self.mission_id = ''
        self.detail = 'F1 motion-neutral fleet foundation active'
        self.paused = False
        self.finder_robot = ''
        self.target_class = ''
        self.target_pose = Pose()
        self.target_latched = False

        # F1.3 obtains the continuously current map-frame pose from TF.
        # AMCL pose messages remain as a retained fallback, but their publication
        # rate is motion-dependent and therefore is not a valid freshness clock.
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(
            self.tf_buffer, self, spin_thread=False
        )

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        amcl_pose_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.state_pub = self.create_publisher(
            FleetState, '/omokai/fleet/state', retained_qos
        )
        self.state_json_pub = self.create_publisher(
            String, '/omokai/fleet/state_json', retained_qos
        )
        self.ready_pub = self.create_publisher(
            Bool, '/omokai/fleet/ready', retained_qos
        )
        self.target_json_pub = self.create_publisher(
            String, '/omokai/fleet/target_found', retained_qos
        )

        self._subscription_handles = []
        for robot_id, agent in self.agents.items():
            self._subscription_handles.extend(
                [
                    self.create_subscription(
                        PoseWithCovarianceStamped,
                        agent.amcl_pose_topic,
                        lambda msg, rid=robot_id: self._pose_cb(rid, msg),
                        amcl_pose_qos,
                        callback_group=self.callback_group,
                    ),
                    self.create_subscription(
                        Bool,
                        agent.localization_ready_topic,
                        lambda msg, rid=robot_id: self._ready_cb(rid, msg),
                        retained_qos,
                        callback_group=self.callback_group,
                    ),
                    self.create_subscription(
                        String,
                        agent.localization_state_topic,
                        lambda msg, rid=robot_id: self._localization_state_cb(rid, msg),
                        retained_qos,
                        callback_group=self.callback_group,
                    ),
                    self.create_subscription(
                        String,
                        agent.navigation_status_topic,
                        lambda msg, rid=robot_id: self._navigation_state_cb(rid, msg),
                        retained_qos,
                        callback_group=self.callback_group,
                    ),
                    self.create_subscription(
                        Bool,
                        agent.route_active_topic,
                        lambda msg, rid=robot_id: self._route_active_cb(rid, msg),
                        retained_qos,
                        callback_group=self.callback_group,
                    ),
                    self.create_subscription(
                        String,
                        agent.route_status_topic,
                        lambda msg, rid=robot_id: self._route_state_cb(rid, msg),
                        retained_qos,
                        callback_group=self.callback_group,
                    ),
                ]
            )

        self.set_mode_srv = self.create_service(
            SetFleetMode,
            '/omokai/fleet/set_mode',
            self._set_mode_cb,
            callback_group=self.callback_group,
        )
        self.report_target_srv = self.create_service(
            ReportTargetFound,
            '/omokai/fleet/report_target_found',
            self._report_target_cb,
            callback_group=self.callback_group,
        )
        self.pause_srv = self.create_service(
            Trigger,
            '/omokai/fleet/pause',
            self._pause_cb,
            callback_group=self.callback_group,
        )
        self.resume_srv = self.create_service(
            Trigger,
            '/omokai/fleet/resume',
            self._resume_cb,
            callback_group=self.callback_group,
        )
        self.cancel_srv = self.create_service(
            Trigger,
            '/omokai/fleet/cancel',
            self._cancel_cb,
            callback_group=self.callback_group,
        )
        self.clear_target_srv = self.create_service(
            Trigger,
            '/omokai/fleet/clear_target',
            self._clear_target_cb,
            callback_group=self.callback_group,
        )

        self.timer = self.create_timer(
            1.0 / publish_hz,
            self._publish_state,
            callback_group=self.callback_group,
        )

        self.get_logger().info('===============================================')
        self.get_logger().info('Omokai Fleet F1 Foundation started')
        self.get_logger().info(f'Agents: {list(self.agents)}')
        self.get_logger().info(
            f'Live pose source: TF {self.global_frame} -> '
            f'{[agent.base_frame for agent in self.agents.values()]}'
        )
        self.get_logger().info('Motion commands: DISABLED in F1')
        self.get_logger().info('Fleet pause/resume: exact multi_robot_route_manager front-action lifecycle; F2 cancels complete router actions and creates fresh actions for preserved fleet targets')
        self.get_logger().info('Open-RMF dependency: NONE')
        self.get_logger().info('===============================================')
        self._publish_state()

    def _string_list(self, name: str) -> List[str]:
        return [
            str(value).strip()
            for value in self.get_parameter(name).value
            if str(value).strip()
        ]

    @staticmethod
    def _copy_pose(source: Pose) -> Pose:
        pose = Pose()
        pose.position.x = float(source.position.x)
        pose.position.y = float(source.position.y)
        pose.position.z = float(source.position.z)
        pose.orientation.x = float(source.orientation.x)
        pose.orientation.y = float(source.orientation.y)
        pose.orientation.z = float(source.orientation.z)
        pose.orientation.w = float(source.orientation.w)
        return pose

    def _refresh_tf_poses(self) -> None:
        """Refresh every robot pose from the live map-to-base TF chain."""
        for robot_id, agent in self.agents.items():
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.global_frame,
                    agent.base_frame,
                    Time(),
                    timeout=Duration(seconds=self.tf_lookup_timeout_sec),
                )
            except TransformException:
                continue

            pose = Pose()
            pose.position.x = float(transform.transform.translation.x)
            pose.position.y = float(transform.transform.translation.y)
            pose.position.z = float(transform.transform.translation.z)
            pose.orientation.x = float(transform.transform.rotation.x)
            pose.orientation.y = float(transform.transform.rotation.y)
            pose.orientation.z = float(transform.transform.rotation.z)
            pose.orientation.w = float(transform.transform.rotation.w)

            with self.lock:
                current = self.agents[robot_id]
                current.pose = pose
                current.pose_wall = time.monotonic()
                current.detail = (
                    f'live_tf_pose:{self.global_frame}->{current.base_frame}'
                )

    def _pose_cb(self, robot_id: str, msg: PoseWithCovarianceStamped) -> None:
        with self.lock:
            agent = self.agents[robot_id]
            agent.pose = self._copy_pose(msg.pose.pose)
            agent.pose_wall = time.monotonic()
            agent.detail = 'retained_amcl_pose_fallback'

    def _ready_cb(self, robot_id: str, msg: Bool) -> None:
        with self.lock:
            self.agents[robot_id].localization_ready = bool(msg.data)

    def _localization_state_cb(self, robot_id: str, msg: String) -> None:
        with self.lock:
            self.agents[robot_id].localization_state = str(msg.data).strip() or 'UNKNOWN'

    def _navigation_state_cb(self, robot_id: str, msg: String) -> None:
        value = str(msg.data).strip()
        # Router status may be JSON or a compact state string. Preserve the raw
        # value while extracting a stable state when possible.
        extracted = value or 'UNKNOWN'
        if value.startswith('{'):
            try:
                payload = json.loads(value)
                extracted = str(
                    payload.get('state', payload.get('status', value))
                ).strip() or 'UNKNOWN'
            except (json.JSONDecodeError, TypeError, ValueError):
                pass
        with self.lock:
            self.agents[robot_id].navigation_state = extracted

    def _route_active_cb(self, robot_id: str, msg: Bool) -> None:
        with self.lock:
            self.agents[robot_id].route_active = bool(msg.data)

    def _route_state_cb(self, robot_id: str, msg: String) -> None:
        value = str(msg.data).strip()
        extracted = value or 'UNKNOWN'
        if value.startswith('{'):
            try:
                payload = json.loads(value)
                extracted = str(
                    payload.get('state', payload.get('status', value))
                ).strip() or 'UNKNOWN'
            except (json.JSONDecodeError, TypeError, ValueError):
                pass
        with self.lock:
            self.agents[robot_id].route_state = extracted

    def _agent_pose_ready(self, agent: AgentRuntime, now_wall: float) -> bool:
        return (
            agent.pose is not None
            and agent.pose_wall > 0.0
            and (now_wall - agent.pose_wall) <= self.pose_stale_sec
        )

    def _all_agents_ready_locked(self, now_wall: Optional[float] = None) -> bool:
        now = time.monotonic() if now_wall is None else now_wall
        return all(
            self._agent_pose_ready(agent, now) and agent.localization_ready
            for agent in self.agents.values()
        )

    def _active_route_owners_locked(self) -> List[str]:
        return [
            agent.robot_id for agent in self.agents.values() if agent.route_active
        ]

    def _set_mode_cb(
        self,
        request: SetFleetMode.Request,
        response: SetFleetMode.Response,
    ) -> SetFleetMode.Response:
        mode = str(request.mode).strip().upper()
        formation = str(request.formation).strip().upper() or 'NONE'
        mission_id = str(request.mission_id).strip()
        request_detail = str(request.detail).strip()

        # SELECTED-LEADER STAGE 2F-B3.1
        #
        # Active Fleet admission must use a TF snapshot taken at the time of
        # the request, rather than depending only on the last periodic Fleet
        # state refresh. The existing freshness/localization checks below are
        # intentionally preserved unchanged and remain fail-closed.
        if mode in ACTIVE_MODES:
            self._refresh_tf_poses()

        with self.lock:
            if mode not in VALID_MODES:
                response.success = False
                response.active_mode = self.mode
                response.active_formation = self.formation
                response.message = (
                    f'Invalid mode {mode!r}; valid modes={sorted(VALID_MODES)}'
                )
                return response

            if formation not in VALID_FORMATIONS:
                response.success = False
                response.active_mode = self.mode
                response.active_formation = self.formation
                response.message = (
                    f'Invalid formation {formation!r}; '
                    f'valid formations={sorted(VALID_FORMATIONS)}'
                )
                return response

            if mode != 'FORMATION' and formation != 'NONE':
                response.success = False
                response.active_mode = self.mode
                response.active_formation = self.formation
                response.message = (
                    f'Formation {formation} is only valid with mode=FORMATION'
                )
                return response

            if mode == 'FORMATION' and formation == 'NONE':
                response.success = False
                response.active_mode = self.mode
                response.active_formation = self.formation
                response.message = 'FORMATION mode requires COLUMN, WEDGE, or SIDE_BY_SIDE'
                return response

            if mode in ACTIVE_MODES:
                if self.require_all_localized and not self._all_agents_ready_locked():
                    response.success = False
                    response.active_mode = self.mode
                    response.active_formation = self.formation
                    response.message = (
                        'Fleet mode rejected: one or more robots do not have a '
                        'fresh map-frame TF pose and localization_ready=true'
                    )
                    return response

                route_owners = self._active_route_owners_locked()
                if self.reject_active_route_ownership and route_owners:
                    response.success = False
                    response.active_mode = self.mode
                    response.active_formation = self.formation
                    response.message = (
                        'Fleet mode rejected: existing route manager still owns '
                        f'robot motion for {route_owners}. Pause/cancel those routes first.'
                    )
                    return response

            self.mode = mode
            self.formation = formation if mode == 'FORMATION' else 'NONE'
            self.paused = mode == 'PAUSED'
            self.mission_id = mission_id
            self.phase = f'{mode}_READY'
            self.detail = request_detail or f'fleet_mode_set_to_{mode.lower()}'

            for agent in self.agents.values():
                agent.assigned_mode = mode
                agent.assigned_task = mission_id

            response.success = True
            response.active_mode = self.mode
            response.active_formation = self.formation
            response.message = (
                f'Fleet ownership set to mode={self.mode}, '
                f'formation={self.formation}. F1 does not move robots.'
            )

        self._publish_state()
        return response

    def _report_target_cb(
        self,
        request: ReportTargetFound.Request,
        response: ReportTargetFound.Response,
    ) -> ReportTargetFound.Response:
        finder = str(request.finder_robot).strip()
        mission_id = str(request.mission_id).strip()
        target_class = str(request.target_class).strip()

        with self.lock:
            if finder not in self.agents:
                response.accepted = False
                response.newly_latched = False
                response.message = f'Unknown finder_robot={finder!r}'
                return response
            if self.mode != 'DISTRIBUTED':
                response.accepted = False
                response.newly_latched = False
                response.message = (
                    f'TARGET_FOUND is accepted only in DISTRIBUTED mode; '
                    f'active mode={self.mode}'
                )
                return response
            if self.mission_id and mission_id and mission_id != self.mission_id:
                response.accepted = False
                response.newly_latched = False
                response.message = (
                    f'Mission mismatch: active={self.mission_id!r}, '
                    f'reported={mission_id!r}'
                )
                return response

            if self.target_latched:
                response.accepted = True
                response.newly_latched = False
                response.message = (
                    f'Target already latched by {self.finder_robot}; '
                    'first confirmed finder remains authoritative'
                )
                return response

            self.target_latched = True
            self.finder_robot = finder
            self.target_class = target_class
            self.target_pose = self._copy_pose(request.target_pose.pose)
            self.phase = 'TARGET_FOUND_LATCHED'
            self.detail = (
                f'target={target_class or "unspecified"}; finder={finder}; '
                f'confidence={float(request.confidence):.3f}; '
                f'evidence={str(request.evidence_uri).strip()}'
            )
            self.agents[finder].assigned_task = 'FINDER_HOLD_PENDING_FUTURE_STAGE'
            for robot_id, agent in self.agents.items():
                if robot_id != finder:
                    agent.assigned_task = 'NON_FINDER_REGROUP_PENDING_FUTURE_STAGE'

            response.accepted = True
            response.newly_latched = True
            response.message = (
                'Target latched. F1 records the coordination decision only; '
                'search cancellation and regroup motion arrive in later stages.'
            )

        self._publish_target_event(request)
        self._publish_state()
        return response

    def _pause_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self.lock:
            if self.paused:
                response.success = True
                response.message = 'Fleet is already PAUSED'
                return response
            self.pre_pause_mode = self.mode
            self.pre_pause_formation = self.formation
            self.mode = 'PAUSED'
            self.formation = 'NONE'
            self.paused = True
            self.phase = 'PAUSED'
            self.detail = 'fleet_foundation_paused; no motion command was issued'
            for agent in self.agents.values():
                agent.assigned_mode = 'PAUSED'
            response.success = True
            response.message = 'Fleet foundation state paused; robot motion is not controlled in F1'
        self._publish_state()
        return response

    def _resume_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """Release fleet pause ownership for route-style fresh-action resume.

        A transient localization sample must not reject the operator command.
        F2 preserves each active fleet stage target, waits for complete front
        action cancellation, and creates a brand-new router action after its
        normal readiness/hold-clear checks pass.
        """
        with self.lock:
            if not self.paused:
                response.success = False
                response.message = 'Fleet is not PAUSED'
                return response
            target_mode = self.pre_pause_mode
            target_formation = self.pre_pause_formation
            route_owners = self._active_route_owners_locked()
            if (
                target_mode in ACTIVE_MODES
                and self.reject_active_route_ownership
                and route_owners
            ):
                response.success = False
                response.message = (
                    f'Resume rejected: route ownership active for {route_owners}'
                )
                return response

            self.mode = target_mode
            self.formation = (
                target_formation if target_mode == 'FORMATION' else 'NONE'
            )
            self.paused = False
            self.phase = f'{self.mode}_RESUME_PENDING'
            self.detail = (
                'fleet_resume_accepted; F2 will create fresh front router actions '
                'for preserved fleet targets after readiness confirmation'
            )
            for agent in self.agents.values():
                agent.assigned_mode = self.mode
            response.success = True
            response.message = (
                f'Fleet resume accepted for {self.mode}/{self.formation}; '
                'active fleet stages use the same cancel-terminal-and-fresh-front-action '
                'lifecycle as the working Multi-Robot Route Manager.'
            )
        self._publish_state()
        return response

    def _cancel_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self.lock:
            self.mode = 'IDLE'
            self.formation = 'NONE'
            self.phase = 'CANCELED'
            self.paused = False
            self.mission_id = ''
            self.detail = 'fleet_foundation_canceled; existing robot navigation untouched'
            for agent in self.agents.values():
                agent.assigned_mode = 'IDLE'
                agent.assigned_task = ''
            response.success = True
            response.message = (
                'Fleet foundation ownership cleared. F1 does not cancel existing Nav2/route goals.'
            )
        self._publish_state()
        return response

    def _clear_target_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        with self.lock:
            self.target_latched = False
            self.finder_robot = ''
            self.target_class = ''
            self.target_pose = Pose()
            if self.mode == 'DISTRIBUTED':
                self.phase = 'DISTRIBUTED_READY'
            self.detail = 'target_latch_cleared'
            response.success = True
            response.message = 'Target-found latch cleared'
        self._publish_state()
        return response

    def _agent_message_locked(
        self, agent: AgentRuntime, now_wall: float
    ) -> FleetAgentState:
        msg = FleetAgentState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame
        msg.robot_id = agent.robot_id
        msg.pose_ready = self._agent_pose_ready(agent, now_wall)
        msg.localization_ready = bool(agent.localization_ready)
        msg.route_active = bool(agent.route_active)
        if agent.pose is not None:
            msg.pose = self._copy_pose(agent.pose)
        msg.pose_age_sec = (
            float(now_wall - agent.pose_wall)
            if agent.pose_wall > 0.0
            else math.inf
        )
        msg.localization_state = agent.localization_state
        msg.navigation_state = agent.navigation_state
        msg.route_state = agent.route_state
        msg.assigned_mode = agent.assigned_mode
        msg.assigned_task = agent.assigned_task
        msg.detail = agent.detail
        return msg

    def _fleet_message_locked(self) -> FleetState:
        now_wall = time.monotonic()
        msg = FleetState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame
        msg.mission_id = self.mission_id
        msg.mode = self.mode
        msg.formation = self.formation
        msg.phase = self.phase
        msg.active = self.mode in ACTIVE_MODES
        msg.paused = self.paused
        msg.all_agents_ready = self._all_agents_ready_locked(now_wall)
        msg.finder_robot = self.finder_robot
        msg.target_class = self.target_class
        msg.target_pose = self._copy_pose(self.target_pose)
        msg.agents = [
            self._agent_message_locked(agent, now_wall)
            for agent in self.agents.values()
        ]
        msg.detail = self.detail
        return msg

    @staticmethod
    def _pose_dict(pose: Pose) -> dict:
        return {
            'position': {
                'x': float(pose.position.x),
                'y': float(pose.position.y),
                'z': float(pose.position.z),
            },
            'orientation': {
                'x': float(pose.orientation.x),
                'y': float(pose.orientation.y),
                'z': float(pose.orientation.z),
                'w': float(pose.orientation.w),
            },
        }

    def _publish_target_event(self, request: ReportTargetFound.Request) -> None:
        payload = {
            'mission_id': self.mission_id or str(request.mission_id),
            'finder_robot': self.finder_robot,
            'target_class': self.target_class,
            'confidence': float(request.confidence),
            'target_pose': self._pose_dict(self.target_pose),
            'evidence_uri': str(request.evidence_uri),
            'latched': True,
        }
        self.target_json_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _publish_state(self) -> None:
        self._refresh_tf_poses()
        with self.lock:
            msg = self._fleet_message_locked()
            payload = {
                'mission_id': msg.mission_id,
                'mode': msg.mode,
                'formation': msg.formation,
                'phase': msg.phase,
                'active': bool(msg.active),
                'paused': bool(msg.paused),
                'all_agents_ready': bool(msg.all_agents_ready),
                'finder_robot': msg.finder_robot,
                'target_class': msg.target_class,
                'detail': msg.detail,
                'agents': [
                    {
                        'robot_id': agent.robot_id,
                        'pose_ready': bool(agent.pose_ready),
                        'localization_ready': bool(agent.localization_ready),
                        'route_active': bool(agent.route_active),
                        'pose_age_sec': float(agent.pose_age_sec),
                        'pose': self._pose_dict(agent.pose),
                        'localization_state': agent.localization_state,
                        'navigation_state': agent.navigation_state,
                        'route_state': agent.route_state,
                        'assigned_mode': agent.assigned_mode,
                        'assigned_task': agent.assigned_task,
                    }
                    for agent in msg.agents
                ],
            }

        self.state_pub.publish(msg)
        self.state_json_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        self.ready_pub.publish(Bool(data=bool(msg.all_agents_ready)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FleetStateManager()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.remove_node(node)
        node.destroy_node()
        # ROS 2 Jazzy may already shut down the default context on SIGINT.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
