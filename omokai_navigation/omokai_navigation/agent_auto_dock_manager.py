#!/usr/bin/env python3

import json
from dataclasses import dataclass
from typing import Dict, List, Optional, Set

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from omokai_interfaces.action import DockAgent


@dataclass
class AgentAutoDockState:
    agent_id: str
    owner_topic: str
    route_active_topic: str

    enabled: bool = True

    current_owner: str = 'UNKNOWN'
    current_requester: str = ''
    current_priority: int = -1
    owner_generation: int = -1

    previous_owner: str = 'UNKNOWN'
    previous_requester: str = ''

    route_active: bool = False
    route_active_received: bool = False

    mission_seen: bool = False
    pending_none_transition: bool = False

    state: str = 'WAITING_FOR_OWNER_STATUS'
    last_event: str = 'startup'

    countdown_started_sec: Optional[float] = None
    countdown_deadline_sec: Optional[float] = None
    remaining_sec: float = -1.0

    dock_server_wait_started_sec: Optional[float] = None
    dock_goal_send_pending: bool = False
    dock_goal_active: bool = False
    auto_dock_goal_owned: bool = False

    last_dock_success: Optional[bool] = None
    last_dock_message: str = ''


class AgentAutoDockManager(Node):
    """
    Generic per-agent automatic docking manager.

    Behavior:
      1. Observe each agent's retained navigation-owner topic.
      2. Do NOT auto-dock merely because startup ownership is NONE.
      3. Arm only after a real eligible mission owner has been observed.
      4. When an eligible owner transitions to NONE, start a countdown.
      5. Cancel the countdown immediately if a new owner appears.
      6. At countdown expiry, re-check that the agent is still free.
      7. Send DockAgent(agent_id=<agent>) to the existing docking manager.
      8. The docking manager remains the only component that acquires
         DOCKING ownership and performs route/Nav2 preemption.

    Default eligible mission owners:
      ROUTE
      DIRECT_NAV
      FOLLOW

    Explicitly not eligible:
      STAYING
      DOCKING
      NONE

    Therefore:
      - ROUTE -> NONE        : countdown starts
      - DIRECT_NAV -> NONE   : countdown starts
      - FOLLOW -> NONE       : countdown starts
      - STAYING              : no auto-dock
      - DOCKING -> NONE      : no new countdown
      - startup NONE         : no countdown
    """

    STATE_WAITING_OWNER = 'WAITING_FOR_OWNER_STATUS'
    STATE_IDLE_UNARMED = 'IDLE_UNARMED'
    STATE_MISSION_ACTIVE = 'MISSION_ACTIVE'
    STATE_WAITING_ROUTE_INACTIVE = 'WAITING_ROUTE_INACTIVE'
    STATE_COUNTDOWN = 'COUNTDOWN'
    STATE_CANCELED_NEW_MISSION = 'CANCELED_BY_NEW_MISSION'
    STATE_DISABLED = 'DISABLED'
    STATE_WAITING_DOCK_SERVER = 'WAITING_FOR_DOCK_SERVER'
    STATE_DOCK_REQUESTED = 'DOCK_REQUESTED'
    STATE_DOCKING = 'DOCKING'
    STATE_DOCKED = 'DOCKED'
    STATE_DOCK_FAILED = 'DOCK_FAILED'
    STATE_IDLE_AFTER_DOCK = 'IDLE_AFTER_DOCK'

    def __init__(self):
        super().__init__('agent_auto_dock_manager')

        # Do not redeclare use_sim_time. ROS 2 provides it automatically,
        # and the launch file may override it.

        self.declare_parameter(
            'agents',
            ['robot_1', 'human_1'],
        )
        self.declare_parameter(
            'owner_topics',
            [
                '/omokai/agents/robot_1/navigation_owner',
                '/omokai/agents/human_1/navigation_owner',
            ],
        )
        self.declare_parameter(
            'route_active_topics',
            [
                '/omokai/route/active',
                '/omokai/human_route/active',
            ],
        )

        self.declare_parameter('countdown_sec', 10.0)
        self.declare_parameter(
            'eligible_previous_owners',
            ['ROUTE', 'DIRECT_NAV', 'FOLLOW'],
        )
        self.declare_parameter(
            'dock_action_name',
            '/omokai/dock_agent',
        )
        self.declare_parameter(
            'dock_server_wait_timeout_sec',
            10.0,
        )
        self.declare_parameter('tick_hz', 10.0)
        self.declare_parameter('status_publish_hz', 2.0)
        self.declare_parameter('enabled_by_default', True)

        self.agents: List[str] = [
            str(value).strip()
            for value in self.get_parameter('agents').value
            if str(value).strip()
        ]
        self.owner_topics: List[str] = [
            str(value).strip()
            for value in self.get_parameter('owner_topics').value
        ]
        self.route_active_topics: List[str] = [
            str(value).strip()
            for value in self.get_parameter('route_active_topics').value
        ]

        if not self.agents:
            raise RuntimeError(
                'Parameter "agents" must contain at least one agent id.'
            )

        if len(set(self.agents)) != len(self.agents):
            raise RuntimeError(
                'Parameter "agents" contains duplicate agent ids.'
            )

        if len(self.owner_topics) != len(self.agents):
            raise RuntimeError(
                'Parameter "owner_topics" must have exactly one entry '
                'for each agent.'
            )

        if len(self.route_active_topics) != len(self.agents):
            raise RuntimeError(
                'Parameter "route_active_topics" must have exactly one '
                'entry for each agent. Use an empty string when an agent '
                'has no route-active topic.'
            )

        self.countdown_sec = max(
            0.1,
            float(self.get_parameter('countdown_sec').value),
        )
        self.eligible_previous_owners: Set[str] = {
            str(value).strip().upper()
            for value in self.get_parameter(
                'eligible_previous_owners'
            ).value
            if str(value).strip()
        }
        self.dock_action_name = str(
            self.get_parameter('dock_action_name').value
        ).strip()
        self.dock_server_wait_timeout_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'dock_server_wait_timeout_sec'
                ).value
            ),
        )
        self.tick_hz = max(
            1.0,
            float(self.get_parameter('tick_hz').value),
        )
        self.status_publish_hz = max(
            0.2,
            float(self.get_parameter('status_publish_hz').value),
        )
        self.enabled_by_default = bool(
            self.get_parameter('enabled_by_default').value
        )

        if not self.eligible_previous_owners:
            raise RuntimeError(
                'Parameter "eligible_previous_owners" must not be empty.'
            )

        retained_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.agent_states: Dict[str, AgentAutoDockState] = {}

        self.owner_subscriptions = []
        self.route_active_subscriptions = []
        self.enable_services = {}

        self.aggregate_status_pub = self.create_publisher(
            String,
            '/omokai/auto_dock/status',
            retained_qos,
        )

        self.agent_status_pubs = {}

        for index, agent_id in enumerate(self.agents):
            owner_topic = self.owner_topics[index]
            route_active_topic = self.route_active_topics[index]

            state = AgentAutoDockState(
                agent_id=agent_id,
                owner_topic=owner_topic,
                route_active_topic=route_active_topic,
                enabled=self.enabled_by_default,
            )
            self.agent_states[agent_id] = state

            owner_subscription = self.create_subscription(
                String,
                owner_topic,
                lambda msg, current_agent_id=agent_id:
                    self.owner_callback(current_agent_id, msg),
                retained_qos,
            )
            self.owner_subscriptions.append(owner_subscription)

            if route_active_topic:
                route_subscription = self.create_subscription(
                    Bool,
                    route_active_topic,
                    lambda msg, current_agent_id=agent_id:
                        self.route_active_callback(
                            current_agent_id,
                            msg,
                        ),
                    retained_qos,
                )
                self.route_active_subscriptions.append(
                    route_subscription
                )

            self.agent_status_pubs[agent_id] = self.create_publisher(
                String,
                f'/omokai/agents/{agent_id}/auto_dock_status',
                retained_qos,
            )

            self.enable_services[agent_id] = self.create_service(
                SetBool,
                f'/omokai/auto_dock/{agent_id}/enabled',
                lambda request, response, current_agent_id=agent_id:
                    self.enable_callback(
                        current_agent_id,
                        request,
                        response,
                    ),
            )

        self.dock_client = ActionClient(
            self,
            DockAgent,
            self.dock_action_name,
        )

        self.tick_timer = self.create_timer(
            1.0 / self.tick_hz,
            self.tick,
        )
        self.status_timer = self.create_timer(
            1.0 / self.status_publish_hz,
            self.publish_all_status,
        )

        self.get_logger().info('==========================================')
        self.get_logger().info('Agent Auto Dock Manager started')
        self.get_logger().info(f'Agents: {self.agents}')
        self.get_logger().info(
            f'Countdown: {self.countdown_sec:.1f} sec'
        )
        self.get_logger().info(
            'Eligible previous owners: '
            f'{sorted(self.eligible_previous_owners)}'
        )
        self.get_logger().info(
            f'Dock action: {self.dock_action_name}'
        )
        self.get_logger().info(
            'Startup NONE does not trigger automatic docking.'
        )
        self.get_logger().info(
            'Any new owner during countdown cancels automatic docking.'
        )
        self.get_logger().info('==========================================')

        self.publish_all_status()

    # ------------------------------------------------------------------
    # Time / status helpers
    # ------------------------------------------------------------------

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def normalize(value: str) -> str:
        return str(value).strip().upper()

    def set_state(
        self,
        state: AgentAutoDockState,
        new_state: str,
        event: str,
    ):
        changed = (
            state.state != new_state
            or state.last_event != event
        )

        state.state = new_state
        state.last_event = event

        if changed:
            self.get_logger().info(
                f'AUTO_DOCK {state.agent_id}: '
                f'state={new_state}, event={event}'
            )

    def clear_countdown(self, state: AgentAutoDockState):
        state.countdown_started_sec = None
        state.countdown_deadline_sec = None
        state.remaining_sec = -1.0
        state.pending_none_transition = False
        state.dock_server_wait_started_sec = None

    # ------------------------------------------------------------------
    # Owner topic
    # ------------------------------------------------------------------

    def owner_callback(self, agent_id: str, msg: String):
        state = self.agent_states[agent_id]

        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(
                f'Could not parse owner status for {agent_id}: {exc}'
            )
            return

        payload_agent_id = str(
            payload.get('agent_id', '')
        ).strip()

        if payload_agent_id and payload_agent_id != agent_id:
            self.get_logger().warning(
                f'Ignoring owner status mismatch: expected {agent_id}, '
                f'got {payload_agent_id}.'
            )
            return

        new_owner = self.normalize(
            payload.get('owner', 'UNKNOWN')
        )
        new_requester = str(
            payload.get('requester', '')
        ).strip()
        new_priority = int(payload.get('priority', -1))
        new_generation = int(payload.get('generation', -1))

        old_owner = state.current_owner
        old_requester = state.current_requester

        # First retained owner sample after startup.
        if old_owner == 'UNKNOWN':
            state.current_owner = new_owner
            state.current_requester = new_requester
            state.current_priority = new_priority
            state.owner_generation = new_generation
            state.previous_owner = 'UNKNOWN'
            state.previous_requester = ''

            if new_owner in self.eligible_previous_owners:
                state.mission_seen = True
                self.set_state(
                    state,
                    self.STATE_MISSION_ACTIVE,
                    f'initial_owner_{new_owner.lower()}',
                )
            elif new_owner == 'DOCKING':
                self.set_state(
                    state,
                    self.STATE_DOCKING,
                    'initial_owner_docking',
                )
            elif new_owner == 'STAYING':
                self.set_state(
                    state,
                    self.STATE_MISSION_ACTIVE,
                    'initial_owner_staying_auto_dock_suppressed',
                )
            elif new_owner == 'NONE':
                self.set_state(
                    state,
                    self.STATE_IDLE_UNARMED,
                    'initial_owner_none_no_countdown',
                )
            else:
                self.set_state(
                    state,
                    self.STATE_IDLE_UNARMED,
                    f'initial_owner_{new_owner.lower()}',
                )

            self.publish_agent_status(state)
            return

        # Ignore duplicate retained/periodic samples that do not represent
        # an ownership transition.
        if (
            old_owner == new_owner
            and old_requester == new_requester
            and state.owner_generation == new_generation
        ):
            return

        state.previous_owner = old_owner
        state.previous_requester = old_requester

        state.current_owner = new_owner
        state.current_requester = new_requester
        state.current_priority = new_priority
        state.owner_generation = new_generation

        self.get_logger().info(
            f'AUTO_DOCK {agent_id}: ownership transition '
            f'{old_owner}/{old_requester or "<none>"} -> '
            f'{new_owner}/{new_requester or "<none>"}'
        )

        # Any new owner means the agent is no longer free. Cancel an active
        # countdown immediately.
        if new_owner != 'NONE':
            if (
                state.state
                in {
                    self.STATE_COUNTDOWN,
                    self.STATE_WAITING_ROUTE_INACTIVE,
                    self.STATE_WAITING_DOCK_SERVER,
                }
            ):
                self.cancel_countdown_for_new_owner(
                    state,
                    new_owner,
                    new_requester,
                )

            if new_owner in self.eligible_previous_owners:
                state.mission_seen = True
                self.set_state(
                    state,
                    self.STATE_MISSION_ACTIVE,
                    f'owner_{new_owner.lower()}_active',
                )
            elif new_owner == 'STAYING':
                self.clear_countdown(state)
                self.set_state(
                    state,
                    self.STATE_MISSION_ACTIVE,
                    'staying_owner_suppresses_auto_dock',
                )
            elif new_owner == 'DOCKING':
                self.clear_countdown(state)
                self.set_state(
                    state,
                    self.STATE_DOCKING,
                    (
                        'auto_docking_owner_active'
                        if state.auto_dock_goal_owned
                        else 'external_docking_owner_active'
                    ),
                )
            else:
                self.clear_countdown(state)
                self.set_state(
                    state,
                    self.STATE_MISSION_ACTIVE,
                    f'owner_{new_owner.lower()}_active',
                )

            self.publish_agent_status(state)
            return

        # new_owner == NONE
        if old_owner in self.eligible_previous_owners:
            state.mission_seen = True
            state.pending_none_transition = True

            if state.route_active_topic and state.route_active:
                self.clear_countdown(state)
                state.pending_none_transition = True
                self.set_state(
                    state,
                    self.STATE_WAITING_ROUTE_INACTIVE,
                    (
                        f'{old_owner.lower()}_released_but_route_still_active'
                    ),
                )
            else:
                self.start_countdown(
                    state,
                    trigger_owner=old_owner,
                )

        elif old_owner == 'DOCKING':
            self.clear_countdown(state)

            if state.auto_dock_goal_owned:
                # Result callback will set DOCKED or DOCK_FAILED.
                self.set_state(
                    state,
                    self.STATE_IDLE_AFTER_DOCK,
                    'docking_owner_released_waiting_for_action_result',
                )
            else:
                self.set_state(
                    state,
                    self.STATE_IDLE_AFTER_DOCK,
                    'external_docking_completed_no_countdown',
                )

        elif old_owner == 'STAYING':
            self.clear_countdown(state)
            self.set_state(
                state,
                self.STATE_IDLE_UNARMED,
                'staying_released_no_auto_dock',
            )

        else:
            self.clear_countdown(state)
            self.set_state(
                state,
                self.STATE_IDLE_UNARMED,
                (
                    f'owner_{old_owner.lower()}_released_'
                    'not_auto_dock_eligible'
                ),
            )

        self.publish_agent_status(state)

    # ------------------------------------------------------------------
    # Route-active guard
    # ------------------------------------------------------------------

    def route_active_callback(self, agent_id: str, msg: Bool):
        state = self.agent_states[agent_id]

        previous = state.route_active
        state.route_active = bool(msg.data)
        state.route_active_received = True

        if previous != state.route_active:
            self.get_logger().info(
                f'AUTO_DOCK {agent_id}: route_active '
                f'{previous} -> {state.route_active}'
            )

        if (
            not state.route_active
            and state.pending_none_transition
            and state.current_owner == 'NONE'
            and state.previous_owner in self.eligible_previous_owners
            and state.enabled
        ):
            self.start_countdown(
                state,
                trigger_owner=state.previous_owner,
            )

        self.publish_agent_status(state)

    # ------------------------------------------------------------------
    # Countdown lifecycle
    # ------------------------------------------------------------------

    def start_countdown(
        self,
        state: AgentAutoDockState,
        trigger_owner: str,
    ):
        if not state.enabled:
            self.clear_countdown(state)
            self.set_state(
                state,
                self.STATE_DISABLED,
                'countdown_not_started_auto_dock_disabled',
            )
            return

        if state.current_owner != 'NONE':
            return

        if state.route_active_topic and state.route_active:
            state.pending_none_transition = True
            self.set_state(
                state,
                self.STATE_WAITING_ROUTE_INACTIVE,
                'waiting_for_route_active_false_before_countdown',
            )
            return

        now = self.now_sec()

        state.pending_none_transition = False
        state.countdown_started_sec = now
        state.countdown_deadline_sec = now + self.countdown_sec
        state.remaining_sec = self.countdown_sec
        state.dock_server_wait_started_sec = None

        # A new eligible mission has just finished. Clear any stale result
        # from an older docking attempt so COUNTDOWN status describes only
        # the current auto-dock cycle.
        state.last_dock_success = None
        state.last_dock_message = ''

        self.set_state(
            state,
            self.STATE_COUNTDOWN,
            (
                f'{trigger_owner.lower()}_released_to_none_'
                f'countdown_{self.countdown_sec:.1f}s'
            ),
        )

        self.get_logger().warning(
            f'AUTO_DOCK {state.agent_id}: '
            f'{trigger_owner} mission released ownership. '
            f'Starting {self.countdown_sec:.1f}s auto-dock countdown.'
        )

    def cancel_countdown_for_new_owner(
        self,
        state: AgentAutoDockState,
        new_owner: str,
        new_requester: str,
    ):
        self.clear_countdown(state)

        self.set_state(
            state,
            self.STATE_CANCELED_NEW_MISSION,
            (
                f'countdown_canceled_by_{new_owner.lower()}_'
                f'{new_requester or "unknown_requester"}'
            ),
        )

        self.get_logger().warning(
            f'AUTO_DOCK {state.agent_id}: countdown canceled because '
            f'new owner appeared: '
            f'{new_owner}/{new_requester or "<none>"}.'
        )

    # ------------------------------------------------------------------
    # Main timer
    # ------------------------------------------------------------------

    def tick(self):
        now = self.now_sec()

        for state in self.agent_states.values():
            if not state.enabled:
                continue

            if state.state == self.STATE_COUNTDOWN:
                self.tick_countdown(state, now)

            elif state.state == self.STATE_WAITING_DOCK_SERVER:
                self.tick_waiting_dock_server(state, now)

    def tick_countdown(
        self,
        state: AgentAutoDockState,
        now: float,
    ):
        if state.current_owner != 'NONE':
            self.cancel_countdown_for_new_owner(
                state,
                state.current_owner,
                state.current_requester,
            )
            return

        if state.route_active_topic and state.route_active:
            state.pending_none_transition = True
            self.clear_countdown(state)
            state.pending_none_transition = True
            self.set_state(
                state,
                self.STATE_WAITING_ROUTE_INACTIVE,
                'route_became_active_during_countdown',
            )
            return

        if state.countdown_deadline_sec is None:
            return

        # Handle simulation-clock reset.
        if (
            state.countdown_started_sec is not None
            and now < state.countdown_started_sec
        ):
            state.countdown_started_sec = now
            state.countdown_deadline_sec = now + self.countdown_sec

            self.get_logger().warning(
                f'AUTO_DOCK {state.agent_id}: ROS clock moved backward. '
                'Auto-dock countdown restarted.'
            )

        state.remaining_sec = max(
            0.0,
            state.countdown_deadline_sec - now,
        )

        if state.remaining_sec > 0.0:
            return

        self.try_send_auto_dock(state, now)

    def tick_waiting_dock_server(
        self,
        state: AgentAutoDockState,
        now: float,
    ):
        if state.current_owner != 'NONE':
            self.cancel_countdown_for_new_owner(
                state,
                state.current_owner,
                state.current_requester,
            )
            return

        if state.route_active_topic and state.route_active:
            self.clear_countdown(state)
            self.set_state(
                state,
                self.STATE_WAITING_ROUTE_INACTIVE,
                'route_active_while_waiting_for_dock_server',
            )
            return

        if self.dock_client.server_is_ready():
            self.send_auto_dock_goal(state)
            return

        if state.dock_server_wait_started_sec is None:
            state.dock_server_wait_started_sec = now

        elapsed = now - state.dock_server_wait_started_sec

        if elapsed >= self.dock_server_wait_timeout_sec:
            self.clear_countdown(state)
            state.last_dock_success = False
            state.last_dock_message = (
                f'Dock action server unavailable for '
                f'{self.dock_server_wait_timeout_sec:.1f}s.'
            )
            self.set_state(
                state,
                self.STATE_DOCK_FAILED,
                'dock_action_server_timeout',
            )

            self.get_logger().error(
                f'AUTO_DOCK {state.agent_id}: '
                f'{state.last_dock_message}'
            )

    def try_send_auto_dock(
        self,
        state: AgentAutoDockState,
        now: float,
    ):
        # Final safety checks immediately before requesting DockAgent.
        if state.current_owner != 'NONE':
            self.cancel_countdown_for_new_owner(
                state,
                state.current_owner,
                state.current_requester,
            )
            return

        if state.route_active_topic and state.route_active:
            state.pending_none_transition = True
            self.clear_countdown(state)
            state.pending_none_transition = True
            self.set_state(
                state,
                self.STATE_WAITING_ROUTE_INACTIVE,
                'countdown_expired_but_route_still_active',
            )
            return

        if state.dock_goal_send_pending or state.dock_goal_active:
            return

        state.remaining_sec = 0.0

        if not self.dock_client.server_is_ready():
            state.dock_server_wait_started_sec = now
            self.set_state(
                state,
                self.STATE_WAITING_DOCK_SERVER,
                'countdown_expired_waiting_for_dock_action_server',
            )
            return

        self.send_auto_dock_goal(state)

    # ------------------------------------------------------------------
    # DockAgent action
    # ------------------------------------------------------------------

    def send_auto_dock_goal(self, state: AgentAutoDockState):
        if state.current_owner != 'NONE':
            self.cancel_countdown_for_new_owner(
                state,
                state.current_owner,
                state.current_requester,
            )
            return

        goal = DockAgent.Goal()
        goal.agent_id = state.agent_id

        state.dock_goal_send_pending = True
        state.auto_dock_goal_owned = True
        state.last_dock_success = None
        state.last_dock_message = ''

        self.set_state(
            state,
            self.STATE_DOCK_REQUESTED,
            'automatic_dock_goal_sent',
        )

        self.get_logger().warning(
            f'AUTO_DOCK {state.agent_id}: '
            f'countdown expired and agent is still free. '
            f'Sending DockAgent("{state.agent_id}").'
        )

        future = self.dock_client.send_goal_async(
            goal,
            feedback_callback=lambda feedback_msg,
            current_agent_id=state.agent_id:
                self.dock_feedback_callback(
                    current_agent_id,
                    feedback_msg,
                ),
        )
        future.add_done_callback(
            lambda done_future, current_agent_id=state.agent_id:
                self.dock_goal_response_callback(
                    current_agent_id,
                    done_future,
                )
        )

    def dock_goal_response_callback(
        self,
        agent_id: str,
        future,
    ):
        state = self.agent_states[agent_id]
        state.dock_goal_send_pending = False

        try:
            goal_handle = future.result()
        except Exception as exc:
            state.auto_dock_goal_owned = False
            state.dock_goal_active = False
            state.last_dock_success = False
            state.last_dock_message = (
                f'Dock action goal request exception: {exc}'
            )
            self.clear_countdown(state)
            self.set_state(
                state,
                self.STATE_DOCK_FAILED,
                'dock_goal_request_exception',
            )
            self.get_logger().error(
                f'AUTO_DOCK {agent_id}: '
                f'{state.last_dock_message}'
            )
            return

        if not goal_handle.accepted:
            state.auto_dock_goal_owned = False
            state.dock_goal_active = False
            state.last_dock_success = False
            state.last_dock_message = (
                'Dock action server rejected automatic docking goal.'
            )
            self.clear_countdown(state)
            self.set_state(
                state,
                self.STATE_DOCK_FAILED,
                'dock_goal_rejected',
            )
            self.get_logger().error(
                f'AUTO_DOCK {agent_id}: '
                f'{state.last_dock_message}'
            )
            return

        state.dock_goal_active = True
        self.clear_countdown(state)

        self.set_state(
            state,
            self.STATE_DOCKING,
            'automatic_dock_goal_accepted',
        )

        self.get_logger().warning(
            f'AUTO_DOCK {agent_id}: DockAgent goal accepted.'
        )

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda done_future, current_agent_id=agent_id:
                self.dock_result_callback(
                    current_agent_id,
                    done_future,
                )
        )

    def dock_feedback_callback(
        self,
        agent_id: str,
        feedback_msg,
    ):
        state = self.agent_states[agent_id]

        try:
            feedback = feedback_msg.feedback
            dock_state = str(feedback.state)
            distance_remaining = float(
                feedback.distance_remaining
            )
        except Exception:
            return

        state.last_event = (
            f'dock_feedback_{dock_state.lower()}_'
            f'distance_{distance_remaining:.3f}'
        )

    def dock_result_callback(
        self,
        agent_id: str,
        future,
    ):
        state = self.agent_states[agent_id]

        state.dock_goal_active = False
        state.dock_goal_send_pending = False

        try:
            wrapped_result = future.result()
            status = int(wrapped_result.status)
            result = wrapped_result.result

            success = bool(result.success)
            message = str(result.message)

        except Exception as exc:
            state.auto_dock_goal_owned = False
            state.last_dock_success = False
            state.last_dock_message = (
                f'Dock action result exception: {exc}'
            )
            self.set_state(
                state,
                self.STATE_DOCK_FAILED,
                'dock_result_exception',
            )
            self.get_logger().error(
                f'AUTO_DOCK {agent_id}: '
                f'{state.last_dock_message}'
            )
            return

        state.auto_dock_goal_owned = False
        state.last_dock_success = (
            success
            and status == GoalStatus.STATUS_SUCCEEDED
        )
        state.last_dock_message = message

        if state.last_dock_success:
            self.set_state(
                state,
                self.STATE_DOCKED,
                'automatic_docking_succeeded',
            )
            self.get_logger().info(
                f'AUTO_DOCK {agent_id}: SUCCESS. {message}'
            )
        else:
            self.set_state(
                state,
                self.STATE_DOCK_FAILED,
                (
                    f'automatic_docking_failed_status_{status}'
                ),
            )
            self.get_logger().error(
                f'AUTO_DOCK {agent_id}: FAILED. '
                f'status={status}, success={success}, '
                f'message={message}'
            )

        self.publish_agent_status(state)

    # ------------------------------------------------------------------
    # Enable / disable
    # ------------------------------------------------------------------

    def enable_callback(
        self,
        agent_id: str,
        request,
        response,
    ):
        state = self.agent_states[agent_id]
        requested_enabled = bool(request.data)

        state.enabled = requested_enabled

        if not requested_enabled:
            if (
                not state.dock_goal_send_pending
                and not state.dock_goal_active
            ):
                self.clear_countdown(state)
                self.set_state(
                    state,
                    self.STATE_DISABLED,
                    'auto_dock_disabled_by_service',
                )
                response.message = (
                    f'Automatic docking disabled for {agent_id}. '
                    'Any active countdown was canceled.'
                )
            else:
                response.message = (
                    f'Automatic docking disabled for future countdowns on '
                    f'{agent_id}. An already accepted docking action is not '
                    'canceled by this service.'
                )
        else:
            if state.current_owner == 'NONE':
                self.set_state(
                    state,
                    self.STATE_IDLE_UNARMED,
                    'auto_dock_enabled_waiting_for_next_mission_transition',
                )
            response.message = (
                f'Automatic docking enabled for {agent_id}. '
                'Startup/current NONE alone does not start a countdown; '
                'the next eligible mission-owner transition to NONE will.'
            )

        response.success = True
        self.publish_agent_status(state)
        return response

    # ------------------------------------------------------------------
    # Status publication
    # ------------------------------------------------------------------

    def state_payload(
        self,
        state: AgentAutoDockState,
    ) -> Dict:
        return {
            'agent_id': state.agent_id,
            'enabled': bool(state.enabled),
            'state': state.state,
            'last_event': state.last_event,

            'current_owner': state.current_owner,
            'current_requester': state.current_requester,
            'current_priority': int(state.current_priority),
            'owner_generation': int(state.owner_generation),

            'previous_owner': state.previous_owner,
            'previous_requester': state.previous_requester,

            'route_active': bool(state.route_active),
            'route_active_received': bool(
                state.route_active_received
            ),

            'mission_seen': bool(state.mission_seen),
            'pending_none_transition': bool(
                state.pending_none_transition
            ),

            'countdown_sec': float(self.countdown_sec),
            'remaining_sec': float(state.remaining_sec),

            'dock_goal_send_pending': bool(
                state.dock_goal_send_pending
            ),
            'dock_goal_active': bool(state.dock_goal_active),
            'auto_dock_goal_owned': bool(
                state.auto_dock_goal_owned
            ),

            'last_dock_success': state.last_dock_success,
            'last_dock_message': state.last_dock_message,
        }

    def publish_agent_status(
        self,
        state: AgentAutoDockState,
    ):
        msg = String()
        msg.data = json.dumps(
            self.state_payload(state),
            sort_keys=True,
        )
        self.agent_status_pubs[state.agent_id].publish(msg)

    def publish_all_status(self):
        payload = {
            'countdown_sec': float(self.countdown_sec),
            'eligible_previous_owners': sorted(
                self.eligible_previous_owners
            ),
            'agents': {},
        }

        for state in self.agent_states.values():
            self.publish_agent_status(state)
            payload['agents'][state.agent_id] = (
                self.state_payload(state)
            )

        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        self.aggregate_status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = AgentAutoDockManager()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(
                f'Agent Auto Dock Manager fatal error: {exc}'
            )
        else:
            print(
                f'Agent Auto Dock Manager fatal error: {exc}'
            )
        raise

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

