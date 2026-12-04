#!/usr/bin/env python3

import json
import threading
from dataclasses import dataclass, asdict
from typing import Dict, List

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger

from omokai_interfaces.srv import (
    AcquireNavigationOwnership,
    ReleaseNavigationOwnership,
)


@dataclass
class OwnershipRecord:
    agent_id: str
    owner: str = 'NONE'
    requester: str = ''
    priority: int = 0
    generation: int = 0
    last_change_sec: float = 0.0
    reason: str = 'initial_state'


class AgentNavigationArbiter(Node):
    """
    Central per-agent navigation ownership authority.

    One record exists for each agent. A subsystem must acquire ownership
    before it is allowed to command that agent's navigation action.

    Default priority policy:

        NONE        = 0
        ROUTE       = 50
        DIRECT_NAV  = 60
        FOLLOW      = 70
        STAYING     = 80
        DOCKING     = 100

    Rules:
      - A free agent can be acquired by any valid owner.
      - The same requester may refresh the same ownership idempotently.
      - A different requester may preempt only when:
            requested_priority > current_priority
        and allow_preempt == true.
      - Equal-priority requests from a different requester are denied.
      - Release normally requires the requester that owns the agent.

    Services:
      /omokai/navigation_arbiter/acquire
      /omokai/navigation_arbiter/release
      /omokai/navigation_arbiter/reset_all

    Retained status topics:
      /omokai/navigation_arbiter/status
      /omokai/agents/<agent_id>/navigation_owner
    """

    OWNER_PRIORITIES = {
        'NONE': 0,
        'ROUTE': 50,
        'DIRECT_NAV': 60,
        'FOLLOW': 70,
        'STAYING': 80,
        'DOCKING': 100,
    }

    def __init__(self):
        super().__init__('agent_navigation_arbiter')

        self.lock = threading.RLock()

        # Do not redeclare use_sim_time. ROS 2 provides it automatically,
        # and the launch file may override it with {'use_sim_time': True}.
        self.declare_parameter('agents', ['robot_1', 'human_1'])
        self.declare_parameter('status_publish_hz', 2.0)
        self.declare_parameter('release_requires_requester_match', True)

        configured_agents = list(self.get_parameter('agents').value)
        self.agents: List[str] = [
            str(agent).strip()
            for agent in configured_agents
            if str(agent).strip()
        ]

        if not self.agents:
            raise RuntimeError('Parameter "agents" must contain at least one agent id.')

        if len(set(self.agents)) != len(self.agents):
            raise RuntimeError('Parameter "agents" contains duplicate agent ids.')

        self.status_publish_hz = max(
            0.2,
            float(self.get_parameter('status_publish_hz').value),
        )
        self.release_requires_requester_match = bool(
            self.get_parameter('release_requires_requester_match').value
        )

        retained_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.records: Dict[str, OwnershipRecord] = {
            agent_id: OwnershipRecord(
                agent_id=agent_id,
                last_change_sec=self.now_sec(),
            )
            for agent_id in self.agents
        }

        self.aggregate_status_pub = self.create_publisher(
            String,
            '/omokai/navigation_arbiter/status',
            retained_qos,
        )

        self.agent_status_pubs = {
            agent_id: self.create_publisher(
                String,
                f'/omokai/agents/{agent_id}/navigation_owner',
                retained_qos,
            )
            for agent_id in self.agents
        }

        self.acquire_srv = self.create_service(
            AcquireNavigationOwnership,
            '/omokai/navigation_arbiter/acquire',
            self.acquire_callback,
        )

        self.release_srv = self.create_service(
            ReleaseNavigationOwnership,
            '/omokai/navigation_arbiter/release',
            self.release_callback,
        )

        self.reset_all_srv = self.create_service(
            Trigger,
            '/omokai/navigation_arbiter/reset_all',
            self.reset_all_callback,
        )

        self.status_timer = self.create_timer(
            1.0 / self.status_publish_hz,
            self.publish_all_status,
        )

        self.get_logger().info('==========================================')
        self.get_logger().info('Agent Navigation Arbiter started')
        self.get_logger().info(f'Agents: {self.agents}')
        self.get_logger().info(
            'Priority policy: '
            + ', '.join(
                f'{owner}={priority}'
                for owner, priority in self.OWNER_PRIORITIES.items()
            )
        )
        self.get_logger().info(
            'Acquire service: /omokai/navigation_arbiter/acquire'
        )
        self.get_logger().info(
            'Release service: /omokai/navigation_arbiter/release'
        )
        self.get_logger().info('==========================================')

        self.publish_all_status()

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def normalize(value: str) -> str:
        return str(value).strip().upper()

    def validate_agent(self, agent_id: str) -> bool:
        return agent_id in self.records

    def snapshot_record(self, agent_id: str) -> OwnershipRecord:
        record = self.records[agent_id]
        return OwnershipRecord(**asdict(record))

    def set_response_from_record(self, response, record: OwnershipRecord):
        response.current_owner = record.owner
        response.current_requester = record.requester
        response.current_priority = int(record.priority)

    def publish_record(self, record: OwnershipRecord):
        msg = String()
        msg.data = json.dumps(
            {
                'agent_id': record.agent_id,
                'owner': record.owner,
                'requester': record.requester,
                'priority': record.priority,
                'generation': record.generation,
                'last_change_sec': record.last_change_sec,
                'reason': record.reason,
            },
            sort_keys=True,
        )
        self.agent_status_pubs[record.agent_id].publish(msg)

    def publish_all_status(self):
        with self.lock:
            snapshots = {
                agent_id: asdict(self.snapshot_record(agent_id))
                for agent_id in self.agents
            }

        for agent_id in self.agents:
            self.publish_record(OwnershipRecord(**snapshots[agent_id]))

        aggregate = String()
        aggregate.data = json.dumps(
            {
                'agents': snapshots,
                'owner_priorities': self.OWNER_PRIORITIES,
            },
            sort_keys=True,
        )
        self.aggregate_status_pub.publish(aggregate)

    def change_owner(
        self,
        agent_id: str,
        owner: str,
        requester: str,
        reason: str,
    ) -> OwnershipRecord:
        record = self.records[agent_id]
        record.owner = owner
        record.requester = requester
        record.priority = int(self.OWNER_PRIORITIES[owner])
        record.generation += 1
        record.last_change_sec = self.now_sec()
        record.reason = reason
        return self.snapshot_record(agent_id)

    # ------------------------------------------------------------------
    # Acquire
    # ------------------------------------------------------------------

    def acquire_callback(self, request, response):
        agent_id = str(request.agent_id).strip()
        requester = str(request.requester).strip()
        requested_owner = self.normalize(request.requested_owner)
        allow_preempt = bool(request.allow_preempt)

        response.granted = False

        if not self.validate_agent(agent_id):
            response.current_owner = 'UNKNOWN'
            response.current_requester = ''
            response.current_priority = -1
            response.message = (
                f'Unknown agent_id={agent_id!r}. Configured agents: {self.agents}'
            )
            return response

        if not requester:
            with self.lock:
                record = self.snapshot_record(agent_id)
            self.set_response_from_record(response, record)
            response.message = 'requester must not be empty.'
            return response

        if requested_owner not in self.OWNER_PRIORITIES:
            with self.lock:
                record = self.snapshot_record(agent_id)
            self.set_response_from_record(response, record)
            response.message = (
                f'Invalid requested_owner={requested_owner!r}. '
                f'Allowed: {sorted(self.OWNER_PRIORITIES.keys())}'
            )
            return response

        if requested_owner == 'NONE':
            with self.lock:
                record = self.snapshot_record(agent_id)
            self.set_response_from_record(response, record)
            response.message = (
                'Acquire request may not use owner NONE. Use the release service.'
            )
            return response

        requested_priority = int(self.OWNER_PRIORITIES[requested_owner])

        with self.lock:
            current = self.records[agent_id]

            # Free agent.
            if current.owner == 'NONE':
                record = self.change_owner(
                    agent_id,
                    requested_owner,
                    requester,
                    reason='acquired_from_none',
                )
                response.granted = True
                self.set_response_from_record(response, record)
                response.message = (
                    f'Ownership granted: {agent_id} -> {requested_owner} '
                    f'by requester {requester}.'
                )

            # Idempotent refresh by current owner/requester.
            elif (
                current.owner == requested_owner
                and current.requester == requester
            ):
                record = self.snapshot_record(agent_id)
                response.granted = True
                self.set_response_from_record(response, record)
                response.message = (
                    f'Ownership already held: {agent_id} -> {requested_owner} '
                    f'by requester {requester}.'
                )

            # Higher-priority preemption.
            elif (
                allow_preempt
                and requested_priority > current.priority
            ):
                previous_owner = current.owner
                previous_requester = current.requester
                previous_priority = current.priority

                record = self.change_owner(
                    agent_id,
                    requested_owner,
                    requester,
                    reason=(
                        f'preempted_{previous_owner}_owned_by_'
                        f'{previous_requester}'
                    ),
                )

                response.granted = True
                self.set_response_from_record(response, record)
                response.message = (
                    f'Ownership preempted: {agent_id} '
                    f'{previous_owner}({previous_priority})/{previous_requester} '
                    f'-> {requested_owner}({requested_priority})/{requester}.'
                )

                self.get_logger().warning(response.message)

            else:
                record = self.snapshot_record(agent_id)
                self.set_response_from_record(response, record)

                if requested_priority == current.priority:
                    reason = 'equal-priority ownership is already held'
                elif requested_priority < current.priority:
                    reason = 'requested priority is lower than current priority'
                else:
                    reason = 'higher-priority preemption was not allowed by requester'

                response.message = (
                    f'Ownership denied for {agent_id}: {reason}. '
                    f'Current={current.owner}({current.priority})/'
                    f'{current.requester}; requested={requested_owner}'
                    f'({requested_priority})/{requester}; '
                    f'allow_preempt={allow_preempt}.'
                )

        self.publish_all_status()
        return response

    # ------------------------------------------------------------------
    # Release
    # ------------------------------------------------------------------

    def release_callback(self, request, response):
        agent_id = str(request.agent_id).strip()
        requester = str(request.requester).strip()

        response.released = False

        if not self.validate_agent(agent_id):
            response.current_owner = 'UNKNOWN'
            response.current_requester = ''
            response.current_priority = -1
            response.message = (
                f'Unknown agent_id={agent_id!r}. Configured agents: {self.agents}'
            )
            return response

        if not requester:
            with self.lock:
                record = self.snapshot_record(agent_id)
            self.set_response_from_record(response, record)
            response.message = 'requester must not be empty.'
            return response

        with self.lock:
            current = self.records[agent_id]

            if current.owner == 'NONE':
                record = self.snapshot_record(agent_id)
                response.released = True
                self.set_response_from_record(response, record)
                response.message = f'{agent_id} is already unowned.'

            elif (
                self.release_requires_requester_match
                and current.requester != requester
            ):
                record = self.snapshot_record(agent_id)
                self.set_response_from_record(response, record)
                response.message = (
                    f'Release denied for {agent_id}: requester {requester!r} '
                    f'does not match current requester {current.requester!r}.'
                )

            else:
                previous_owner = current.owner
                previous_requester = current.requester

                record = self.change_owner(
                    agent_id,
                    'NONE',
                    '',
                    reason=(
                        f'released_{previous_owner}_owned_by_'
                        f'{previous_requester}'
                    ),
                )

                response.released = True
                self.set_response_from_record(response, record)
                response.message = (
                    f'Ownership released: {agent_id} was {previous_owner}/'
                    f'{previous_requester}; current owner is NONE.'
                )

        self.publish_all_status()
        return response

    # ------------------------------------------------------------------
    # Emergency reset
    # ------------------------------------------------------------------

    def reset_all_callback(self, request, response):
        del request

        with self.lock:
            for agent_id in self.agents:
                self.change_owner(
                    agent_id,
                    'NONE',
                    '',
                    reason='manual_reset_all_service',
                )

        self.publish_all_status()

        response.success = True
        response.message = (
            'All navigation ownership records reset to NONE. '
            'This does not itself cancel active Nav2 goals.'
        )

        self.get_logger().warning(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = AgentNavigationArbiter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(
                f'Agent Navigation Arbiter fatal error: {exc}'
            )
        else:
            print(f'Agent Navigation Arbiter fatal error: {exc}')
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

