#!/usr/bin/env python3
# OMOKAI_FLEET_F2_V1_7_RESOURCE_EXECUTOR_CPU_TUNING
# OMOKAI_FLEET_F2_V1_2_JAZZY_RESOURCE_SHUTDOWN_GUARD
"""Lightweight deterministic tokens for non-passable fleet resources.

This is not a planner and does not replace Nav2 or Collision Monitor. It only
provides right-of-way ownership for explicitly configured bottlenecks such as a
one-lane aisle, a proven deadlock-prone intersection, or a regroup area.
"""

from __future__ import annotations

import json
import threading
from dataclasses import dataclass
from typing import Dict, List

import rclpy
from omokai_fleet_interfaces.msg import ResourceState
from omokai_fleet_interfaces.srv import ReleaseResource, RequestResource
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


@dataclass
class Reservation:
    resource_id: str
    resource_type: str
    owner_id: str = ''
    direction: str = ''
    expires_ns: int = 0
    detail: str = 'FREE'


class ResourceReservationManager(Node):
    """Central reservation ledger with owner-safe renew/release semantics."""

    def __init__(self) -> None:
        super().__init__('omokai_resource_reservation_manager')
        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        self.declare_parameter(
            'resource_ids', ['aisle_A', 'intersection_I1', 'regroup_R1']
        )
        self.declare_parameter(
            'resource_types', ['NARROW_AISLE', 'INTERSECTION', 'REGROUP_AREA']
        )
        self.declare_parameter('default_lease_sec', 60.0)
        self.declare_parameter('maximum_lease_sec', 300.0)
        self.declare_parameter('publish_hz', 2.0)

        ids = self._string_list('resource_ids')
        types = self._string_list('resource_types')
        if not ids:
            raise RuntimeError('resource_ids must not be empty')
        if len(ids) != len(types):
            raise RuntimeError(
                f'resource_ids count={len(ids)} != resource_types count={len(types)}'
            )
        if len(set(ids)) != len(ids):
            raise RuntimeError('resource_ids contains duplicates')

        self.default_lease_sec = max(
            1.0, float(self.get_parameter('default_lease_sec').value)
        )
        self.maximum_lease_sec = max(
            self.default_lease_sec,
            float(self.get_parameter('maximum_lease_sec').value),
        )
        publish_hz = max(0.5, float(self.get_parameter('publish_hz').value))

        self.resources: Dict[str, Reservation] = {
            resource_id: Reservation(resource_id, types[index])
            for index, resource_id in enumerate(ids)
        }

        retained_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=max(1, len(self.resources)),
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(
            ResourceState, '/omokai/fleet/resources/state', retained_qos
        )
        self.state_json_pub = self.create_publisher(
            String, '/omokai/fleet/resources/state_json', retained_qos
        )

        self.request_srv = self.create_service(
            RequestResource,
            '/omokai/fleet/resources/request',
            self._request_cb,
            callback_group=self.callback_group,
        )
        self.release_srv = self.create_service(
            ReleaseResource,
            '/omokai/fleet/resources/release',
            self._release_cb,
            callback_group=self.callback_group,
        )
        self.timer = self.create_timer(
            1.0 / publish_hz,
            self._timer_cb,
            callback_group=self.callback_group,
        )

        self.get_logger().info('===============================================')
        self.get_logger().info('Omokai F1 Resource Reservation Manager started')
        self.get_logger().info(f'Resources: {[(r.resource_id, r.resource_type) for r in self.resources.values()]}')
        self.get_logger().info('Scope: explicit bottlenecks only; normal space remains Nav2-owned')
        self.get_logger().info('===============================================')
        self._publish_all()

    def _string_list(self, name: str) -> List[str]:
        return [
            str(value).strip()
            for value in self.get_parameter(name).value
            if str(value).strip()
        ]

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _expire_locked(self, now_ns: int) -> None:
        for reservation in self.resources.values():
            if reservation.owner_id and reservation.expires_ns <= now_ns:
                old_owner = reservation.owner_id
                reservation.owner_id = ''
                reservation.direction = ''
                reservation.expires_ns = 0
                reservation.detail = f'LEASE_EXPIRED owner={old_owner}'
                self.get_logger().warning(
                    f'RESOURCE LEASE EXPIRED | resource={reservation.resource_id} '
                    f'| old_owner={old_owner}'
                )

    def _remaining_sec_locked(self, reservation: Reservation, now_ns: int) -> float:
        if not reservation.owner_id or reservation.expires_ns <= now_ns:
            return 0.0
        return max(0.0, (reservation.expires_ns - now_ns) / 1e9)

    def _request_cb(
        self,
        request: RequestResource.Request,
        response: RequestResource.Response,
    ) -> RequestResource.Response:
        resource_id = str(request.resource_id).strip()
        owner_id = str(request.owner_id).strip()
        direction = str(request.direction).strip()

        with self.lock:
            now_ns = self._now_ns()
            self._expire_locked(now_ns)
            reservation = self.resources.get(resource_id)
            if reservation is None:
                response.granted = False
                response.current_owner = ''
                response.lease_remaining_sec = 0.0
                response.message = f'Unknown resource_id={resource_id!r}'
                return response
            if not owner_id:
                response.granted = False
                response.current_owner = reservation.owner_id
                response.lease_remaining_sec = self._remaining_sec_locked(
                    reservation, now_ns
                )
                response.message = 'owner_id must not be empty'
                return response

            lease_sec = float(request.lease_sec)
            if lease_sec <= 0.0:
                lease_sec = self.default_lease_sec
            lease_sec = min(self.maximum_lease_sec, max(1.0, lease_sec))

            if reservation.owner_id and reservation.owner_id != owner_id:
                response.granted = False
                response.current_owner = reservation.owner_id
                response.lease_remaining_sec = self._remaining_sec_locked(
                    reservation, now_ns
                )
                response.message = (
                    f'{resource_id} is owned by {reservation.owner_id}; '
                    'wait outside the protected resource'
                )
                return response

            renewed = reservation.owner_id == owner_id
            reservation.owner_id = owner_id
            reservation.direction = direction
            reservation.expires_ns = now_ns + int(lease_sec * 1e9)
            reservation.detail = 'RENEWED' if renewed else 'GRANTED'

            response.granted = True
            response.current_owner = owner_id
            response.lease_remaining_sec = lease_sec
            response.message = (
                f'{resource_id} {reservation.detail.lower()} to {owner_id} '
                f'for {lease_sec:.1f}s'
            )

        self._publish_all()
        return response

    def _release_cb(
        self,
        request: ReleaseResource.Request,
        response: ReleaseResource.Response,
    ) -> ReleaseResource.Response:
        resource_id = str(request.resource_id).strip()
        owner_id = str(request.owner_id).strip()

        with self.lock:
            now_ns = self._now_ns()
            self._expire_locked(now_ns)
            reservation = self.resources.get(resource_id)
            if reservation is None:
                response.released = False
                response.message = f'Unknown resource_id={resource_id!r}'
                return response
            if not reservation.owner_id:
                response.released = True
                response.message = f'{resource_id} is already free'
                return response
            if reservation.owner_id != owner_id:
                response.released = False
                response.message = (
                    f'Release rejected: {resource_id} is owned by '
                    f'{reservation.owner_id}, not {owner_id}'
                )
                return response

            reservation.owner_id = ''
            reservation.direction = ''
            reservation.expires_ns = 0
            reservation.detail = f'RELEASED_BY {owner_id}'
            response.released = True
            response.message = f'{resource_id} released by {owner_id}'

        self._publish_all()
        return response

    def _timer_cb(self) -> None:
        with self.lock:
            before = [
                (resource.resource_id, resource.owner_id)
                for resource in self.resources.values()
            ]
            self._expire_locked(self._now_ns())
            after = [
                (resource.resource_id, resource.owner_id)
                for resource in self.resources.values()
            ]
        if before != after:
            self._publish_all()
        else:
            self._publish_all()

    def _publish_all(self) -> None:
        with self.lock:
            now_ns = self._now_ns()
            self._expire_locked(now_ns)
            payload = []
            messages = []
            stamp = self.get_clock().now().to_msg()
            for reservation in self.resources.values():
                remaining = self._remaining_sec_locked(reservation, now_ns)
                state = 'RESERVED' if reservation.owner_id else 'FREE'
                msg = ResourceState()
                msg.header.stamp = stamp
                msg.header.frame_id = 'map'
                msg.resource_id = reservation.resource_id
                msg.resource_type = reservation.resource_type
                msg.state = state
                msg.owner_id = reservation.owner_id
                msg.direction = reservation.direction
                msg.lease_remaining_sec = float(remaining)
                msg.detail = reservation.detail
                messages.append(msg)
                payload.append(
                    {
                        'resource_id': reservation.resource_id,
                        'resource_type': reservation.resource_type,
                        'state': state,
                        'owner_id': reservation.owner_id,
                        'direction': reservation.direction,
                        'lease_remaining_sec': remaining,
                        'detail': reservation.detail,
                    }
                )

        for msg in messages:
            self.state_pub.publish(msg)
        self.state_json_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ResourceReservationManager()
    executor = MultiThreadedExecutor(num_threads=1)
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
