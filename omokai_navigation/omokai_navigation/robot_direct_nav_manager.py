#!/usr/bin/env python3

import json
import threading
import time
from typing import Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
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
from std_msgs.msg import String

from omokai_interfaces.srv import (
    AcquireNavigationOwnership,
    ReleaseNavigationOwnership,
)


class RobotDirectNavManager(Node):
    """
    Arbiter-aware proxy for one-shot robot navigation.

    External action:
        /omokai/direct_nav

    Internal Nav2 action:
        /navigate_to_pose

    Flow:
        external goal
          -> acquire DIRECT_NAV for robot_1
          -> forward the same NavigateToPose goal to Nav2
          -> forward Nav2 feedback/result
          -> release DIRECT_NAV
          -> existing auto-dock manager observes DIRECT_NAV -> NONE
    """

    STATUS_NAMES = {
        GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
        GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
        GoalStatus.STATUS_EXECUTING: 'EXECUTING',
        GoalStatus.STATUS_CANCELING: 'CANCELING',
        GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
        GoalStatus.STATUS_CANCELED: 'CANCELED',
        GoalStatus.STATUS_ABORTED: 'ABORTED',
    }

    def __init__(self):
        super().__init__('robot_direct_nav_manager')

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        # --------------------------------------------------------------
        # Parameters
        # --------------------------------------------------------------
        self.declare_parameter('agent_id', 'robot_1')
        self.declare_parameter(
            'external_action_name',
            '/omokai/direct_nav',
        )
        self.declare_parameter(
            'navigate_to_pose_action_name',
            '/navigate_to_pose',
        )
        self.declare_parameter(
            'arbiter_acquire_service',
            '/omokai/navigation_arbiter/acquire',
        )
        self.declare_parameter(
            'arbiter_release_service',
            '/omokai/navigation_arbiter/release',
        )
        self.declare_parameter(
            'arbiter_owner_topic',
            '/omokai/agents/robot_1/navigation_owner',
        )
        self.declare_parameter(
            'arbiter_requester',
            'robot_direct_nav_manager',
        )
        self.declare_parameter('allow_preempt', True)
        self.declare_parameter('service_timeout_sec', 3.0)
        self.declare_parameter('navigation_server_timeout_sec', 10.0)
        self.declare_parameter('poll_hz', 20.0)

        self.agent_id = str(
            self.get_parameter('agent_id').value
        ).strip()
        self.external_action_name = str(
            self.get_parameter('external_action_name').value
        ).strip()
        self.navigate_to_pose_action_name = str(
            self.get_parameter('navigate_to_pose_action_name').value
        ).strip()
        self.arbiter_acquire_service = str(
            self.get_parameter('arbiter_acquire_service').value
        ).strip()
        self.arbiter_release_service = str(
            self.get_parameter('arbiter_release_service').value
        ).strip()
        self.arbiter_owner_topic = str(
            self.get_parameter('arbiter_owner_topic').value
        ).strip()
        self.arbiter_requester = str(
            self.get_parameter('arbiter_requester').value
        ).strip()
        self.allow_preempt = bool(
            self.get_parameter('allow_preempt').value
        )
        self.service_timeout_sec = max(
            0.1,
            float(self.get_parameter('service_timeout_sec').value),
        )
        self.navigation_server_timeout_sec = max(
            0.1,
            float(
                self.get_parameter(
                    'navigation_server_timeout_sec'
                ).value
            ),
        )
        self.poll_hz = max(
            1.0,
            float(self.get_parameter('poll_hz').value),
        )
        self.poll_period = 1.0 / self.poll_hz

        if not self.agent_id:
            raise RuntimeError('Parameter "agent_id" must not be empty.')
        if not self.external_action_name:
            raise RuntimeError(
                'Parameter "external_action_name" must not be empty.'
            )
        if not self.navigate_to_pose_action_name:
            raise RuntimeError(
                'Parameter "navigate_to_pose_action_name" must not be empty.'
            )
        if (
            self.external_action_name
            == self.navigate_to_pose_action_name
        ):
            raise RuntimeError(
                'External and internal action names must be different, '
                'otherwise the proxy would forward goals to itself.'
            )
        if not self.arbiter_requester:
            raise RuntimeError(
                'Parameter "arbiter_requester" must not be empty.'
            )

        # --------------------------------------------------------------
        # QoS and interfaces
        # --------------------------------------------------------------
        retained_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.arbiter_acquire_client = self.create_client(
            AcquireNavigationOwnership,
            self.arbiter_acquire_service,
            callback_group=self.callback_group,
        )
        self.arbiter_release_client = self.create_client(
            ReleaseNavigationOwnership,
            self.arbiter_release_service,
            callback_group=self.callback_group,
        )

        self.owner_sub = self.create_subscription(
            String,
            self.arbiter_owner_topic,
            self.owner_callback,
            retained_qos,
            callback_group=self.callback_group,
        )

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            self.navigate_to_pose_action_name,
            callback_group=self.callback_group,
        )

        self.action_server = ActionServer(
            self,
            NavigateToPose,
            self.external_action_name,
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )

        # --------------------------------------------------------------
        # Runtime state
        # --------------------------------------------------------------
        self.goal_reserved = False
        self.active_outer_goal_handle = None
        self.inner_goal_handle = None
        self.inner_cancel_requested = False

        self.ownership_held = False
        self.current_owner = 'UNKNOWN'
        self.current_requester = ''
        self.current_priority = -1
        self.owner_generation = -1

        self.preempted_by_owner = ''
        self.preempted_by_requester = ''

        self.get_logger().info('==========================================')
        self.get_logger().info('Robot Direct Nav Manager started')
        self.get_logger().info(
            f'External action: {self.external_action_name}'
        )
        self.get_logger().info(
            f'Internal Nav2 action: {self.navigate_to_pose_action_name}'
        )
        self.get_logger().info(
            f'Arbiter owner: DIRECT_NAV for {self.agent_id}'
        )
        self.get_logger().info(
            f'Arbiter requester: {self.arbiter_requester}'
        )
        self.get_logger().info(
            'Both RViz/user goals and LLM/Mission Manager goals '
            'must target the external action.'
        )
        self.get_logger().info('==========================================')

    # ------------------------------------------------------------------
    # Action callbacks
    # ------------------------------------------------------------------

    def goal_callback(
        self,
        request: NavigateToPose.Goal,
    ) -> GoalResponse:
        frame_id = str(request.pose.header.frame_id).strip()

        if not frame_id:
            self.get_logger().warning(
                'Rejecting direct-nav goal with an empty frame_id.'
            )
            return GoalResponse.REJECT

        with self.lock:
            if self.goal_reserved:
                self.get_logger().warning(
                    'Rejecting direct-nav goal because another direct-nav '
                    'goal is already active. Cancel it before sending a new one.'
                )
                return GoalResponse.REJECT

            # Reserve immediately so two nearly simultaneous requests cannot
            # both pass the goal callback.
            self.goal_reserved = True

        self.get_logger().info(
            'Accepted external DIRECT_NAV request: '
            f'frame={frame_id}, '
            f'x={request.pose.pose.position.x:.3f}, '
            f'y={request.pose.pose.position.y:.3f}'
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        del goal_handle

        self.get_logger().warning(
            'External DIRECT_NAV cancellation requested.'
        )

        self.request_inner_cancel()
        return CancelResponse.ACCEPT

    def execute_callback(
        self,
        outer_goal_handle,
    ) -> NavigateToPose.Result:
        with self.lock:
            self.active_outer_goal_handle = outer_goal_handle
            self.preempted_by_owner = ''
            self.preempted_by_requester = ''
            self.inner_goal_handle = None
            self.inner_cancel_requested = False

        ownership_acquired = False

        try:
            acquire_outcome, acquire_message = (
                self.acquire_direct_nav_ownership(
                    outer_goal_handle
                )
            )

            if acquire_outcome == 'CANCELED':
                outer_goal_handle.canceled()
                return self.make_result(
                    0,
                    acquire_message,
                )

            if acquire_outcome != 'GRANTED':
                outer_goal_handle.abort()
                return self.make_result(
                    900,
                    acquire_message,
                )

            ownership_acquired = True

            if outer_goal_handle.is_cancel_requested:
                outer_goal_handle.canceled()
                return self.make_result(
                    0,
                    'DIRECT_NAV canceled before Nav2 goal was sent.',
                )

            if not self.nav_client.wait_for_server(
                timeout_sec=self.navigation_server_timeout_sec
            ):
                outer_goal_handle.abort()
                return self.make_result(
                    900,
                    'Internal NavigateToPose action server unavailable: '
                    f'{self.navigate_to_pose_action_name}',
                )

            inner_goal = NavigateToPose.Goal()
            inner_goal.pose = outer_goal_handle.request.pose
            inner_goal.behavior_tree = (
                outer_goal_handle.request.behavior_tree
            )

            self.get_logger().info(
                'DIRECT_NAV ownership granted. Forwarding goal to '
                f'{self.navigate_to_pose_action_name}.'
            )

            send_future = self.nav_client.send_goal_async(
                inner_goal,
                feedback_callback=lambda feedback_msg:
                    self.forward_feedback(
                        outer_goal_handle,
                        feedback_msg,
                    ),
            )
            send_future.add_done_callback(
                self.late_goal_response_guard
            )

            send_wait = self.wait_future(
                send_future,
                outer_goal_handle,
                self.navigation_server_timeout_sec,
            )

            if send_wait == 'CANCELED':
                outer_goal_handle.canceled()
                return self.make_result(
                    0,
                    'DIRECT_NAV canceled while waiting for Nav2 '
                    'goal acceptance.',
                )

            if send_wait != 'DONE':
                outer_goal_handle.abort()
                return self.make_result(
                    900,
                    'Timed out waiting for internal Nav2 goal acceptance.',
                )

            try:
                inner_goal_handle = send_future.result()
            except Exception as exc:
                outer_goal_handle.abort()
                return self.make_result(
                    900,
                    f'Failed to send internal Nav2 goal: {exc}',
                )

            if inner_goal_handle is None or not inner_goal_handle.accepted:
                outer_goal_handle.abort()
                return self.make_result(
                    900,
                    'Internal Nav2 NavigateToPose goal was rejected.',
                )

            with self.lock:
                self.inner_goal_handle = inner_goal_handle

            self.get_logger().info(
                'Internal NavigateToPose goal accepted.'
            )

            # A cancel may have arrived between goal acceptance and storing
            # the goal handle.
            if outer_goal_handle.is_cancel_requested:
                self.request_inner_cancel()

            result_future = inner_goal_handle.get_result_async()

            while rclpy.ok() and not result_future.done():
                if outer_goal_handle.is_cancel_requested:
                    self.request_inner_cancel()

                with self.lock:
                    preempted = bool(self.preempted_by_owner)

                if preempted:
                    self.request_inner_cancel()

                time.sleep(self.poll_period)

            if not result_future.done():
                outer_goal_handle.abort()
                return self.make_result(
                    900,
                    'ROS shutdown occurred before DIRECT_NAV completed.',
                )

            try:
                wrapped_result = result_future.result()
                inner_status = int(wrapped_result.status)
                inner_result = wrapped_result.result
            except Exception as exc:
                outer_goal_handle.abort()
                return self.make_result(
                    900,
                    f'Could not read internal Nav2 result: {exc}',
                )

            status_name = self.STATUS_NAMES.get(
                inner_status,
                str(inner_status),
            )
            error_code = int(
                getattr(inner_result, 'error_code', 0)
            )
            error_msg = str(
                getattr(inner_result, 'error_msg', '')
            ).strip()

            self.get_logger().info(
                'Internal DIRECT_NAV goal finished: '
                f'status={status_name}, '
                f'error_code={error_code}, '
                f'error_msg={error_msg!r}'
            )

            with self.lock:
                preempted_by_owner = self.preempted_by_owner
                preempted_by_requester = (
                    self.preempted_by_requester
                )

            if preempted_by_owner:
                outer_goal_handle.canceled()
                return self.make_result(
                    error_code,
                    'DIRECT_NAV was preempted by '
                    f'{preempted_by_owner}/'
                    f'{preempted_by_requester or "<unknown requester>"}.',
                    source_result=inner_result,
                )

            if (
                outer_goal_handle.is_cancel_requested
                or inner_status == GoalStatus.STATUS_CANCELED
            ):
                outer_goal_handle.canceled()
                return self.copy_result(inner_result)

            if inner_status == GoalStatus.STATUS_SUCCEEDED:
                outer_goal_handle.succeed()
                return self.copy_result(inner_result)

            outer_goal_handle.abort()
            return self.copy_result(inner_result)

        except Exception as exc:
            self.get_logger().exception(
                f'Unhandled DIRECT_NAV error: {exc}'
            )

            try:
                outer_goal_handle.abort()
            except Exception:
                pass

            return self.make_result(
                900,
                f'DIRECT_NAV internal error: {exc}',
            )

        finally:
            with self.lock:
                self.inner_goal_handle = None
                self.inner_cancel_requested = False

            if ownership_acquired:
                self.release_direct_nav_ownership()

            with self.lock:
                self.ownership_held = False
                self.active_outer_goal_handle = None
                self.goal_reserved = False
                self.preempted_by_owner = ''
                self.preempted_by_requester = ''

    # ------------------------------------------------------------------
    # Arbiter
    # ------------------------------------------------------------------

    def acquire_direct_nav_ownership(
        self,
        outer_goal_handle,
    ) -> Tuple[str, str]:
        if (
            not self.arbiter_acquire_client.service_is_ready()
            and not self.arbiter_acquire_client.wait_for_service(
                timeout_sec=self.service_timeout_sec
            )
        ):
            return (
                'FAILED',
                'Navigation arbiter acquire service unavailable: '
                f'{self.arbiter_acquire_service}',
            )

        request = AcquireNavigationOwnership.Request()
        request.agent_id = self.agent_id
        request.requester = self.arbiter_requester
        request.requested_owner = 'DIRECT_NAV'
        request.allow_preempt = self.allow_preempt

        future = self.arbiter_acquire_client.call_async(request)

        wait_outcome = self.wait_future(
            future,
            outer_goal_handle,
            self.service_timeout_sec,
        )

        if wait_outcome == 'CANCELED':
            return (
                'CANCELED',
                'DIRECT_NAV canceled while acquiring ownership.',
            )

        if wait_outcome != 'DONE':
            return (
                'FAILED',
                'Timed out acquiring DIRECT_NAV ownership.',
            )

        try:
            response = future.result()
        except Exception as exc:
            return (
                'FAILED',
                f'DIRECT_NAV ownership request failed: {exc}',
            )

        if not response.granted:
            return (
                'FAILED',
                'DIRECT_NAV ownership denied: '
                f'{response.message}',
            )

        with self.lock:
            self.ownership_held = True
            self.current_owner = str(response.current_owner)
            self.current_requester = str(
                response.current_requester
            )
            self.current_priority = int(
                response.current_priority
            )

        self.get_logger().warning(
            'DIRECT_NAV ownership GRANTED: '
            f'{response.message}'
        )

        return 'GRANTED', str(response.message)

    def release_direct_nav_ownership(self):
        with self.lock:
            held = self.ownership_held
            current_owner = self.current_owner
            current_requester = self.current_requester

        if not held:
            return

        # A higher-priority owner may already have preempted DIRECT_NAV.
        # In that case this requester no longer owns the agent and must not
        # attempt to release somebody else's ownership.
        if (
            current_owner != 'DIRECT_NAV'
            or current_requester != self.arbiter_requester
        ):
            with self.lock:
                self.ownership_held = False
            return

        if (
            not self.arbiter_release_client.service_is_ready()
            and not self.arbiter_release_client.wait_for_service(
                timeout_sec=self.service_timeout_sec
            )
        ):
            self.get_logger().error(
                'Could not release DIRECT_NAV ownership because '
                'the arbiter release service is unavailable.'
            )
            return

        request = ReleaseNavigationOwnership.Request()
        request.agent_id = self.agent_id
        request.requester = self.arbiter_requester

        future = self.arbiter_release_client.call_async(request)

        deadline = time.monotonic() + self.service_timeout_sec
        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                self.get_logger().error(
                    'Timed out releasing DIRECT_NAV ownership.'
                )
                return
            time.sleep(self.poll_period)

        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'DIRECT_NAV ownership release failed: {exc}'
            )
            return

        if response.released:
            self.get_logger().warning(
                'DIRECT_NAV ownership RELEASED: '
                f'{response.message}'
            )
        else:
            self.get_logger().warning(
                'DIRECT_NAV ownership was not released: '
                f'{response.message}'
            )

        with self.lock:
            self.ownership_held = False
            self.current_owner = str(response.current_owner)
            self.current_requester = str(
                response.current_requester
            )
            self.current_priority = int(
                response.current_priority
            )

    def owner_callback(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(
                f'Could not parse navigation-owner status: {exc}'
            )
            return

        payload_agent_id = str(
            payload.get('agent_id', '')
        ).strip()

        if payload_agent_id and payload_agent_id != self.agent_id:
            return

        owner = str(
            payload.get('owner', 'UNKNOWN')
        ).strip().upper()
        requester = str(
            payload.get('requester', '')
        ).strip()
        priority = int(payload.get('priority', -1))
        generation = int(payload.get('generation', -1))

        with self.lock:
            previous_owner = self.current_owner
            previous_requester = self.current_requester

            self.current_owner = owner
            self.current_requester = requester
            self.current_priority = priority
            self.owner_generation = generation

            direct_nav_active = (
                self.active_outer_goal_handle is not None
                and self.ownership_held
            )

            still_owned_by_this_node = (
                owner == 'DIRECT_NAV'
                and requester == self.arbiter_requester
            )

            if direct_nav_active and not still_owned_by_this_node:
                self.ownership_held = False
                self.preempted_by_owner = owner
                self.preempted_by_requester = requester

        if (
            previous_owner != owner
            or previous_requester != requester
        ):
            self.get_logger().info(
                'Navigation owner changed: '
                f'{previous_owner}/{previous_requester or "<none>"} '
                f'-> {owner}/{requester or "<none>"}'
            )

        if direct_nav_active and not still_owned_by_this_node:
            self.get_logger().warning(
                'DIRECT_NAV ownership was preempted by '
                f'{owner}/{requester or "<none>"}. '
                'Canceling the internal Nav2 goal.'
            )
            self.request_inner_cancel()

    # ------------------------------------------------------------------
    # Navigation helpers
    # ------------------------------------------------------------------

    def late_goal_response_guard(self, future):
        """Cancel an accepted inner goal if its outer request already ended."""
        try:
            goal_handle = future.result()
        except Exception:
            return

        if goal_handle is None or not goal_handle.accepted:
            return

        with self.lock:
            outer_goal_handle = self.active_outer_goal_handle
            preempted = bool(self.preempted_by_owner)
            already_tracked = self.inner_goal_handle is goal_handle

        outer_ended_or_canceled = (
            outer_goal_handle is None
            or outer_goal_handle.is_cancel_requested
            or preempted
        )

        if outer_ended_or_canceled and not already_tracked:
            try:
                goal_handle.cancel_goal_async()
                self.get_logger().warning(
                    'Canceled a late-accepted internal Nav2 goal because '
                    'the external DIRECT_NAV request had already ended.'
                )
            except Exception as exc:
                self.get_logger().error(
                    'Could not cancel late-accepted internal Nav2 goal: '
                    f'{exc}'
                )

    def request_inner_cancel(self):
        with self.lock:
            inner_goal_handle = self.inner_goal_handle

            if (
                inner_goal_handle is None
                or self.inner_cancel_requested
            ):
                return

            self.inner_cancel_requested = True

        try:
            future = inner_goal_handle.cancel_goal_async()
            future.add_done_callback(
                self.inner_cancel_done_callback
            )
        except Exception as exc:
            with self.lock:
                self.inner_cancel_requested = False

            self.get_logger().error(
                f'Failed to request internal Nav2 cancellation: {exc}'
            )

    def inner_cancel_done_callback(self, future):
        try:
            response = future.result()
            goals_canceling = getattr(
                response,
                'goals_canceling',
                [],
            )
            self.get_logger().info(
                'Internal Nav2 cancellation response received: '
                f'goals_canceling={len(goals_canceling)}'
            )
        except Exception as exc:
            self.get_logger().error(
                f'Internal Nav2 cancellation request failed: {exc}'
            )

    def forward_feedback(
        self,
        outer_goal_handle,
        feedback_msg,
    ):
        try:
            if not outer_goal_handle.is_active:
                return

            outer_goal_handle.publish_feedback(
                feedback_msg.feedback
            )
        except Exception as exc:
            self.get_logger().debug(
                f'Could not forward DIRECT_NAV feedback: {exc}'
            )

    def wait_future(
        self,
        future,
        outer_goal_handle,
        timeout_sec: float,
    ) -> str:
        deadline = time.monotonic() + max(0.0, timeout_sec)

        while rclpy.ok() and not future.done():
            if outer_goal_handle.is_cancel_requested:
                return 'CANCELED'

            if time.monotonic() >= deadline:
                return 'TIMEOUT'

            time.sleep(self.poll_period)

        return 'DONE' if future.done() else 'SHUTDOWN'

    # ------------------------------------------------------------------
    # Result helpers
    # ------------------------------------------------------------------

    @staticmethod
    def copy_result(source_result) -> NavigateToPose.Result:
        result = NavigateToPose.Result()

        if source_result is None:
            return result

        if hasattr(result, 'error_code'):
            result.error_code = int(
                getattr(source_result, 'error_code', 0)
            )

        if hasattr(result, 'error_msg'):
            result.error_msg = str(
                getattr(source_result, 'error_msg', '')
            )

        return result

    @staticmethod
    def make_result(
        error_code: int,
        error_msg: str,
        source_result=None,
    ) -> NavigateToPose.Result:
        result = RobotDirectNavManager.copy_result(
            source_result
        )

        if hasattr(result, 'error_code'):
            result.error_code = int(error_code)

        if hasattr(result, 'error_msg'):
            result.error_msg = str(error_msg)

        return result


def main(args=None):
    rclpy.init(args=args)

    node: Optional[RobotDirectNavManager] = None
    executor: Optional[MultiThreadedExecutor] = None

    try:
        node = RobotDirectNavManager()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        if executor is not None:
            executor.shutdown()

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
