#!/usr/bin/env python3
from __future__ import annotations

import copy
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


HOTFIX_TAG = 'NAV2-FORMATION-DRIVER-V3-STAGE2H-P2-PAUSE-PRESERVE'


def infer_namespace_from_odom(odom_topic: str) -> str:
    cleaned = str(odom_topic).strip().strip('/')
    if '/' not in cleaned:
        return '/robot_1'
    return '/' + cleaned.rsplit('/', 1)[0]


class FormationFollower(Node):
    """Thin F2 owner/FollowPath bridge.

    IMPORTANT:
      - This node does NOT calculate formation velocity.
      - This node does NOT point-chase the moving slot.
      - This node does NOT run a global planner.
      - Velocity is calculated by OmokaiFormationController inside Nav2 ControllerServer.
      - This node only starts/cancels the long-lived FollowPath action and forwards the
        resulting Nav2 raw cmd into the pre-existing V7.1 formation mux channel.
    """

    def __init__(self) -> None:
        super().__init__('formation_follower')

        self.declare_parameter('robot_id', 'robot_2')
        self.declare_parameter('target_topic', '/omokai/fleet/formation/robot_2/target')
        self.declare_parameter('owner_topic', '/omokai/fleet/formation/robot_2/owner')
        self.declare_parameter('odom_topic', '/omokai_tb3_rgbd1/odom')
        self.declare_parameter('command_topic', '/omokai/robot_2/formation/cmd_vel_raw')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('follow_path_action', '')
        self.declare_parameter('nav2_raw_command_topic', '')
        self.declare_parameter('physical_command_topic', '')
        self.declare_parameter('controller_id', 'FormationController')
        self.declare_parameter('goal_checker_id', 'FormationGoalChecker')
        self.declare_parameter('progress_checker_id', 'FormationProgressChecker')

        # SELECTED-LEADER STAGE 2C
        #
        # The coordinator publishes one retained mission-level leader identity.
        # Each follower resolves that identity to a statically configured Nav2
        # FormationController plugin ID.
        self.declare_parameter(
            'selected_leader_topic',
            '/omokai/fleet/formation/selected_leader',
        )
        self.declare_parameter('controller_for_robot_1', '')
        self.declare_parameter('controller_for_robot_2', '')
        self.declare_parameter('controller_for_robot_3', '')

        self.robot_id = str(self.get_parameter('robot_id').value)
        self.target_topic = str(self.get_parameter('target_topic').value)
        self.owner_topic = str(self.get_parameter('owner_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.command_topic = str(self.get_parameter('command_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value).strip() or 'map'

        ns = infer_namespace_from_odom(self.odom_topic)
        action = str(self.get_parameter('follow_path_action').value).strip()
        raw_cmd = str(self.get_parameter('nav2_raw_command_topic').value).strip()
        self.follow_path_action = action or f'{ns}/follow_path'
        self.nav2_raw_command_topic = raw_cmd or f'{ns}/cmd_vel_nav2_raw'
        physical_cmd = str(self.get_parameter('physical_command_topic').value).strip()
        self.physical_command_topic = physical_cmd or f'{ns}/cmd_vel'

        self.controller_id = str(self.get_parameter('controller_id').value)
        self.goal_checker_id = str(self.get_parameter('goal_checker_id').value)
        self.progress_checker_id = str(self.get_parameter('progress_checker_id').value)

        self.selected_leader_topic = str(
            self.get_parameter('selected_leader_topic').value
        ).strip() or '/omokai/fleet/formation/selected_leader'

        self.controller_by_leader = {
            'robot_1': str(
                self.get_parameter('controller_for_robot_1').value
            ).strip(),
            'robot_2': str(
                self.get_parameter('controller_for_robot_2').value
            ).strip(),
            'robot_3': str(
                self.get_parameter('controller_for_robot_3').value
            ).strip(),
        }

        # Backward-compatible R1-leader behavior:
        # if no explicit mapping was supplied, the existing controller_id
        # remains the fallback only for a valid non-self selected leader.
        self.selected_leader = ''
        self.active_controller_id = ''

        retained = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(PoseStamped, self.target_topic, self.target_cb, retained)
        self.create_subscription(String, self.owner_topic, self.owner_cb, retained)
        self.create_subscription(
            String,
            self.selected_leader_topic,
            self.selected_leader_cb,
            retained,
        )
        self.create_subscription(Twist, self.nav2_raw_command_topic, self.nav2_raw_cmd_cb, 20)
        self.create_subscription(Twist, self.physical_command_topic, self.physical_cmd_cb, 20)
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 20)

        self.pub = self.create_publisher(Twist, self.command_topic, 20)
        self.client = ActionClient(self, FollowPath, self.follow_path_action)

        self.owner = 'NAV2'
        self.target: Optional[PoseStamped] = None
        self.goal_handle = None
        self.send_future = None
        self.cancel_future = None
        self.retry_after_wall = 0.0
        self.goal_generation = 0
        self.last_forwarded_wall = 0.0
        self.last_trace_wall = 0.0
        self.last_nav2_raw = Twist()
        self.last_physical_cmd = Twist()
        self.last_odom_linear = 0.0
        self.last_odom_angular = 0.0

        self.create_timer(0.05, self.tick)

        self.get_logger().warning(
            f'FormationFollower {HOTFIX_TAG} ready | robot={self.robot_id} | '
            f'architecture=NAV2_CONTROLLERSERVER_FORMATION_PLUGIN | '
            f'action={self.follow_path_action} | controller_default={self.controller_id} | '
            f'leader_topic={self.selected_leader_topic} | '
            f'controller_map={self.controller_by_leader} | '
            f'nav2_raw={self.nav2_raw_command_topic} -> existing_mux_formation={self.command_topic} | '
            f'physical_cmd_trace={self.physical_command_topic} | '
            'DUMMY_PATH_STAMP=ZERO_LATEST_TF | CMD_CHAIN_TRACE=TRUE | '
            'DIRECT_FORMATION_CMD_CALCULATION=FALSE | GLOBAL_PLANNER_FOR_FOLLOWER=FALSE'
        )

    def target_cb(self, msg: PoseStamped) -> None:
        self.target = msg

    def selected_leader_cb(self, msg: String) -> None:
        selected = str(msg.data).strip()

        if not selected:
            return

        previous = self.selected_leader

        if selected == previous:
            return

        self.selected_leader = selected

        mapped = self.controller_by_leader.get(selected, '')

        if selected == self.robot_id:
            mapped = ''

        self.get_logger().warning(
            f'NAV2 FORMATION SELECTED LEADER | robot={self.robot_id} | '
            f'{previous or "NONE"}->{selected} | '
            f'controller={mapped or "NONE"}'
        )

        # A mission-level leader must never silently change underneath an
        # already-running formation FollowPath action. Cancel first. A fresh
        # action may only start after ownership/mapping are valid again.
        if (
            previous
            and previous != selected
            and (
                self.goal_handle is not None
                or self.send_future is not None
            )
        ):
            self.get_logger().error(
                f'NAV2 FORMATION LEADER CHANGED WHILE ACTION ACTIVE | '
                f'robot={self.robot_id} | {previous}->{selected} | '
                'action_will_cancel=TRUE'
            )
            self.request_cancel()

    def resolve_controller_id(self) -> str:
        leader = str(self.selected_leader).strip()

        if not leader:
            return ''

        if leader == self.robot_id:
            return ''

        mapped = str(self.controller_by_leader.get(leader, '')).strip()

        if mapped:
            return mapped

        return str(self.controller_id).strip()

    def owner_cb(self, msg: String) -> None:
        previous = self.owner
        self.owner = str(msg.data).strip().upper() or 'NAV2'

        if previous != self.owner:
            self.get_logger().warning(
                f'NAV2 FORMATION DRIVER OWNER | robot={self.robot_id} | '
                f'{previous}->{self.owner}'
            )

        # STAGE 2H-P2:
        #
        # A Fleet user PAUSE must stop physical command forwarding without
        # destroying the long-lived Nav2 Formation FollowPath action.
        #
        # The downstream command/status mux owns the physical PAUSED zero
        # output. Keeping this action alive preserves the FormationController
        # runtime state across pause/resume.
        if self.owner == 'PAUSED':
            self.pub.publish(Twist())

            if previous != 'PAUSED':
                self.get_logger().warning(
                    f'NAV2 FORMATION PAUSE PRESERVE | robot={self.robot_id} | '
                    f'goal_generation={self.goal_generation} | '
                    f'active_goal={self.goal_handle is not None} | '
                    f'send_pending={self.send_future is not None} | '
                    'followpath_cancel=FALSE | physical_output=SUPPRESSED'
                )
            return

        # Leaving PAUSED for FORMATION reuses the exact same FollowPath
        # action. start_goal() below is idempotent while that handle exists.
        if self.owner == 'FORMATION':
            if previous == 'PAUSED':
                self.get_logger().warning(
                    f'NAV2 FORMATION RESUME REUSE | robot={self.robot_id} | '
                    f'goal_generation={self.goal_generation} | '
                    f'active_goal={self.goal_handle is not None} | '
                    f'send_pending={self.send_future is not None} | '
                    'same_followpath=TRUE'
                )
            return

        # NAV2 / CANCELED / STOPPED / SENDING are real ownership exits.
        # They retain the original behavior and terminate the formation action.
        self.request_cancel()
        self.pub.publish(Twist())

    def nav2_raw_cmd_cb(self, msg: Twist) -> None:
        # Preserve the existing V7.1 command/status mux and downstream safety chain.
        # The command itself was generated inside Nav2 ControllerServer.
        self.last_nav2_raw = copy.deepcopy(msg)
        if self.owner == 'FORMATION':
            self.pub.publish(msg)
            self.last_forwarded_wall = time.monotonic()

    def physical_cmd_cb(self, msg: Twist) -> None:
        self.last_physical_cmd = copy.deepcopy(msg)

    def odom_cb(self, msg: Odometry) -> None:
        self.last_odom_linear = float(msg.twist.twist.linear.x)
        self.last_odom_angular = float(msg.twist.twist.angular.z)

    def build_lifetime_path(self) -> Optional[Path]:
        if self.target is None:
            return None
        target = copy.deepcopy(self.target)
        if not target.header.frame_id:
            target.header.frame_id = self.map_frame
        # This is only a lifetime carrier for ControllerServer. The formation
        # controller ignores its geometry, so use a ZERO timestamp to request the
        # latest available TF. This prevents wall-time stamped dummy paths from
        # being compared against Gazebo simulation-time TF.
        target.header.stamp.sec = 0
        target.header.stamp.nanosec = 0

        path = Path()
        path.header.frame_id = target.header.frame_id
        path.header.stamp.sec = 0
        path.header.stamp.nanosec = 0
        # The controller plugin ignores geometric path tracking. Two poses keep the
        # ControllerServer FollowPath action structurally valid.
        path.poses = [copy.deepcopy(target), copy.deepcopy(target)]
        return path

    def start_goal(self) -> None:
        if self.owner != 'FORMATION':
            return

        controller_id = self.resolve_controller_id()

        if not self.selected_leader:
            return

        if self.selected_leader == self.robot_id:
            self.get_logger().error(
                f'NAV2 FORMATION SELF-LEADER REFUSAL | robot={self.robot_id} | '
                f'leader={self.selected_leader} | owner={self.owner}'
            )
            return

        if not controller_id:
            self.get_logger().error(
                f'NAV2 FORMATION CONTROLLER MAP MISSING | robot={self.robot_id} | '
                f'leader={self.selected_leader} | owner={self.owner}'
            )
            return

        if self.goal_handle is not None or self.send_future is not None:
            return
        if time.monotonic() < self.retry_after_wall:
            return
        path = self.build_lifetime_path()
        if path is None:
            return
        if not self.client.server_is_ready():
            return

        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = controller_id
        goal.goal_checker_id = self.goal_checker_id
        goal.progress_checker_id = self.progress_checker_id

        self.active_controller_id = controller_id

        self.goal_generation += 1
        generation = self.goal_generation
        self.get_logger().warning(
            f'NAV2 FORMATION FOLLOWPATH SEND | robot={self.robot_id} | gen={generation} | '
            f'leader={self.selected_leader} | '
            f'controller={controller_id} | goal_checker={self.goal_checker_id} | '
            f'progress_checker={self.progress_checker_id} | no_global_plan=TRUE'
        )
        self.send_future = self.client.send_goal_async(goal)
        self.send_future.add_done_callback(
            lambda future, gen=generation: self.goal_response_cb(future, gen)
        )

    def goal_response_cb(self, future, generation: int) -> None:
        self.send_future = None
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'NAV2 FORMATION FOLLOWPATH SEND ERROR | robot={self.robot_id} | {exc}'
            )
            self.retry_after_wall = time.monotonic() + 0.50
            return
        if not handle.accepted:
            self.get_logger().error(
                f'NAV2 FORMATION FOLLOWPATH REJECTED | robot={self.robot_id} | gen={generation}'
            )
            self.retry_after_wall = time.monotonic() + 0.50
            return

        self.goal_handle = handle
        self.get_logger().warning(
            f'NAV2 FORMATION FOLLOWPATH ACCEPTED | robot={self.robot_id} | gen={generation} | '
            'MOVEMENT_AUTHORITY=NAV2_CONTROLLERSERVER'
        )
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda future, gen=generation: self.result_cb(future, gen)
        )

        # A goal that finishes being accepted during a user PAUSE is still
        # the preserved formation action. Do not immediately cancel it.
        if self.owner not in {'FORMATION', 'PAUSED'}:
            self.request_cancel()

    def result_cb(self, future, generation: int) -> None:
        try:
            wrapped = future.result()
            status = int(wrapped.status)
        except Exception as exc:
            status = -1
            self.get_logger().error(
                f'NAV2 FORMATION FOLLOWPATH RESULT ERROR | robot={self.robot_id} | {exc}'
            )
        self.goal_handle = None
        self.cancel_future = None
        self.active_controller_id = ''

        if self.owner == 'FORMATION':
            self.get_logger().error(
                f'NAV2 FORMATION FOLLOWPATH ENDED WHILE OWNER ACTIVE | robot={self.robot_id} | '
                f'gen={generation} | status={status} | retry=0.50s'
            )
            self.retry_after_wall = time.monotonic() + 0.50
        else:
            self.get_logger().info(
                f'NAV2 FORMATION FOLLOWPATH TERMINAL | robot={self.robot_id} | '
                f'gen={generation} | status={status} | owner={self.owner}'
            )

    def request_cancel(self) -> None:
        if self.goal_handle is None or self.cancel_future is not None:
            return
        try:
            self.cancel_future = self.goal_handle.cancel_goal_async()
            self.get_logger().warning(
                f'NAV2 FORMATION FOLLOWPATH CANCEL REQUESTED | robot={self.robot_id} | '
                f'owner={self.owner}'
            )
        except Exception as exc:
            self.get_logger().error(
                f'NAV2 FORMATION FOLLOWPATH CANCEL ERROR | robot={self.robot_id} | {exc}'
            )

    def tick(self) -> None:
        if self.owner == 'FORMATION':
            self.start_goal()
            now = time.monotonic()
            if now - self.last_trace_wall >= 1.0:
                self.last_trace_wall = now
                self.get_logger().info(
                    'NAV2 FORMATION CMD CHAIN V3 | '
                    f'robot={self.robot_id} | '
                    f'nav2_raw=({self.last_nav2_raw.linear.x:.3f},'
                    f'{self.last_nav2_raw.angular.z:.3f}) | '
                    f'forwarded=TRUE | '
                    f'physical_cmd=({self.last_physical_cmd.linear.x:.3f},'
                    f'{self.last_physical_cmd.angular.z:.3f}) | '
                    f'odom=({self.last_odom_linear:.3f},'
                    f'{self.last_odom_angular:.3f})'
                )
        elif self.owner == 'PAUSED':
            # Keep the long-lived FollowPath action alive. The command/status
            # mux publishes zero while PAUSED, and nav2_raw_cmd_cb intentionally
            # does not forward ControllerServer commands in this state.
            pass
        else:
            self.request_cancel()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FormationFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())
            node.request_cancel()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
