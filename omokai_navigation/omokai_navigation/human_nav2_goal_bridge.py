#!/usr/bin/env python3

import rclpy

from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class HumanNav2GoalBridge(Node):

    def __init__(self):

        super().__init__(
            'human_nav2_goal_bridge'
        )


        # ==================================================
        # HUMAN NAV2 ACTION CLIENT
        #
        # Human Nav2 remains completely namespaced and
        # independent from Robot Nav2.
        # ==================================================

        self.navigate_client = ActionClient(
            self,
            NavigateToPose,
            '/human_nav2/navigate_to_pose'
        )


        # ==================================================
        # HUMAN GOAL SUBSCRIBER
        #
        # Input goal is now directly in the common:
        #
        #     map
        #
        # frame.
        #
        # No map -> actor_odom goal conversion is needed.
        # ==================================================

        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/human/goal_pose',
            self.goal_callback,
            10
        )


        # ==================================================
        # STARTUP LOGS
        # ==================================================

        self.get_logger().info(
            'Human Nav2 Goal Bridge Started'
        )

        self.get_logger().info(
            'Goal input: /human/goal_pose'
        )

        self.get_logger().info(
            'Goal frame: map'
        )

        self.get_logger().info(
            'Nav2 action: /human_nav2/navigate_to_pose'
        )


    # ==================================================
    # GOAL CALLBACK
    # ==================================================

    def goal_callback(
        self,
        msg: PoseStamped
    ):

        goal = NavigateToPose.Goal()


        # ==================================================
        # COPY HUMAN GOAL
        # ==================================================

        goal.pose = msg


        # ==================================================
        # FORCE COMMON GLOBAL FRAME
        #
        # Robot global navigation:
        #     map
        #
        # Human global navigation:
        #     map
        # ==================================================

        goal.pose.header.frame_id = 'map'

        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )


        self.get_logger().info(
            'Received Human Nav2 goal in map frame: '
            f'x={goal.pose.pose.position.x:.2f}, '
            f'y={goal.pose.pose.position.y:.2f}'
        )


        # ==================================================
        # WAIT FOR HUMAN NAV2 ACTION SERVER
        # ==================================================

        if not self.navigate_client.wait_for_server(
            timeout_sec=2.0
        ):

            self.get_logger().error(
                'Human Nav2 navigate_to_pose '
                'action server is unavailable'
            )

            return


        # ==================================================
        # SEND GOAL
        # ==================================================

        send_future = (
            self.navigate_client.send_goal_async(
                goal,
                feedback_callback=self.feedback_callback
            )
        )


        send_future.add_done_callback(
            self.goal_response_callback
        )


    # ==================================================
    # GOAL RESPONSE
    # ==================================================

    def goal_response_callback(
        self,
        future
    ):

        try:

            goal_handle = future.result()

        except Exception as error:

            self.get_logger().error(
                f'Failed to send Human Nav2 goal: '
                f'{error}'
            )

            return


        if not goal_handle.accepted:

            self.get_logger().error(
                'Human Nav2 goal was rejected'
            )

            return


        self.get_logger().info(
            'Human Nav2 goal accepted'
        )


        result_future = (
            goal_handle.get_result_async()
        )


        result_future.add_done_callback(
            self.result_callback
        )


    # ==================================================
    # NAV2 FEEDBACK
    # ==================================================

    def feedback_callback(
        self,
        feedback_msg
    ):

        feedback = feedback_msg.feedback


        self.get_logger().debug(
            'Human distance remaining: '
            f'{feedback.distance_remaining:.2f} m'
        )


    # ==================================================
    # NAV2 RESULT
    # ==================================================

    def result_callback(
        self,
        future
    ):

        try:

            result = future.result()

        except Exception as error:

            self.get_logger().error(
                f'Human Nav2 action failed: {error}'
            )

            return


        self.get_logger().info(
            'Human Nav2 navigation action finished '
            f'with status code {result.status}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = HumanNav2GoalBridge()


    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass


    node.destroy_node()


    if rclpy.ok():

        rclpy.shutdown()


if __name__ == '__main__':

    main()
