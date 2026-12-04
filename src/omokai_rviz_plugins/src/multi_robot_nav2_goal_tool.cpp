#include "omokai_rviz_plugins/multi_robot_nav2_goal_tool.hpp"

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/load_resource.hpp"

namespace omokai_rviz_plugins
{

namespace
{
constexpr char kRobotRoutePrefix[] =
  "__omokai_selected_robot__:";
}

MultiRobotNav2GoalTool::MultiRobotNav2GoalTool()
: selected_robot_("robot_1")
{
  shortcut_key_ = 'n';
}


void MultiRobotNav2GoalTool::onInitialize()
{
  PoseTool::onInitialize();

  setName("Nav2 Goal");
  setIcon(
    rviz_common::loadPixmap(
      "package://rviz_default_plugins/"
      "icons/classes/SetGoal.png"));

  node_abstraction_ =
    context_->getRosNodeAbstraction().lock();

  if (!node_abstraction_) {
    return;
  }

  node_ = node_abstraction_->get_raw_node();

  action_client_ =
    rclcpp_action::create_client<NavigateToPose>(
    node_,
    "/omokai/navigation/navigate_to_pose");

  auto retained_qos = rclcpp::QoS(rclcpp::KeepLast(1));
  retained_qos.reliable();
  retained_qos.transient_local();

  selected_robot_subscription_ =
    node_->create_subscription<std_msgs::msg::String>(
    "/omokai/navigation/active_robot",
    retained_qos,
    std::bind(
      &MultiRobotNav2GoalTool::selectedRobotCallback,
      this,
      std::placeholders::_1));

  // OMOKAI_FLEET_RVIZ_NAV2_GOAL_V1_3
  // Fleet Manager arms the next RViz Nav2 Goal through this retained mode
  // topic.  When armed, the pose is published to Fleet Manager instead of
  // being sent as an individual robot NavigateToPose goal.
  fleet_goal_mode_subscription_ =
    node_->create_subscription<std_msgs::msg::String>(
    "/omokai/fleet/rviz_goal_mode",
    retained_qos,
    std::bind(
      &MultiRobotNav2GoalTool::fleetGoalModeCallback,
      this,
      std::placeholders::_1));

  fleet_rviz_goal_publisher_ =
    node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/omokai/fleet/rviz_goal",
    rclcpp::QoS(10).reliable());
}


void MultiRobotNav2GoalTool::selectedRobotCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!message->data.empty()) {
    selected_robot_ = message->data;
  }
}


void MultiRobotNav2GoalTool::fleetGoalModeCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  fleet_goal_mode_ = message->data.empty() ? "IDLE" : message->data;
}


bool MultiRobotNav2GoalTool::isCurrentGoal(
  const std::string & robot_id,
  std::uint64_t sequence)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = latest_goal_sequence_.find(robot_id);

  return found != latest_goal_sequence_.end() &&
         found->second == sequence;
}


void MultiRobotNav2GoalTool::onPoseSet(
  double x,
  double y,
  double theta)
{
  if (!node_) {
    return;
  }

  std::string fleet_mode;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fleet_mode = fleet_goal_mode_;

    // Consume an armed Fleet click locally immediately. Fleet Manager also
    // publishes IDLE/ACTIVE after it receives the pose.  This prevents a
    // double-click from producing two Fleet start requests.
    if (fleet_mode.rfind("ARMED|", 0) == 0) {
      fleet_goal_mode_ = "PENDING";
    }
  }

  if (fleet_mode.rfind("ARMED|", 0) == 0) {
    if (!fleet_rviz_goal_publisher_) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Fleet Nav2 Goal capture is armed, but the Fleet goal publisher is unavailable.");
      return;
    }

    geometry_msgs::msg::PoseStamped fleet_goal;
    fleet_goal.header.frame_id = context_->getFixedFrame().toStdString();
    fleet_goal.header.stamp = node_->now();
    fleet_goal.pose.position.x = x;
    fleet_goal.pose.position.y = y;
    fleet_goal.pose.position.z = 0.0;
    fleet_goal.pose.orientation.x = 0.0;
    fleet_goal.pose.orientation.y = 0.0;
    fleet_goal.pose.orientation.z = std::sin(theta / 2.0);
    fleet_goal.pose.orientation.w = std::cos(theta / 2.0);

    fleet_rviz_goal_publisher_->publish(fleet_goal);
    RCLCPP_INFO(
      node_->get_logger(),
      "RViz Nav2 Goal captured for Fleet Manager; individual robot goal was not sent.");
    return;
  }

  if (fleet_mode == "ACTIVE" || fleet_mode == "PENDING") {
    RCLCPP_WARN(
      node_->get_logger(),
      "Fleet goal ownership is active/pending. Individual RViz Nav2 Goal is blocked until the Fleet mission is stopped, completed, or the pending Fleet start is rejected.");
    return;
  }

  if (!action_client_) {
    return;
  }

  if (!action_client_->action_server_is_ready()) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "Multi-robot Nav2 goal router action is unavailable.");
    return;
  }

  std::string selected_robot;
  std::uint64_t goal_sequence = 0;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    selected_robot = selected_robot_;
    goal_sequence = ++latest_goal_sequence_[selected_robot];
  }

  NavigateToPose::Goal goal;

  goal.pose.header.frame_id =
    context_->getFixedFrame().toStdString();
  goal.pose.header.stamp = node_->now();

  goal.pose.pose.position.x = x;
  goal.pose.pose.position.y = y;
  goal.pose.pose.position.z = 0.0;

  goal.pose.pose.orientation.x = 0.0;
  goal.pose.pose.orientation.y = 0.0;
  goal.pose.pose.orientation.z = std::sin(theta / 2.0);
  goal.pose.pose.orientation.w = std::cos(theta / 2.0);

  // The router strips this internal marker before forwarding the goal to the
  // selected robot's Nav2 action server.
  goal.behavior_tree =
    std::string(kRobotRoutePrefix) + selected_robot;

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;

  options.goal_response_callback =
    [this, selected_robot, goal_sequence](
    const GoalHandle::SharedPtr & goal_handle)
    {
      if (!isCurrentGoal(selected_robot, goal_sequence)) {
        return;
      }

      if (!goal_handle) {
        RCLCPP_ERROR(
          node_->get_logger(),
          "Router rejected the Nav2 goal for %s.",
          selected_robot.c_str());
        return;
      }

      RCLCPP_INFO(
        node_->get_logger(),
        "Nav2 goal accepted for %s.",
        selected_robot.c_str());
    };

  options.feedback_callback =
    [this, selected_robot, goal_sequence](
    GoalHandle::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
      if (!isCurrentGoal(selected_robot, goal_sequence)) {
        return;
      }

      RCLCPP_INFO_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        2000,
        "%s distance remaining: %.3f m",
        selected_robot.c_str(),
        feedback->distance_remaining);
    };

  options.result_callback =
    [this, selected_robot, goal_sequence](
    const GoalHandle::WrappedResult & result)
    {
      if (!isCurrentGoal(selected_robot, goal_sequence)) {
        RCLCPP_INFO(
          node_->get_logger(),
          "Previous %s goal finished after replacement; "
          "its terminal result is ignored because a newer goal owns the robot.",
          selected_robot.c_str());
        return;
      }

      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          RCLCPP_INFO(
            node_->get_logger(),
            "%s Nav2 goal succeeded.",
            selected_robot.c_str());
          break;

        case rclcpp_action::ResultCode::CANCELED:
          RCLCPP_WARN(
            node_->get_logger(),
            "%s Nav2 goal canceled and hard-stopped.",
            selected_robot.c_str());
          break;

        case rclcpp_action::ResultCode::ABORTED:
          RCLCPP_ERROR(
            node_->get_logger(),
            "%s current Nav2 goal aborted after recovery attempts: %s",
            selected_robot.c_str(),
            result.result ?
            result.result->error_msg.c_str() :
            "no result message");
          break;

        default:
          RCLCPP_ERROR(
            node_->get_logger(),
            "%s Nav2 goal ended in an unknown state.",
            selected_robot.c_str());
          break;
      }
    };

  RCLCPP_INFO(
    node_->get_logger(),
    "Sending %s Nav2 goal: x=%.3f, y=%.3f, yaw=%.3f, sequence=%lu",
    selected_robot.c_str(),
    x,
    y,
    theta,
    static_cast<unsigned long>(goal_sequence));

  action_client_->async_send_goal(goal, options);
}

}  // namespace omokai_rviz_plugins


PLUGINLIB_EXPORT_CLASS(
  omokai_rviz_plugins::MultiRobotNav2GoalTool,
  rviz_common::Tool)

