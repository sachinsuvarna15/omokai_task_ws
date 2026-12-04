#ifndef OMOKAI_RVIZ_PLUGINS__MULTI_ROBOT_NAV2_GOAL_TOOL_HPP_
#define OMOKAI_RVIZ_PLUGINS__MULTI_ROBOT_NAV2_GOAL_TOOL_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_default_plugins/tools/pose/pose_tool.hpp"
#include "std_msgs/msg/string.hpp"

namespace omokai_rviz_plugins
{

class MultiRobotNav2GoalTool
  : public rviz_default_plugins::tools::PoseTool
{
  Q_OBJECT

public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  MultiRobotNav2GoalTool();
  ~MultiRobotNav2GoalTool() override = default;

  void onInitialize() override;

protected:
  void onPoseSet(double x, double y, double theta) override;

private:
  void selectedRobotCallback(
    const std_msgs::msg::String::SharedPtr message);
  void fleetGoalModeCallback(
    const std_msgs::msg::String::SharedPtr message);

  bool isCurrentGoal(
    const std::string & robot_id,
    std::uint64_t sequence);

  std::shared_ptr<
    rviz_common::ros_integration::
    RosNodeAbstractionIface> node_abstraction_;

  rclcpp::Node::SharedPtr node_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
  selected_robot_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
  fleet_goal_mode_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
  fleet_rviz_goal_publisher_;

  std::mutex mutex_;
  std::string selected_robot_;
  std::string fleet_goal_mode_{"IDLE"};

  // SEAMLESS_GOAL_REPLACEMENT_RESULT_FILTER
  // Results from a superseded front action are intentionally ignored so they
  // cannot be displayed as the result of the newer goal for the same robot.
  std::unordered_map<std::string, std::uint64_t> latest_goal_sequence_;
};

}  // namespace omokai_rviz_plugins

#endif  // OMOKAI_RVIZ_PLUGINS__MULTI_ROBOT_NAV2_GOAL_TOOL_HPP_
