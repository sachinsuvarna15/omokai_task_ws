#ifndef OMOKAI_RVIZ_PLUGINS__ROBOT_SELECTOR_PANEL_HPP_
#define OMOKAI_RVIZ_PLUGINS__ROBOT_SELECTOR_PANEL_HPP_

#include <memory>

#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QWidget>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "std_msgs/msg/string.hpp"

namespace omokai_rviz_plugins
{

class RobotSelectorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RobotSelectorPanel(QWidget * parent = nullptr);
  ~RobotSelectorPanel() override = default;

  void onInitialize() override;

  void save(
    rviz_common::Config config) const override;

  void load(
    const rviz_common::Config & config) override;

Q_SIGNALS:
  void activeRobotSignal(
    const QString & text);

  void statusSignal(
    const QString & text);

  void routeStatusSignal(
    const QString & text);

  void routeResponseSignal(
    const QString & text);

  // RVIZ_ROUTE_MODE_SELECTOR_V1
  void routeModeSignal(
    const QString & mode);

private Q_SLOTS:
  // OMOKAI_PANEL_PAUSE_RESUME_V1
  void publishSelection();

  void pauseNavigation();
  void resumeNavigation();
  void cancelNavigation();

  void startRoute();
  void pauseRoute();
  void resumeRoute();
  void stopRoute();

  // RVIZ_ROUTE_MODE_SELECTOR_V1
  void applyRouteMode();

private:
  QString selectedRouteTarget() const;

  QString selectedRouteMode() const;

  void publishRouteCommand(
    const QString & action);

  void publishRouteModeCommand();

  void activeRobotCallback(
    const std_msgs::msg::String::SharedPtr message);

  void statusCallback(
    const std_msgs::msg::String::SharedPtr message);

  void routeStatusCallback(
    const std_msgs::msg::String::SharedPtr message);

  void routeResponseCallback(
    const std_msgs::msg::String::SharedPtr message);

  std::shared_ptr<
    rviz_common::ros_integration::
    RosNodeAbstractionIface> node_abstraction_;

  rclcpp::Node::SharedPtr node_;

  // ----------------------------------------------------------
  // Manual/general robot navigation controls
  // ----------------------------------------------------------

  rclcpp::Publisher<
    std_msgs::msg::String>::SharedPtr
  selection_publisher_;

  rclcpp::Publisher<
    std_msgs::msg::String>::SharedPtr
  pause_publisher_;

  rclcpp::Publisher<
    std_msgs::msg::String>::SharedPtr
  resume_publisher_;

  rclcpp::Publisher<
    std_msgs::msg::String>::SharedPtr
  cancel_publisher_;

  rclcpp::Subscription<
    std_msgs::msg::String>::SharedPtr
  active_robot_subscription_;

  rclcpp::Subscription<
    std_msgs::msg::String>::SharedPtr
  status_subscription_;

  QComboBox * robot_combo_;

  QPushButton * select_button_;
  QPushButton * pause_button_;
  QPushButton * resume_button_;
  QPushButton * cancel_button_;

  QLabel * active_robot_label_;
  QLabel * status_label_;

  // ----------------------------------------------------------
  // Multi-Robot Route Manager controls
  // ----------------------------------------------------------

  rclcpp::Publisher<
    std_msgs::msg::String>::SharedPtr
  route_command_publisher_;

  rclcpp::Subscription<
    std_msgs::msg::String>::SharedPtr
  route_status_subscription_;

  rclcpp::Subscription<
    std_msgs::msg::String>::SharedPtr
  route_response_subscription_;

  // RVIZ_ROUTE_MODE_SELECTOR_V1
  // ROUTE_MODE_PENDING_SELECTION_FIX_V1
  // The combo stores the user's pending selection. The label shows
  // the mode currently accepted by the Route Manager.
  QComboBox * route_mode_combo_;
  QPushButton * route_mode_apply_button_;
  QLabel * route_mode_active_label_;

  QComboBox * route_target_combo_;

  QPushButton * route_start_button_;
  QPushButton * route_pause_button_;
  QPushButton * route_resume_button_;
  QPushButton * route_stop_button_;

  QLabel * route_status_label_;
  QLabel * route_response_label_;
};

}  // namespace omokai_rviz_plugins

#endif  // OMOKAI_RVIZ_PLUGINS__ROBOT_SELECTOR_PANEL_HPP_
