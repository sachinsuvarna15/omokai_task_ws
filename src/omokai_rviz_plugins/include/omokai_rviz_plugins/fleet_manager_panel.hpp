#ifndef OMOKAI_RVIZ_PLUGINS__FLEET_MANAGER_PANEL_HPP_
#define OMOKAI_RVIZ_PLUGINS__FLEET_MANAGER_PANEL_HPP_

#include <memory>
#include <mutex>
#include <string>

#include <QString>
#include <QWidget>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "omokai_fleet_interfaces/srv/start_column.hpp"

class QComboBox;
class QLabel;
class QPushButton;
class QTextEdit;
class QTimer;

namespace omokai_rviz_plugins
{

class FleetManagerPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit FleetManagerPanel(QWidget * parent = nullptr);
  ~FleetManagerPanel() override = default;

  void onInitialize() override;

Q_SIGNALS:
  void columnStatusSignal(const QString & json_text);
  void fleetStateSignal(const QString & json_text);
  void semanticStatusSignal(const QString & text);
  void commandResultSignal(const QString & text, bool ok);

private Q_SLOTS:
  void onStartClicked();
  void onPauseClicked();
  void onResumeClicked();
  void onStopClicked();
  void updateServiceAvailability();
  void applyColumnStatus(const QString & json_text);
  void applyFleetState(const QString & json_text);
  void applySemanticStatus(const QString & text);
  void applyCommandResult(const QString & text, bool ok);

private:
  void buildUi();
  void createRosInterfaces();
  void handleColumnStatus(const std_msgs::msg::String::SharedPtr message);
  void handleFleetState(const std_msgs::msg::String::SharedPtr message);
  void handleSemanticStatus(const std_msgs::msg::String::SharedPtr message);
  void handleFleetRvizGoal(const geometry_msgs::msg::PoseStamped::SharedPtr message);
  void callTrigger(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    const QString & action_name);
  void publishFleetGoalMode(const std::string & mode);
  void disarmFleetGoalCapture(const QString & reason, bool show_result);
  void sendColumnStartFromPose(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::string & leader_robot);

  static QString joinJsonArray(const class QJsonValue & value);
  static QString boolText(bool value);
  static QString phaseStyle(const QString & phase, bool active, bool paused);
  static QString activeFleetType(
    const QString & mode,
    const QString & formation,
    const QString & phase,
    bool active);

  QComboBox * fleet_type_combo_{nullptr};
  QComboBox * leader_combo_{nullptr};

  QPushButton * start_button_{nullptr};
  QPushButton * pause_button_{nullptr};
  QPushButton * resume_button_{nullptr};
  QPushButton * stop_button_{nullptr};

  QLabel * ros_state_label_{nullptr};
  QLabel * active_fleet_type_value_{nullptr};
  QLabel * phase_value_{nullptr};
  QLabel * fleet_mode_value_{nullptr};
  QLabel * formation_value_{nullptr};
  QLabel * mission_value_{nullptr};
  QLabel * leader_value_{nullptr};
  QLabel * paused_value_{nullptr};
  QLabel * ready_value_{nullptr};
  QLabel * active_robots_value_{nullptr};
  QLabel * released_followers_value_{nullptr};
  QLabel * physical_value_{nullptr};
  QLabel * semantic_robot_status_value_{nullptr};
  QLabel * command_result_label_{nullptr};
  QTextEdit * detail_text_{nullptr};

  QTimer * availability_timer_{nullptr};

  std::shared_ptr<
    rviz_common::ros_integration::RosNodeAbstractionIface> node_abstraction_;
  rclcpp::Node::SharedPtr node_;

  rclcpp::Client<omokai_fleet_interfaces::srv::StartColumn>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pause_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr resume_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fleet_goal_mode_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr fleet_rviz_goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr column_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fleet_state_json_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr semantic_status_sub_;

  std::mutex fleet_goal_mutex_;
  bool fleet_goal_armed_{false};
  bool fleet_start_pending_{false};
  std::string armed_leader_robot_{"robot_1"};

  // OMOKAI_FLEET_RVIZ_NAV2_GOAL_V1_3
  // This is deliberately internal to the RViz UI. The public StartColumn
  // service still accepts spacing_m, so LLM / backend callers may choose a
  // different spacing without exposing a coordinate/spacing editor in RViz.
  // F2 V6.8: tight 0.50 m internal column spacing; UI remains intentionally simple.
  const float internal_column_spacing_m_{0.50F};

  bool have_column_status_{false};
  bool have_semantic_status_{false};
  bool fleet_active_{false};
  bool fleet_paused_{false};
  QString current_phase_{"UNKNOWN"};
  QString latest_fleet_state_json_;
};

}  // namespace omokai_rviz_plugins

#endif  // OMOKAI_RVIZ_PLUGINS__FLEET_MANAGER_PANEL_HPP_
