#include "omokai_rviz_plugins/robot_selector_panel.hpp"

#include <functional>
#include <memory>
#include <string>

#include <QFrame>
#include <QHBoxLayout>
#include <QTimer>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"

namespace omokai_rviz_plugins
{

RobotSelectorPanel::RobotSelectorPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * main_layout = new QVBoxLayout;

  // ==========================================================
  // MANUAL NAVIGATION ROBOT SELECTOR
  // ==========================================================

  auto * title = new QLabel(
    "<b>Robot Nav2 Goal Target</b>");

  main_layout->addWidget(title);

  robot_combo_ = new QComboBox;

  robot_combo_->addItem("robot_1");
  robot_combo_->addItem("robot_2");
  robot_combo_->addItem("robot_3");

  select_button_ = new QPushButton(
    "Select Robot");

  auto * selection_layout = new QHBoxLayout;

  selection_layout->addWidget(robot_combo_);
  selection_layout->addWidget(select_button_);

  main_layout->addLayout(selection_layout);

  active_robot_label_ = new QLabel(
    "Selected robot: waiting for router");

  main_layout->addWidget(
    active_robot_label_);

  status_label_ = new QLabel(
    "Status: waiting for router");

  status_label_->setWordWrap(true);

  main_layout->addWidget(
    status_label_);

  // OMOKAI_PANEL_PAUSE_RESUME_V1
  pause_button_ = new QPushButton(
    "Pause Selected Robot");

  resume_button_ = new QPushButton(
    "Resume Selected Robot");

  auto * nav_pause_resume_layout =
    new QHBoxLayout;

  nav_pause_resume_layout->addWidget(
    pause_button_);

  nav_pause_resume_layout->addWidget(
    resume_button_);

  main_layout->addLayout(
    nav_pause_resume_layout);

  cancel_button_ = new QPushButton(
    "Cancel Selected Robot");

  main_layout->addWidget(
    cancel_button_);

  auto * navigation_help = new QLabel(
    "Pause preserves the exact active Nav2 goal. Resume "
    "creates a fresh path from the current robot pose to "
    "that same goal. Cancel ends the goal permanently.");

  navigation_help->setWordWrap(true);

  main_layout->addWidget(
    navigation_help);

  // ==========================================================
  // SEPARATOR
  // ==========================================================

  auto * separator = new QFrame;

  separator->setFrameShape(
    QFrame::HLine);

  separator->setFrameShadow(
    QFrame::Sunken);

  main_layout->addWidget(separator);

  // ==========================================================
  // ROUTE MANAGER CONTROLS
  // ==========================================================

  auto * route_title = new QLabel(
    "<b>Multi-Robot Route Manager</b>");

  main_layout->addWidget(route_title);

  auto * route_target_title = new QLabel(
    "Route Control Target");

  main_layout->addWidget(
    route_target_title);

  route_target_combo_ = new QComboBox;

  route_target_combo_->addItem(
    "Multi-Robot Route");

  route_target_combo_->addItem(
    "Robot 1 Route Only");

  route_target_combo_->addItem(
    "Robot 2 Route Only");

  route_target_combo_->addItem(
    "Robot 3 Route Only");

  main_layout->addWidget(
    route_target_combo_);

  route_start_button_ = new QPushButton(
    "Start Route");

  route_pause_button_ = new QPushButton(
    "Pause Route");

  route_resume_button_ = new QPushButton(
    "Resume Route");

  route_stop_button_ = new QPushButton(
    "Stop Route");

  auto * route_first_row =
    new QHBoxLayout;

  route_first_row->addWidget(
    route_start_button_);

  route_first_row->addWidget(
    route_pause_button_);

  main_layout->addLayout(
    route_first_row);

  auto * route_second_row =
    new QHBoxLayout;

  route_second_row->addWidget(
    route_resume_button_);

  route_second_row->addWidget(
    route_stop_button_);

  main_layout->addLayout(
    route_second_row);

  route_status_label_ = new QLabel(
    "Routes: waiting for Route Manager");

  route_status_label_->setWordWrap(true);

  main_layout->addWidget(
    route_status_label_);

  route_response_label_ = new QLabel(
    "Route command: no command sent");

  route_response_label_->setWordWrap(true);

  main_layout->addWidget(
    route_response_label_);

  auto * route_help = new QLabel(
    "Multi-Robot Route applies the command to all three "
    "routes. Selecting Robot 1, 2 or 3 affects only that "
    "robot. Pause keeps its waypoint reserved; Stop "
    "releases the waypoint.");

  route_help->setWordWrap(true);

  main_layout->addWidget(route_help);

  main_layout->addStretch();

  setLayout(main_layout);

  // ==========================================================
  // QT CONNECTIONS
  // ==========================================================

  connect(
    select_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::publishSelection);

  connect(
    pause_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::pauseNavigation);

  connect(
    resume_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::resumeNavigation);

  connect(
    cancel_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::cancelNavigation);

  connect(
    route_start_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::startRoute);

  connect(
    route_pause_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::pauseRoute);

  connect(
    route_resume_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::resumeRoute);

  connect(
    route_stop_button_,
    &QPushButton::clicked,
    this,
    &RobotSelectorPanel::stopRoute);

  connect(
    this,
    &RobotSelectorPanel::activeRobotSignal,
    active_robot_label_,
    &QLabel::setText);

  connect(
    this,
    &RobotSelectorPanel::statusSignal,
    status_label_,
    &QLabel::setText);

  connect(
    this,
    &RobotSelectorPanel::routeStatusSignal,
    route_status_label_,
    &QLabel::setText);

  connect(
    this,
    &RobotSelectorPanel::routeResponseSignal,
    route_response_label_,
    &QLabel::setText);
}


void RobotSelectorPanel::onInitialize()
{
  node_abstraction_ =
    getDisplayContext()
    ->getRosNodeAbstraction()
    .lock();

  if (!node_abstraction_) {
    active_robot_label_->setText(
      "Selected robot: RViz ROS node unavailable");

    route_status_label_->setText(
      "Routes: RViz ROS node unavailable");

    return;
  }

  node_ =
    node_abstraction_->get_raw_node();

  auto retained_qos =
    rclcpp::QoS(
    rclcpp::KeepLast(1));

  retained_qos.reliable();
  retained_qos.transient_local();

  auto command_qos =
    rclcpp::QoS(
    rclcpp::KeepLast(10));

  command_qos.reliable();

  // ----------------------------------------------------------
  // Manual/general navigation topics
  // ----------------------------------------------------------

  selection_publisher_ =
    node_->create_publisher<
    std_msgs::msg::String>(
    "/omokai/navigation/selected_robot",
    retained_qos);

  pause_publisher_ =
    node_->create_publisher<
    std_msgs::msg::String>(
    "/omokai/navigation/pause_request",
    command_qos);

  resume_publisher_ =
    node_->create_publisher<
    std_msgs::msg::String>(
    "/omokai/navigation/resume_request",
    command_qos);

  // The message contains the logical robot ID, preventing a
  // selector update from redirecting a cancellation.
  cancel_publisher_ =
    node_->create_publisher<
    std_msgs::msg::String>(
    "/omokai/navigation/cancel_request",
    command_qos);

  active_robot_subscription_ =
    node_->create_subscription<
    std_msgs::msg::String>(
    "/omokai/navigation/active_robot",
    retained_qos,
    std::bind(
      &RobotSelectorPanel::activeRobotCallback,
      this,
      std::placeholders::_1));

  status_subscription_ =
    node_->create_subscription<
    std_msgs::msg::String>(
    "/omokai/navigation/status",
    retained_qos,
    std::bind(
      &RobotSelectorPanel::statusCallback,
      this,
      std::placeholders::_1));

  // ----------------------------------------------------------
  // Route Manager panel topics
  // ----------------------------------------------------------

  route_command_publisher_ =
    node_->create_publisher<
    std_msgs::msg::String>(
    "/omokai/routes/panel_command",
    command_qos);

  route_status_subscription_ =
    node_->create_subscription<
    std_msgs::msg::String>(
    "/omokai/routes/panel_status",
    retained_qos,
    std::bind(
      &RobotSelectorPanel::routeStatusCallback,
      this,
      std::placeholders::_1));

  route_response_subscription_ =
    node_->create_subscription<
    std_msgs::msg::String>(
    "/omokai/routes/panel_response",
    retained_qos,
    std::bind(
      &RobotSelectorPanel::routeResponseCallback,
      this,
      std::placeholders::_1));

  // Restore and publish the robot selected in the RViz config.
  QTimer::singleShot(
    500,
    this,
    [this]() {
      publishSelection();
    });
}


QString RobotSelectorPanel::selectedRouteTarget() const
{
  switch (route_target_combo_->currentIndex()) {
    case 0:
      return "ALL";

    case 1:
      return "robot_1";

    case 2:
      return "robot_2";

    case 3:
      return "robot_3";

    default:
      return "ALL";
  }
}


void RobotSelectorPanel::publishSelection()
{
  if (!selection_publisher_) {
    status_label_->setText(
      "Status: selector publisher unavailable");

    return;
  }

  std_msgs::msg::String message;

  message.data =
    robot_combo_->currentText().toStdString();

  selection_publisher_->publish(message);

  status_label_->setText(
    QString(
      "Status: selected %1 for the next Nav2 goal")
    .arg(robot_combo_->currentText()));
}


void RobotSelectorPanel::pauseNavigation()
{
  if (!pause_publisher_) {
    status_label_->setText(
      "Status: pause publisher unavailable");

    return;
  }

  std_msgs::msg::String message;

  message.data =
    robot_combo_->currentText().toStdString();

  pause_publisher_->publish(message);

  status_label_->setText(
    QString(
      "Status: PAUSE requested for %1")
    .arg(robot_combo_->currentText()));
}


void RobotSelectorPanel::resumeNavigation()
{
  if (!resume_publisher_) {
    status_label_->setText(
      "Status: resume publisher unavailable");

    return;
  }

  std_msgs::msg::String message;

  message.data =
    robot_combo_->currentText().toStdString();

  resume_publisher_->publish(message);

  status_label_->setText(
    QString(
      "Status: RESUME requested for %1")
    .arg(robot_combo_->currentText()));
}


void RobotSelectorPanel::cancelNavigation()
{
  if (!cancel_publisher_) {
    status_label_->setText(
      "Status: cancel publisher unavailable");

    return;
  }

  std_msgs::msg::String message;

  message.data =
    robot_combo_->currentText().toStdString();

  cancel_publisher_->publish(message);

  RCLCPP_WARN(
    node_->get_logger(),
    "Immediate hard-stop requested for %s.",
    message.data.c_str());

  status_label_->setText(
    QString(
      "Status: HARD STOP requested for %1; "
      "waiting for CANCELED latch")
    .arg(robot_combo_->currentText()));
}


void RobotSelectorPanel::publishRouteCommand(
  const QString & action)
{
  if (!route_command_publisher_) {
    route_response_label_->setText(
      "Route command: publisher unavailable");

    return;
  }

  const QString target =
    selectedRouteTarget();

  std_msgs::msg::String message;

  message.data =
    QString("%1|%2")
    .arg(action)
    .arg(target)
    .toStdString();

  route_command_publisher_->publish(message);

  route_response_label_->setText(
    QString(
      "Route command: %1 requested for %2")
    .arg(action)
    .arg(route_target_combo_->currentText()));
}


void RobotSelectorPanel::startRoute()
{
  publishRouteCommand("START");
}


void RobotSelectorPanel::pauseRoute()
{
  publishRouteCommand("PAUSE");
}


void RobotSelectorPanel::resumeRoute()
{
  publishRouteCommand("RESUME");
}


void RobotSelectorPanel::stopRoute()
{
  publishRouteCommand("STOP");
}


void RobotSelectorPanel::activeRobotCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  Q_EMIT activeRobotSignal(
    QString::fromStdString(
      "Selected robot: " + message->data));
}


void RobotSelectorPanel::statusCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  Q_EMIT statusSignal(
    QString::fromStdString(
      "Status: " + message->data));
}


void RobotSelectorPanel::routeStatusCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  Q_EMIT routeStatusSignal(
    QString::fromStdString(
      message->data));
}


void RobotSelectorPanel::routeResponseCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  Q_EMIT routeResponseSignal(
    QString::fromStdString(
      "Route command: " + message->data));
}


void RobotSelectorPanel::save(
  rviz_common::Config config) const
{
  rviz_common::Panel::save(config);

  config.mapSetValue(
    "SelectedRobot",
    robot_combo_->currentText());

  config.mapSetValue(
    "SelectedRouteTarget",
    route_target_combo_->currentText());
}


void RobotSelectorPanel::load(
  const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);

  QString selected_robot;

  if (
    config.mapGetString(
      "SelectedRobot",
      &selected_robot))
  {
    const int index =
      robot_combo_->findText(
      selected_robot);

    if (index >= 0) {
      robot_combo_->setCurrentIndex(index);
    }
  }

  QString selected_route_target;

  if (
    config.mapGetString(
      "SelectedRouteTarget",
      &selected_route_target))
  {
    const int index =
      route_target_combo_->findText(
      selected_route_target);

    if (index >= 0) {
      route_target_combo_->setCurrentIndex(index);
    }
  }
}

}  // namespace omokai_rviz_plugins


PLUGINLIB_EXPORT_CLASS(
  omokai_rviz_plugins::RobotSelectorPanel,
  rviz_common::Panel)
