#include "omokai_rviz_plugins/fleet_manager_panel.hpp"

#include <functional>
#include <utility>

#include <QComboBox>
#include <QDateTime>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QJsonValue>
#include <QLabel>
#include <QPushButton>
#include <QStringList>
#include <QTextEdit>
#include <QTimer>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"

namespace omokai_rviz_plugins
{

namespace
{
constexpr char kFleetGoalModeTopic[] = "/omokai/fleet/rviz_goal_mode";
constexpr char kFleetRvizGoalTopic[] = "/omokai/fleet/rviz_goal";
constexpr char kMapFrame[] = "map";
}

FleetManagerPanel::FleetManagerPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  buildUi();

  connect(
    this,
    &FleetManagerPanel::columnStatusSignal,
    this,
    &FleetManagerPanel::applyColumnStatus,
    Qt::QueuedConnection);
  connect(
    this,
    &FleetManagerPanel::fleetStateSignal,
    this,
    &FleetManagerPanel::applyFleetState,
    Qt::QueuedConnection);
  connect(
    this,
    &FleetManagerPanel::semanticStatusSignal,
    this,
    &FleetManagerPanel::applySemanticStatus,
    Qt::QueuedConnection);
  connect(
    this,
    &FleetManagerPanel::commandResultSignal,
    this,
    &FleetManagerPanel::applyCommandResult,
    Qt::QueuedConnection);

  availability_timer_ = new QTimer(this);
  connect(
    availability_timer_,
    &QTimer::timeout,
    this,
    &FleetManagerPanel::updateServiceAvailability);
}

void FleetManagerPanel::onInitialize()
{
  node_abstraction_ =
    getDisplayContext()
    ->getRosNodeAbstraction()
    .lock();

  if (!node_abstraction_) {
    ros_state_label_->setText("ROS: RViz ROS node unavailable");
    applyCommandResult(
      "Fleet Manager could not access the RViz ROS node.",
      false);
    return;
  }

  node_ = node_abstraction_->get_raw_node();

  if (!node_) {
    ros_state_label_->setText("ROS: RViz raw node unavailable");
    applyCommandResult(
      "Fleet Manager could not access the RViz raw ROS node.",
      false);
    return;
  }

  createRosInterfaces();
  publishFleetGoalMode("IDLE");
  updateServiceAvailability();
  availability_timer_->start(250);
}

void FleetManagerPanel::buildUi()
{
  auto * root = new QVBoxLayout(this);

  auto * title = new QLabel("<b>Omokai Fleet Manager</b>", this);
  root->addWidget(title);

  ros_state_label_ = new QLabel("ROS: waiting for RViz initialization...", this);
  ros_state_label_->setWordWrap(true);
  root->addWidget(ros_state_label_);

  auto * type_group = new QGroupBox("Fleet Selection", this);
  auto * type_layout = new QFormLayout(type_group);

  fleet_type_combo_ = new QComboBox(type_group);
  fleet_type_combo_->addItem("Column Formation (F2)", "COLUMN_F2");
  type_layout->addRow("Fleet Type", fleet_type_combo_);

  leader_combo_ = new QComboBox(type_group);
  leader_combo_->addItem("robot_1");
  leader_combo_->addItem("robot_2");
  leader_combo_->addItem("robot_3");
  type_layout->addRow("Leader", leader_combo_);

  auto * goal_note = new QLabel(
    "Press Start to arm Fleet goal input, then choose the RViz Nav2 Goal tool "
    "and click/drag the desired destination on the map. The clicked pose becomes "
    "the leader goal and the formation geometry is computed internally.",
    type_group);
  goal_note->setWordWrap(true);
  type_layout->addRow(goal_note);

  root->addWidget(type_group);

  auto * controls_group = new QGroupBox("Fleet Controls", this);
  auto * controls = new QHBoxLayout(controls_group);
  start_button_ = new QPushButton("Start", controls_group);
  pause_button_ = new QPushButton("Pause", controls_group);
  resume_button_ = new QPushButton("Resume", controls_group);
  stop_button_ = new QPushButton("Stop", controls_group);
  controls->addWidget(start_button_);
  controls->addWidget(pause_button_);
  controls->addWidget(resume_button_);
  controls->addWidget(stop_button_);
  root->addWidget(controls_group);

  connect(
    start_button_,
    &QPushButton::clicked,
    this,
    &FleetManagerPanel::onStartClicked);
  connect(
    pause_button_,
    &QPushButton::clicked,
    this,
    &FleetManagerPanel::onPauseClicked);
  connect(
    resume_button_,
    &QPushButton::clicked,
    this,
    &FleetManagerPanel::onResumeClicked);
  connect(
    stop_button_,
    &QPushButton::clicked,
    this,
    &FleetManagerPanel::onStopClicked);

  command_result_label_ = new QLabel(
    "Fleet idle. Press Start, then set a Nav2 Goal on the map.", this);
  command_result_label_->setWordWrap(true);
  root->addWidget(command_result_label_);

  auto * status_group = new QGroupBox("Fleet Status", this);
  auto * status_layout = new QFormLayout(status_group);

  active_fleet_type_value_ = new QLabel("None / Idle", status_group);
  phase_value_ = new QLabel("UNKNOWN", status_group);
  fleet_mode_value_ = new QLabel("UNKNOWN", status_group);
  formation_value_ = new QLabel("UNKNOWN", status_group);
  mission_value_ = new QLabel("-", status_group);
  leader_value_ = new QLabel("-", status_group);
  paused_value_ = new QLabel("-", status_group);
  ready_value_ = new QLabel("-", status_group);
  active_robots_value_ = new QLabel("-", status_group);
  released_followers_value_ = new QLabel("-", status_group);
  physical_value_ = new QLabel("-", status_group);
  semantic_robot_status_value_ = new QLabel(
    "Waiting for Fleet semantic status...",
    status_group);

  active_fleet_type_value_->setWordWrap(true);
  active_robots_value_->setWordWrap(true);
  released_followers_value_->setWordWrap(true);
  physical_value_->setWordWrap(true);
  semantic_robot_status_value_->setWordWrap(true);

  status_layout->addRow("Active Fleet Type", active_fleet_type_value_);
  status_layout->addRow("Phase", phase_value_);
  status_layout->addRow("Fleet Mode", fleet_mode_value_);
  status_layout->addRow("Formation", formation_value_);
  status_layout->addRow("Mission", mission_value_);
  status_layout->addRow("Leader", leader_value_);
  status_layout->addRow("Paused", paused_value_);
  status_layout->addRow("All Agents Ready", ready_value_);
  status_layout->addRow("Active Robots", active_robots_value_);
  status_layout->addRow("Released Followers", released_followers_value_);
  status_layout->addRow("Physical", physical_value_);
  status_layout->addRow("Robot Fleet Status", semantic_robot_status_value_);

  detail_text_ = new QTextEdit(status_group);
  detail_text_->setReadOnly(true);
  detail_text_->setMaximumHeight(105);
  status_layout->addRow("Detail", detail_text_);
  root->addWidget(status_group);

  root->addStretch(1);

  start_button_->setEnabled(false);
  pause_button_->setEnabled(false);
  resume_button_->setEnabled(false);
  stop_button_->setEnabled(false);
}

void FleetManagerPanel::createRosInterfaces()
{
  start_client_ = node_->create_client<omokai_fleet_interfaces::srv::StartColumn>(
    "/omokai/fleet/column/start");
  pause_client_ = node_->create_client<std_srvs::srv::Trigger>(
    "/omokai/fleet/pause");
  resume_client_ = node_->create_client<std_srvs::srv::Trigger>(
    "/omokai/fleet/resume");
  stop_client_ = node_->create_client<std_srvs::srv::Trigger>(
    "/omokai/fleet/cancel");

  auto retained_qos = rclcpp::QoS(rclcpp::KeepLast(1));
  retained_qos.reliable();
  retained_qos.transient_local();

  fleet_goal_mode_pub_ = node_->create_publisher<std_msgs::msg::String>(
    kFleetGoalModeTopic,
    retained_qos);

  fleet_rviz_goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    kFleetRvizGoalTopic,
    rclcpp::QoS(10).reliable(),
    std::bind(
      &FleetManagerPanel::handleFleetRvizGoal,
      this,
      std::placeholders::_1));

  column_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/omokai/fleet/column/status_json",
    retained_qos,
    std::bind(
      &FleetManagerPanel::handleColumnStatus,
      this,
      std::placeholders::_1));

  fleet_state_json_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/omokai/fleet/state_json",
    retained_qos,
    std::bind(
      &FleetManagerPanel::handleFleetState,
      this,
      std::placeholders::_1));

  semantic_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/omokai/fleet/column/robot_statuses",
    retained_qos,
    std::bind(
      &FleetManagerPanel::handleSemanticStatus,
      this,
      std::placeholders::_1));
}

void FleetManagerPanel::updateServiceAvailability()
{
  const bool start_ready = start_client_ && start_client_->service_is_ready();
  const bool pause_ready = pause_client_ && pause_client_->service_is_ready();
  const bool resume_ready = resume_client_ && resume_client_->service_is_ready();
  const bool stop_ready = stop_client_ && stop_client_->service_is_ready();

  bool armed = false;
  bool pending = false;
  {
    std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
    armed = fleet_goal_armed_;
    pending = fleet_start_pending_;
  }

  ros_state_label_->setText(
    QString(
      "ROS: Start=%1 | Pause=%2 | Resume=%3 | Stop=%4 | FleetStatus=%5 | GoalInput=%6")
    .arg(start_ready ? "ready" : "wait")
    .arg(pause_ready ? "ready" : "wait")
    .arg(resume_ready ? "ready" : "wait")
    .arg(stop_ready ? "ready" : "wait")
    .arg(have_column_status_ ? "live" : "waiting")
    .arg(armed ? "ARMED" : (pending ? "start-pending" : (fleet_active_ ? "fleet-active" : "idle"))));

  start_button_->setEnabled(start_ready && !fleet_active_ && !armed && !pending);
  pause_button_->setEnabled(pause_ready && fleet_active_ && !fleet_paused_);
  resume_button_->setEnabled(resume_ready && fleet_active_ && fleet_paused_);
  stop_button_->setEnabled(armed || (stop_ready && fleet_active_));
}

void FleetManagerPanel::onStartClicked()
{
  if (!node_) {
    applyCommandResult("Start rejected locally: RViz ROS node is unavailable.", false);
    return;
  }

  if (!start_client_ || !start_client_->service_is_ready()) {
    applyCommandResult(
      "Start rejected locally: /omokai/fleet/column/start is unavailable.",
      false);
    return;
  }

  if (fleet_active_) {
    applyCommandResult(
      "A Fleet mission is already active. Stop it before starting another Fleet goal.",
      false);
    return;
  }

  if (fleet_type_combo_->currentData().toString() != "COLUMN_F2") {
    applyCommandResult("Selected Fleet type is not implemented yet.", false);
    return;
  }

  const std::string leader = leader_combo_->currentText().toStdString();
  {
    std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
    fleet_goal_armed_ = true;
    fleet_start_pending_ = false;
    armed_leader_robot_ = leader;
  }

  publishFleetGoalMode("ARMED|COLUMN_F2|" + leader);
  applyCommandResult(
    "Fleet Start armed. Select the RViz Nav2 Goal tool, then click/drag the destination on the map.",
    true);
  updateServiceAvailability();
}

void FleetManagerPanel::onPauseClicked()
{
  callTrigger(pause_client_, "Pause");
}

void FleetManagerPanel::onResumeClicked()
{
  callTrigger(resume_client_, "Resume");
}

void FleetManagerPanel::onStopClicked()
{
  bool armed = false;
  {
    std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
    armed = fleet_goal_armed_;
  }

  if (armed && !fleet_active_) {
    disarmFleetGoalCapture("Fleet Start arming canceled.", true);
    return;
  }

  publishFleetGoalMode("ACTIVE");
  callTrigger(stop_client_, "Stop");
}

void FleetManagerPanel::callTrigger(
  const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
  const QString & action_name)
{
  if (!client || !client->service_is_ready()) {
    applyCommandResult(
      action_name + " rejected locally: service unavailable.",
      false);
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  applyCommandResult(action_name + " request sent...", true);

  client->async_send_request(
    request,
    [this, action_name](
      rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future)
    {
      try {
        const auto response = future.get();
        Q_EMIT commandResultSignal(
          QString("%1: success=%2 | %3")
          .arg(action_name)
          .arg(response->success ? "true" : "false")
          .arg(QString::fromStdString(response->message)),
          response->success);
      } catch (const std::exception & exception) {
        Q_EMIT commandResultSignal(
          QString("%1 service exception: %2")
          .arg(action_name)
          .arg(exception.what()),
          false);
      }
    });
}

void FleetManagerPanel::publishFleetGoalMode(const std::string & mode)
{
  if (!fleet_goal_mode_pub_) {
    return;
  }

  std_msgs::msg::String message;
  message.data = mode;
  fleet_goal_mode_pub_->publish(message);
}

void FleetManagerPanel::disarmFleetGoalCapture(
  const QString & reason,
  bool show_result)
{
  {
    std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
    fleet_goal_armed_ = false;
    fleet_start_pending_ = false;
  }

  publishFleetGoalMode(fleet_active_ ? "ACTIVE" : "IDLE");
  if (show_result) {
    applyCommandResult(reason, true);
  }
  updateServiceAvailability();
}

void FleetManagerPanel::handleFleetRvizGoal(
  const geometry_msgs::msg::PoseStamped::SharedPtr message)
{
  std::string leader;
  {
    std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
    if (!fleet_goal_armed_) {
      return;
    }
    fleet_goal_armed_ = false;
    fleet_start_pending_ = true;
    leader = armed_leader_robot_;
  }

  publishFleetGoalMode("PENDING");

  if (message->header.frame_id != kMapFrame) {
    {
      std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
      fleet_start_pending_ = false;
    }
    publishFleetGoalMode("IDLE");
    Q_EMIT commandResultSignal(
      QString(
        "Fleet goal rejected: RViz fixed frame is '%1'. Set RViz Fixed Frame to 'map' and try again.")
      .arg(QString::fromStdString(message->header.frame_id)),
      false);
    return;
  }

  Q_EMIT commandResultSignal(
    "Fleet Nav2 Goal captured. Sending Column Formation start request...",
    true);
  sendColumnStartFromPose(*message, leader);
}

void FleetManagerPanel::sendColumnStartFromPose(
  const geometry_msgs::msg::PoseStamped & pose,
  const std::string & leader_robot)
{
  if (!start_client_ || !start_client_->service_is_ready()) {
    {
      std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
      fleet_start_pending_ = false;
    }
    publishFleetGoalMode("IDLE");
    Q_EMIT commandResultSignal(
      "Fleet goal captured, but StartColumn service became unavailable. Press Start and try again.",
      false);
    return;
  }

  auto request =
    std::make_shared<omokai_fleet_interfaces::srv::StartColumn::Request>();

  request->mission_id = QString("rviz_column_%1")
    .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"))
    .toStdString();
  request->leader_robot = leader_robot;
  request->leader_goal = pose;
  request->spacing_m = internal_column_spacing_m_;

  start_client_->async_send_request(
    request,
    [this](
      rclcpp::Client<omokai_fleet_interfaces::srv::StartColumn>::SharedFuture future)
    {
      try {
        const auto response = future.get();
        {
          std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
          fleet_start_pending_ = false;
        }
        if (response->accepted) {
          publishFleetGoalMode("ACTIVE");
        } else {
          publishFleetGoalMode("IDLE");
        }
        Q_EMIT commandResultSignal(
          QString("Start: accepted=%1 | phase=%2 | %3")
          .arg(response->accepted ? "true" : "false")
          .arg(QString::fromStdString(response->phase))
          .arg(QString::fromStdString(response->message)),
          response->accepted);
      } catch (const std::exception & exception) {
        {
          std::lock_guard<std::mutex> lock(fleet_goal_mutex_);
          fleet_start_pending_ = false;
        }
        publishFleetGoalMode("IDLE");
        Q_EMIT commandResultSignal(
          QString("Start service exception: %1").arg(exception.what()),
          false);
      }
    });
}

void FleetManagerPanel::handleColumnStatus(
  const std_msgs::msg::String::SharedPtr message)
{
  Q_EMIT columnStatusSignal(QString::fromStdString(message->data));
}

void FleetManagerPanel::handleFleetState(
  const std_msgs::msg::String::SharedPtr message)
{
  Q_EMIT fleetStateSignal(QString::fromStdString(message->data));
}

void FleetManagerPanel::handleSemanticStatus(
  const std_msgs::msg::String::SharedPtr message)
{
  Q_EMIT semanticStatusSignal(QString::fromStdString(message->data));
}

void FleetManagerPanel::applyColumnStatus(const QString & json_text)
{
  have_column_status_ = true;

  QJsonParseError error;
  const QJsonDocument document = QJsonDocument::fromJson(
    json_text.toUtf8(),
    &error);

  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    phase_value_->setText("STATUS JSON ERROR");
    detail_text_->setPlainText(error.errorString());
    updateServiceAvailability();
    return;
  }

  const QJsonObject object = document.object();

  const bool previous_active = fleet_active_;
  fleet_active_ = object.value("active").toBool(false);
  fleet_paused_ =
    object.value("fleet_paused").toBool(false) ||
    object.value("phase").toString().contains("PAUS", Qt::CaseInsensitive);
  current_phase_ = object.value("phase").toString("UNKNOWN");

  if (fleet_active_) {
    publishFleetGoalMode("ACTIVE");
  } else if (previous_active) {
    publishFleetGoalMode("IDLE");
  }

  const QString mode = object.value("fleet_mode").toString("UNKNOWN");
  const QString formation =
    object.value("fleet_formation").toString("UNKNOWN");

  active_fleet_type_value_->setText(
    activeFleetType(mode, formation, current_phase_, fleet_active_));
  phase_value_->setText(current_phase_);
  phase_value_->setStyleSheet(
    phaseStyle(current_phase_, fleet_active_, fleet_paused_));
  fleet_mode_value_->setText(mode);
  formation_value_->setText(formation);
  mission_value_->setText(object.value("mission_id").toString("-"));
  leader_value_->setText(object.value("leader_robot").toString("-"));
  paused_value_->setText(boolText(fleet_paused_));
  ready_value_->setText(
    boolText(object.value("all_agents_ready").toBool(false)));
  active_robots_value_->setText(
    joinJsonArray(object.value("active_goal_robots")));
  released_followers_value_->setText(
    joinJsonArray(object.value("released_followers")));

  QString detail = object.value("detail").toString("");
  const QString hold_reason = object.value("hold_reason").toString("");
  const QString last_error = object.value("last_error").toString("");

  if (!hold_reason.isEmpty()) {
    detail += QString("\nHold: %1").arg(hold_reason);
  }
  if (!last_error.isEmpty()) {
    detail += QString("\nError: %1").arg(last_error);
  }
  detail_text_->setPlainText(detail.trimmed());

  const QJsonObject physical = object.value("physical_state").toObject();
  QStringList states;
  for (auto iterator = physical.constBegin(); iterator != physical.constEnd(); ++iterator) {
    states << QString("%1=%2")
      .arg(iterator.key(), iterator.value().toString("UNKNOWN"));
  }
  physical_value_->setText(states.isEmpty() ? "-" : states.join(" | "));

  updateServiceAvailability();
}

void FleetManagerPanel::applyFleetState(const QString & json_text)
{
  latest_fleet_state_json_ = json_text;

  if (have_column_status_) {
    return;
  }

  QJsonParseError error;
  const QJsonDocument document = QJsonDocument::fromJson(
    json_text.toUtf8(),
    &error);

  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    return;
  }

  const QJsonObject object = document.object();
  const QString mode = object.value("mode").toString(
    object.value("fleet_mode").toString("UNKNOWN"));
  const QString formation = object.value("formation").toString(
    object.value("fleet_formation").toString("NONE"));
  const QString phase = object.value("phase").toString(
    object.value("fleet_phase").toString("IDLE"));

  active_fleet_type_value_->setText(
    activeFleetType(mode, formation, phase, false));
  fleet_mode_value_->setText(mode);
  formation_value_->setText(formation);
}

void FleetManagerPanel::applySemanticStatus(const QString & text)
{
  have_semantic_status_ = true;
  semantic_robot_status_value_->setText(text.isEmpty() ? "-" : text);
  updateServiceAvailability();
}

void FleetManagerPanel::applyCommandResult(const QString & text, bool ok)
{
  command_result_label_->setText(text);
  command_result_label_->setStyleSheet(
    ok ? "color: #2e8b57;" : "color: #c0392b;");
  updateServiceAvailability();
}

QString FleetManagerPanel::joinJsonArray(const QJsonValue & value)
{
  if (!value.isArray()) {
    return "-";
  }

  QStringList items;
  for (const QJsonValue & entry : value.toArray()) {
    items << entry.toString();
  }

  return items.isEmpty() ? "-" : items.join(", ");
}

QString FleetManagerPanel::boolText(bool value)
{
  return value ? "YES" : "NO";
}

QString FleetManagerPanel::phaseStyle(
  const QString & phase,
  bool active,
  bool paused)
{
  if (
    phase.contains("FAILED", Qt::CaseInsensitive) ||
    phase.contains("ABORT", Qt::CaseInsensitive) ||
    phase.contains("ERROR", Qt::CaseInsensitive))
  {
    return "font-weight: bold; color: #c0392b;";
  }

  if (phase.contains("SUCCEEDED", Qt::CaseInsensitive)) {
    return "font-weight: bold; color: #2e8b57;";
  }

  if (paused || phase.contains("PAUS", Qt::CaseInsensitive)) {
    return "font-weight: bold; color: #c27c0e;";
  }

  if (active) {
    return "font-weight: bold; color: #2980b9;";
  }

  return "font-weight: bold;";
}

QString FleetManagerPanel::activeFleetType(
  const QString & mode,
  const QString & formation,
  const QString & phase,
  bool active)
{
  const bool column =
    formation.compare("COLUMN", Qt::CaseInsensitive) == 0 ||
    phase.contains("COLUMN", Qt::CaseInsensitive);

  if (active && column) {
    return "Column Formation (F2)";
  }

  if (active && !formation.isEmpty() && formation != "NONE" && formation != "UNKNOWN") {
    return QString("%1 / %2").arg(mode).arg(formation);
  }

  return "None / Idle";
}

}  // namespace omokai_rviz_plugins

PLUGINLIB_EXPORT_CLASS(
  omokai_rviz_plugins::FleetManagerPanel,
  rviz_common::Panel)
