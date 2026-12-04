// OMOKAI_F2_HYBRID_V1_17_NATURAL_MOVING_TERMINAL_SYNC
// OMOKAI_F2_HYBRID_V1_16_SLOT_SETTLE_EXACT_R1_MIRROR_PROACTIVE_MPPI_REJOIN
// OMOKAI_F2_HYBRID_V1_15_NATURAL_R1_ANGULAR_MIRROR
// OMOKAI_F2_HYBRID_V1_14_CENTERLINE_MERGE_AND_LATCHED_YAW_SYNC
// OMOKAI_F2_HYBRID_V1_13_OBSTACLE_STALL_SIGNAL_FOR_NAV2_REJOIN

#include "omokai_nav2_formation_controller/formation_controller.hpp"

// OMOKAI_F2_HYBRID_V1_12_YAW_ONLY_AT_FROZEN_TRAIL_POSITION

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "nav2_core/controller_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2/utils.hpp"

namespace omokai_nav2_formation_controller
{

double FormationController::wrap(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double FormationController::yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tq(q.x, q.y, q.z, q.w);
  return tf2::getYaw(tq);
}

double FormationController::clamp(double value, double low, double high)
{
  return std::min(high, std::max(low, value));
}

void FormationController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw nav2_core::ControllerException("FormationController V2: parent lifecycle node expired");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);

  auto declare_string = [this](const std::string & key, const std::string & value) {
      const auto full = name_ + "." + key;
      if (!node_->has_parameter(full)) {
        node_->declare_parameter(full, value);
      }
      return node_->get_parameter(full).as_string();
    };
  auto declare_double = [this](const std::string & key, double value) {
      const auto full = name_ + "." + key;
      if (!node_->has_parameter(full)) {
        node_->declare_parameter(full, value);
      }
      return node_->get_parameter(full).as_double();
    };
  auto declare_int = [this](const std::string & key, int value) {
      const auto full = name_ + "." + key;
      if (!node_->has_parameter(full)) {
        node_->declare_parameter(full, value);
      }
      return static_cast<int>(node_->get_parameter(full).as_int());
    };

  robot_id_ = declare_string("robot_id", "robot_2");
  target_topic_ = declare_string("target_topic", "/omokai/fleet/formation/robot_2/target");
  odom_topic_ = declare_string("odom_topic", "/omokai_tb3_rgbd1/odom");
  predecessor_odom_topic_ = declare_string("predecessor_odom_topic", "/odom");
  ordering_predecessor_odom_topic_ = declare_string("ordering_predecessor_odom_topic", "");
  map_frame_ = declare_string("map_frame", "map");
  odom_frame_ = declare_string("odom_frame", "omokai_tb3_rgbd1/odom");
  predecessor_odom_frame_ = declare_string("predecessor_odom_frame", "odom");
  ordering_predecessor_odom_frame_ = declare_string("ordering_predecessor_odom_frame", "");
  base_frame_ = declare_string("base_frame", "omokai_tb3_rgbd1/base_footprint");
  pairwise_status_topic_ = declare_string(
    "pairwise_status_topic", "/omokai/fleet/formation/" + robot_id_ + "/pairwise_status");
  entry_target_topic_ = declare_string(
    "entry_target_topic", "/omokai/fleet/formation/" + robot_id_ + "/entry_target");
  entry_command_topic_ = declare_string(
    "entry_command_topic", "/omokai/fleet/formation/" + robot_id_ + "/entry_command");
  entry_speed_scale_topic_ = declare_string(
    "entry_speed_scale_topic", "/omokai/fleet/formation/" + robot_id_ + "/entry_speed_scale");
  scan_match_ratio_topic_ = declare_string(
    "scan_match_ratio_topic", "/omokai/" + robot_id_ + "/localization/scan_match_ratio");
  scan_mean_distance_topic_ = declare_string(
    "scan_mean_distance_topic", "/omokai/" + robot_id_ + "/localization/scan_mean_obstacle_distance");
  leader_terminal_topic_ = declare_string(
    "leader_terminal_topic", "/omokai/fleet/formation/leader_terminal");

  // OMOKAI_SELECTED_LEADER_STAGE2A_GENERIC_S1P_ROLE
  //
  // AUTO preserves the frozen S1Y robot_1-leader topology exactly:
  //   robot_2 -> PUBLISHER
  //   robot_3 -> SUBSCRIBER
  //   otherwise -> NONE
  //
  // Future selected-leader controller profiles explicitly select
  // PUBLISHER / SUBSCRIBER / NONE and their leader-specific trail topic.
  s1p_shared_trail_role_ =
    declare_string("s1p_shared_trail_role", "AUTO");
  s1p_shared_trail_topic_ =
    declare_string(
      "s1p_shared_trail_topic",
      "/omokai/fleet/formation/r1_actual_trail_s1p");

  if (s1p_shared_trail_role_ == "AUTO") {
    if (robot_id_ == "robot_2") {
      s1p_shared_trail_role_ = "PUBLISHER";
    } else if (robot_id_ == "robot_3") {
      s1p_shared_trail_role_ = "SUBSCRIBER";
    } else {
      s1p_shared_trail_role_ = "NONE";
    }
  }

  if (
    s1p_shared_trail_role_ != "PUBLISHER" &&
    s1p_shared_trail_role_ != "SUBSCRIBER" &&
    s1p_shared_trail_role_ != "NONE")
  {
    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI STAGE2A INVALID S1P ROLE | robot=%s | requested=%s | "
      "fallback=NONE",
      robot_id_.c_str(),
      s1p_shared_trail_role_.c_str());

    s1p_shared_trail_role_ = "NONE";
  }

  target_timeout_sec_ = std::max(0.20, declare_double("target_timeout_sec", 0.50));
  odom_timeout_sec_ = std::max(0.10, declare_double("odom_timeout_sec", 0.30));

  desired_spacing_m_ = std::max(0.20, declare_double("desired_spacing_m", 0.50));
  canonical_r1_hybrid_enabled_ = declare_int("canonical_r1_hybrid_enabled", 0) != 0;
  ordering_spacing_m_ = std::max(0.20, declare_double("ordering_spacing_m", 0.50));
  hybrid_curvature_feedforward_gain_ =
    std::max(0.0, declare_double("hybrid_curvature_feedforward_gain", 0.90));
  hybrid_curvature_limit_per_m_ =
    std::max(0.20, declare_double("hybrid_curvature_limit_per_m", 2.50));
  hybrid_track_lateral_angular_cap_rps_ =
    clamp(declare_double("hybrid_track_lateral_angular_cap_rps", 0.12), 0.03, 0.30);
  hybrid_catchup_lateral_angular_cap_rps_ =
    clamp(declare_double("hybrid_catchup_lateral_angular_cap_rps", 0.16), 0.04, 0.35);
  hybrid_track_yaw_correction_cap_rps_ =
    clamp(declare_double("hybrid_track_yaw_correction_cap_rps", 0.16), 0.04, 0.35);
  hybrid_catchup_yaw_correction_cap_rps_ =
    clamp(declare_double("hybrid_catchup_yaw_correction_cap_rps", 0.22), 0.05, 0.40);
  hybrid_angular_slew_rps2_ =
    clamp(declare_double("hybrid_angular_slew_rps2", 0.70), 0.15, 1.50);
  hybrid_back_out_slew_mps_ =
    std::max(0.10, declare_double("hybrid_back_out_slew_mps", 0.70));
  hybrid_back_in_slew_mps_ =
    std::max(0.10, declare_double("hybrid_back_in_slew_mps", 0.35));
  hybrid_ordering_soft_gap_m_ =
    std::max(0.25, declare_double("hybrid_ordering_soft_gap_m", 0.42));
  hybrid_ordering_hard_gap_m_ = clamp(
    declare_double("hybrid_ordering_hard_gap_m", 0.30), 0.15, hybrid_ordering_soft_gap_m_ - 0.03);

  catchup_vmax_ = std::max(0.05, declare_double("max_linear_mps", 0.48));
  catchup_vmax_ = std::max(0.05, declare_double("catchup_max_linear_mps", catchup_vmax_));
  track_vmax_ = clamp(declare_double("track_max_linear_mps", 0.41), 0.05, catchup_vmax_);
  wmax_ = std::max(0.20, declare_double("max_angular_rps", 0.60));
  catchup_wmax_ = clamp(declare_double("catchup_max_angular_rps", 0.50), 0.20, wmax_);
  angular_slew_rps2_ = std::max(0.10, declare_double("angular_slew_rps2", 1.00));
  track_lateral_angular_cap_rps_ = clamp(declare_double("track_lateral_angular_cap_rps", 0.12), 0.04, 0.30);
  catchup_lateral_angular_cap_rps_ = clamp(declare_double("catchup_lateral_angular_cap_rps", 0.16), 0.05, 0.35);
  handoff_stabilization_sec_ = std::max(0.50, declare_double("handoff_stabilization_sec", 1.50));
  handoff_convergence_stable_sec_ = std::max(0.25, declare_double("handoff_convergence_stable_sec", 1.00));
  handoff_release_yaw_rad_ = clamp(declare_double("handoff_release_yaw_rad", 0.20), 0.08, 0.45);
  handoff_release_lateral_m_ = clamp(declare_double("handoff_release_lateral_m", 0.10), 0.04, 0.25);
  handoff_release_trail_error_m_ = clamp(declare_double("handoff_release_trail_error_m", 0.18), 0.08, 0.35);
  handoff_initial_correction_cap_rps_ = clamp(declare_double("handoff_initial_correction_cap_rps", 0.08), 0.03, 0.20);
  handoff_good_correction_cap_rps_ = clamp(declare_double("handoff_good_correction_cap_rps", 0.18), handoff_initial_correction_cap_rps_, 0.35);
  handoff_bad_scan_correction_cap_rps_ = clamp(declare_double("handoff_bad_scan_correction_cap_rps", 0.06), 0.02, handoff_good_correction_cap_rps_);
  handoff_bad_scan_post_correction_cap_rps_ = clamp(declare_double("handoff_bad_scan_post_correction_cap_rps", 0.10), 0.03, 0.30);
  handoff_angular_slew_rps2_ = clamp(declare_double("handoff_angular_slew_rps2", 0.45), 0.15, 1.00);
  scan_confidence_timeout_sec_ = std::max(0.50, declare_double("scan_confidence_timeout_sec", 1.20));
  scan_match_ratio_good_min_ = clamp(declare_double("scan_match_ratio_good_min", 0.90), 0.0, 1.0);
  scan_mean_distance_good_max_ = std::max(0.03, declare_double("scan_mean_distance_good_max", 0.07));
  no_side_pair_distance_max_m_ = std::max(desired_spacing_m_, declare_double("no_side_pair_distance_max_m", 0.75));
  no_side_forward_hard_m_ = clamp(declare_double("no_side_forward_hard_m", 0.14), 0.02, 0.25);
  no_side_forward_soft_m_ = std::max(no_side_forward_hard_m_ + 0.04, declare_double("no_side_forward_soft_m", 0.28));
  no_side_forward_release_m_ = std::max(no_side_forward_soft_m_ + 0.04, declare_double("no_side_forward_release_m", 0.34));
  leader_terminal_timeout_sec_ = std::max(0.50, declare_double("leader_terminal_timeout_sec", 1.00));

  track_longitudinal_gain_ = std::max(0.0, declare_double("track_longitudinal_gain", 0.75));
  track_lateral_gain_ = std::max(0.0, declare_double("track_lateral_gain", 1.15));
  track_yaw_gain_ = std::max(0.0, declare_double("track_yaw_gain", 0.85));

  catchup_longitudinal_gain_ =
    std::max(0.0, declare_double("catchup_longitudinal_gain", 1.15));
  catchup_lateral_gain_ =
    std::max(0.0, declare_double("catchup_lateral_gain", 0.90));
  catchup_yaw_gain_ =
    std::max(0.0, declare_double("catchup_yaw_gain", 0.70));

  track_enter_distance_m_ = std::max(0.03, declare_double("track_enter_distance_m", 0.11));
  track_exit_distance_m_ = std::max(
    track_enter_distance_m_ + 0.03, declare_double("track_exit_distance_m", 0.20));
  position_deadband_m_ = std::max(0.0, declare_double("position_deadband_m", 0.030));
  yaw_deadband_rad_ = std::max(0.0, declare_double("yaw_deadband_rad", 0.0872664626));

  predecessor_linear_feedforward_ =
    std::max(0.0, declare_double("predecessor_linear_feedforward", 0.95));
  predecessor_angular_feedforward_ =
    std::max(0.0, declare_double("predecessor_angular_feedforward", 0.85));

  trail_sample_distance_m_ =
    std::max(0.003, declare_double("trail_sample_distance_m", 0.010));
  trail_sample_yaw_rad_ =
    std::max(0.010, declare_double("trail_sample_yaw_rad", 0.040));
  trail_max_samples_ = std::max(100, declare_int("trail_max_samples", 1000));

  heading_full_speed_rad_ =
    std::max(0.0, declare_double("heading_full_speed_rad", 0.40));
  heading_min_speed_rad_ = std::max(
    heading_full_speed_rad_ + 0.05, declare_double("heading_min_speed_rad", 1.30));
  heading_min_speed_scale_ =
    clamp(declare_double("heading_min_speed_scale", 0.25), 0.0, 1.0);

  entry_blend_distance_m_ =
    std::max(0.20, declare_double("entry_blend_distance_m", 0.80));
  predictive_entry_manager_enabled_ =
    declare_int("predictive_entry_manager_enabled", 1) != 0;
  entry_manager_timeout_sec_ =
    std::max(0.30, declare_double("entry_manager_timeout_sec", 0.70));
  entry_merge_max_linear_mps_ =
    clamp(declare_double("entry_merge_max_linear_mps", 0.38), 0.10, catchup_vmax_);
  entry_merge_max_angular_rps_ =
    clamp(declare_double("entry_merge_max_angular_rps", 0.50), 0.15, 1.00);
  entry_merge_heading_gain_ =
    std::max(0.20, declare_double("entry_merge_heading_gain", 1.35));
  entry_merge_yaw_gain_ =
    std::max(0.05, declare_double("entry_merge_yaw_gain", 0.55));
  entry_merge_min_linear_mps_ =
    clamp(declare_double("entry_merge_min_linear_mps", 0.06), 0.0, 0.20);
  entry_capture_position_m_ =
    std::max(0.08, declare_double("entry_capture_position_m", 0.22));
  entry_capture_yaw_rad_ =
    std::max(0.15, declare_double("entry_capture_yaw_rad", 0.45));
  entry_capture_trail_error_m_ =
    std::max(0.12, declare_double("entry_capture_trail_error_m", 0.30));
  entry_pair_guard_stop_m_ =
    std::max(0.30, declare_double("entry_pair_guard_stop_m", 0.42));
  entry_pair_guard_release_m_ =
    std::max(entry_pair_guard_stop_m_ + 0.05,
      declare_double("entry_pair_guard_release_m", 0.58));
  entry_capture_report_sec_ =
    std::max(0.50, declare_double("entry_capture_report_sec", 1.50));

  final_slot_enabled_ =
    declare_int("final_slot_enabled", 1) != 0;
  final_predecessor_stop_sec_ =
    std::max(0.30, declare_double("final_predecessor_stop_sec", 0.80));
  final_target_stable_sec_ =
    std::max(0.30, declare_double("final_target_stable_sec", 0.80));
  final_max_linear_mps_ =
    std::max(0.03, declare_double("final_max_linear_mps", 0.15));
  final_max_angular_rps_ =
    std::max(0.08, declare_double("final_max_angular_rps", 0.22));
  final_position_tolerance_m_ =
    std::max(0.03, declare_double("final_position_tolerance_m", 0.08));
  final_yaw_tolerance_rad_ =
    std::max(0.05, declare_double("final_yaw_tolerance_rad", 0.12));
  final_linear_gain_ =
    std::max(0.10, declare_double("final_linear_gain", 0.80));
  final_heading_gain_ =
    std::max(0.10, declare_double("final_heading_gain", 1.20));
  final_yaw_gain_ =
    std::max(0.10, declare_double("final_yaw_gain", 0.80));

  auto target_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  target_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    target_topic_, target_qos,
    std::bind(&FormationController::targetCallback, this, std::placeholders::_1));

  auto odom_qos = rclcpp::SensorDataQoS();
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, odom_qos,
    std::bind(&FormationController::odomCallback, this, std::placeholders::_1));
  predecessor_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    predecessor_odom_topic_, odom_qos,
    std::bind(&FormationController::predecessorOdomCallback, this, std::placeholders::_1));
  if (!ordering_predecessor_odom_topic_.empty()) {
    ordering_predecessor_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      ordering_predecessor_odom_topic_, odom_qos,
      std::bind(&FormationController::orderingPredecessorOdomCallback, this, std::placeholders::_1));
  }

  entry_target_sub_ =
    node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      entry_target_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&FormationController::entryTargetCallback, this, std::placeholders::_1));
  entry_command_sub_ =
    node_->create_subscription<geometry_msgs::msg::Vector3Stamped>(
      entry_command_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&FormationController::entryCommandCallback, this, std::placeholders::_1));
  entry_speed_scale_sub_ =
    node_->create_subscription<std_msgs::msg::Float64>(
      entry_speed_scale_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&FormationController::entrySpeedScaleCallback, this, std::placeholders::_1));
  scan_match_ratio_sub_ =
    node_->create_subscription<std_msgs::msg::Float32>(
      scan_match_ratio_topic_, rclcpp::QoS(10),
      std::bind(&FormationController::scanMatchRatioCallback, this, std::placeholders::_1));
  scan_mean_distance_sub_ =
    node_->create_subscription<std_msgs::msg::Float32>(
      scan_mean_distance_topic_, rclcpp::QoS(10),
      std::bind(&FormationController::scanMeanDistanceCallback, this, std::placeholders::_1));
  leader_terminal_sub_ =
    node_->create_subscription<std_msgs::msg::Bool>(
      leader_terminal_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&FormationController::leaderTerminalCallback, this, std::placeholders::_1));
  hybrid_terminal_align_sub_ =
    node_->create_subscription<std_msgs::msg::Bool>(
      "/omokai/fleet/formation/hybrid_terminal_yaw_only_v1_12", rclcpp::QoS(10).reliable(),
      std::bind(&FormationController::hybridTerminalAlignCallback, this, std::placeholders::_1));
  hybrid_moving_terminal_sync_sub_ =
    node_->create_subscription<std_msgs::msg::Bool>(
      "/omokai/fleet/formation/hybrid_moving_terminal_sync_v1_17",
      rclcpp::QoS(10).reliable(),
      std::bind(
        &FormationController::hybridMovingTerminalSyncCallback,
        this,
        std::placeholders::_1));

  // OMOKAI_F2_V1_17_4_S1P_AUTHORITATIVE_LIVE_R1_TRAIL
  // OMOKAI_SELECTED_LEADER_STAGE2A_GENERIC_S1P_ROLE
  const auto shared_r1_trail_qos_s1p =
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

  if (s1p_shared_trail_role_ == "PUBLISHER") {
    shared_r1_trail_pub_s1p_ =
      node_->create_publisher<nav_msgs::msg::Path>(
      s1p_shared_trail_topic_,
      shared_r1_trail_qos_s1p);

    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI S1P AUTHORITATIVE LIVE TRAIL READY | "
      "robot=%s | role=PUBLISHER | topic=%s | "
      "source=SELECTED_LEADER_ACTUAL_ODOM_TRANSFORMED_TO_MAP | "
      "sample_distance=0.025m | yaw_only_samples=EXCLUDED",
      robot_id_.c_str(),
      s1p_shared_trail_topic_.c_str());

  } else if (s1p_shared_trail_role_ == "SUBSCRIBER") {
    shared_r1_trail_sub_s1p_ =
      node_->create_subscription<nav_msgs::msg::Path>(
      s1p_shared_trail_topic_,
      shared_r1_trail_qos_s1p,
      std::bind(
        &FormationController::sharedR1TrailCallback,
        this,
        std::placeholders::_1));

    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI S1P AUTHORITATIVE LIVE TRAIL READY | "
      "robot=%s | role=SUBSCRIBER | topic=%s | "
      "private_selected_leader_steering_trail=DISABLED_WHEN_SHARED_READY",
      robot_id_.c_str(),
      s1p_shared_trail_topic_.c_str());

  } else {
    RCLCPP_INFO(
      node_->get_logger(),
      "OMOKAI S1P SHARED TRAIL DISABLED | robot=%s | role=NONE",
      robot_id_.c_str());
  }

  pairwise_status_pub_ =
    node_->create_publisher<geometry_msgs::msg::Vector3Stamped>(
    pairwise_status_topic_, rclcpp::QoS(10).reliable());

  RCLCPP_INFO(
    node_->get_logger(),
    "OmokaiFormationController CANONICAL-R1-TRAIL-HYBRID-V1 configured | NO_ARTIFICIAL_STARTUP_CRAWL_V1_6=TRUE | robot=%s | "
    "hybrid=%s | canonical_trail_odom=%s | canonical_trail_frame=%s | spacing=%.2f | "
    "ordering_odom=%s | ordering_frame=%s | ordering_spacing=%.2f | "
    "turn_feedforward=TRAIL_LOCAL_CURVATURE_NOT_CURRENT_LEADER_YAW_RATE | "
    "predictive_capture_handoff=BYPASSED_IN_HYBRID | terminal=YAW_ONLY_FROZEN_TRAIL_POSITION_V1_12 | "
    "V1_14_STARTUP_CENTERLINE_MERGE=TRUE | V1_16_PROACTIVE_MPPI=TRUE | "
    "V1_17_MOVING_TERMINAL_SYNC=TRUE | status=%s",
    robot_id_.c_str(), canonical_r1_hybrid_enabled_ ? "TRUE" : "FALSE",
    predecessor_odom_topic_.c_str(), predecessor_odom_frame_.c_str(), desired_spacing_m_,
    ordering_predecessor_odom_topic_.empty() ? "NONE" : ordering_predecessor_odom_topic_.c_str(),
    ordering_predecessor_odom_frame_.empty() ? "NONE" : ordering_predecessor_odom_frame_.c_str(),
    ordering_spacing_m_, pairwise_status_topic_.c_str());

}

void FormationController::cleanup()
{
  std::lock_guard<std::mutex> lock(mutex_);
  target_sub_.reset();
  odom_sub_.reset();
  predecessor_odom_sub_.reset();
  ordering_predecessor_odom_sub_.reset();
  entry_target_sub_.reset();
  entry_command_sub_.reset();
  entry_speed_scale_sub_.reset();
  scan_match_ratio_sub_.reset();
  scan_mean_distance_sub_.reset();
  leader_terminal_sub_.reset();
  hybrid_terminal_align_sub_.reset();
  hybrid_moving_terminal_sync_sub_.reset();
  pairwise_status_pub_.reset();
  target_.reset();
  own_odom_pose_.reset();
  predecessor_odom_pose_.reset();
  ordering_predecessor_odom_pose_.reset();
  own_map_odom_anchor_.reset();
  predecessor_map_odom_anchor_.reset();
  ordering_predecessor_map_odom_anchor_.reset();
  predecessor_trail_.clear();
  node_.reset();
  tf_.reset();
  costmap_ros_.reset();
}

void FormationController::activate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = true;
  resetControlStateLocked();
  RCLCPP_WARN(
    node_->get_logger(),
    "OMOKAI CANONICAL R1 TRAIL HYBRID V1 ACTIVE | ACTIVE_ACQUIRE_V1_5=TRUE | robot=%s | "
    "ONE_R1_TRAVELLED_TRAIL=TRUE | PREDICTIVE_MERGE=FALSE | CAPTURE_HANDOFF=FALSE | "
    "POINT_CHASE=FALSE | TURN_FF=LOCAL_TRAIL_CURVATURE | "
    "R3_ORDERING=ACTUAL_R2_PROGRESS_CONSTRAINT_ONLY | "
    "DOWNSTREAM_SAFETY_CHAIN=PRESERVED",
    robot_id_.c_str());
}

void FormationController::deactivate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
  resetControlStateLocked();
}

void FormationController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  plan_ = path;
  // FollowPath remains only the ControllerServer action lifetime carrier.
  // V2 geometry comes from the predecessor's ACTUAL odometry trail.
  resetControlStateLocked();
}

void FormationController::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  resetControlStateLocked();
}

void FormationController::resetControlStateLocked()
{
  own_map_odom_anchor_.reset();
  predecessor_map_odom_anchor_.reset();
  ordering_predecessor_map_odom_anchor_.reset();
  predecessor_trail_.clear();

  // S1P is action-local; never reuse a prior mission's travelled geometry.
  shared_r1_trail_s1p_.clear();
  shared_r1_trail_consumed_s1p_ = 0;
  have_shared_r1_trail_wall_s1p_ = false;

  predecessor_travel_m_ = 0.0;
  hybrid_reference_back_m_ = desired_spacing_m_;
  have_hybrid_reference_back_ = false;

  follower_owned_path_active_s1j_ = false;
  follower_owned_path_retired_s1j_ = false;
  follower_owned_path_s1j_.clear();
  follower_owned_cursor_s_s1j_ = 0.0;

  predecessor_has_moved_ = false;
  have_predecessor_stop_since_ = false;

  entry_bias_initialized_ = false;
  entry_bias_x_ = 0.0;
  entry_bias_y_ = 0.0;
  entry_bias_yaw_ = 0.0;
  entry_start_travel_m_ = 0.0;

  entry_target_.reset();
  entry_command_state_ = "RESET";
  entry_command_time_remaining_sec_ = 0.0;
  entry_command_plan_id_ = 0.0;
  have_entry_target_wall_ = false;
  have_entry_command_wall_ = false;
  entry_speed_scale_ = 1.0;
  have_entry_speed_scale_wall_ = false;
  entry_captured_ = false;
  entry_capture_report_active_ = false;
  have_scan_match_ = false;
  have_scan_mean_ = false;
  handoff_stabilization_active_ = false;
  handoff_convergence_timing_ = false;
  no_side_guard_active_ = false;
  leader_terminal_ = false;
  have_leader_terminal_wall_ = false;
  hybrid_terminal_align_ = false;
  have_hybrid_terminal_align_wall_ = false;
  hybrid_moving_terminal_sync_ = false;
  have_hybrid_moving_terminal_sync_wall_ = false;
  obstacle_stall_candidate_v1_13_ = false;
  obstacle_stall_active_v1_13_ = false;

  mode_ = Mode::TRACK;
  last_angular_ref_ = 0.0;
  have_control_wall_ = false;
}

void FormationController::targetCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = std::chrono::steady_clock::now();

  bool changed = !target_.has_value();
  if (target_) {
    const double dx = msg->pose.position.x - target_->pose.position.x;
    const double dy = msg->pose.position.y - target_->pose.position.y;
    const double dyaw = std::abs(
      wrap(yawFromQuaternion(msg->pose.orientation) -
      yawFromQuaternion(target_->pose.orientation)));
    changed = std::hypot(dx, dy) >= 0.010 || dyaw >= 0.020;
  }

  target_ = *msg;
  target_wall_ = now;
  have_target_wall_ = true;

  if (changed || !have_target_last_change_wall_) {
    target_last_change_wall_ = now;
    have_target_last_change_wall_ = true;
  }
}

void FormationController::odomCallback(
  const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  own_odom_pose_ = Pose2D{
    msg->pose.pose.position.x,
    msg->pose.pose.position.y,
    yawFromQuaternion(msg->pose.pose.orientation)};
  own_linear_ = msg->twist.twist.linear.x;
  own_angular_ = msg->twist.twist.angular.z;
  own_odom_wall_ = std::chrono::steady_clock::now();
  have_odom_wall_ = true;
}

void FormationController::predecessorOdomCallback(
  const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  predecessor_odom_pose_ = Pose2D{
    msg->pose.pose.position.x,
    msg->pose.pose.position.y,
    yawFromQuaternion(msg->pose.pose.orientation)};
  predecessor_linear_ = msg->twist.twist.linear.x;
  predecessor_angular_ = msg->twist.twist.angular.z;
  predecessor_odom_wall_ = std::chrono::steady_clock::now();
  have_predecessor_odom_wall_ = true;
}

void FormationController::orderingPredecessorOdomCallback(
  const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  ordering_predecessor_odom_pose_ = Pose2D{
    msg->pose.pose.position.x,
    msg->pose.pose.position.y,
    yawFromQuaternion(msg->pose.pose.orientation)};
  ordering_predecessor_linear_ = msg->twist.twist.linear.x;
  ordering_predecessor_angular_ = msg->twist.twist.angular.z;
  ordering_predecessor_odom_wall_ = std::chrono::steady_clock::now();
  have_ordering_predecessor_odom_wall_ = true;
}

// OMOKAI_F2_V1_17_4_S1P_AUTHORITATIVE_LIVE_R1_TRAIL
void FormationController::sharedR1TrailCallback(
  const nav_msgs::msg::Path::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (s1p_shared_trail_role_ != "SUBSCRIBER" || !msg) {
    return;
  }

  if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "OMOKAI S1P SHARED TRAIL REJECTED | robot=%s | "
      "reason=FRAME_MISMATCH | received=%s | expected=%s",
      robot_id_.c_str(),
      msg->header.frame_id.c_str(),
      map_frame_.c_str());
    return;
  }

  shared_r1_trail_s1p_.clear();
  for (const auto & stamped : msg->poses) {
    shared_r1_trail_s1p_.push_back(
      Pose2D{
        stamped.pose.position.x,
        stamped.pose.position.y,
        yawFromQuaternion(stamped.pose.orientation)});
  }

  double total_s_s1p = 0.0;
  for (std::size_t i = 1; i < shared_r1_trail_s1p_.size(); ++i) {
    total_s_s1p += std::hypot(
      shared_r1_trail_s1p_[i].x - shared_r1_trail_s1p_[i - 1].x,
      shared_r1_trail_s1p_[i].y - shared_r1_trail_s1p_[i - 1].y);
  }

  // Existing pre-capture acquisition and R3 ordering projection now consume
  // exactly the same geometry as S1J/S1M will consume after handoff.
  predecessor_trail_ = shared_r1_trail_s1p_;
  predecessor_travel_m_ = total_s_s1p;
  predecessor_has_moved_ = predecessor_travel_m_ >= 0.25;

  shared_r1_trail_wall_s1p_ = std::chrono::steady_clock::now();
  have_shared_r1_trail_wall_s1p_ = true;

  RCLCPP_INFO_THROTTLE(
    node_->get_logger(), *node_->get_clock(), 1000,
    "OMOKAI S1P SELECTED-LEADER ACTUAL TRAIL RECEIVED | "
    "robot=%s | samples=%zu | total_s=%.3fm | "
    "geometry=AUTHORITATIVE_SHARED_SELECTED_LEADER_ACTUAL_TRAIL",
    robot_id_.c_str(),
    shared_r1_trail_s1p_.size(),
    total_s_s1p);
}


void FormationController::entryTargetCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  entry_target_ = *msg;
  entry_target_wall_ = std::chrono::steady_clock::now();
  have_entry_target_wall_ = true;
}

void FormationController::entryCommandCallback(
  const geometry_msgs::msg::Vector3Stamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  entry_command_state_ = msg->header.frame_id;
  entry_command_time_remaining_sec_ = std::max(0.0, msg->vector.x);
  entry_command_plan_id_ = msg->vector.y;
  entry_command_wall_ = std::chrono::steady_clock::now();
  have_entry_command_wall_ = true;

  if (entry_command_state_ == "RESET") {
    entry_target_.reset();
    have_entry_target_wall_ = false;
    entry_captured_ = false;
    entry_capture_report_active_ = false;
  }
}

void FormationController::entrySpeedScaleCallback(
  const std_msgs::msg::Float64::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  entry_speed_scale_ = clamp(msg->data, 0.0, 1.0);
  entry_speed_scale_wall_ = std::chrono::steady_clock::now();
  have_entry_speed_scale_wall_ = true;
}

void FormationController::scanMatchRatioCallback(
  const std_msgs::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  scan_match_ratio_ = clamp(static_cast<double>(msg->data), 0.0, 1.0);
  scan_match_wall_ = std::chrono::steady_clock::now();
  have_scan_match_ = true;
}

void FormationController::scanMeanDistanceCallback(
  const std_msgs::msg::Float32::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  scan_mean_distance_ = std::max(0.0, static_cast<double>(msg->data));
  scan_mean_wall_ = std::chrono::steady_clock::now();
  have_scan_mean_ = true;
}

void FormationController::leaderTerminalCallback(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  leader_terminal_ = msg->data;
  leader_terminal_wall_ = std::chrono::steady_clock::now();
  have_leader_terminal_wall_ = true;
}

void FormationController::hybridTerminalAlignCallback(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  hybrid_terminal_align_ = msg->data;
  hybrid_terminal_align_wall_ = std::chrono::steady_clock::now();
  have_hybrid_terminal_align_wall_ = true;
}

void FormationController::hybridMovingTerminalSyncCallback(
  const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  hybrid_moving_terminal_sync_ = msg->data;
  hybrid_moving_terminal_sync_wall_ = std::chrono::steady_clock::now();
  have_hybrid_moving_terminal_sync_wall_ = true;
}

bool FormationController::captureAnchorsLocked()
{
  if (!tf_) {
    return false;
  }

  try {
    const auto own_tf =
      tf_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
    const auto pred_tf =
      tf_->lookupTransform(map_frame_, predecessor_odom_frame_, tf2::TimePointZero);

    own_map_odom_anchor_ = Pose2D{
      own_tf.transform.translation.x,
      own_tf.transform.translation.y,
      yawFromQuaternion(own_tf.transform.rotation)};
    predecessor_map_odom_anchor_ = Pose2D{
      pred_tf.transform.translation.x,
      pred_tf.transform.translation.y,
      yawFromQuaternion(pred_tf.transform.rotation)};

    ordering_predecessor_map_odom_anchor_.reset();
    if (!ordering_predecessor_odom_topic_.empty()) {
      if (ordering_predecessor_odom_frame_.empty()) {
        return false;
      }
      const auto order_tf =
        tf_->lookupTransform(map_frame_, ordering_predecessor_odom_frame_, tf2::TimePointZero);
      ordering_predecessor_map_odom_anchor_ = Pose2D{
        order_tf.transform.translation.x,
        order_tf.transform.translation.y,
        yawFromQuaternion(order_tf.transform.rotation)};
    }

    predecessor_trail_.clear();
    mode_ = Mode::TRACK;
    last_angular_ref_ = 0.0;
    have_control_wall_ = false;

    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI NAV2 FORMATION V3 ANCHORS CAPTURED | robot=%s | "
      "own_map_odom=(%.3f,%.3f,%.3f) | pred_map_odom=(%.3f,%.3f,%.3f) | "
      "policy=CANONICAL_R1_TRAIL_FROZEN_FLEET_FRAME+OPTIONAL_R2_ORDERING",
      robot_id_.c_str(),
      own_map_odom_anchor_->x, own_map_odom_anchor_->y, own_map_odom_anchor_->yaw,
      predecessor_map_odom_anchor_->x, predecessor_map_odom_anchor_->y,
      predecessor_map_odom_anchor_->yaw);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

FormationController::Pose2D FormationController::odomPoseToMapLocked(
  const Pose2D & pose, const Pose2D & map_odom) const
{
  const double c = std::cos(map_odom.yaw);
  const double s = std::sin(map_odom.yaw);
  return Pose2D{
    map_odom.x + c * pose.x - s * pose.y,
    map_odom.y + s * pose.x + c * pose.y,
    wrap(map_odom.yaw + pose.yaw)};
}

FormationController::Pose2D FormationController::mapPoseToOwnOdomLocked(
  const Pose2D & pose_map) const
{
  const auto & anchor = *own_map_odom_anchor_;
  const double dx = pose_map.x - anchor.x;
  const double dy = pose_map.y - anchor.y;
  const double c = std::cos(anchor.yaw);
  const double s = std::sin(anchor.yaw);
  return Pose2D{
    c * dx + s * dy,
    -s * dx + c * dy,
    wrap(pose_map.yaw - anchor.yaw)};
}

bool FormationController::updatePredecessorTrailLocked()
{
  // OMOKAI_F2_V1_17_4_S1P_AUTHORITATIVE_LIVE_R1_TRAIL
  // OMOKAI_SELECTED_LEADER_STAGE2A_GENERIC_S1P_ROLE
  //
  // F1 publishes one authoritative selected-leader physical centreline.
  // F2 consumes exactly that same Path. No private F2 steering trail exists.
  //
  // AUTO preserves the proven robot_1 -> robot_2 -> robot_3 behavior.
  if (
    canonical_r1_hybrid_enabled_ &&
    (s1p_shared_trail_role_ == "PUBLISHER" ||
    s1p_shared_trail_role_ == "SUBSCRIBER"))
  {
    constexpr double kS1PSharedSampleDistanceM = 0.025;

    if (s1p_shared_trail_role_ == "SUBSCRIBER") {
      if (shared_r1_trail_s1p_.empty()) {
        RCLCPP_INFO_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "OMOKAI S1P AUTHORITATIVE TRAIL WAIT | "
          "robot=%s | role=SUBSCRIBER | samples=0 | "
          "private_fallback=DISABLED",
          robot_id_.c_str());
        return false;
      }

      predecessor_trail_ = shared_r1_trail_s1p_;
      return true;
    }

    if (!predecessor_odom_pose_ || !predecessor_map_odom_anchor_) {
      return false;
    }

    const Pose2D current_s1p =
      odomPoseToMapLocked(
        *predecessor_odom_pose_,
        *predecessor_map_odom_anchor_);

    bool appended_s1p = false;
    double appended_ds_s1p = 0.0;

    if (shared_r1_trail_s1p_.empty()) {
      shared_r1_trail_s1p_.push_back(current_s1p);
      appended_s1p = true;
    } else {
      const auto & last_s1p = shared_r1_trail_s1p_.back();
      appended_ds_s1p = std::hypot(
        current_s1p.x - last_s1p.x,
        current_s1p.y - last_s1p.y);

      // Translation only: yaw-only R1 rotation never grows path geometry.
      if (appended_ds_s1p >= kS1PSharedSampleDistanceM) {
        shared_r1_trail_s1p_.push_back(current_s1p);
        predecessor_travel_m_ += appended_ds_s1p;
        appended_s1p = true;
      }
    }

    predecessor_trail_ = shared_r1_trail_s1p_;
    predecessor_has_moved_ = predecessor_travel_m_ >= 0.25;

    if (appended_s1p) {
      shared_r1_trail_wall_s1p_ = std::chrono::steady_clock::now();
      have_shared_r1_trail_wall_s1p_ = true;

      if (shared_r1_trail_pub_s1p_) {
        nav_msgs::msg::Path trail_msg_s1p;
        trail_msg_s1p.header.stamp = node_->now();
        trail_msg_s1p.header.frame_id = map_frame_;
        trail_msg_s1p.poses.reserve(shared_r1_trail_s1p_.size());

        for (const auto & p_s1p : shared_r1_trail_s1p_) {
          geometry_msgs::msg::PoseStamped stamped_s1p;
          stamped_s1p.header = trail_msg_s1p.header;
          stamped_s1p.pose.position.x = p_s1p.x;
          stamped_s1p.pose.position.y = p_s1p.y;
          stamped_s1p.pose.orientation.z = std::sin(0.5 * p_s1p.yaw);
          stamped_s1p.pose.orientation.w = std::cos(0.5 * p_s1p.yaw);
          trail_msg_s1p.poses.push_back(stamped_s1p);
        }
        shared_r1_trail_pub_s1p_->publish(trail_msg_s1p);
      }

      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "OMOKAI S1P SELECTED-LEADER ACTUAL TRAIL PUBLISHED | "
        "robot=%s | samples=%zu | total_s=%.3fm | "
        "latest=(%.3f,%.3f) | "
        "geometry=SELECTED_LEADER_ACTUAL_TRANSLATION_ONLY",
        robot_id_.c_str(),
        shared_r1_trail_s1p_.size(),
        predecessor_travel_m_,
        current_s1p.x,
        current_s1p.y);
    }

    return !predecessor_trail_.empty();
  }

  if (!predecessor_odom_pose_ || !predecessor_map_odom_anchor_) {
    return false;
  }

  const Pose2D current =
    odomPoseToMapLocked(*predecessor_odom_pose_, *predecessor_map_odom_anchor_);

  if (predecessor_trail_.empty()) {
    predecessor_trail_.push_back(current);
    return true;
  }

  const auto & last = predecessor_trail_.back();
  const double ds = std::hypot(current.x - last.x, current.y - last.y);
  const double dyaw = std::abs(wrap(current.yaw - last.yaw));

  if (ds >= trail_sample_distance_m_ || dyaw >= trail_sample_yaw_rad_) {
    predecessor_travel_m_ += ds;
    if (predecessor_travel_m_ >= 0.25) {
      predecessor_has_moved_ = true;
    }
    predecessor_trail_.push_back(current);
    while (static_cast<int>(predecessor_trail_.size()) > trail_max_samples_) {
      predecessor_trail_.pop_front();
    }
  }
  return true;
}

std::optional<FormationController::Pose2D>
FormationController::trailReferenceLocked() const
{
  if (predecessor_trail_.empty()) {
    return std::nullopt;
  }

  // Search backward by arc length from the predecessor's actual current path.
  // The reference is soft: it provides tangent/behind geometry, not a hard rail.
  double remaining = desired_spacing_m_;

  if (predecessor_trail_.size() >= 2) {
    for (std::size_t i = predecessor_trail_.size() - 1; i > 0; --i) {
      const auto & newer = predecessor_trail_[i];
      const auto & older = predecessor_trail_[i - 1];
      const double seg = std::hypot(newer.x - older.x, newer.y - older.y);
      if (seg < 1e-6) {
        continue;
      }

      const double tangent =
        std::atan2(newer.y - older.y, newer.x - older.x);

      if (remaining <= seg) {
        const double frac = remaining / seg;
        return Pose2D{
          newer.x + frac * (older.x - newer.x),
          newer.y + frac * (older.y - newer.y),
          tangent};
      }
      remaining -= seg;
    }
  }

  // The predecessor has not yet travelled a full spacing distance after F2 start.
  // Extend behind the oldest sampled predecessor pose instead of forcing the
  // follower to wait or point-chase a moving absolute slot.
  const auto & oldest = predecessor_trail_.front();
  const double yaw = oldest.yaw;
  return Pose2D{
    oldest.x - remaining * std::cos(yaw),
    oldest.y - remaining * std::sin(yaw),
    yaw};
}


std::optional<FormationController::TrailReference>
FormationController::trailReferenceAtBackDistanceLocked(double back_distance) const
{
  if (predecessor_trail_.empty()) {
    return std::nullopt;
  }

  double remaining = std::max(0.0, back_distance);

  if (predecessor_trail_.size() >= 2) {
    for (std::size_t i = predecessor_trail_.size() - 1; i > 0; --i) {
      const auto & newer = predecessor_trail_[i];
      const auto & older = predecessor_trail_[i - 1];
      const double dx = newer.x - older.x;
      const double dy = newer.y - older.y;
      const double seg = std::hypot(dx, dy);
      if (seg < 1e-6) {
        continue;
      }

      const double tangent = std::atan2(dy, dx);
      if (remaining <= seg) {
        const double frac = remaining / seg;
        double curvature = 0.0;

        bool have_older_tangent = false;
        bool have_newer_tangent = false;
        double older_tangent = tangent;
        double newer_tangent = tangent;
        double older_seg = seg;
        double newer_seg = seg;

        if (i >= 2) {
          const auto & p0 = predecessor_trail_[i - 2];
          const auto & p1 = predecessor_trail_[i - 1];
          const double odx = p1.x - p0.x;
          const double ody = p1.y - p0.y;
          older_seg = std::hypot(odx, ody);
          if (older_seg >= 1e-6) {
            older_tangent = std::atan2(ody, odx);
            have_older_tangent = true;
          }
        }

        if (i + 1 < predecessor_trail_.size()) {
          const auto & p0 = predecessor_trail_[i];
          const auto & p1 = predecessor_trail_[i + 1];
          const double ndx = p1.x - p0.x;
          const double ndy = p1.y - p0.y;
          newer_seg = std::hypot(ndx, ndy);
          if (newer_seg >= 1e-6) {
            newer_tangent = std::atan2(ndy, ndx);
            have_newer_tangent = true;
          }
        }

        if (have_older_tangent && have_newer_tangent) {
          const double ds = std::max(
            0.02, 0.5 * older_seg + seg + 0.5 * newer_seg);
          curvature = wrap(newer_tangent - older_tangent) / ds;
        } else if (have_newer_tangent) {
          const double ds = std::max(0.02, 0.5 * (seg + newer_seg));
          curvature = wrap(newer_tangent - tangent) / ds;
        } else if (have_older_tangent) {
          const double ds = std::max(0.02, 0.5 * (older_seg + seg));
          curvature = wrap(tangent - older_tangent) / ds;
        }

        curvature = clamp(
          curvature, -hybrid_curvature_limit_per_m_, hybrid_curvature_limit_per_m_);

        return TrailReference{
          Pose2D{
            newer.x + frac * (older.x - newer.x),
            newer.y + frac * (older.y - newer.y),
            tangent},
          curvature,
          back_distance};
      }
      remaining -= seg;
    }
  }

  // Before the leader has physically laid enough trail, extend the oldest
  // tangent backwards. The carried-start bias makes this extension exert zero
  // initial correction and smoothly morphs it into the real R1 trail.
  const auto & oldest = predecessor_trail_.front();
  double yaw = oldest.yaw;
  if (predecessor_trail_.size() >= 2) {
    const auto & next = predecessor_trail_[1];
    const double dx = next.x - oldest.x;
    const double dy = next.y - oldest.y;
    if (std::hypot(dx, dy) >= 1e-6) {
      yaw = std::atan2(dy, dx);
    }
  }
  return TrailReference{
    Pose2D{
      oldest.x - remaining * std::cos(yaw),
      oldest.y - remaining * std::sin(yaw),
      yaw},
    0.0,
    back_distance};
}

std::optional<double>
FormationController::trailBackDistanceForMapPoseLocked(const Pose2D & query_map) const
{
  if (predecessor_trail_.size() < 2) {
    return std::nullopt;
  }

  double best_distance = std::numeric_limits<double>::infinity();
  double best_back = 0.0;
  double accumulated_back = 0.0;

  for (std::size_t i = predecessor_trail_.size() - 1; i > 0; --i) {
    const auto & newer = predecessor_trail_[i];
    const auto & older = predecessor_trail_[i - 1];
    const double vx = newer.x - older.x;
    const double vy = newer.y - older.y;
    const double seg2 = vx * vx + vy * vy;
    const double seg = std::sqrt(seg2);
    if (seg < 1e-6) {
      continue;
    }

    const double qx = query_map.x - older.x;
    const double qy = query_map.y - older.y;
    const double t = clamp((qx * vx + qy * vy) / seg2, 0.0, 1.0);
    const double px = older.x + t * vx;
    const double py = older.y + t * vy;
    const double distance = std::hypot(query_map.x - px, query_map.y - py);
    const double back = accumulated_back + (1.0 - t) * seg;

    if (distance < best_distance) {
      best_distance = distance;
      best_back = back;
    }
    accumulated_back += seg;
  }

  if (!std::isfinite(best_distance)) {
    return std::nullopt;
  }
  return best_back;
}

geometry_msgs::msg::TwistStamped FormationController::computeCanonicalHybridLocked(
  const std::chrono::steady_clock::time_point & now)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = node_->now();
  cmd.header.frame_id = base_frame_;

  const bool ordering_enabled = !ordering_predecessor_odom_topic_.empty();
  if (ordering_enabled) {
    if (!ordering_predecessor_odom_pose_ || !have_ordering_predecessor_odom_wall_) {
      logWaitThrottled("hybrid_ordering_predecessor_odom_missing");
      return cmd;
    }
    if (std::chrono::duration<double>(now - ordering_predecessor_odom_wall_).count() >
      odom_timeout_sec_)
    {
      logWaitThrottled("hybrid_ordering_predecessor_odom_stale");
      return cmd;
    }
    if (!ordering_predecessor_map_odom_anchor_) {
      logWaitThrottled("hybrid_ordering_map_odom_anchor_missing");
      return cmd;
    }
  }

  const Pose2D own_map =
    odomPoseToMapLocked(*own_odom_pose_, *own_map_odom_anchor_);

  // ================================================================
  // OMOKAI_F2_S1X_LIVE_SELECTED_LEADER_STEERING_FRAME
  // ================================================================
  //
  // S1W deliberately keeps its historical leader trail in the frozen
  // fleet frame captured at formation start. That preserves a perfectly
  // continuous historical trajectory, but the follower pose previously
  // stayed in its OWN independently frozen fleet frame as localization
  // map->odom corrections evolved.
  //
  // S1X changes ONLY the pose used by S1J/S1M steering:
  //
  //   follower odom
  //       -> LIVE selected-leader odom
  //       -> selected leader's ORIGINAL frozen trail frame
  //
  // This preserves:
  //   - existing S1P geometry
  //   - S1J monotonic cursor
  //   - S1M lookahead / pure-pursuit gains
  //   - all longitudinal spacing / ordering behavior
  //
  // predecessor_odom_frame_ is the configured selected-leader odom frame
  // for canonical leader-trail steering. Therefore this remains generic
  // when the selected leader changes through configuration.
  Pose2D own_s1x_steering = own_map;
  if (
    canonical_r1_hybrid_enabled_ &&
    tf_ &&
    predecessor_map_odom_anchor_)
  {
    try {
      const auto live_leader_from_own_odom_s1x =
        tf_->lookupTransform(
          predecessor_odom_frame_,
          odom_frame_,
          tf2::TimePointZero);

      const double live_tf_yaw_s1x =
        yawFromQuaternion(
          live_leader_from_own_odom_s1x.transform.rotation);

      const double live_c_s1x = std::cos(live_tf_yaw_s1x);
      const double live_s_s1x = std::sin(live_tf_yaw_s1x);

      const Pose2D own_in_leader_odom_s1x{
        live_leader_from_own_odom_s1x.transform.translation.x +
          live_c_s1x * own_odom_pose_->x -
          live_s_s1x * own_odom_pose_->y,
        live_leader_from_own_odom_s1x.transform.translation.y +
          live_s_s1x * own_odom_pose_->x +
          live_c_s1x * own_odom_pose_->y,
        wrap(live_tf_yaw_s1x + own_odom_pose_->yaw)};

      own_s1x_steering =
        odomPoseToMapLocked(
          own_in_leader_odom_s1x,
          *predecessor_map_odom_anchor_);

      RCLCPP_INFO_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        1000,
        "OMOKAI S1X LIVE SELECTED-LEADER STEERING FRAME | "
        "robot=%s | leader_odom_frame=%s | own_odom_frame=%s | "
        "frozen_own=(%.3f,%.3f) | corrected_own=(%.3f,%.3f) | "
        "STEERING_ONLY=TRUE | S1P_GEOMETRY_UNCHANGED=TRUE | "
        "LONGITUDINAL_CONTROL_UNCHANGED=TRUE",
        robot_id_.c_str(),
        predecessor_odom_frame_.c_str(),
        odom_frame_.c_str(),
        own_map.x,
        own_map.y,
        own_s1x_steering.x,
        own_s1x_steering.y);

    } catch (const std::exception & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        1000,
        "OMOKAI S1X LIVE SELECTED-LEADER FRAME UNAVAILABLE | "
        "robot=%s | fallback=EXACT_S1W_FROZEN_POSE | reason=%s",
        robot_id_.c_str(),
        ex.what());
    }
  }

  double ordering_back = -1.0;
  double target_back = desired_spacing_m_;
  if (ordering_enabled) {
    const Pose2D ordering_map = odomPoseToMapLocked(
      *ordering_predecessor_odom_pose_, *ordering_predecessor_map_odom_anchor_);
    const auto projected = trailBackDistanceForMapPoseLocked(ordering_map);
    if (projected) {
      ordering_back = *projected;
      // R3's nominal geometry is always R1_s - 1.00 m. Actual R2 progress can
      // only push R3 farther back; it can never pull R3 ahead of that nominal slot.
      target_back = std::max(
        desired_spacing_m_, ordering_back + ordering_spacing_m_);
    }
  }

  double dt = 1.0 / 20.0;
  if (have_control_wall_) {
    dt = clamp(
      std::chrono::duration<double>(now - last_control_wall_).count(), 1e-3, 0.20);
  }

  if (!have_hybrid_reference_back_) {
    hybrid_reference_back_m_ = target_back;
    have_hybrid_reference_back_ = true;
  } else {
    const double rate =
      target_back > hybrid_reference_back_m_ ? hybrid_back_out_slew_mps_ : hybrid_back_in_slew_mps_;
    const double delta = std::max(0.0, rate) * dt;
    hybrid_reference_back_m_ = clamp(
      target_back,
      hybrid_reference_back_m_ - delta,
      hybrid_reference_back_m_ + delta);
  }

  const auto nominal_reference =
    trailReferenceAtBackDistanceLocked(hybrid_reference_back_m_);
  if (!nominal_reference) {
    logWaitThrottled("hybrid_r1_trail_reference_unavailable");
    return cmd;
  }

  Pose2D reference_map = nominal_reference->pose;

  // GitHub-style continuous start, but on the R1 travelled trail: at t=0 the
  // control reference is exactly the follower's actual pose. As R1 lays trail,
  // the offset continuously decays; there is no staging/capture/handoff event.
  if (!entry_bias_initialized_) {
    // Store the initial displacement in the local tangent frame of the slot, not
    // in fixed map x/y. If R1 curves during the startup morph, the carried
    // displacement rotates with the trail instead of becoming a stale world-axis
    // offset. This preserves the GitHub-style continuous convergence while the
    // canonical geometry remains the actually travelled R1 centerline.
    const double initial_dx = own_map.x - reference_map.x;
    const double initial_dy = own_map.y - reference_map.y;
    const double initial_c = std::cos(reference_map.yaw);
    const double initial_s = std::sin(reference_map.yaw);
    entry_bias_x_ = initial_c * initial_dx + initial_s * initial_dy;  // longitudinal
    entry_bias_y_ = -initial_s * initial_dx + initial_c * initial_dy;  // lateral
    entry_bias_yaw_ = wrap(own_map.yaw - reference_map.yaw);
    entry_start_travel_m_ = predecessor_travel_m_;
    entry_capture_wall_ = now;
    entry_bias_initialized_ = true;
    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI CANONICAL HYBRID CONTINUOUS START V1.5 | robot=%s | "
      "initial_bias_trail_frame=(long=%.3f,lat=%.3f,yaw=%.3f) | morph_distance=%.2fm | "
      "time_floor=5.5s | staging=FALSE | capture=FALSE | handoff=FALSE | initial_control_error=ZERO",
      robot_id_.c_str(), entry_bias_x_, entry_bias_y_, entry_bias_yaw_, entry_blend_distance_m_);
  }

  const double entry_travel =
    std::max(0.0, predecessor_travel_m_ - entry_start_travel_m_);
  const double entry_distance_progress =
    clamp(entry_travel / std::max(1e-6, entry_blend_distance_m_), 0.0, 1.0);
  const double entry_elapsed_sec =
    std::max(0.0, std::chrono::duration<double>(now - entry_capture_wall_).count());
  // V1.14: collapse the startup spawn-bias reference sooner so the followers
  // do not spend the first part of normal travel visually side-by-side.
  // This changes ACQUIRE only; canonical TRACK/CATCHUP equations below remain unchanged.
  constexpr double kHybridAcquireTimeSec = 5.5;
  const double entry_time_x =
    clamp(entry_elapsed_sec / kHybridAcquireTimeSec, 0.0, 1.0);
  const double entry_time_progress =
    entry_time_x * entry_time_x * (3.0 - 2.0 * entry_time_x);
  // V1.5: preserve the original R1-distance morph, but add a smooth wall-time
  // progress floor so acquisition cannot take minutes when R1 is temporarily
  // slowed by its normal Nav2 / Collision Monitor safety chain.
  const double entry_progress =
    std::max(entry_distance_progress, entry_time_progress);
  // ================================================================
  // OMOKAI_F2_S1W_CONTINUOUS_COMMUNICATED_TRAIL_REFERENCE
  // ================================================================
  //
  // No temporary carried spawn-bias trajectory.
  //
  // From the first control cycle the geometric reference remains the
  // canonical communicated R1 historical trail slot.
  //
  // Until R1 has physically laid enough trail,
  // trailReferenceAtBackDistanceLocked() already provides the oldest
  // trail tangent extension. Therefore no artificial merge geometry
  // is needed here.
  //
  // entry_progress remains compatibility/diagnostic state only.
  const double entry_weight = 0.0;
  (void)entry_weight;

  const Pose2D reference = mapPoseToOwnOdomLocked(reference_map);
  const auto & own = *own_odom_pose_;
  const double dx = reference.x - own.x;
  const double dy = reference.y - own.y;
  const double distance = std::hypot(dx, dy);
  const double ct = std::cos(reference.yaw);
  const double st = std::sin(reference.yaw);
  const double e_long_raw = ct * dx + st * dy;
  const double e_lat_raw = -st * dx + ct * dy;
  const double e_yaw_raw = wrap(reference.yaw - own.yaw);

  const double e_long =
    std::abs(e_long_raw) <= position_deadband_m_ ? 0.0 : e_long_raw;
  const double e_lat =
    std::abs(e_lat_raw) <= position_deadband_m_ ? 0.0 : e_lat_raw;
  const double e_yaw =
    std::abs(e_yaw_raw) <= yaw_deadband_rad_ ? 0.0 : e_yaw_raw;

  const auto previous_mode = mode_;
  if (mode_ == Mode::FINAL_SLOT) {
    mode_ = Mode::TRACK;
  }
  if (mode_ == Mode::TRACK) {
    if (distance > track_exit_distance_m_) {
      mode_ = Mode::CATCHUP_TRACK;
    }
  } else if (mode_ == Mode::CATCHUP_TRACK && distance < track_enter_distance_m_) {
    mode_ = Mode::TRACK;
  }

  if (mode_ != previous_mode) {
    RCLCPP_INFO(
      node_->get_logger(),
      "OMOKAI CANONICAL HYBRID MODE | robot=%s | %s->%s | error=%.3fm | point_chase=FALSE",
      robot_id_.c_str(),
      previous_mode == Mode::TRACK ? "TRACK" :
      (previous_mode == Mode::CATCHUP_TRACK ? "CATCHUP" : "FINAL_SLOT"),
      mode_ == Mode::TRACK ? "TRACK" : "CATCHUP",
      distance);
  }

  const bool scale_fresh =
    have_entry_speed_scale_wall_ &&
    std::chrono::duration<double>(now - entry_speed_scale_wall_).count() <=
      entry_manager_timeout_sec_;
  const double manager_speed_scale =
    scale_fresh ? clamp(entry_speed_scale_, 0.35, 1.0) : 1.0;

  const bool catchup = mode_ == Mode::CATCHUP_TRACK;
  const double k_long =
    catchup ? catchup_longitudinal_gain_ : track_longitudinal_gain_;
  const double k_lat =
    catchup ? catchup_lateral_gain_ : track_lateral_gain_;
  const double k_yaw =
    catchup ? catchup_yaw_gain_ : track_yaw_gain_;

  // R1's ACTUAL measured linear speed is the translational feed-forward. For
  // angular feed-forward we deliberately do NOT copy R1's current yaw rate:
  // R2/R3 turn only when their own slot reaches the curved part of R1's trail.
  const double ff_linear = clamp(
    predecessor_linear_feedforward_ * std::max(0.0, predecessor_linear_),
    0.0, catchup_vmax_);
  double local_curvature = clamp(
    nominal_reference->curvature * entry_progress,
    -hybrid_curvature_limit_per_m_, hybrid_curvature_limit_per_m_);
  double ff_angular = clamp(
    hybrid_curvature_feedforward_gain_ * ff_linear * local_curvature,
    -wmax_, wmax_);

  // OMOKAI_F2_HYBRID_V1_17_NATURAL_MOVING_TERMINAL_SYNC
  //
  // Normal V1.6 TRACK uses local R1-trail curvature so each follower turns when
  // its own slot reaches a bend. During the final moving pose approach, Robot 1
  // naturally begins yawing BEFORE translational speed reaches zero. The
  // coordinator observes that actual motion and authorizes this overlay.
  //
  // In this overlay:
  //   * linear slot control stays EXACTLY the canonical V1.6 controller;
  //   * the angular feed-forward becomes Robot-1's SAME live measured yaw rate;
  //   * a small bounded correction remains so the follower can still remove its
  //     own lateral/heading error while reaching the maintained slot;
  //   * there is no R1 hold and no artificial wait for exact slot completion.
  constexpr double kMovingTerminalHeartbeatSecV117 = 0.60;
  const bool moving_terminal_sync_fresh_v1_17 =
    have_hybrid_moving_terminal_sync_wall_ &&
    std::chrono::duration<double>(
      now - hybrid_moving_terminal_sync_wall_).count() <=
      kMovingTerminalHeartbeatSecV117;
  const bool moving_terminal_sync_v1_17 =
    moving_terminal_sync_fresh_v1_17 && hybrid_moving_terminal_sync_;

  const Pose2D live_r1_map_v1_17 = odomPoseToMapLocked(
    *predecessor_odom_pose_, *predecessor_map_odom_anchor_);
  const double live_r1_yaw_error_v1_17 =
    wrap(live_r1_map_v1_17.yaw - own_map.yaw);

  if (moving_terminal_sync_v1_17) {
    // Direct live Robot-1 angular feed-forward. Do not apply the normal 0.85
    // predecessor multiplier or local-trail curvature feed-forward here.
    ff_angular = predecessor_angular_;
  }

  double linear = ff_linear + k_long * e_long;

  const double lateral_cap = catchup ?
    hybrid_catchup_lateral_angular_cap_rps_ : hybrid_track_lateral_angular_cap_rps_;
  const double yaw_cap = catchup ?
    hybrid_catchup_yaw_correction_cap_rps_ : hybrid_track_yaw_correction_cap_rps_;
  const double lateral_correction = clamp(k_lat * e_lat, -lateral_cap, lateral_cap);
  const double yaw_correction_raw = clamp(k_yaw * e_yaw, -yaw_cap, yaw_cap);

  // S1J:
  // Slot errors remain authoritative for longitudinal formation spacing.
  // These steering variables become follower-owned-path based only after
  // true physical merge.
  double steering_lateral_correction_s1j = lateral_correction;
  double steering_yaw_correction_s1j = yaw_correction_raw;
  double steering_heading_error_s1j = e_yaw_raw;

  // OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_5_ACTIVE_ACQUIRE
  //
  // V1.4 is smooth after convergence, but during a large startup lateral miss
  // the lateral and reference-yaw terms can cancel almost exactly
  // (-0.160 + 0.160 ~= 0). A differential-drive follower then has almost no
  // steering authority toward the trail and crawls for a very long time.
  //
  // V1.5 uses a startup-only vector-field approach heading. It points the robot
  // toward the canonical trail while far sideways, then fades continuously back
  // to the normal trail heading as lateral error shrinks. Normal TRACK behavior
  // after the startup window is unchanged.
  const double lateral_abs = std::abs(e_lat_raw);
  const double acquire_elapsed_sec = entry_elapsed_sec;

  // OMOKAI_F2_HYBRID_V1_17_4_MERGE_WINDOW_ONLY
  //
  // Preserve the exact known-good V1.17 speeds, gains and steering
  // authority. The only correction here is allowing V1.5 ACTIVE_ACQUIRE
  // enough time to finish the large initial lateral centerline merge.
  //
  // The previous 20-second expiration could occur while R2/R3 were still
  // far sideways. That returned them to the normal lateral+yaw correction
  // combination where the two terms could cancel and cause the observed
  // long low-speed crawl.
  // ================================================================
  // OMOKAI_F2_S1W_NO_SPECIAL_MERGE_ACQUISITION
  // ================================================================
  //
  // S1G runway / approach_offset steering is intentionally removed.
  //
  // The followers use the communicated historical leader trajectory
  // itself as steering geometry.
  //
  // These variables remain only so the existing diagnostics and pace
  // interfaces retain their structure.
  const bool startup_acquire_window = false;
  double acquire_blend = 0.0;
  double acquire_heading_error = e_yaw_raw;
  double approach_offset = 0.0;

  (void)startup_acquire_window;
  (void)acquire_heading_error;
  (void)approach_offset;


  // ================================================================
  // OMOKAI_F2_V1_17_4_S1J_TRUE_FOLLOWER_OWNED_TRAJECTORY
  // ================================================================
  //
  // S1I repeatedly projected the follower onto R1's LIVE back-distance
  // coordinate. That did not create true trajectory ownership.
  //
  // S1J instead:
  //
  //   1. Latches only after true physical convergence.
  //   2. Copies the already travelled R1 centreline.
  //   3. Extends that copy append-only as R1 translates.
  //   4. Ignores yaw-only R1 samples.
  //   5. Gives each follower its own monotonic arc-length cursor.
  //   6. Searches only locally forward from that cursor.
  //   7. Uses a forward window to smooth tangent/curvature.
  //   8. Leaves formation spacing/speed control unchanged.
  //
  // Therefore:
  //
  //      steering geometry = follower-owned path
  //      longitudinal speed = canonical formation spacing
  //
  // No global nearest-path re-projection is performed after latching.
  // ================================================================

  bool just_latched_s1j = false;

  // OMOKAI_F2_V1_17_4_S1M_OWNED_TRAIL_CLOSED_LOOP
  // Per-cycle steering geometry generated ONLY from this follower's
  // persistent S1J copy of R1's travelled centreline.
  bool s1m_owned_pp_available = false;
  double s1m_owned_pp_kappa = 0.0;
  double s1m_owned_pp_lookahead_m = 0.0;
  double s1m_owned_pp_alpha = 0.0;
  double s1m_owned_pp_target_y_robot = 0.0;
  double s1m_owned_path_error_m = 0.0;

  constexpr double kS1JOwnedSampleDistanceM = 0.025;
  constexpr double kS1JCursorBackToleranceM = 0.03;
  constexpr double kS1JCursorForwardSearchM = 0.70;
  constexpr double kS1JLookbackM = 0.12;
  constexpr double kS1JLookaheadM = 0.32;

  // ================================================================
  // OMOKAI_F2_V1_17_4_S1K_PHYSICAL_TRAIL_CAPTURE
  // ================================================================
  //
  // S1J originally required yaw convergence before trail ownership.
  // A follower could therefore physically reach the R1 trail, remain
  // unowned only because |e_yaw| > 0.20 rad, and continue S1G long
  // enough to cross the centreline.
  //
  // S1K makes ownership a PHYSICAL capture decision:
  //   - acquisition geometry is complete,
  //   - total slot error is already within the existing 0.14 m gate,
  //   - lateral trail distance is within the existing 0.08 m gate.
  //
  // Yaw is intentionally NOT a latch gate. Once captured, the existing
  // S1J owned-path forward-lookahead steering aligns yaw while preserving
  // the monotonic path cursor. Spacing remains speed authority.
  //
  // No S1C/S1D/S1H/S1E or pace/coordinator behavior is changed here.
  // ================================================================
  // ================================================================
  // OMOKAI_F2_S1W_EARLY_COMMUNICATED_TRAIL_OWNERSHIP
  // ================================================================
  //
  // This is not a geometric merge/capture event.
  //
  // Once a real R1 translation segment exists, S1J/S1M becomes the
  // follower steering authority immediately.
  if (
    !follower_owned_path_active_s1j_ &&
    !follower_owned_path_retired_s1j_ &&
    predecessor_trail_.size() >= 2)
  {
    follower_owned_path_s1j_.clear();

    // Copy POSITION geometry only.
    //
    // Yaw-only trail samples are deliberately discarded because the final
    // in-place R1 rotation belongs to S1H/S1E, not the translating path.
    for (const auto & p : predecessor_trail_) {
      if (follower_owned_path_s1j_.empty()) {
        follower_owned_path_s1j_.push_back(p);
        continue;
      }

      const auto & last = follower_owned_path_s1j_.back();

      if (
        std::hypot(
          p.x - last.x,
          p.y - last.y) >= kS1JOwnedSampleDistanceM)
      {
        follower_owned_path_s1j_.push_back(p);
      }
    }

    if (follower_owned_path_s1j_.size() >= 2) {
      // Initialise the owned cursor from the canonical slot coordinate ONCE.
      // After this line the cursor can only move forward.
      double total_s_s1j = 0.0;

      for (std::size_t i = 1;
        i < follower_owned_path_s1j_.size();
        ++i)
      {
        total_s_s1j += std::hypot(
          follower_owned_path_s1j_[i].x -
            follower_owned_path_s1j_[i - 1].x,
          follower_owned_path_s1j_[i].y -
            follower_owned_path_s1j_[i - 1].y);
      }

      follower_owned_cursor_s_s1j_ =
        std::max(
          0.0,
          total_s_s1j - hybrid_reference_back_m_);

      follower_owned_path_active_s1j_ = true;
      just_latched_s1j = true;

      shared_r1_trail_consumed_s1p_ =
        shared_r1_trail_s1p_.size();

      RCLCPP_WARN(
        node_->get_logger(),
        "OMOKAI S1P SHARED TRAIL OWNERSHIP LATCHED | "
        "robot=%s | shared_samples=%zu | consumed_samples=%zu | "
        "source=ONE_AUTHORITATIVE_LIVE_R1_ACTUAL_TRAIL | "
        "private_live_r1_append=DISABLED",
        robot_id_.c_str(),
        shared_r1_trail_s1p_.size(),
        shared_r1_trail_consumed_s1p_);

      RCLCPP_WARN(
        node_->get_logger(),
        "OMOKAI S1W COMMUNICATED TRAIL OWNERSHIP STARTED | "
        "robot=%s | slot_error=%.3f | slot_e_lat=%.3f | "
        "slot_e_yaw=%.3f | initial_cursor_s=%.3f | "
        "owned_samples=%zu | "
        "policy=MONOTONIC_CURSOR_FORWARD_LOOKAHEAD",
        robot_id_.c_str(),
        distance,
        e_lat_raw,
        e_yaw_raw,
        follower_owned_cursor_s_s1j_,
        follower_owned_path_s1j_.size());
    }
  }


  if (
    follower_owned_path_active_s1j_ &&
    !follower_owned_path_retired_s1j_ &&
    !moving_terminal_sync_v1_17)
  {
    // --------------------------------------------------------------
    // Extend this follower's OWN path with new R1 TRANSLATION only.
    //
    // This intentionally does not append R1 yaw-only rotation.
    // --------------------------------------------------------------

    // OMOKAI_F2_V1_17_4_S1P_AUTHORITATIVE_LIVE_R1_TRAIL
    // Append only NEW samples from the one shared R1 path.
    if (
      shared_r1_trail_s1p_.size() <
      shared_r1_trail_consumed_s1p_)
    {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "OMOKAI S1P SHARED TRAIL SHRANK WHILE OWNED | "
        "robot=%s | shared=%zu | consumed=%zu | "
        "action=KEEP_EXISTING_S1J_PATH_NO_BACKWARD_REWRITE",
        robot_id_.c_str(),
        shared_r1_trail_s1p_.size(),
        shared_r1_trail_consumed_s1p_);
    } else {
      for (
        std::size_t i = shared_r1_trail_consumed_s1p_;
        i < shared_r1_trail_s1p_.size();
        ++i)
      {
        const auto & p_s1p = shared_r1_trail_s1p_[i];

        if (follower_owned_path_s1j_.empty()) {
          follower_owned_path_s1j_.push_back(p_s1p);
          continue;
        }

        const auto & last_s1j =
          follower_owned_path_s1j_.back();

        if (
          std::hypot(
            p_s1p.x - last_s1j.x,
            p_s1p.y - last_s1j.y) >=
          kS1JOwnedSampleDistanceM)
        {
          follower_owned_path_s1j_.push_back(p_s1p);
        }
      }

      shared_r1_trail_consumed_s1p_ =
        shared_r1_trail_s1p_.size();
    }


    if (follower_owned_path_s1j_.size() >= 2) {

      // ------------------------------------------------------------
      // Arc-length helper.
      // ------------------------------------------------------------

      auto owned_total_length_s1j = [&]() -> double {
        double total = 0.0;

        for (std::size_t i = 1;
          i < follower_owned_path_s1j_.size();
          ++i)
        {
          total += std::hypot(
            follower_owned_path_s1j_[i].x -
              follower_owned_path_s1j_[i - 1].x,
            follower_owned_path_s1j_[i].y -
              follower_owned_path_s1j_[i - 1].y);
        }

        return total;
      };


      // ------------------------------------------------------------
      // Sample the persistent owned trajectory at fixed arc length.
      // Tangent comes from POSITION geometry, not stored R1 yaw.
      // ------------------------------------------------------------

      auto owned_pose_at_s_s1j =
        [&](double query_s) -> std::optional<Pose2D>
        {
          if (follower_owned_path_s1j_.size() < 2) {
            return std::nullopt;
          }

          const double total =
            owned_total_length_s1j();

          query_s =
            clamp(query_s, 0.0, total);

          double accumulated = 0.0;

          for (std::size_t i = 1;
            i < follower_owned_path_s1j_.size();
            ++i)
          {
            const auto & older =
              follower_owned_path_s1j_[i - 1];

            const auto & newer =
              follower_owned_path_s1j_[i];

            const double dx =
              newer.x - older.x;

            const double dy =
              newer.y - older.y;

            const double seg =
              std::hypot(dx, dy);

            if (seg < 1e-6) {
              continue;
            }

            if (query_s <= accumulated + seg) {
              const double frac =
                clamp(
                  (query_s - accumulated) / seg,
                  0.0,
                  1.0);

              return Pose2D{
                older.x + frac * dx,
                older.y + frac * dy,
                std::atan2(dy, dx)};
            }

            accumulated += seg;
          }

          const auto & p0 =
            follower_owned_path_s1j_[
              follower_owned_path_s1j_.size() - 2];

          const auto & p1 =
            follower_owned_path_s1j_.back();

          return Pose2D{
            p1.x,
            p1.y,
            std::atan2(
              p1.y - p0.y,
              p1.x - p0.x)};
        };


      const double owned_total_s_s1j =
        owned_total_length_s1j();


      // ------------------------------------------------------------
      // LOCAL forward projection only.
      //
      // S1I searched the entire live R1 trail again every cycle.
      // S1J searches only a small window around its PREVIOUS cursor.
      //
      // candidate_s < old_cursor is rejected.
      // Therefore the cursor is strictly monotonic.
      // ------------------------------------------------------------

      double best_distance_s1j =
        std::numeric_limits<double>::infinity();

      double best_s_s1j =
        follower_owned_cursor_s_s1j_;

      double accumulated_s1j = 0.0;

      const double search_min_s1j =
        std::max(
          0.0,
          follower_owned_cursor_s_s1j_ -
            kS1JCursorBackToleranceM);

      const double search_max_s1j =
        std::min(
          owned_total_s_s1j,
          follower_owned_cursor_s_s1j_ +
            kS1JCursorForwardSearchM);

      for (std::size_t i = 1;
        i < follower_owned_path_s1j_.size();
        ++i)
      {
        const auto & older =
          follower_owned_path_s1j_[i - 1];

        const auto & newer =
          follower_owned_path_s1j_[i];

        const double vx =
          newer.x - older.x;

        const double vy =
          newer.y - older.y;

        const double seg2 =
          vx * vx + vy * vy;

        if (seg2 < 1e-12) {
          continue;
        }

        const double seg =
          std::sqrt(seg2);

        const double seg_start_s1j =
          accumulated_s1j;

        const double seg_end_s1j =
          accumulated_s1j + seg;

        accumulated_s1j = seg_end_s1j;

        if (
          seg_end_s1j < search_min_s1j ||
          seg_start_s1j > search_max_s1j)
        {
          continue;
        }

        // OMOKAI_F2_S1Y_COHERENT_S1X_PATH_PROJECTION
        //
        // S1X steering geometry lives in the selected leader's frozen
        // trail frame using the LIVE inter-odom relationship. The local
        // path projection must use that SAME follower pose for both:
        //
        //   1. segment projection parameter t
        //   2. candidate-point distance
        //
        // S1X previously computed t from legacy own_map but ranked the
        // candidate using own_s1x_steering. On sharp curvature this could
        // shift best_s_s1j along the historical trail and therefore shift
        // the +0.32 m S1M pure-pursuit target.
        //
        // S1Y changes ONLY this projection pose. It does NOT change:
        //   - S1P historical trail geometry
        //   - monotonic cursor policy
        //   - S1M lookahead
        //   - pure-pursuit gains
        //   - angular slew
        //   - longitudinal spacing / ordering
        //   - terminal behavior
        const double qx =
          own_s1x_steering.x - older.x;

        const double qy =
          own_s1x_steering.y - older.y;

        const double t =
          clamp(
            (qx * vx + qy * vy) / seg2,
            0.0,
            1.0);

        const double candidate_s =
          seg_start_s1j + t * seg;

        // Cursor ownership rule:
        // never go backward.
        if (
          !just_latched_s1j &&
          candidate_s + 1e-6 <
            follower_owned_cursor_s_s1j_)
        {
          continue;
        }

        const double px =
          older.x + t * vx;

        const double py =
          older.y + t * vy;

        const double d =
          std::hypot(
            own_s1x_steering.x - px,
            own_s1x_steering.y - py);

        if (d < best_distance_s1j) {
          best_distance_s1j = d;
          best_s_s1j = candidate_s;
        }
      }

      // S1M: use the existing monotonic S1J projection and existing
      // 0.32 m arc-length lookahead. No second trajectory or global
      // nearest-point search is introduced.
      const double s1m_base_s =
        std::max(follower_owned_cursor_s_s1j_, best_s_s1j);
      const double s1m_target_s =
        std::min(owned_total_s_s1j, s1m_base_s + kS1JLookaheadM);
      const auto s1m_target_pose = owned_pose_at_s_s1j(s1m_target_s);

      if (s1m_target_pose) {
        const double dx_s1m =
          s1m_target_pose->x - own_s1x_steering.x;
        const double dy_s1m =
          s1m_target_pose->y - own_s1x_steering.y;
        const double c_s1m = std::cos(own_s1x_steering.yaw);
        const double s_s1m = std::sin(own_s1x_steering.yaw);
        const double x_robot_s1m = c_s1m * dx_s1m + s_s1m * dy_s1m;
        const double y_robot_s1m = -s_s1m * dx_s1m + c_s1m * dy_s1m;
        const double ld2_s1m =
          x_robot_s1m * x_robot_s1m + y_robot_s1m * y_robot_s1m;
        const double ld_s1m = std::sqrt(ld2_s1m);

        if (ld_s1m >= 0.05) {
          constexpr double kS1MMaxPPCurvaturePerM = 4.0;
          s1m_owned_pp_kappa = clamp(
            2.0 * y_robot_s1m / std::max(1e-6, ld2_s1m),
            -kS1MMaxPPCurvaturePerM,
            kS1MMaxPPCurvaturePerM);
          s1m_owned_pp_lookahead_m = ld_s1m;
          s1m_owned_pp_alpha = wrap(std::atan2(y_robot_s1m, x_robot_s1m));
          s1m_owned_pp_target_y_robot = y_robot_s1m;
          s1m_owned_path_error_m =
            std::isfinite(best_distance_s1j) ? best_distance_s1j : 0.0;
          s1m_owned_pp_available = true;
        }
      }

      follower_owned_cursor_s_s1j_ =
        std::max(
          follower_owned_cursor_s_s1j_,
          best_s_s1j);

      follower_owned_cursor_s_s1j_ =
        std::min(
          follower_owned_cursor_s_s1j_,
          owned_total_s_s1j);


      // ------------------------------------------------------------
      // Smooth path window:
      //
      //               ahead
      //                 *
      //              .'
      //           .'
      // robot -> * center
      //        .'
      //      * behind
      //
      // We do NOT use tiny adjacent raw odometry segments directly.
      // ------------------------------------------------------------

      const double center_s_s1j =
        follower_owned_cursor_s_s1j_;

      const double behind_s_s1j =
        std::max(
          0.0,
          center_s_s1j - kS1JLookbackM);

      const double middle_s_s1j =
        std::min(
          owned_total_s_s1j,
          center_s_s1j +
            0.5 * kS1JLookaheadM);

      const double ahead_s_s1j =
        std::min(
          owned_total_s_s1j,
          center_s_s1j +
            kS1JLookaheadM);

      const auto behind_s1j =
        owned_pose_at_s_s1j(
          behind_s_s1j);

      const auto center_s1j =
        owned_pose_at_s_s1j(
          center_s_s1j);

      const auto middle_s1j =
        owned_pose_at_s_s1j(
          middle_s_s1j);

      const auto ahead_s1j =
        owned_pose_at_s_s1j(
          ahead_s_s1j);


      if (
        behind_s1j &&
        center_s1j &&
        middle_s1j &&
        ahead_s1j)
      {
        // Smoothed local tangent through a broad position chord.
        double smooth_path_yaw_s1j =
          center_s1j->yaw;

        const double chord_dx_s1j =
          ahead_s1j->x -
          behind_s1j->x;

        const double chord_dy_s1j =
          ahead_s1j->y -
          behind_s1j->y;

        if (
          std::hypot(
            chord_dx_s1j,
            chord_dy_s1j) >= 0.05)
        {
          smooth_path_yaw_s1j =
            std::atan2(
              chord_dy_s1j,
              chord_dx_s1j);
        }


        // Cross-track error is measured to our own persistent cursor.
        const double path_dx_s1j =
          center_s1j->x - own_map.x;

        const double path_dy_s1j =
          center_s1j->y - own_map.y;

        const double path_c_s1j =
          std::cos(smooth_path_yaw_s1j);

        const double path_s_s1j =
          std::sin(smooth_path_yaw_s1j);

        const double owned_lat_raw_s1j =
          -path_s_s1j * path_dx_s1j +
          path_c_s1j * path_dy_s1j;


        // Forward lookahead heading:
        //
        // Unlike S1I, we do not only look at the tangent underneath the
        // robot. The follower sees the next part of ITS path before the
        // turn physically arrives under the axle.
        double desired_heading_s1j =
          smooth_path_yaw_s1j;

        const double look_dx_s1j =
          ahead_s1j->x - own_map.x;

        const double look_dy_s1j =
          ahead_s1j->y - own_map.y;

        if (
          std::hypot(
            look_dx_s1j,
            look_dy_s1j) >= 0.08)
        {
          desired_heading_s1j =
            std::atan2(
              look_dy_s1j,
              look_dx_s1j);
        }

        const double owned_yaw_raw_s1j =
          wrap(
            desired_heading_s1j -
            own_map.yaw);

        const double owned_lat_s1j =
          std::abs(owned_lat_raw_s1j) <=
            position_deadband_m_ ?
          0.0 :
          owned_lat_raw_s1j;

        const double owned_yaw_s1j =
          std::abs(owned_yaw_raw_s1j) <=
            yaw_deadband_rad_ ?
          0.0 :
          owned_yaw_raw_s1j;


        steering_lateral_correction_s1j =
          clamp(
            k_lat * owned_lat_s1j,
            -lateral_cap,
            lateral_cap);

        steering_yaw_correction_s1j =
          clamp(
            k_yaw * owned_yaw_s1j,
            -yaw_cap,
            yaw_cap);

        steering_heading_error_s1j =
          owned_yaw_raw_s1j;


        // ----------------------------------------------------------
        // Smoothed curvature over the broad owned-path window.
        // No tiny yaw-only odometry segments are used.
        // ----------------------------------------------------------

        const double h1_dx_s1j =
          middle_s1j->x -
          behind_s1j->x;

        const double h1_dy_s1j =
          middle_s1j->y -
          behind_s1j->y;

        const double h2_dx_s1j =
          ahead_s1j->x -
          middle_s1j->x;

        const double h2_dy_s1j =
          ahead_s1j->y -
          middle_s1j->y;

        const double h1_len_s1j =
          std::hypot(
            h1_dx_s1j,
            h1_dy_s1j);

        const double h2_len_s1j =
          std::hypot(
            h2_dx_s1j,
            h2_dy_s1j);

        double smooth_curvature_s1j = 0.0;

        if (
          h1_len_s1j >= 0.04 &&
          h2_len_s1j >= 0.04)
        {
          const double h1_yaw_s1j =
            std::atan2(
              h1_dy_s1j,
              h1_dx_s1j);

          const double h2_yaw_s1j =
            std::atan2(
              h2_dy_s1j,
              h2_dx_s1j);

          const double curvature_ds_s1j =
            std::max(
              0.12,
              0.5 *
              (h1_len_s1j +
               h2_len_s1j));

          smooth_curvature_s1j =
            wrap(
              h2_yaw_s1j -
              h1_yaw_s1j) /
            curvature_ds_s1j;
        }

        local_curvature =
          clamp(
            smooth_curvature_s1j,
            -hybrid_curvature_limit_per_m_,
            hybrid_curvature_limit_per_m_);

        ff_angular =
          clamp(
            hybrid_curvature_feedforward_gain_ *
            ff_linear *
            local_curvature,
            -wmax_,
            wmax_);


        const double canonical_slot_s_s1j =
          std::max(
            0.0,
            owned_total_s_s1j -
              hybrid_reference_back_m_);


        RCLCPP_INFO_THROTTLE(
          node_->get_logger(),
          *node_->get_clock(),
          1000,
          "OMOKAI S1J TRUE OWNED TRAJECTORY | "
          "robot=%s | cursor_s=%.3f | slot_s=%.3f | "
          "total_s=%.3f | cursor_minus_slot=%.3f | "
          "path_lat=%.3f | lookahead_yaw_err=%.3f | "
          "smooth_curvature=%.3f/m | samples=%zu | "
          "cursor_policy=MONOTONIC | "
          "STEERING=OWNED_PATH | SPACING=FORMATION_SPEED_ONLY",
          robot_id_.c_str(),
          follower_owned_cursor_s_s1j_,
          canonical_slot_s_s1j,
          owned_total_s_s1j,
          follower_owned_cursor_s_s1j_ -
            canonical_slot_s_s1j,
          owned_lat_s1j,
          owned_yaw_s1j,
          local_curvature,
          follower_owned_path_s1j_.size());
      }
    }
  }

  const double approach_yaw_correction = clamp(
    0.90 * acquire_heading_error, -0.22, 0.22);
  const double normal_correction_cap = catchup ? 0.30 : 0.22;
  const double normal_angular_correction = clamp(
    steering_lateral_correction_s1j +
    steering_yaw_correction_s1j,
    -normal_correction_cap, normal_correction_cap);
  const double acquire_angular_correction = clamp(
    approach_yaw_correction + 0.25 * lateral_correction,
    -0.22, 0.22);

  // Moving-terminal correction is deliberately SMALL. Robot 1's live angular
  // rate is the dominant term; this correction only preserves enough steering
  // freedom for R2/R3 to finish their maintained slots while converging to the
  // same live Robot-1 yaw.
  const double moving_terminal_live_yaw_correction_v1_17 = clamp(
    0.45 * live_r1_yaw_error_v1_17, -0.10, 0.10);
  const double moving_terminal_slot_correction_v1_17 = clamp(
    lateral_correction +
    0.35 * yaw_correction_raw +
    moving_terminal_live_yaw_correction_v1_17,
    -0.16,
    0.16);

  const double angular_correction = moving_terminal_sync_v1_17 ?
    moving_terminal_slot_correction_v1_17 :
    ((1.0 - acquire_blend) * normal_angular_correction +
    acquire_blend * acquire_angular_correction);
  const double yaw_priority_scale = 1.0;  // retained diagnostic field
  const double yaw_correction =
    (1.0 - acquire_blend) * steering_yaw_correction_s1j +
    acquire_blend * approach_yaw_correction;

  const double mode_vmax = catchup ? catchup_vmax_ : track_vmax_;
  double effective_vmax = mode_vmax * speed_limit_scale_ * manager_speed_scale;
  if (speed_limit_absolute_ > 0.0) {
    effective_vmax = std::min(effective_vmax, speed_limit_absolute_);
  }
  effective_vmax = std::max(0.0, effective_vmax);
  linear = clamp(linear, 0.0, effective_vmax);

  // ================================================================
  // OMOKAI_STAGE2K_P1_CONTINUOUS_MOVING_SLOT
  // ================================================================
  //
  // ROLE-BASED ONLY:
  //
  //   logical F1 predecessor = selected Leader
  //   logical F2 predecessor = logical F1
  //
  // The common steering geometry remains the communicated selected-leader
  // path. This block only makes spacing/order speed control usable while a
  // follower is still physically away from that path.
  //
  // There is NO merge state and NO robot-ID special case.
  //
  // When far off the path:
  //
  //   speed reference =
  //       logical predecessor measured velocity
  //       + pair-spacing proportional correction
  //       + relative-velocity damping
  //
  // As lateral error approaches zero the extra moving-slot authority fades
  // continuously and the exact canonical longitudinal controller resumes.
  //
  // For F2, the normal trail-order guard is NOT deleted. While F2 is far
  // sideways, finite-trail ordering is blended with real physical pair
  // separation so F2 can steer toward its moving slot without being falsely
  // frozen by endpoint projection.
  // ================================================================

  const Pose2D moving_slot_predecessor_map =
    ordering_enabled ?
    odomPoseToMapLocked(
      *ordering_predecessor_odom_pose_,
      *ordering_predecessor_map_odom_anchor_) :
    live_r1_map_v1_17;

  const double moving_slot_predecessor_v =
    std::max(
      0.0,
      ordering_enabled ?
      ordering_predecessor_linear_ :
      predecessor_linear_);

  const double moving_slot_pair_spacing =
    ordering_enabled ?
    ordering_spacing_m_ :
    desired_spacing_m_;

  const double moving_slot_pair_distance =
    std::hypot(
      moving_slot_predecessor_map.x - own_map.x,
      moving_slot_predecessor_map.y - own_map.y);

  // 0 below 10 cm cross-track error.
  // 1 from 45 cm and farther.
  //
  // This is a geometric blend, NOT a mode/state.
  const double moving_slot_blend_x =
    clamp(
      (lateral_abs - 0.10) /
      (0.45 - 0.10),
      0.0,
      1.0);

  const double moving_slot_blend =
    moving_slot_blend_x *
    moving_slot_blend_x *
    (3.0 - 2.0 * moving_slot_blend_x);

  const double moving_slot_pair_error =
    moving_slot_pair_distance -
    moving_slot_pair_spacing;

  const double moving_slot_relative_v_error =
    moving_slot_predecessor_v -
    std::max(0.0, own_linear_);

  // Continuous predecessor-based speed target.
  //
  // Kp controls distance recovery.
  // Kd damps closing velocity.
  double moving_slot_target_v =
    moving_slot_predecessor_v +
    0.45 * moving_slot_pair_error +
    0.20 * moving_slot_relative_v_error;

  // Never allow a large speed advantage over the logical predecessor.
  const double moving_slot_closure_cap =
    std::min(
      effective_vmax,
      moving_slot_predecessor_v + 0.16);

  moving_slot_target_v =
    clamp(
      moving_slot_target_v,
      0.0,
      moving_slot_closure_cap);

  // Real pairwise collision/order safety.
  //
  // <= 0.34 m : no extra moving-slot forward permission
  // >= 0.50 m : full physical-spacing permission
  const double moving_slot_physical_x =
    clamp(
      (moving_slot_pair_distance - 0.34) /
      (0.50 - 0.34),
      0.0,
      1.0);

  const double moving_slot_physical_guard =
    moving_slot_physical_x *
    moving_slot_physical_x *
    (3.0 - 2.0 * moving_slot_physical_x);

  double moving_slot_effective_order_guard = 1.0;

  double own_back = -1.0;
  double ordering_gap = -1.0;

  if (ordering_enabled && ordering_back >= 0.0) {
    const auto projected_own =
      trailBackDistanceForMapPoseLocked(own_map);

    if (projected_own) {
      own_back = *projected_own;
      ordering_gap = own_back - ordering_back;

      double canonical_trail_order_guard = 1.0;

      if (ordering_gap < hybrid_ordering_soft_gap_m_) {
        canonical_trail_order_guard = 0.0;

        if (ordering_gap > hybrid_ordering_hard_gap_m_) {
          const double x =
            clamp(
              (ordering_gap - hybrid_ordering_hard_gap_m_) /
              std::max(
                1e-6,
                hybrid_ordering_soft_gap_m_ -
                hybrid_ordering_hard_gap_m_),
              0.0,
              1.0);

          canonical_trail_order_guard =
            x * x * (3.0 - 2.0 * x);
        }
      }

      // Far sideways:
      //   use actual pair separation progressively more.
      //
      // Near/on trail:
      //   return continuously to canonical trail ordering.
      moving_slot_effective_order_guard =
        (1.0 - moving_slot_blend) *
          canonical_trail_order_guard +
        moving_slot_blend *
          moving_slot_physical_guard;

      linear *= moving_slot_effective_order_guard;
    }
  }

  const double speed_heading_error =
    (1.0 - acquire_blend) *
      std::abs(steering_heading_error_s1j) +
    acquire_blend *
      std::abs(acquire_heading_error);
  linear *= headingSpeedScale(speed_heading_error);
  linear = clamp(linear, 0.0, effective_vmax);

  // OMOKAI_F2_CANONICAL_R1_TRAIL_HYBRID_V1_6_POST_HEADING_ACQUIRE_DRIVE
  //
  // V1.5 applied its startup drive floor BEFORE headingSpeedScale(). With the
  // normal minimum heading scale of 0.25, a requested 0.26 m/s floor could be
  // cut back to about 0.065 m/s -- exactly the crawl still visible in the
  // runtime video. V1.6 applies the startup floor after heading attenuation.
  //
  // The floor remains startup-only, is softened if the follower is too far
  // longitudinally ahead, and is re-checked by the existing R3 ordering gap
  // after the floor is applied.
  if (startup_acquire_window && acquire_blend > 0.0) {
    const double longitudinal_guard =
      clamp((e_long_raw + 0.35) / 0.25, 0.0, 1.0);
    const double heading_guard =
      clamp(1.0 - 0.30 * std::abs(acquire_heading_error) / 1.20, 0.70, 1.0);

    // OMOKAI_F2_V1_17_4_S1A_STARTUP_CROSS_DRIVE
    //
    // Preserve the exact V1.17.4 trail target and approach heading.
    //
    // The original V1.6 startup floor can become exactly zero whenever the
    // follower is longitudinally ahead of its temporary trail slot. During
    // the large initial lateral miss this can leave a correctly-oriented
    // follower almost stationary even though it still needs to cross toward
    // the canonical R1 trail.
    //
    // Keep the original longitudinal floor as the primary term. Add only a
    // bounded startup-only CROSSING allowance while:
    //   * lateral miss is still large,
    //   * the V1.17.4 approach heading is actually active,
    //   * the follower is not excessively ahead.
    //
    // This changes only translational convergence speed. It does NOT change:
    //   * R1 trail geometry,
    //   * R2/R3 slot definition,
    //   * approach_offset,
    //   * steering authority,
    //   * post-startup TRACK,
    //   * terminal behaviour.

    const double normal_acquire_floor =
      (0.20 + 0.12 * acquire_blend) *
      longitudinal_guard *
      heading_guard;

    const double lateral_cross_blend =
      clamp((lateral_abs - 0.18) / 0.42, 0.0, 1.0);

    const double approach_cross_blend =
      clamp(std::abs(approach_offset) / 0.40, 0.0, 1.0);

    // Full crossing permission near the normal large startup miss.
    // Fade it progressively if the temporary slot reports the follower
    // more than about 0.70 m ahead, and remove it completely by -1.15 m.
    const double ahead_cross_guard =
      clamp((e_long_raw + 1.15) / 0.45, 0.0, 1.0);

    const double lateral_cross_floor =
      0.16 *
      acquire_blend *
      lateral_cross_blend *
      approach_cross_blend *
      ahead_cross_guard *
      heading_guard;

    const double acquire_floor =
      std::max(normal_acquire_floor, lateral_cross_floor);

    linear = std::max(
      linear,
      std::min(acquire_floor, effective_vmax));

    // Never let the new floor defeat Robot 3's actual-R2 ordering rule.
    if (ordering_enabled && ordering_back >= 0.0 && own_back >= 0.0) {
      ordering_gap = own_back - ordering_back;
      if (ordering_gap < hybrid_ordering_soft_gap_m_) {
        double guard = 0.0;
        if (ordering_gap > hybrid_ordering_hard_gap_m_) {
          const double x = clamp(
            (ordering_gap - hybrid_ordering_hard_gap_m_) /
            std::max(1e-6, hybrid_ordering_soft_gap_m_ - hybrid_ordering_hard_gap_m_),
            0.0, 1.0);
          guard = x * x * (3.0 - 2.0 * x);
        }
        linear *= guard;
      }
    }
  }

  // ================================================================
  // OMOKAI_F2_V1_17_4_S1G_NEAR_TRAIL_TANGENT_SPEED_GUARD
  // ================================================================
  //
  // Do not let forward progress outrun the remaining heading
  // convergence immediately before trail entry.
  //
  // This is deliberately continuous:
  //   * no stop
  //   * no hold
  //   * no rotate-in-place
  //   * maximum reduction = 35 percent of current effective_vmax
  //
  // It is startup-acquire only.

  if (startup_acquire_window) {
    const double s1g_near_trail = 1.0 - clamp(
      (lateral_abs - 0.18) / (0.42 - 0.18),
      0.0,
      1.0);

    const double s1g_heading_need = clamp(
      (std::abs(acquire_heading_error) - 0.10) /
      (0.28 - 0.10),
      0.0,
      1.0);

    const double s1g_tangent_guard =
      s1g_near_trail *
      s1g_heading_need;

    constexpr double kS1GMaxSpeedReduction = 0.35;

    const double s1g_tangent_speed_cap =
      std::max(
        std::min(0.18, effective_vmax),
        effective_vmax *
        (1.0 - kS1GMaxSpeedReduction * s1g_tangent_guard));

    linear = std::min(
      linear,
      s1g_tangent_speed_cap);
  }

  linear = clamp(linear, 0.0, effective_vmax);

  // ================================================================
  // OMOKAI_F2_S1W_CONTINUOUS_CROSS_TRACK_SPEED_SHAPING
  // ================================================================
  //
  // There is no acquire/merge state here.
  //
  // A follower which is still far from the historical centerline must
  // not race longitudinally beside the leader.
  //
  // This scales only LINEAR speed.
  //
  // Angular steering remains the existing S1M pure-pursuit calculation.
  if (
    follower_owned_path_active_s1j_ &&
    !follower_owned_path_retired_s1j_ &&
    s1m_owned_pp_available)
  {
    const double s1w_path_error =
      std::max(
        0.0,
        s1m_owned_path_error_m);

    const double s1w_error_blend =
      clamp(
        (s1w_path_error - 0.05) / 0.55,
        0.0,
        1.0);

    // path error <= 5 cm  -> scale 1.00
    // path error ~32 cm   -> scale ~0.64
    // path error >= 60 cm -> scale 0.28
    //
    // Never creates a stop/hold stage.
    const double s1w_speed_scale =
      1.0 -
      0.72 * s1w_error_blend;

    linear *= s1w_speed_scale;

    linear = clamp(
      linear,
      0.0,
      effective_vmax);

    RCLCPP_INFO_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      1000,
      "OMOKAI S1W CONTINUOUS COMM TRAIL | "
      "robot=%s | path_error=%.3f | "
      "speed_scale=%.2f | v=%.3f | "
      "STEERING=COMMUNICATED_R1_TRAIL_S1J_S1M | "
      "SPACING_ORDER=LINEAR_SPEED_ONLY | "
      "SPECIAL_MERGE=FALSE",
      robot_id_.c_str(),
      s1w_path_error,
      s1w_speed_scale,
      linear);
  }

  // ================================================================
  // OMOKAI_STAGE2K_P1_MOVING_SLOT_SPEED_OVERLAY
  // ================================================================
  //
  // Existing S1J/S1M already knows:
  //   - our pose/orientation
  //   - selected-leader path
  //   - moving path lookahead
  //
  // This adds only the missing role-based translational behavior:
  // follow the ACTUAL logical predecessor's motion and maintain pair spacing.
  //
  // There is no transition to/from a merge controller. The blend is simply
  // proportional to current cross-track error every control cycle.

  if (
    follower_owned_path_active_s1j_ &&
    !follower_owned_path_retired_s1j_ &&
    s1m_owned_pp_available &&
    moving_slot_blend > 0.0)
  {
    // If the follower needs a large heading change, reduce translation
    // continuously rather than stopping/rotating in place.
    const double moving_slot_heading_scale =
      headingSpeedScale(
        std::abs(s1m_owned_pp_alpha));

    double moving_slot_overlay_v =
      moving_slot_blend *
      moving_slot_target_v *
      moving_slot_heading_scale *
      moving_slot_physical_guard;

    if (ordering_enabled) {
      moving_slot_overlay_v *=
        moving_slot_effective_order_guard;
    }

    // Far off-path, also cap total speed relative to the logical predecessor.
    //
    // As moving_slot_blend -> 0 this cap fades back to effective_vmax,
    // restoring exact normal Stage-2H tracking speed.
    const double moving_slot_dynamic_cap =
      (1.0 - moving_slot_blend) *
        effective_vmax +
      moving_slot_blend *
        moving_slot_closure_cap;

    linear =
      std::max(
        linear,
        moving_slot_overlay_v);

    linear =
      std::min(
        linear,
        moving_slot_dynamic_cap);

    linear =
      clamp(
        linear,
        0.0,
        effective_vmax);

    RCLCPP_INFO_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      1000,
      "OMOKAI STAGE2K CONTINUOUS MOVING SLOT | "
      "robot=%s | role=%s | "
      "pair_distance=%.3f | pair_spacing=%.3f | "
      "predecessor_v=%.3f | own_v=%.3f | "
      "pair_error=%.3f | e_lat=%.3f | "
      "blend=%.2f | target_v=%.3f | overlay_v=%.3f | "
      "physical_guard=%.2f | order_guard=%.2f | "
      "v=%.3f | "
      "PATH=SELECTED_LEADER_COMMUNICATED_TRAIL | "
      "SPACING=LOGICAL_PREDECESSOR | "
      "MERGE_STATE=FALSE",
      robot_id_.c_str(),
      ordering_enabled ? "F2" : "F1",
      moving_slot_pair_distance,
      moving_slot_pair_spacing,
      moving_slot_predecessor_v,
      own_linear_,
      moving_slot_pair_error,
      e_lat_raw,
      moving_slot_blend,
      moving_slot_target_v,
      moving_slot_overlay_v,
      moving_slot_physical_guard,
      moving_slot_effective_order_guard,
      linear);
  }

  const double normal_active_wmax = catchup ? catchup_wmax_ : wmax_;
  double angular = 0.0;

  if (moving_terminal_sync_v1_17) {
    // Do not delay Robot-1's natural terminal turn with the normal follower
    // angular slew. Robot 1's measured rate is already smooth from its normal
    // Nav2/smoother chain. The only differential term is the bounded slot/yaw
    // correction above. Never impose a formation cap BELOW Robot-1's live rate.
    const double moving_active_wmax_v1_17 = std::max(
      normal_active_wmax,
      std::abs(predecessor_angular_) + 0.16);
    const double requested_angular_v1_17 =
      predecessor_angular_ + angular_correction;
    angular = clamp(
      requested_angular_v1_17,
      -moving_active_wmax_v1_17,
      moving_active_wmax_v1_17);
    last_angular_ref_ = angular;
    last_control_wall_ = now;
    have_control_wall_ = true;
  } else {
    const bool s1m_owned_closed_loop =
      follower_owned_path_active_s1j_ &&
      !follower_owned_path_retired_s1j_ &&
      s1m_owned_pp_available;

    const double raw_pp_w_s1m = linear * s1m_owned_pp_kappa;
    const double requested_angular = clamp(
      s1m_owned_closed_loop ?
        raw_pp_w_s1m :
        (ff_angular + angular_correction),
      -normal_active_wmax,
      normal_active_wmax);

    if (s1m_owned_closed_loop) {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "OMOKAI S1M OWNED TRAIL CLOSED LOOP | "
        "robot=%s | v=%.3f | path_error=%.3f | "
        "lookahead=%.3f | alpha=%.3f | target_y_robot=%.3f | "
        "pp_kappa=%.3f/m | raw_pp_w=%.3f | requested_w=%.3f | "
        "wmax=%.3f | blocked_ff_w=%.3f | blocked_legacy_corr=%.3f | "
        "STEERING_AUTHORITY=S1J_OWNED_TRAIL_PURE_PURSUIT_ONLY | "
        "S1P_SOURCE=ONE_AUTHORITATIVE_LIVE_R1_ACTUAL_TRAIL | "
        "S1X_STEERING_POSE=LIVE_SELECTED_LEADER_ODOM_RELATION | "
        "SPACING_AUTHORITY=LINEAR_SPEED_ONLY",
        robot_id_.c_str(), linear, s1m_owned_path_error_m,
        s1m_owned_pp_lookahead_m, s1m_owned_pp_alpha,
        s1m_owned_pp_target_y_robot, s1m_owned_pp_kappa,
        raw_pp_w_s1m, requested_angular, normal_active_wmax,
        ff_angular, angular_correction);

      if (s1m_owned_path_error_m > 0.20) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "OMOKAI S1M OWNED TRAIL TRACKING DEGRADED | "
          "robot=%s | path_error=%.3f | lookahead=%.3f | "
          "alpha=%.3f | pp_kappa=%.3f/m | "
          "action=DIAGNOSTIC_ONLY_NO_NEW_HARD_STOP",
          robot_id_.c_str(), s1m_owned_path_error_m,
          s1m_owned_pp_lookahead_m, s1m_owned_pp_alpha,
          s1m_owned_pp_kappa);
      }
    } else if (
      follower_owned_path_active_s1j_ &&
      !follower_owned_path_retired_s1j_)
    {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "OMOKAI S1M OWNED TRAIL GEOMETRY UNAVAILABLE | "
        "robot=%s | fallback=EXISTING_S1K_S1J_ANGULAR_COMPOSITION",
        robot_id_.c_str());
    }

    const double max_delta = hybrid_angular_slew_rps2_ * dt;
    last_angular_ref_ = clamp(
      requested_angular,
      last_angular_ref_ - max_delta,
      last_angular_ref_ + max_delta);
    last_control_wall_ = now;
    have_control_wall_ = true;
    angular = clamp(last_angular_ref_, -normal_active_wmax, normal_active_wmax);
  }

  cmd.twist.linear.x = linear;
  cmd.twist.angular.z = angular;

  // OMOKAI_F2_HYBRID_V1_16_PROACTIVE_INDEPENDENT_OBSTACLE_DETOUR
  //
  // V1.13 waited until the follower was essentially stationary for 1.8 s.
  // In the shelf test that was too late: Collision Monitor / contact physics had
  // already reduced Robot 3 to almost zero and the robot was physically trapped.
  //
  // V1.16 observes the same safe downstream evidence earlier. If this controller
  // is requesting useful forward motion, heading demand is modest, trail error is
  // already significant, but measured physical progress remains <= 50% of the
  // requested speed and <= 0.18 m/s for 0.60 s, report a sustained obstacle
  // constraint BEFORE a full stall. The coordinator then gives only that follower
  // to its existing normal NavigateToPose + global planner + MPPI + Collision
  // Monitor. No scan, costmap, Collision Monitor, or Nav2 YAML is bypassed.
  const double obstacle_progress_ratio_v1_16 =
    std::abs(own_linear_) / std::max(0.05, linear);
  const bool obstacle_constrained_now_v1_16 =
    entry_progress >= 0.995 &&
    distance >= 0.35 &&
    linear >= 0.22 &&
    std::abs(angular) <= 0.22 &&
    std::abs(e_yaw) <= 0.35 &&
    std::abs(own_linear_) <= 0.18 &&
    obstacle_progress_ratio_v1_16 <= 0.50;

  if (obstacle_constrained_now_v1_16) {
    if (!obstacle_stall_candidate_v1_13_) {
      obstacle_stall_candidate_v1_13_ = true;
      obstacle_stall_since_v1_13_ = now;
    } else if (
      std::chrono::duration<double>(now - obstacle_stall_since_v1_13_).count() >= 0.60)
    {
      if (!obstacle_stall_active_v1_13_) {
        RCLCPP_WARN(
          node_->get_logger(),
          "OMOKAI HYBRID V1.16 OBSTACLE CONSTRAINT DETECTED | robot=%s | "
          "trail_error=%.3fm | requested_v=%.3fmps | actual_v=%.3fmps | "
          "progress_ratio=%.2f | action=REQUEST_EARLY_NORMAL_NAV2_MPPI_REJOIN | "
          "COLLISION_MONITOR_UNCHANGED=TRUE",
          robot_id_.c_str(), distance, linear, own_linear_,
          obstacle_progress_ratio_v1_16);
      }
      obstacle_stall_active_v1_13_ = true;
    }
  } else {
    obstacle_stall_candidate_v1_13_ = false;
    // Hysteresis: once a constraint has been raised, clear only after useful
    // physical progress returns or the canonical trail error is already small.
    if (std::abs(own_linear_) >= 0.20 || distance <= 0.25) {
      obstacle_stall_active_v1_13_ = false;
    }
  }

  std::string status_mode;
  if (obstacle_stall_active_v1_13_) {
    // Preserve the old hard-stall token as a fallback/diagnostic when physical
    // speed really reaches the V1.13 stationary threshold. Otherwise expose the
    // earlier proactive state so the coordinator can switch to Nav2 sooner.
    status_mode =
      std::abs(own_linear_) <= 0.055 ?
      "HYBRID_OBSTACLE_STALL" : "HYBRID_OBSTACLE_CONSTRAINED";
  } else if (entry_progress < 0.995) {
    status_mode = "HYBRID_ACQUIRE";
  } else {
    status_mode = catchup ? "HYBRID_CATCHUP" : "HYBRID_TRACK";
  }
  publishPairwiseStatusLocked(distance, e_long, e_lat, status_mode);

  if (!have_control_log_ ||
    std::chrono::duration<double>(now - last_control_log_).count() >= 1.0)
  {
    last_control_log_ = now;
    have_control_log_ = true;
    const double ratio = predecessor_linear_ > 0.02 ? own_linear_ / predecessor_linear_ : 0.0;
    RCLCPP_INFO(
      node_->get_logger(),
      "OMOKAI CANONICAL R1 TRAIL HYBRID CONTROL | robot=%s | mode=%s | "
      "slot_back_target=%.3f | slot_back_applied=%.3f | ordering_back=%.3f | "
      "own_back=%.3f | ordering_gap=%.3f | trail_error=%.3f | "
      "e_long=%.3f | e_lat=%.3f | e_yaw=%.3f | entry_progress=%.2f | "
      "entry_distance_progress=%.2f | entry_time_progress=%.2f | acquire_blend=%.2f | approach_offset=%.3f | "
      "curvature=%.3f/m | ff=R1_ACTUAL_LINEAR+TERMINAL_OR_LOCAL_CURVATURE:%.3fmps/%.3frps | "
      "actual_r1_v=%.3f | actual_r1_w=%.3f | actual_own_v=%.3f | motion_ratio=%.2f | "
      "pace_scale=%.2f | v=%.3f | w=%.3f | vmax=%.3f | "
      "lat_corr=%.3f | yaw_corr=%.3f | live_r1_yaw_err=%.3f | terminal_corr=%.3f | "
      "moving_terminal_sync=%s | yaw_priority=%.2f | "
      "point_chase=FALSE | predictive=FALSE | handoff=FALSE",
      robot_id_.c_str(), status_mode.c_str(),
      target_back, hybrid_reference_back_m_, ordering_back,
      own_back, ordering_gap, distance,
      e_long, e_lat, e_yaw, entry_progress,
      entry_distance_progress, entry_time_progress, acquire_blend, approach_offset,
      local_curvature, ff_linear, ff_angular,
      predecessor_linear_, predecessor_angular_, own_linear_, ratio,
      manager_speed_scale, linear, angular, effective_vmax,
      lateral_correction, yaw_correction, live_r1_yaw_error_v1_17,
      moving_terminal_sync_v1_17 ? moving_terminal_slot_correction_v1_17 : 0.0,
      moving_terminal_sync_v1_17 ? "TRUE" : "FALSE",
      yaw_priority_scale);
  }

  return cmd;
}

std::optional<FormationController::Pose2D>
FormationController::currentOwnMapOdomLocked()
{
  if (!tf_) {
    return std::nullopt;
  }
  try {
    const auto own_tf =
      tf_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
    return Pose2D{
      own_tf.transform.translation.x,
      own_tf.transform.translation.y,
      yawFromQuaternion(own_tf.transform.rotation)};
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

void FormationController::publishPairwiseStatusLocked(
  double error, double e_long, double e_lat, const std::string & mode)
{
  if (!pairwise_status_pub_) {
    return;
  }
  geometry_msgs::msg::Vector3Stamped status;
  status.header.stamp = node_->now();
  status.header.frame_id = mode;
  status.vector.x = error;
  status.vector.y = e_long;
  status.vector.z = e_lat;
  pairwise_status_pub_->publish(status);
}

double FormationController::headingSpeedScale(double abs_heading) const
{
  if (abs_heading <= heading_full_speed_rad_) {
    return 1.0;
  }
  if (abs_heading >= heading_min_speed_rad_) {
    return heading_min_speed_scale_;
  }
  const double x =
    (abs_heading - heading_full_speed_rad_) /
    std::max(1e-6, heading_min_speed_rad_ - heading_full_speed_rad_);
  const double smooth = x * x * (3.0 - 2.0 * x);
  return 1.0 - smooth * (1.0 - heading_min_speed_scale_);
}

double FormationController::slewAngular(
  double requested, const std::chrono::steady_clock::time_point & now)
{
  double dt = 1.0 / 20.0;
  if (have_control_wall_) {
    dt = clamp(
      std::chrono::duration<double>(now - last_control_wall_).count(),
      1e-3, 0.20);
  }
  const double max_delta = angular_slew_rps2_ * dt;
  last_angular_ref_ = clamp(
    requested,
    last_angular_ref_ - max_delta,
    last_angular_ref_ + max_delta);
  last_control_wall_ = now;
  have_control_wall_ = true;
  return last_angular_ref_;
}

void FormationController::logWaitThrottled(const std::string & reason)
{
  const auto now = std::chrono::steady_clock::now();
  if (!have_wait_log_ ||
    std::chrono::duration<double>(now - last_wait_log_).count() >= 1.0)
  {
    last_wait_log_ = now;
    have_wait_log_ = true;
    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI NAV2 FORMATION V3 INPUT WAIT | robot=%s | reason=%s",
      robot_id_.c_str(), reason.c_str());
  }
}

geometry_msgs::msg::TwistStamped FormationController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped &,
  const geometry_msgs::msg::Twist &,
  nav2_core::GoalChecker *)
{
  const auto now = std::chrono::steady_clock::now();
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = node_->now();
  cmd.header.frame_id = base_frame_;

  std::lock_guard<std::mutex> lock(mutex_);

  if (!active_) {
    return cmd;
  }
  if (!target_ || !have_target_wall_) {
    logWaitThrottled("formation_heartbeat_missing");
    return cmd;
  }
  if (std::chrono::duration<double>(now - target_wall_).count() > target_timeout_sec_) {
    logWaitThrottled("formation_heartbeat_stale");
    return cmd;
  }
  if (!own_odom_pose_ || !have_odom_wall_) {
    logWaitThrottled("own_odom_missing");
    return cmd;
  }
  if (std::chrono::duration<double>(now - own_odom_wall_).count() > odom_timeout_sec_) {
    logWaitThrottled("own_odom_stale");
    return cmd;
  }
  if (!predecessor_odom_pose_ || !have_predecessor_odom_wall_) {
    logWaitThrottled("predecessor_odom_missing");
    return cmd;
  }
  if (std::chrono::duration<double>(now - predecessor_odom_wall_).count() > odom_timeout_sec_) {
    logWaitThrottled("predecessor_odom_stale");
    return cmd;
  }

  if ((!own_map_odom_anchor_ || !predecessor_map_odom_anchor_) &&
    !captureAnchorsLocked())
  {
    logWaitThrottled("pairwise_map_odom_anchors_unavailable");
    return cmd;
  }

  if (!updatePredecessorTrailLocked()) {
    logWaitThrottled("predecessor_trail_unavailable");
    return cmd;
  }

  // Hybrid V1.12: normal V1.6 ACQUIRE/CATCHUP/TRACK remains unchanged.
  // Only a fresh coordinator authorization enables yaw-only terminal behavior.
  // During this mode the follower's commanded linear velocity is EXACTLY ZERO:
  // it rotates at the physical trail position where it stopped. The coordinator
  // keeps the target position frozen and updates only target yaw from LIVE R1 yaw.
  if (canonical_r1_hybrid_enabled_) {
    constexpr double kHybridTerminalYawOnlyTimeoutSec = 1.00;
    const bool hybrid_terminal_align_fresh =
      have_hybrid_terminal_align_wall_ &&
      std::chrono::duration<double>(now - hybrid_terminal_align_wall_).count() <=
        kHybridTerminalYawOnlyTimeoutSec;
    const bool hybrid_terminal_align_authorized =
      hybrid_terminal_align_fresh && hybrid_terminal_align_;

    if (!hybrid_terminal_align_authorized) {
      return computeCanonicalHybridLocked(now);
    }

    const bool hybrid_terminal_target_fresh =
      target_.has_value() && have_target_wall_ &&
      std::chrono::duration<double>(now - target_wall_).count() <= target_timeout_sec_;
    if (!hybrid_terminal_target_fresh) {
      // Fail back to the proven V1.6 trail controller if coordinator heartbeat
      // or the final-goal-yaw target disappears.
      return computeCanonicalHybridLocked(now);
    }

    const auto live_anchor_v1_12 = currentOwnMapOdomLocked();
    if (!live_anchor_v1_12) {
      logWaitThrottled("v1_12_yaw_only_live_map_odom_unavailable");
      return cmd;
    }

    const auto & own_v1_12 = *own_odom_pose_;
    const Pose2D own_map_v1_12 = odomPoseToMapLocked(
      own_v1_12, *live_anchor_v1_12);
    const double target_yaw_v1_12 =
      yawFromQuaternion(target_->pose.orientation);
    const double yaw_error_v1_12 =
      wrap(target_yaw_v1_12 - own_map_v1_12.yaw);

    if (mode_ != Mode::FINAL_SLOT) {
      mode_ = Mode::FINAL_SLOT;
      last_angular_ref_ = 0.0;
      have_control_wall_ = false;
      have_predecessor_stop_since_ = false;
      RCLCPP_WARN(
        node_->get_logger(),
        "OMOKAI HYBRID V1.12 TERMINAL YAW-ONLY ENTER | robot=%s | "
        "position=FROZEN_ACTUAL_TRAIL_STOP | linear_command=ZERO | "
        "yaw_source=R1_FINAL_GOAL_YAW | control=FOLLOWER_OWN_FEEDBACK | final_wmax=%.3f",
        robot_id_.c_str(), final_max_angular_rps_);
    }

    // OMOKAI_F2_V1_17_4_S1Q_INDEPENDENT_FINAL_GOAL_YAW
    //
    // S1E still owns terminal POSITION:
    //   - follower translation is exactly ZERO
    //   - follower remains at its frozen historical-trail stop
    //
    // S1Q owns terminal YAW:
    //   - target_->pose.orientation is the original R1 FINAL GOAL yaw
    //   - R2 and R3 each close their OWN yaw error independently
    //   - no predecessor_angular_ / live-R1 angular mirroring
    //   - existing final_yaw_gain_, final_max_angular_rps_ and angular slew
    //     remain the only formation-layer yaw controller/limits
    //
    // This is intentionally feedback control, not copied leader motion.
    constexpr double kS1QFinalYawToleranceRad = 0.05;

    // OMOKAI_F2_V1_17_4_S1R_FAST_FINAL_GOAL_YAW
    //
    // S1Q's architecture is unchanged. Only terminal yaw dynamics are tuned.
    // The old 0.22-rad/s formation final cap was far below Robot 1's normal
    // Nav2 terminal turn (~0.45-0.65 rad/s in the proven runs), so followers
    // could remain rotating long after R1 had settled.
    //
    // 0.60 rad/s is already inside the follower controller's proven normal
    // angular operating envelope. slewAngular() remains active.
    constexpr double kS1RFinalYawGain = 1.20;
    constexpr double kS1RFinalMaxAngularRps = 0.60;

    const bool s1q_goal_yaw_settled =
      std::abs(yaw_error_v1_12) <=
      kS1QFinalYawToleranceRad;

    double requested_angular_s1q = 0.0;
    if (!s1q_goal_yaw_settled) {
      requested_angular_s1q = clamp(
        kS1RFinalYawGain * yaw_error_v1_12,
        -kS1RFinalMaxAngularRps,
        kS1RFinalMaxAngularRps);
    }

    const double angular_v1_15 = clamp(
      slewAngular(requested_angular_s1q, now),
      -kS1RFinalMaxAngularRps,
      kS1RFinalMaxAngularRps);

    const char * terminal_phase_v1_15 =
      s1q_goal_yaw_settled ?
      "OWN_GOAL_YAW_SETTLED" :
      "OWN_GOAL_YAW_TRACKING";

    // CRITICAL V1.12/V1.15 CONTRACT: no terminal translation at all.
    cmd.twist.linear.x = 0.0;
    cmd.twist.angular.z = angular_v1_15;

    publishPairwiseStatusLocked(
      std::abs(yaw_error_v1_12),
      0.0,
      0.0,
      "HYBRID_TERMINAL_YAW_ONLY");

    if (!have_control_log_ ||
      std::chrono::duration<double>(now - last_control_log_).count() >= 1.0)
    {
      last_control_log_ = now;
      have_control_log_ = true;
      RCLCPP_INFO(
        node_->get_logger(),
        "OMOKAI S1Q INDEPENDENT FINAL GOAL YAW | robot=%s | "
        "mode=HYBRID_TERMINAL_YAW_ONLY | phase=%s | yaw_error=%.3f | "
        "actual_own_v=%.3f | goal_yaw=%.3f | own_yaw=%.3f | "
        "v=0.000 | w=%.3f | "
        "target_role=FROZEN_TRAIL_POSITION_R1_FINAL_GOAL_YAW | "
        "linear_command=ZERO | "
        "YAW_AUTHORITY=FOLLOWER_OWN_FEEDBACK | "
        "LIVE_R1_ANGULAR_MIRROR=FALSE | "
        "S1R_FAST_FINAL_YAW=TRUE | yaw_gain=1.20 | yaw_wmax=0.60 | "
        "S1E_TERMINAL_PHASE_LOCK=TRUE",
        robot_id_.c_str(), terminal_phase_v1_15, yaw_error_v1_12, own_linear_,
        target_yaw_v1_12, own_map_v1_12.yaw, angular_v1_15);
    }
    return cmd;
  }

  // FINAL_SLOT is intentionally not eligible at startup. The predecessor must
  // have travelled first, then stop while the coordinator target also becomes stable.
  const bool predecessor_still =
    std::abs(predecessor_linear_) <= 0.020 &&
    std::abs(predecessor_angular_) <= 0.080;
  const bool predecessor_restarted =
    std::abs(predecessor_linear_) >= 0.050 ||
    std::abs(predecessor_angular_) >= 0.180;

  if (predecessor_still) {
    if (!have_predecessor_stop_since_) {
      predecessor_stop_since_ = now;
      have_predecessor_stop_since_ = true;
    }
  } else {
    have_predecessor_stop_since_ = false;
  }

  const bool target_stable =
    have_target_last_change_wall_ &&
    std::chrono::duration<double>(now - target_last_change_wall_).count() >=
      final_target_stable_sec_;
  const bool predecessor_stable_stop =
    have_predecessor_stop_since_ &&
    std::chrono::duration<double>(now - predecessor_stop_since_).count() >=
      final_predecessor_stop_sec_;

  const bool predictive_entry_active =
    predictive_entry_manager_enabled_ &&
    have_entry_command_wall_ &&
    std::chrono::duration<double>(now - entry_command_wall_).count() <=
      entry_manager_timeout_sec_ &&
    (entry_command_state_ == "RESET" ||
     entry_command_state_ == "STAGED" ||
     entry_command_state_ == "MERGE");

  const bool leader_terminal_fresh =
    have_leader_terminal_wall_ &&
    std::chrono::duration<double>(now - leader_terminal_wall_).count() <=
      leader_terminal_timeout_sec_;
  const bool final_slot_authorized = leader_terminal_fresh && leader_terminal_;

  if (
    final_slot_enabled_ &&
    final_slot_authorized &&
    !predictive_entry_active &&
    predecessor_has_moved_ &&
    mode_ != Mode::FINAL_SLOT &&
    predecessor_stable_stop &&
    target_stable)
  {
    mode_ = Mode::FINAL_SLOT;
    last_angular_ref_ = 0.0;
    have_control_wall_ = false;
    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI NAV2 FORMATION V3 MODE | robot=%s | ->FINAL_SLOT | "
      "leader_terminal=TRUE | predecessor_stable_stop=TRUE | target_stable=TRUE | "
      "final_target=(%.3f,%.3f)",
      robot_id_.c_str(), target_->pose.position.x, target_->pose.position.y);
  } else if (mode_ == Mode::FINAL_SLOT && predecessor_restarted) {
    mode_ = Mode::TRACK;
    have_predecessor_stop_since_ = false;
    entry_bias_initialized_ = false;
    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI NAV2 FORMATION V3 MODE | robot=%s | FINAL_SLOT->TRACK | "
      "reason=predecessor_restarted",
      robot_id_.c_str());
  }

  if (predictive_entry_active && mode_ == Mode::FINAL_SLOT) {
    mode_ = Mode::TRACK;
    have_predecessor_stop_since_ = false;
    last_angular_ref_ = 0.0;
    have_control_wall_ = false;
    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI V3 RENDEZVOUS ENTRY | robot=%s | "
      "FINAL_SLOT_SUPPRESSED_DURING_ENTRY=TRUE",
      robot_id_.c_str());
  }

  if (mode_ == Mode::FINAL_SLOT) {
    const auto live_anchor = currentOwnMapOdomLocked();
    if (!live_anchor) {
      logWaitThrottled("final_live_map_odom_unavailable");
      return cmd;
    }

    Pose2D target_map{
      target_->pose.position.x,
      target_->pose.position.y,
      yawFromQuaternion(target_->pose.orientation)};

    const double mdx = target_map.x - live_anchor->x;
    const double mdy = target_map.y - live_anchor->y;
    const double ac = std::cos(live_anchor->yaw);
    const double as = std::sin(live_anchor->yaw);
    const Pose2D target_odom{
      ac * mdx + as * mdy,
      -as * mdx + ac * mdy,
      wrap(target_map.yaw - live_anchor->yaw)};

    const auto & own = *own_odom_pose_;
    const double dx = target_odom.x - own.x;
    const double dy = target_odom.y - own.y;
    const double distance = std::hypot(dx, dy);
    const double heading =
      distance > 1e-5 ? std::atan2(dy, dx) : own.yaw;
    const double heading_error = wrap(heading - own.yaw);
    const double yaw_error = wrap(target_odom.yaw - own.yaw);

    double linear = 0.0;
    double requested_angular = 0.0;

    if (distance > final_position_tolerance_m_) {
      linear = clamp(
        final_linear_gain_ * distance,
        0.0,
        final_max_linear_mps_);
      linear *= headingSpeedScale(std::abs(heading_error));
      requested_angular =
        final_heading_gain_ * heading_error +
        0.20 * final_yaw_gain_ * yaw_error;
    } else if (std::abs(yaw_error) > final_yaw_tolerance_rad_) {
      requested_angular = final_yaw_gain_ * yaw_error;
    }

    // V1.8 terminal ordering: Robot 3 still may not close through Robot 2 while
    // both move to the rotated final column. Project the actual R2/R3 positions
    // onto the FINAL leader heading and reuse the proven soft/hard 0.42/0.30 m guard.
    double terminal_ordering_gap = -1.0;
    if (canonical_r1_hybrid_enabled_ && !ordering_predecessor_odom_topic_.empty()) {
      const bool ordering_fresh =
        ordering_predecessor_odom_pose_.has_value() &&
        have_ordering_predecessor_odom_wall_ &&
        ordering_predecessor_map_odom_anchor_.has_value() &&
        std::chrono::duration<double>(now - ordering_predecessor_odom_wall_).count() <=
          odom_timeout_sec_;
      if (!ordering_fresh) {
        // Fail safe: do not let R3 advance if actual R2 ordering cannot be verified.
        linear = 0.0;
      } else {
        const Pose2D ordering_map = odomPoseToMapLocked(
          *ordering_predecessor_odom_pose_, *ordering_predecessor_map_odom_anchor_);
        const Pose2D own_map_live = odomPoseToMapLocked(own, *live_anchor);
        const double axis_c = std::cos(target_map.yaw);
        const double axis_s = std::sin(target_map.yaw);
        terminal_ordering_gap =
          (ordering_map.x - own_map_live.x) * axis_c +
          (ordering_map.y - own_map_live.y) * axis_s;
        if (terminal_ordering_gap < hybrid_ordering_soft_gap_m_) {
          double guard = 0.0;
          if (terminal_ordering_gap > hybrid_ordering_hard_gap_m_) {
            const double x = clamp(
              (terminal_ordering_gap - hybrid_ordering_hard_gap_m_) /
              std::max(1e-6, hybrid_ordering_soft_gap_m_ - hybrid_ordering_hard_gap_m_),
              0.0, 1.0);
            guard = x * x * (3.0 - 2.0 * x);
          }
          linear *= guard;
        }
      }
    }

    requested_angular = clamp(
      requested_angular,
      -final_max_angular_rps_,
      final_max_angular_rps_);
    const double angular = clamp(
      slewAngular(requested_angular, now),
      -final_max_angular_rps_,
      final_max_angular_rps_);

    cmd.twist.linear.x = linear;
    cmd.twist.angular.z = angular;
    const std::string final_status_mode =
      canonical_r1_hybrid_enabled_ ? "HYBRID_TERMINAL_ALIGN" : "FINAL_SLOT";
    publishPairwiseStatusLocked(distance, distance, 0.0, final_status_mode);

    if (!have_control_log_ ||
      std::chrono::duration<double>(now - last_control_log_).count() >= 1.0)
    {
      last_control_log_ = now;
      have_control_log_ = true;
      RCLCPP_INFO(
        node_->get_logger(),
        "OMOKAI NAV2 FORMATION V3 CONTROL | robot=%s | mode=%s | "
        "final_error=%.3fm | final_yaw_error=%.3f | terminal_ordering_gap=%.3f | "
        "actual_own_v=%.3f | v=%.3f | w=%.3f | "
        "target_role=ACTUAL_R1_POSE_YAW_TERMINAL_SLOT | live_map_odom=TRUE | V1_8=TRUE",
        robot_id_.c_str(), final_status_mode.c_str(), distance, yaw_error,
        terminal_ordering_gap, own_linear_, linear, angular);
    }
    return cmd;
  }

  const auto nominal_reference_map = trailReferenceLocked();
  if (!nominal_reference_map) {
    logWaitThrottled("predecessor_reference_unavailable");
    return cmd;
  }

  Pose2D reference_map = *nominal_reference_map;

  const bool entry_manager_fresh =
    predictive_entry_manager_enabled_ &&
    have_entry_command_wall_ &&
    std::chrono::duration<double>(now - entry_command_wall_).count() <=
      entry_manager_timeout_sec_;

  const bool entry_scale_fresh =
    have_entry_speed_scale_wall_ &&
    std::chrono::duration<double>(now - entry_speed_scale_wall_).count() <=
      entry_manager_timeout_sec_;
  const double manager_speed_scale =
    entry_scale_fresh ? clamp(entry_speed_scale_, 0.0, 1.0) : 1.0;

  if (entry_manager_fresh && !entry_captured_ &&
    (entry_command_state_ == "STAGED" || entry_command_state_ == "RESET"))
  {
    publishPairwiseStatusLocked(0.0, 0.0, 0.0, "ENTRY_STAGED");
    if (!have_control_log_ ||
      std::chrono::duration<double>(now - last_control_log_).count() >= 1.0)
    {
      last_control_log_ = now;
      have_control_log_ = true;
      RCLCPP_INFO(
        node_->get_logger(),
        "OMOKAI V3 RENDEZVOUS V2 ENTRY | robot=%s | state=STAGED | "
        "plan_id=%.0f | manager_speed_scale=%.2f | command=HOLD | "
        "continuous_future_point_chase=FALSE",
        robot_id_.c_str(), entry_command_plan_id_, manager_speed_scale);
    }
    return cmd;
  }

  if (entry_manager_fresh && !entry_captured_ && entry_command_state_ == "MERGE") {
    if (!entry_target_ || !have_entry_target_wall_) {
      logWaitThrottled("entry_merge_target_missing");
      return cmd;
    }

    const Pose2D own_map =
      odomPoseToMapLocked(*own_odom_pose_, *own_map_odom_anchor_);
    const Pose2D pred_map =
      odomPoseToMapLocked(*predecessor_odom_pose_, *predecessor_map_odom_anchor_);

    Pose2D target_map{
      entry_target_->pose.position.x,
      entry_target_->pose.position.y,
      yawFromQuaternion(entry_target_->pose.orientation)};
    const Pose2D target_odom = mapPoseToOwnOdomLocked(target_map);
    const auto & own = *own_odom_pose_;

    const double dx = target_odom.x - own.x;
    const double dy = target_odom.y - own.y;
    const double distance = std::hypot(dx, dy);
    const double heading = distance > 1e-5 ? std::atan2(dy, dx) : target_odom.yaw;
    const double heading_error = wrap(heading - own.yaw);
    const double yaw_error = wrap(target_odom.yaw - own.yaw);

    const double pair_distance =
      std::hypot(pred_map.x - own_map.x, pred_map.y - own_map.y);
    const double live_trail_dx = nominal_reference_map->x - own_map.x;
    const double live_trail_dy = nominal_reference_map->y - own_map.y;
    const double live_trail_error = std::hypot(live_trail_dx, live_trail_dy);
    const double live_ct = std::cos(nominal_reference_map->yaw);
    const double live_st = std::sin(nominal_reference_map->yaw);
    const double live_e_long = live_ct * live_trail_dx + live_st * live_trail_dy;
    const double live_e_lat = -live_st * live_trail_dx + live_ct * live_trail_dy;

    double linear = 0.0;
    if (distance > entry_capture_position_m_) {
      double schedule_v = entry_merge_max_linear_mps_;
      if (entry_command_time_remaining_sec_ > 0.20) {
        schedule_v = clamp(distance / entry_command_time_remaining_sec_,
          entry_merge_min_linear_mps_, entry_merge_max_linear_mps_);
      }
      linear = schedule_v * manager_speed_scale;
      linear *= std::max(0.30, headingSpeedScale(std::abs(heading_error)));

      if (pair_distance <= entry_pair_guard_stop_m_) {
        linear = 0.0;
      } else if (pair_distance < entry_pair_guard_release_m_) {
        const double guard = clamp(
          (pair_distance - entry_pair_guard_stop_m_) /
          std::max(1e-6, entry_pair_guard_release_m_ - entry_pair_guard_stop_m_),
          0.0, 1.0);
        linear *= guard;
      }
    }

    const double near_blend = 1.0 - clamp(distance / 0.60, 0.0, 1.0);
    double requested_angular =
      entry_merge_heading_gain_ * heading_error +
      near_blend * entry_merge_yaw_gain_ * yaw_error;
    requested_angular = clamp(requested_angular,
      -entry_merge_max_angular_rps_, entry_merge_max_angular_rps_);
    const double angular = clamp(slewAngular(requested_angular, now),
      -entry_merge_max_angular_rps_, entry_merge_max_angular_rps_);

    cmd.twist.linear.x = clamp(linear, 0.0, entry_merge_max_linear_mps_);
    cmd.twist.angular.z = angular;

    // Rolling capture: enter the real predecessor-trail corridor, then hand
    // off before exact final spacing/yaw. Normal V3 finishes both while moving.
    const bool captured =
      distance <= entry_capture_position_m_ &&
      live_trail_error <= entry_capture_trail_error_m_ &&
      pair_distance >= 0.48;

    if (captured) {
      entry_captured_ = true;
      entry_capture_wall_ = now;
      entry_capture_report_active_ = true;
      handoff_stabilization_active_ = true;
      handoff_stabilization_wall_ = now;
      handoff_convergence_timing_ = false;
      no_side_guard_active_ = false;
      entry_bias_initialized_ = true;
      entry_bias_x_ = 0.0;
      entry_bias_y_ = 0.0;
      entry_bias_yaw_ = 0.0;
      entry_start_travel_m_ = predecessor_travel_m_;
      publishPairwiseStatusLocked(
        live_trail_error, live_trail_error, pair_distance, "ENTRY_CAPTURED");
      RCLCPP_WARN(
        node_->get_logger(),
        "OMOKAI V3 RENDEZVOUS V2 ROLLING CAPTURED | robot=%s | plan_id=%.0f | "
        "fixed_target_error=%.3fm | live_trail_error=%.3fm | "
        "pair_distance=%.3fm | exact_spacing_required_before_handoff=FALSE | "
        "handoff=STRICT_SCAN_CONVERGENCE_MOVING_V3_TRAIL_TRACKING | "
        "soft_entry_bias=BYPASSED_ZERO",
        robot_id_.c_str(), entry_command_plan_id_, distance, live_trail_error, pair_distance);
      return cmd;
    }

    // V5 status semantics are consistent across ENTRY_MERGE and normal track:
    // vector.y is signed longitudinal trail error; vector.z is signed lateral
    // trail error. This lets the manager pace only genuine lag, never lateral miss.
    publishPairwiseStatusLocked(distance, live_e_long, live_e_lat, "ENTRY_MERGE");
    if (!have_control_log_ ||
      std::chrono::duration<double>(now - last_control_log_).count() >= 1.0)
    {
      last_control_log_ = now;
      have_control_log_ = true;
      RCLCPP_INFO(
        node_->get_logger(),
        "OMOKAI V3 RENDEZVOUS V2 ENTRY | robot=%s | state=MERGE | "
        "plan_id=%.0f | fixed_target_error=%.3fm | live_trail_error=%.3fm | "
        "live_e_long=%.3f | live_e_lat=%.3f | pair_distance=%.3fm | "
        "time_remaining=%.2fs | speed_scale=%.2f | "
        "v=%.3f | w=%.3f | target=FIXED_ONE_SHOT",
        robot_id_.c_str(), entry_command_plan_id_, distance, live_trail_error,
        live_e_long, live_e_lat, pair_distance, entry_command_time_remaining_sec_, manager_speed_scale,
        cmd.twist.linear.x, cmd.twist.angular.z);
    }
    return cmd;
  }

  if (entry_capture_report_active_ &&
    std::chrono::duration<double>(now - entry_capture_wall_).count() <=
      entry_capture_report_sec_)
  {
    const Pose2D own_map =
      odomPoseToMapLocked(*own_odom_pose_, *own_map_odom_anchor_);
    const double live_trail_error =
      std::hypot(nominal_reference_map->x - own_map.x,
        nominal_reference_map->y - own_map.y);
    publishPairwiseStatusLocked(
      live_trail_error, live_trail_error, 0.0, "ENTRY_CAPTURED");
  } else {
    entry_capture_report_active_ = false;
  }

  // Manager stale before capture => exact V3 soft-entry fallback.

  // Carried-entry blend. At entry_progress=0, the control reference is the
  // follower's actual current pose, so there is no artificial 0.7m/2m jump.
  // As the predecessor travels, the bias smoothly disappears.
  if (!entry_bias_initialized_) {
    const Pose2D own_map =
      odomPoseToMapLocked(*own_odom_pose_, *own_map_odom_anchor_);
    entry_bias_x_ = own_map.x - reference_map.x;
    entry_bias_y_ = own_map.y - reference_map.y;
    entry_bias_yaw_ = wrap(own_map.yaw - reference_map.yaw);
    entry_start_travel_m_ = predecessor_travel_m_;
    entry_bias_initialized_ = true;

    RCLCPP_WARN(
      node_->get_logger(),
      "OMOKAI NAV2 FORMATION V3 SOFT ENTRY CAPTURED | robot=%s | "
      "bias=(%.3f,%.3f,%.3f) | blend_distance=%.2fm | "
      "initial_control_error=ZERO_BY_CONSTRUCTION",
      robot_id_.c_str(), entry_bias_x_, entry_bias_y_, entry_bias_yaw_,
      entry_blend_distance_m_);
  }

  const double entry_travel =
    std::max(0.0, predecessor_travel_m_ - entry_start_travel_m_);
  const double entry_progress =
    clamp(entry_travel / std::max(1e-6, entry_blend_distance_m_), 0.0, 1.0);
  const double entry_weight = 1.0 - entry_progress;

  reference_map.x += entry_weight * entry_bias_x_;
  reference_map.y += entry_weight * entry_bias_y_;
  reference_map.yaw =
    wrap(reference_map.yaw + entry_weight * entry_bias_yaw_);

  const Pose2D reference = mapPoseToOwnOdomLocked(reference_map);
  const auto & own = *own_odom_pose_;

  const double dx = reference.x - own.x;
  const double dy = reference.y - own.y;
  const double distance = std::hypot(dx, dy);

  const double ct = std::cos(reference.yaw);
  const double st = std::sin(reference.yaw);
  const double e_long_raw = ct * dx + st * dy;
  const double e_lat_raw = -st * dx + ct * dy;
  const double e_yaw_raw = wrap(reference.yaw - own.yaw);

  const double e_long =
    std::abs(e_long_raw) <= position_deadband_m_ ? 0.0 : e_long_raw;
  const double e_lat =
    std::abs(e_lat_raw) <= position_deadband_m_ ? 0.0 : e_lat_raw;
  const double e_yaw =
    std::abs(e_yaw_raw) <= yaw_deadband_rad_ ? 0.0 : e_yaw_raw;

  const auto previous_mode = mode_;
  if (mode_ == Mode::TRACK) {
    if (distance > track_exit_distance_m_) {
      mode_ = Mode::CATCHUP_TRACK;
    }
  } else if (mode_ == Mode::CATCHUP_TRACK && distance < track_enter_distance_m_) {
    mode_ = Mode::TRACK;
  }

  if (mode_ != previous_mode) {
    RCLCPP_INFO(
      node_->get_logger(),
      "OMOKAI NAV2 FORMATION V3 MODE | robot=%s | %s->%s | error=%.3fm | "
      "NO_POINT_CHASE=TRUE",
      robot_id_.c_str(),
      previous_mode == Mode::TRACK ? "TRACK" : "CATCHUP_TRACK",
      mode_ == Mode::TRACK ? "TRACK" : "CATCHUP_TRACK",
      distance);
  }

  // When the manager deliberately slows this follower for a downstream lag,
  // scale predecessor feed-forward on both axes so curvature is preserved.
  // Correction authority remains independent and bounded below.
  const double ff_linear = clamp(
    predecessor_linear_feedforward_ * std::max(0.0, predecessor_linear_) * manager_speed_scale,
    0.0, catchup_vmax_);
  const double ff_angular = clamp(
    predecessor_angular_feedforward_ * predecessor_angular_ * manager_speed_scale,
    -wmax_, wmax_);

  const bool catchup = mode_ == Mode::CATCHUP_TRACK;
  const double k_long =
    catchup ? catchup_longitudinal_gain_ : track_longitudinal_gain_;
  const double k_lat =
    catchup ? catchup_lateral_gain_ : track_lateral_gain_;
  const double k_yaw =
    catchup ? catchup_yaw_gain_ : track_yaw_gain_;

  double linear = ff_linear + k_long * e_long;
  const double lateral_cap =
    catchup ? catchup_lateral_angular_cap_rps_ : track_lateral_angular_cap_rps_;
  const double lateral_angular =
    clamp(k_lat * e_lat, -lateral_cap, lateral_cap);
  const double raw_angular_correction = k_yaw * e_yaw + lateral_angular;

  const Pose2D own_map_now =
    odomPoseToMapLocked(*own_odom_pose_, *own_map_odom_anchor_);
  const Pose2D pred_map_now =
    odomPoseToMapLocked(*predecessor_odom_pose_, *predecessor_map_odom_anchor_);
  const double pair_dx = pred_map_now.x - own_map_now.x;
  const double pair_dy = pred_map_now.y - own_map_now.y;
  const double pair_distance_now = std::hypot(pair_dx, pair_dy);
  const double pc = std::cos(pred_map_now.yaw);
  const double ps = std::sin(pred_map_now.yaw);
  const double pair_forward = pc * pair_dx + ps * pair_dy;
  const double pair_lateral = -ps * pair_dx + pc * pair_dy;

  const double mode_vmax = catchup ? catchup_vmax_ : track_vmax_;
  double effective_vmax = mode_vmax * speed_limit_scale_ * manager_speed_scale;
  if (speed_limit_absolute_ > 0.0) {
    effective_vmax = std::min(effective_vmax, speed_limit_absolute_);
  }
  effective_vmax = std::max(0.0, effective_vmax);

  linear = clamp(linear, 0.0, effective_vmax);

  // V5 longitudinal no-side-by-side guard. This is deliberately a speed-only
  // guard: the actual predecessor trail/tangent remains the geometry source and
  // no extra lateral chase is introduced. It only operates after rolling capture.
  if (entry_captured_) {
    if (no_side_guard_active_) {
      if (pair_forward >= no_side_forward_release_m_ ||
        pair_distance_now > no_side_pair_distance_max_m_ + 0.10)
      {
        no_side_guard_active_ = false;
        RCLCPP_INFO(
          node_->get_logger(),
          "OMOKAI NO-SIDE-BY-SIDE RELEASED | robot=%s | pair_forward=%.3f | pair_lateral=%.3f | pair_distance=%.3f",
          robot_id_.c_str(), pair_forward, pair_lateral, pair_distance_now);
      }
    } else if (pair_distance_now <= no_side_pair_distance_max_m_ &&
      pair_forward < no_side_forward_soft_m_)
    {
      no_side_guard_active_ = true;
      RCLCPP_WARN(
        node_->get_logger(),
        "OMOKAI NO-SIDE-BY-SIDE ACTIVE | robot=%s | pair_forward=%.3f | pair_lateral=%.3f | pair_distance=%.3f | action=LONGITUDINAL_SLOW_ONLY",
        robot_id_.c_str(), pair_forward, pair_lateral, pair_distance_now);
    }

    if (no_side_guard_active_) {
      double guard = 0.0;
      if (pair_forward > no_side_forward_hard_m_) {
        const double x = clamp(
          (pair_forward - no_side_forward_hard_m_) /
          std::max(1e-6, no_side_forward_release_m_ - no_side_forward_hard_m_),
          0.0, 1.0);
        guard = x * x * (3.0 - 2.0 * x);
      }
      linear *= guard;
    }
  }

  double active_wmax = catchup ? catchup_wmax_ : wmax_;
  double active_slew = angular_slew_rps2_;

  const bool scan_confidence_fresh =
    have_scan_match_ && have_scan_mean_ &&
    std::chrono::duration<double>(now - scan_match_wall_).count() <= scan_confidence_timeout_sec_ &&
    std::chrono::duration<double>(now - scan_mean_wall_).count() <= scan_confidence_timeout_sec_;
  const bool scan_confidence_good =
    scan_confidence_fresh &&
    scan_match_ratio_ >= scan_match_ratio_good_min_ &&
    scan_mean_distance_ <= scan_mean_distance_good_max_;

  double handoff_progress = 1.0;
  double correction_cap = catchup ? catchup_wmax_ : wmax_;
  double convergence_stable_age = 0.0;

  if (handoff_stabilization_active_) {
    const double age =
      std::chrono::duration<double>(now - handoff_stabilization_wall_).count();
    handoff_progress =
      clamp(age / std::max(1e-6, handoff_stabilization_sec_), 0.0, 1.0);
    const double q = handoff_progress * handoff_progress *
      (3.0 - 2.0 * handoff_progress);
    const double good_cap =
      handoff_initial_correction_cap_rps_ +
      q * (handoff_good_correction_cap_rps_ - handoff_initial_correction_cap_rps_);
    correction_cap = scan_confidence_good ? good_cap : handoff_bad_scan_correction_cap_rps_;
    active_slew = handoff_angular_slew_rps2_;

    const bool converged_now =
      age >= handoff_stabilization_sec_ &&
      scan_confidence_good &&
      std::abs(e_yaw_raw) <= handoff_release_yaw_rad_ &&
      std::abs(e_lat_raw) <= handoff_release_lateral_m_ &&
      distance <= handoff_release_trail_error_m_ &&
      !no_side_guard_active_;

    if (converged_now) {
      if (!handoff_convergence_timing_) {
        handoff_convergence_timing_ = true;
        handoff_convergence_wall_ = now;
      }
      convergence_stable_age =
        std::chrono::duration<double>(now - handoff_convergence_wall_).count();
      if (convergence_stable_age >= handoff_convergence_stable_sec_) {
        handoff_stabilization_active_ = false;
        handoff_convergence_timing_ = false;
        RCLCPP_WARN(
          node_->get_logger(),
          "OMOKAI LASER-STABLE HANDOFF RELEASED | robot=%s | scan_ratio=%.3f | scan_mean=%.3f | e_yaw=%.3f | e_lat=%.3f | trail_error=%.3f | release=CONVERGENCE_NOT_TIMER_ONLY",
          robot_id_.c_str(), scan_match_ratio_, scan_mean_distance_, e_yaw_raw, e_lat_raw, distance);
      }
    } else {
      handoff_convergence_timing_ = false;
    }
  } else if (!scan_confidence_good) {
    // Missing/stale confidence is also conservative after handoff; unlike V4
    // it is never silently treated as permission for full correction authority.
    correction_cap = std::min(correction_cap, handoff_bad_scan_post_correction_cap_rps_);
  }

  const double bounded_correction =
    clamp(raw_angular_correction, -correction_cap, correction_cap);
  double requested_angular = ff_angular + bounded_correction;
  // Preserve predecessor angular feed-forward even when scan confidence is bad.
  // The cap is applied to the correction term; active_wmax only enforces the
  // controller's physical/mode limit.
  requested_angular = clamp(requested_angular, -active_wmax, active_wmax);

  double dt = 1.0 / 20.0;
  if (have_control_wall_) {
    dt = clamp(
      std::chrono::duration<double>(now - last_control_wall_).count(),
      1e-3, 0.20);
  }
  const double max_delta = active_slew * dt;
  last_angular_ref_ = clamp(
    requested_angular,
    last_angular_ref_ - max_delta,
    last_angular_ref_ + max_delta);
  last_control_wall_ = now;
  have_control_wall_ = true;
  const double angular =
    clamp(last_angular_ref_, -active_wmax, active_wmax);

  linear *= headingSpeedScale(std::abs(e_yaw_raw));
  linear = clamp(linear, 0.0, effective_vmax);

  cmd.twist.linear.x = linear;
  cmd.twist.angular.z = angular;

  if (!entry_capture_report_active_) {
    publishPairwiseStatusLocked(
      distance, e_long, e_lat,
      mode_ == Mode::TRACK ? "TRACK" : "CATCHUP_TRACK");
  }

  if (!have_control_log_ ||
    std::chrono::duration<double>(now - last_control_log_).count() >= 1.0)
  {
    last_control_log_ = now;
    have_control_log_ = true;

    const double ratio =
      predecessor_linear_ > 0.02 ? own_linear_ / predecessor_linear_ : 0.0;

    RCLCPP_INFO(
      node_->get_logger(),
      "OMOKAI NAV2 FORMATION V3 CONTROL | robot=%s | mode=%s | "
      "trail_error=%.3fm | e_long=%.3f | e_lat=%.3f | e_yaw=%.3f | "
      "entry_progress=%.2f | ff=PREDECESSOR_PRIMARY:%.3fmps/%.3frps | "
      "actual_pred_v=%.3f | actual_own_v=%.3f | motion_ratio=%.2f | "
      "v=%.3f | w=%.3f | active_vmax=%.3f | entry_speed_scale=%.2f | "
      "lat_w=%.3f | correction_raw=%.3f | correction_cap=%.3f | active_wmax=%.3f | "
      "handoff=%.2f | handoff_active=%s | convergence_stable=%.2fs | "
      "scan_ratio=%.3f | scan_mean=%.3f | scan_good=%s | "
      "pair_forward=%.3f | pair_lateral=%.3f | pair_distance=%.3f | no_side_guard=%s | "
      "trail_samples=%zu | point_chase=FALSE | centerline_priority=TRUE",
      robot_id_.c_str(),
      mode_ == Mode::TRACK ? "TRACK" : "CATCHUP_TRACK",
      distance, e_long, e_lat, e_yaw,
      entry_progress,
      ff_linear, ff_angular,
      predecessor_linear_, own_linear_, ratio,
      linear, angular, effective_vmax, manager_speed_scale,
      lateral_angular, raw_angular_correction, correction_cap, active_wmax,
      handoff_progress, handoff_stabilization_active_ ? "TRUE" : "FALSE",
      convergence_stable_age,
      have_scan_match_ ? scan_match_ratio_ : -1.0,
      have_scan_mean_ ? scan_mean_distance_ : -1.0,
      scan_confidence_good ? "TRUE" : "FALSE",
      pair_forward, pair_lateral, pair_distance_now,
      no_side_guard_active_ ? "TRUE" : "FALSE",
      predecessor_trail_.size());
  }

  return cmd;
}

void FormationController::setSpeedLimit(
  const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (percentage) {
    speed_limit_absolute_ = -1.0;
    speed_limit_scale_ =
      speed_limit <= 0.0 ? 1.0 : clamp(speed_limit / 100.0, 0.0, 1.0);
  } else {
    speed_limit_scale_ = 1.0;
    speed_limit_absolute_ = speed_limit <= 0.0 ? -1.0 : speed_limit;
  }
}

void FormationGoalChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>)
{
  node_ = parent.lock();
  plugin_name_ = plugin_name;
  if (node_) {
    RCLCPP_INFO(
      node_->get_logger(),
      "FormationGoalChecker V3 ready | behavior=ACTION_LIFETIME_UNTIL_OWNER_CANCEL");
  }
}

void FormationGoalChecker::reset() {}

bool FormationGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose &,
  const geometry_msgs::msg::Pose &,
  const geometry_msgs::msg::Twist &)
{
  return false;
}

bool FormationGoalChecker::getTolerances(
  geometry_msgs::msg::Pose &,
  geometry_msgs::msg::Twist &)
{
  return false;
}

void FormationProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  node_ = parent.lock();
  plugin_name_ = plugin_name;
  if (node_) {
    RCLCPP_INFO(
      node_->get_logger(),
      "FormationProgressChecker V3 ready | behavior=PAIRWISE_TRACKING_NO_GLOBAL_PROGRESS_TIMEOUT");
  }
}

bool FormationProgressChecker::check(geometry_msgs::msg::PoseStamped &)
{
  return true;
}

void FormationProgressChecker::reset() {}

}  // namespace omokai_nav2_formation_controller

PLUGINLIB_EXPORT_CLASS(
  omokai_nav2_formation_controller::FormationController,
  nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(
  omokai_nav2_formation_controller::FormationGoalChecker,
  nav2_core::GoalChecker)
PLUGINLIB_EXPORT_CLASS(
  omokai_nav2_formation_controller::FormationProgressChecker,
  nav2_core::ProgressChecker)
