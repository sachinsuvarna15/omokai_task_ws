#pragma once

// OMOKAI_F2_HYBRID_V1_12_YAW_ONLY_AT_FROZEN_TRAIL_POSITION
// OMOKAI_F2_HYBRID_V1_13_OBSTACLE_STALL_SIGNAL_FOR_NAV2_REJOIN
// OMOKAI_F2_HYBRID_V1_17_NATURAL_MOVING_TERMINAL_SYNC

#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_core/progress_checker.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2_ros/buffer.h"

namespace omokai_nav2_formation_controller
{

class FormationController : public nav2_core::Controller
{
public:
  FormationController() = default;
  ~FormationController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

private:
  struct Pose2D
  {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
  };

  struct TrailReference
  {
    Pose2D pose;
    double curvature{0.0};
    double back_distance{0.0};
  };

  static double wrap(double angle);
  static double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q);
  static double clamp(double value, double low, double high);

  void targetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void predecessorOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void orderingPredecessorOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void sharedR1TrailCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void entryTargetCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void entryCommandCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);
  void entrySpeedScaleCallback(const std_msgs::msg::Float64::SharedPtr msg);
  void scanMatchRatioCallback(const std_msgs::msg::Float32::SharedPtr msg);
  void scanMeanDistanceCallback(const std_msgs::msg::Float32::SharedPtr msg);
  void leaderTerminalCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void hybridTerminalAlignCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void hybridMovingTerminalSyncCallback(const std_msgs::msg::Bool::SharedPtr msg);

  bool captureAnchorsLocked();
  Pose2D odomPoseToMapLocked(const Pose2D & pose, const Pose2D & map_odom) const;
  Pose2D mapPoseToOwnOdomLocked(const Pose2D & pose_map) const;

  bool updatePredecessorTrailLocked();
  std::optional<Pose2D> trailReferenceLocked() const;
  std::optional<TrailReference> trailReferenceAtBackDistanceLocked(double back_distance) const;
  std::optional<double> trailBackDistanceForMapPoseLocked(const Pose2D & query_map) const;
  geometry_msgs::msg::TwistStamped computeCanonicalHybridLocked(
    const std::chrono::steady_clock::time_point & now);
  std::optional<Pose2D> currentOwnMapOdomLocked();
  void publishPairwiseStatusLocked(double error, double e_long, double e_lat, const std::string & mode);

  double headingSpeedScale(double abs_heading) const;
  double slewAngular(double requested, const std::chrono::steady_clock::time_point & now);
  void resetControlStateLocked();
  void logWaitThrottled(const std::string & reason);

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr predecessor_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ordering_predecessor_odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr entry_target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr entry_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr entry_speed_scale_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr scan_match_ratio_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr scan_mean_distance_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr leader_terminal_sub_;
  // V1.12 yaw-only terminal authorization; internal legacy member name retained for minimal delta.
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hybrid_terminal_align_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hybrid_moving_terminal_sync_sub_;

  // OMOKAI_F2_V1_17_4_S1P_AUTHORITATIVE_LIVE_R1_TRAIL
  // OMOKAI_SELECTED_LEADER_STAGE2A_GENERIC_S1P_ROLE
  //
  // Internal legacy shared_r1_* member names are intentionally retained
  // to minimize delta to the frozen S1Y algorithm.
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr shared_r1_trail_pub_s1p_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr shared_r1_trail_sub_s1p_;

  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr pairwise_status_pub_;

  std::mutex mutex_;
  bool active_{false};
  nav_msgs::msg::Path plan_;

  std::string robot_id_;
  std::string target_topic_;
  std::string odom_topic_;
  std::string predecessor_odom_topic_;
  std::string ordering_predecessor_odom_topic_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string predecessor_odom_frame_;
  std::string ordering_predecessor_odom_frame_;
  std::string base_frame_;
  std::string pairwise_status_topic_;
  std::string entry_target_topic_;
  std::string entry_command_topic_;
  std::string entry_speed_scale_topic_;
  std::string scan_match_ratio_topic_;
  std::string scan_mean_distance_topic_;
  std::string leader_terminal_topic_;

  // Selected-leader Stage 2A S1P role configuration.
  std::string s1p_shared_trail_role_{"NONE"};
  std::string s1p_shared_trail_topic_;

  double target_timeout_sec_{0.50};
  double odom_timeout_sec_{0.30};

  // Canonical R1-trail hybrid contract. Both followers reference ONE Robot-1
  // travelled trail. R2 uses 0.50 m back. R3 uses 1.00 m nominal back and
  // only uses actual R2 progress as an ordering constraint.
  double desired_spacing_m_{0.50};
  bool canonical_r1_hybrid_enabled_{false};
  double ordering_spacing_m_{0.50};
  double hybrid_curvature_feedforward_gain_{0.90};
  double hybrid_curvature_limit_per_m_{2.50};
  double hybrid_track_lateral_angular_cap_rps_{0.12};
  double hybrid_catchup_lateral_angular_cap_rps_{0.16};
  double hybrid_track_yaw_correction_cap_rps_{0.16};
  double hybrid_catchup_yaw_correction_cap_rps_{0.22};
  double hybrid_angular_slew_rps2_{0.70};
  double hybrid_back_out_slew_mps_{0.70};
  double hybrid_back_in_slew_mps_{0.35};
  double hybrid_ordering_soft_gap_m_{0.42};
  double hybrid_ordering_hard_gap_m_{0.30};

  double track_vmax_{0.38};
  double catchup_vmax_{0.45};
  double wmax_{0.60};
  double catchup_wmax_{0.50};
  double angular_slew_rps2_{1.00};
  double track_lateral_angular_cap_rps_{0.12};
  double catchup_lateral_angular_cap_rps_{0.16};
  // V5: scan confidence gates CORRECTION authority, not predecessor feed-forward.
  double handoff_stabilization_sec_{1.50};
  double handoff_convergence_stable_sec_{1.00};
  double handoff_release_yaw_rad_{0.20};
  double handoff_release_lateral_m_{0.10};
  double handoff_release_trail_error_m_{0.18};
  double handoff_initial_correction_cap_rps_{0.08};
  double handoff_good_correction_cap_rps_{0.18};
  double handoff_bad_scan_correction_cap_rps_{0.06};
  double handoff_bad_scan_post_correction_cap_rps_{0.10};
  double handoff_angular_slew_rps2_{0.45};
  double scan_confidence_timeout_sec_{1.20};
  double scan_match_ratio_good_min_{0.90};
  double scan_mean_distance_good_max_{0.07};

  // Post-capture longitudinal ordering guard. It never changes the trail
  // reference and never increases lateral steering.
  double no_side_pair_distance_max_m_{0.75};
  double no_side_forward_hard_m_{0.14};
  double no_side_forward_soft_m_{0.28};
  double no_side_forward_release_m_{0.34};

  double track_longitudinal_gain_{0.75};
  double track_lateral_gain_{1.15};
  double track_yaw_gain_{0.85};

  double catchup_longitudinal_gain_{1.15};
  double catchup_lateral_gain_{0.90};
  double catchup_yaw_gain_{0.70};

  double track_enter_distance_m_{0.11};
  double track_exit_distance_m_{0.20};
  double position_deadband_m_{0.030};
  double yaw_deadband_rad_{0.0872664626};

  // PRIMARY velocity authority: predecessor odometry.
  double predecessor_linear_feedforward_{0.95};
  double predecessor_angular_feedforward_{0.85};

  double trail_sample_distance_m_{0.010};
  double trail_sample_yaw_rad_{0.040};
  int trail_max_samples_{1000};

  double heading_full_speed_rad_{0.40};
  double heading_min_speed_rad_{1.30};
  double heading_min_speed_scale_{0.25};

  // Original V3 soft-entry remains only as a fail-safe if the separate
  // Predictive Formation Entry Manager is absent/stale. A healthy run performs
  // a fixed rendezvous first, then zeroes this bias before normal V3 trail track.
  double entry_blend_distance_m_{0.80};
  bool entry_bias_initialized_{false};
  double entry_bias_x_{0.0};
  double entry_bias_y_{0.0};
  double entry_bias_yaw_{0.0};
  double entry_start_travel_m_{0.0};

  bool predictive_entry_manager_enabled_{true};
  double entry_manager_timeout_sec_{0.70};
  double entry_merge_max_linear_mps_{0.34};
  double entry_merge_max_angular_rps_{0.50};
  double entry_merge_heading_gain_{1.35};
  double entry_merge_yaw_gain_{0.55};
  double entry_merge_min_linear_mps_{0.06};
  double entry_capture_position_m_{0.18};
  double entry_capture_yaw_rad_{0.45};
  double entry_capture_trail_error_m_{0.28};
  double entry_pair_guard_stop_m_{0.42};
  double entry_pair_guard_release_m_{0.58};
  double entry_capture_report_sec_{1.50};

  std::optional<geometry_msgs::msg::PoseStamped> entry_target_;
  std::string entry_command_state_{"RESET"};
  double entry_command_time_remaining_sec_{0.0};
  double entry_command_plan_id_{0.0};
  std::chrono::steady_clock::time_point entry_target_wall_{};
  std::chrono::steady_clock::time_point entry_command_wall_{};
  bool have_entry_target_wall_{false};
  bool have_entry_command_wall_{false};

  double entry_speed_scale_{1.0};
  std::chrono::steady_clock::time_point entry_speed_scale_wall_{};
  bool have_entry_speed_scale_wall_{false};

  bool entry_captured_{false};
  std::chrono::steady_clock::time_point entry_capture_wall_{};
  bool entry_capture_report_active_{false};

  double scan_match_ratio_{0.0};
  double scan_mean_distance_{0.0};
  std::chrono::steady_clock::time_point scan_match_wall_{};
  std::chrono::steady_clock::time_point scan_mean_wall_{};
  bool have_scan_match_{false};
  bool have_scan_mean_{false};
  bool handoff_stabilization_active_{false};
  std::chrono::steady_clock::time_point handoff_stabilization_wall_{};
  bool handoff_convergence_timing_{false};
  std::chrono::steady_clock::time_point handoff_convergence_wall_{};
  bool no_side_guard_active_{false};

  bool leader_terminal_{false};
  std::chrono::steady_clock::time_point leader_terminal_wall_{};
  bool have_leader_terminal_wall_{false};
  double leader_terminal_timeout_sec_{1.00};

  // V1.8: explicit coordinator authorization for actual-leader-pose terminal alignment.
  // Separate from the legacy leader_terminal topic so the V1.6 pace manager stays byte-identical.
  bool hybrid_terminal_align_{false};
  std::chrono::steady_clock::time_point hybrid_terminal_align_wall_{};
  bool have_hybrid_terminal_align_wall_{false};

  // V1.17 moving-terminal authorization. Unlike yaw-only terminal mode,
  // followers KEEP canonical linear slot control while beginning the same
  // live Robot-1 yaw evolution during the final moving approach.
  bool hybrid_moving_terminal_sync_{false};
  std::chrono::steady_clock::time_point hybrid_moving_terminal_sync_wall_{};
  bool have_hybrid_moving_terminal_sync_wall_{false};

  // Automatic final-slot mode: only eligible after the predecessor has really
  // travelled and then becomes stably stationary while the coordinator target
  // is also stable.
  bool final_slot_enabled_{true};
  double final_predecessor_stop_sec_{0.80};
  double final_target_stable_sec_{0.80};
  double final_max_linear_mps_{0.15};
  double final_max_angular_rps_{0.22};
  double final_position_tolerance_m_{0.08};
  double final_yaw_tolerance_rad_{0.12};
  double final_linear_gain_{0.80};
  double final_heading_gain_{1.20};
  double final_yaw_gain_{0.80};

  double speed_limit_scale_{1.0};
  double speed_limit_absolute_{-1.0};

  // Target topic is retained as the F2 lifetime/heartbeat input.
  // It is deliberately NOT the primary geometry or velocity source in V2.
  std::optional<geometry_msgs::msg::PoseStamped> target_;
  std::chrono::steady_clock::time_point target_wall_{};
  bool have_target_wall_{false};
  std::chrono::steady_clock::time_point target_last_change_wall_{};
  bool have_target_last_change_wall_{false};

  std::optional<Pose2D> own_odom_pose_;
  double own_linear_{0.0};
  double own_angular_{0.0};
  std::chrono::steady_clock::time_point own_odom_wall_{};
  bool have_odom_wall_{false};

  std::optional<Pose2D> predecessor_odom_pose_;
  double predecessor_linear_{0.0};
  double predecessor_angular_{0.0};
  std::chrono::steady_clock::time_point predecessor_odom_wall_{};
  bool have_predecessor_odom_wall_{false};

  std::optional<Pose2D> ordering_predecessor_odom_pose_;
  double ordering_predecessor_linear_{0.0};
  double ordering_predecessor_angular_{0.0};
  std::chrono::steady_clock::time_point ordering_predecessor_odom_wall_{};
  bool have_ordering_predecessor_odom_wall_{false};

  // Frozen anchors are captured together for one FollowPath formation action.
  // This gives the formation a stable fleet-local geometric frame while AMCL /
  // LaserScan localization remains independently supervised by the existing stack.
  std::optional<Pose2D> own_map_odom_anchor_;
  std::optional<Pose2D> predecessor_map_odom_anchor_;
  std::optional<Pose2D> ordering_predecessor_map_odom_anchor_;

  // Actual predecessor path, not old leader-relative moving-slot history.
  std::deque<Pose2D> predecessor_trail_;
  double predecessor_travel_m_{0.0};
  bool predecessor_has_moved_{false};
  double hybrid_reference_back_m_{0.0};
  bool have_hybrid_reference_back_{false};

  // OMOKAI_F2_V1_17_4_S1P_AUTHORITATIVE_LIVE_R1_TRAIL
  // One action-local, continuously growing POSITION trajectory of actual R1.
  std::deque<Pose2D> shared_r1_trail_s1p_;
  std::size_t shared_r1_trail_consumed_s1p_{0};
  std::chrono::steady_clock::time_point shared_r1_trail_wall_s1p_{};
  bool have_shared_r1_trail_wall_s1p_{false};

  // OMOKAI_F2_V1_17_4_S1J_TRUE_FOLLOWER_OWNED_TRAJECTORY
  //
  // Once physically merged, the follower owns an append-only copy of
  // the travelled R1 centreline and advances through it with its own
  // monotonically increasing arc-length cursor.
  //
  // It is NOT re-projected globally onto the live R1 trail every cycle.
  bool follower_owned_path_active_s1j_{false};
  bool follower_owned_path_retired_s1j_{false};
  std::deque<Pose2D> follower_owned_path_s1j_;
  double follower_owned_cursor_s_s1j_{0.0};

  std::chrono::steady_clock::time_point predecessor_stop_since_{};
  bool have_predecessor_stop_since_{false};

  enum class Mode { TRACK, CATCHUP_TRACK, FINAL_SLOT };
  Mode mode_{Mode::TRACK};

  double last_angular_ref_{0.0};
  std::chrono::steady_clock::time_point last_control_wall_{};
  bool have_control_wall_{false};

  std::chrono::steady_clock::time_point last_wait_log_{};
  bool have_wait_log_{false};
  std::chrono::steady_clock::time_point last_control_log_{};
  bool have_control_log_{false};

  // V1.13: detect a persistent downstream motion stall without bypassing the
  // Collision Monitor. This only changes the pairwise diagnostic mode so the
  // coordinator can hand the follower to its normal Nav2 planner for a bounded
  // obstacle detour and then re-enter the formation controller.
  bool obstacle_stall_candidate_v1_13_{false};
  bool obstacle_stall_active_v1_13_{false};
  std::chrono::steady_clock::time_point obstacle_stall_since_v1_13_{};
};

class FormationGoalChecker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void reset() override;
  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;
  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance) override;

private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string plugin_name_;
};

class FormationProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;
  void reset() override;

private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string plugin_name_;
};

}  // namespace omokai_nav2_formation_controller
