#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <iterator>
#include <memory>
#include <mutex>
#include <limits>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

// OMOKAI_FINAL_MAP_FREEZE_V1

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/map_meta_data.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace omokai_map_fusion_cpp
{

using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using MapMetaData = nav_msgs::msg::MapMetaData;
using SteadyClock = std::chrono::steady_clock;

struct SourceState
{
  std::string robot;
  std::string topic;
  OccupancyGrid::SharedPtr latest_map;
  std::shared_ptr<const std::vector<std::int8_t>> cached_layer;
  bool quarantined{false};
  bool frozen_layer{false};
  bool awaiting_fresh_map{false};
  std::string quarantine_source;
  std::string quarantine_reason;
  std::uint64_t received{0};
  std::uint64_t accepted{0};
  std::uint64_t dropped_invalid{0};
  std::uint64_t dropped_quarantine{0};
  std::uint64_t dropped_tf{0};
  std::uint64_t layer_generation{0};
  std::uint64_t fused_generation{0};
  std::size_t transformed_cells{0};
  std::size_t suppressed_robot_cells{0};
  std::string last_frame;
  SteadyClock::time_point last_receipt{};
  bool has_receipt{false};

  // Guarded inter-robot alignment diagnostics. Phase 1 runs in shadow mode:
  // estimates are reported but never applied to a fused map layer.
  bool alignment_evaluated{false};
  double alignment_baseline_score{0.0};
  double alignment_candidate_score{0.0};
  double alignment_score_improvement{0.0};
  double alignment_candidate_dx_m{0.0};
  double alignment_candidate_dy_m{0.0};
  double alignment_candidate_yaw_rad{0.0};
  std::size_t alignment_overlap_samples{0};
  std::uint64_t alignment_evaluation_count{0};
  double alignment_last_evaluation_ms{0.0};
  int alignment_agreement_count{0};
  bool alignment_stable_candidate{false};
  SteadyClock::time_point last_alignment_evaluation{};
  bool has_alignment_evaluation_time{false};

  // Guarded gradual correction applied only to this replaceable fused layer.
  // The robot's SLAM pose graph and TF tree are never rewritten here.
  double applied_alignment_dx_m{0.0};
  double applied_alignment_dy_m{0.0};
  double applied_alignment_yaw_rad{0.0};
  double previous_alignment_dx_m{0.0};
  double previous_alignment_dy_m{0.0};
  double previous_alignment_yaw_rad{0.0};
  bool has_previous_alignment{false};
  std::uint64_t alignment_application_count{0};
  std::string alignment_last_command_result{"NONE"};
};

struct SourceSnapshot
{
  std::size_t index{0};
  std::string robot;
  std::string topic;
  OccupancyGrid::SharedPtr map;
  std::shared_ptr<const std::vector<std::int8_t>> cached_layer;
  bool quarantined{false};
  bool frozen_layer{false};
  std::uint64_t generation{0};
  std::uint64_t cached_generation{0};
  double applied_alignment_dx_m{0.0};
  double applied_alignment_dy_m{0.0};
  double applied_alignment_yaw_rad{0.0};
};

struct RobotPose2D
{
  double x{0.0};
  double y{0.0};
};

struct TransformResult
{
  bool success{false};
  std::size_t transformed_cells{0};
  std::size_t suppressed_robot_cells{0};
};

struct AlignmentPoint2D
{
  double x{0.0};
  double y{0.0};
};

struct AlignmentDirectionScore
{
  double score{-1.0};
  std::size_t considered{0};
  std::size_t matches{0};
  std::size_t conflicts{0};
};

struct AlignmentEstimate
{
  bool valid{false};
  double baseline_score{0.0};
  double candidate_score{0.0};
  double improvement{0.0};
  double dx_m{0.0};
  double dy_m{0.0};
  double yaw_rad{0.0};
  std::size_t overlap_samples{0};
};

class ReplaceableLayerFuser final : public rclcpp::Node
{
public:
  ReplaceableLayerFuser()
  : Node("replaceable_layer_fuser")
  {
    declare_parameters();
    load_parameters();

    const auto total_cells = static_cast<std::size_t>(width_) *
      static_cast<std::size_t>(height_);
    grid_.assign(total_cells, static_cast<std::int8_t>(-1));
    map_load_time_ = static_cast<builtin_interfaces::msg::Time>(now());

    sources_.reserve(source_map_topics_.size());
    for (std::size_t i = 0; i < source_map_topics_.size(); ++i) {
      SourceState state;
      state.robot = robot_names_[i];
      state.topic = source_map_topics_[i];
      robot_to_source_[state.robot] = i;
      sources_.push_back(std::move(state));
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    // The dedicated listener thread keeps TF responsive while the C++ fuser
    // performs a bounded rebuild of the three replaceable map layers.
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    map_qos.reliable();
    map_qos.transient_local();

    map_publisher_ = create_publisher<OccupancyGrid>(map_topic_, map_qos);
    metadata_publisher_ = create_publisher<MapMetaData>(map_metadata_topic_, map_qos);
    status_publisher_ = create_publisher<std_msgs::msg::String>(status_topic_, 10);

    map_subscriptions_.reserve(source_map_topics_.size());
    for (std::size_t i = 0; i < source_map_topics_.size(); ++i) {
      map_subscriptions_.push_back(
        create_subscription<OccupancyGrid>(
          source_map_topics_[i],
          map_qos,
          [this, i](OccupancyGrid::SharedPtr message) {
            map_callback(i, std::move(message));
          }));
    }

    quarantine_subscription_ = create_subscription<std_msgs::msg::String>(
      quarantine_topic_,
      20,
      std::bind(&ReplaceableLayerFuser::quarantine_callback, this, std::placeholders::_1));

    alignment_control_subscription_ = create_subscription<std_msgs::msg::String>(
      alignment_control_topic_,
      10,
      std::bind(
        &ReplaceableLayerFuser::alignment_control_callback,
        this,
        std::placeholders::_1));

    freeze_control_subscription_ = create_subscription<std_msgs::msg::String>(
      freeze_control_topic_,
      10,
      std::bind(
        &ReplaceableLayerFuser::freeze_control_callback,
        this,
        std::placeholders::_1));

    reset_service_server_ = create_service<std_srvs::srv::Empty>(
      reset_service_,
      std::bind(
        &ReplaceableLayerFuser::reset_callback,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    const auto fusion_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / fusion_rate_));
    fusion_timer_ = create_wall_timer(
      fusion_period,
      std::bind(&ReplaceableLayerFuser::fuse_if_dirty, this));

    const auto status_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(status_period_sec_));
    status_timer_ = create_wall_timer(
      status_period,
      std::bind(&ReplaceableLayerFuser::publish_status, this));

    RCLCPP_INFO(
      get_logger(),
      "C++ replaceable-layer fuser started: %dx%d at %.3f m/cell, %.2f Hz",
      width_, height_, resolution_, fusion_rate_);
    for (const auto & source : sources_) {
      RCLCPP_INFO(
        get_logger(),
        "  %s <- %s",
        source.robot.c_str(), source.topic.c_str());
    }
  }

private:
  void declare_parameters()
  {
    declare_parameter<std::string>("map_frame", "map");
    declare_parameter<std::string>("map_topic", "/global_map");
    declare_parameter<std::string>("map_metadata_topic", "/global_map_metadata");
    declare_parameter<std::string>("status_topic", "/global_mapping/status");
    declare_parameter<std::string>("reset_service", "/global_mapping/reset");
    declare_parameter<std::string>(
      "quarantine_topic", "/multi_robot_exploration/slam_quarantine");
    declare_parameter<std::vector<std::string>>(
      "robot_names", std::vector<std::string>{});
    declare_parameter<std::vector<std::string>>(
      "source_map_topics", std::vector<std::string>{});
    declare_parameter<std::vector<std::string>>(
      "base_frames", std::vector<std::string>{});

    declare_parameter<bool>("robot_footprint_mask_enabled", true);
    declare_parameter<double>("robot_footprint_mask_radius", 0.32);

    declare_parameter<double>("resolution", 0.05);
    declare_parameter<int>("width", 600);
    declare_parameter<int>("height", 600);
    declare_parameter<double>("origin_x", -15.0);
    declare_parameter<double>("origin_y", -15.0);

    declare_parameter<double>("fusion_rate", 1.0);
    declare_parameter<double>("status_period_sec", 2.0);
    declare_parameter<double>("tf_timeout", 0.20);
    declare_parameter<int>("minimum_sources", 1);

    declare_parameter<int>("free_threshold", 25);
    declare_parameter<int>("occupied_threshold", 65);
    declare_parameter<int>("uncertain_value", 50);
    declare_parameter<int>("occupied_dilation_cells", 0);
    declare_parameter<double>("resolution_tolerance", 1.0e-5);
    // Quarantine policy:
    // - automatic SLAM-jump quarantine freezes the last successfully fused
    //   per-robot layer, so one bad robot cannot collapse the shared map;
    // - explicitly manual isolation still removes that robot's layer.
    declare_parameter<bool>("clear_layer_on_quarantine", false);
    declare_parameter<bool>("freeze_last_good_on_automatic_quarantine", true);
    declare_parameter<bool>("clear_layer_on_manual_quarantine", true);
    declare_parameter<std::vector<std::string>>(
      "manual_quarantine_sources",
      std::vector<std::string>{"manual_test", "manual_operator"});
    declare_parameter<bool>("require_fresh_map_after_release", true);

    // Guarded rigid alignment estimator. Phase 1 is deliberately shadow-only:
    // it measures a bounded correction relative to robot_1 but never modifies
    // any layer until repeated live-run evidence has been reviewed.
    declare_parameter<bool>("alignment_shadow_enabled", true);
    declare_parameter<std::string>("alignment_reference_robot", "robot_1");
    declare_parameter<double>("alignment_estimation_period_sec", 20.0);
    declare_parameter<double>("alignment_max_translation_m", 0.15);
    declare_parameter<double>("alignment_translation_step_m", 0.05);
    declare_parameter<double>("alignment_max_yaw_rad", 0.01745329252);
    declare_parameter<double>("alignment_yaw_step_rad", 0.00436332313);
    declare_parameter<int>("alignment_match_radius_cells", 1);
    declare_parameter<int>("alignment_min_overlap_samples", 1000);
    declare_parameter<int>("alignment_max_samples", 2500);
    declare_parameter<double>("alignment_conflict_weight", 0.50);
    declare_parameter<double>("alignment_min_score", 0.80);
    declare_parameter<double>("alignment_min_improvement", 0.04);
    declare_parameter<double>("alignment_agreement_translation_m", 0.075);
    declare_parameter<double>("alignment_agreement_yaw_rad", 0.00872664626);
    declare_parameter<int>("alignment_stable_estimates_required", 4);

    // Phase 2 guarded gradual application. A String command is used so the
    // manager can name a robot without introducing a custom service type.
    declare_parameter<std::string>(
      "alignment_control_topic", "/global_mapping/alignment_control");
    declare_parameter<std::string>(
      "freeze_control_topic", "/global_mapping/freeze_control");
    declare_parameter<bool>("alignment_gradual_apply_enabled", true);
    declare_parameter<double>("alignment_apply_translation_step_m", 0.025);
    declare_parameter<double>("alignment_apply_yaw_step_rad", 0.00218166156);
    declare_parameter<double>("alignment_apply_max_total_translation_m", 0.15);
    declare_parameter<double>("alignment_apply_max_total_yaw_rad", 0.03490658504);
    declare_parameter<double>("alignment_boundary_margin_translation_m", 0.025);
    declare_parameter<double>("alignment_boundary_margin_yaw_rad", 0.00218166156);
  }

  void load_parameters()
  {
    map_frame_ = get_parameter("map_frame").as_string();
    map_topic_ = get_parameter("map_topic").as_string();
    map_metadata_topic_ = get_parameter("map_metadata_topic").as_string();
    status_topic_ = get_parameter("status_topic").as_string();
    reset_service_ = get_parameter("reset_service").as_string();
    quarantine_topic_ = get_parameter("quarantine_topic").as_string();
    robot_names_ = get_parameter("robot_names").as_string_array();
    source_map_topics_ = get_parameter("source_map_topics").as_string_array();
    base_frames_ = get_parameter("base_frames").as_string_array();
    robot_footprint_mask_enabled_ =
      get_parameter("robot_footprint_mask_enabled").as_bool();
    robot_footprint_mask_radius_ =
      get_parameter("robot_footprint_mask_radius").as_double();

    resolution_ = get_parameter("resolution").as_double();
    width_ = static_cast<int>(get_parameter("width").as_int());
    height_ = static_cast<int>(get_parameter("height").as_int());
    origin_x_ = get_parameter("origin_x").as_double();
    origin_y_ = get_parameter("origin_y").as_double();

    fusion_rate_ = get_parameter("fusion_rate").as_double();
    status_period_sec_ = get_parameter("status_period_sec").as_double();
    tf_timeout_ = get_parameter("tf_timeout").as_double();
    minimum_sources_ = static_cast<int>(get_parameter("minimum_sources").as_int());

    free_threshold_ = static_cast<int>(get_parameter("free_threshold").as_int());
    occupied_threshold_ = static_cast<int>(get_parameter("occupied_threshold").as_int());
    uncertain_value_ = static_cast<int>(get_parameter("uncertain_value").as_int());
    occupied_dilation_cells_ =
      static_cast<int>(get_parameter("occupied_dilation_cells").as_int());
    resolution_tolerance_ = get_parameter("resolution_tolerance").as_double();
    clear_layer_on_quarantine_ = get_parameter("clear_layer_on_quarantine").as_bool();
    freeze_last_good_on_automatic_quarantine_ =
      get_parameter("freeze_last_good_on_automatic_quarantine").as_bool();
    clear_layer_on_manual_quarantine_ =
      get_parameter("clear_layer_on_manual_quarantine").as_bool();
    manual_quarantine_sources_ =
      get_parameter("manual_quarantine_sources").as_string_array();
    require_fresh_map_after_release_ =
      get_parameter("require_fresh_map_after_release").as_bool();

    alignment_shadow_enabled_ =
      get_parameter("alignment_shadow_enabled").as_bool();
    alignment_reference_robot_ =
      get_parameter("alignment_reference_robot").as_string();
    alignment_estimation_period_sec_ =
      get_parameter("alignment_estimation_period_sec").as_double();
    alignment_max_translation_m_ =
      get_parameter("alignment_max_translation_m").as_double();
    alignment_translation_step_m_ =
      get_parameter("alignment_translation_step_m").as_double();
    alignment_max_yaw_rad_ =
      get_parameter("alignment_max_yaw_rad").as_double();
    alignment_yaw_step_rad_ =
      get_parameter("alignment_yaw_step_rad").as_double();
    alignment_match_radius_cells_ = static_cast<int>(
      get_parameter("alignment_match_radius_cells").as_int());
    alignment_min_overlap_samples_ = static_cast<std::size_t>(
      get_parameter("alignment_min_overlap_samples").as_int());
    alignment_max_samples_ = static_cast<std::size_t>(
      get_parameter("alignment_max_samples").as_int());
    alignment_conflict_weight_ =
      get_parameter("alignment_conflict_weight").as_double();
    alignment_min_score_ =
      get_parameter("alignment_min_score").as_double();
    alignment_min_improvement_ =
      get_parameter("alignment_min_improvement").as_double();
    alignment_agreement_translation_m_ =
      get_parameter("alignment_agreement_translation_m").as_double();
    alignment_agreement_yaw_rad_ =
      get_parameter("alignment_agreement_yaw_rad").as_double();
    alignment_stable_estimates_required_ = static_cast<int>(
      get_parameter("alignment_stable_estimates_required").as_int());

    alignment_control_topic_ =
      get_parameter("alignment_control_topic").as_string();
    freeze_control_topic_ =
      get_parameter("freeze_control_topic").as_string();
    alignment_gradual_apply_enabled_ =
      get_parameter("alignment_gradual_apply_enabled").as_bool();
    alignment_apply_translation_step_m_ =
      get_parameter("alignment_apply_translation_step_m").as_double();
    alignment_apply_yaw_step_rad_ =
      get_parameter("alignment_apply_yaw_step_rad").as_double();
    alignment_apply_max_total_translation_m_ =
      get_parameter("alignment_apply_max_total_translation_m").as_double();
    alignment_apply_max_total_yaw_rad_ =
      get_parameter("alignment_apply_max_total_yaw_rad").as_double();
    alignment_boundary_margin_translation_m_ =
      get_parameter("alignment_boundary_margin_translation_m").as_double();
    alignment_boundary_margin_yaw_rad_ =
      get_parameter("alignment_boundary_margin_yaw_rad").as_double();

    manual_quarantine_source_set_.insert(
      manual_quarantine_sources_.begin(),
      manual_quarantine_sources_.end());

    if (robot_names_.empty() || robot_names_.size() != source_map_topics_.size()) {
      throw std::invalid_argument(
              "robot_names and source_map_topics must be non-empty equal-length arrays");
    }
    if (base_frames_.size() != robot_names_.size()) {
      throw std::invalid_argument(
              "base_frames must have the same length as robot_names");
    }
    if (robot_footprint_mask_radius_ < 0.0) {
      throw std::invalid_argument(
              "robot_footprint_mask_radius cannot be negative");
    }
    if (resolution_ <= 0.0 || width_ <= 0 || height_ <= 0) {
      throw std::invalid_argument("resolution, width, and height must be positive");
    }
    if (fusion_rate_ <= 0.0 || status_period_sec_ <= 0.0) {
      throw std::invalid_argument("fusion_rate and status_period_sec must be positive");
    }
    if (minimum_sources_ < 1 ||
      minimum_sources_ > static_cast<int>(source_map_topics_.size()))
    {
      throw std::invalid_argument("minimum_sources is outside the source count");
    }
    if (!(0 <= free_threshold_ && free_threshold_ < occupied_threshold_ &&
      occupied_threshold_ <= 100))
    {
      throw std::invalid_argument(
              "Require 0 <= free_threshold < occupied_threshold <= 100");
    }
    if (uncertain_value_ < 0 || uncertain_value_ > 100) {
      throw std::invalid_argument("uncertain_value must be in [0, 100]");
    }
    if (occupied_dilation_cells_ < 0) {
      throw std::invalid_argument("occupied_dilation_cells cannot be negative");
    }

    const auto reference_iterator = std::find(
      robot_names_.begin(), robot_names_.end(), alignment_reference_robot_);
    if (reference_iterator == robot_names_.end()) {
      throw std::invalid_argument(
              "alignment_reference_robot must name one configured robot");
    }
    alignment_reference_index_ = static_cast<std::size_t>(
      std::distance(robot_names_.begin(), reference_iterator));

    if (alignment_estimation_period_sec_ <= 0.0 ||
      alignment_max_translation_m_ < 0.0 ||
      alignment_translation_step_m_ <= 0.0 ||
      alignment_max_yaw_rad_ < 0.0 ||
      alignment_yaw_step_rad_ <= 0.0 ||
      alignment_match_radius_cells_ < 0 ||
      alignment_min_overlap_samples_ < 1 ||
      alignment_max_samples_ < 100 ||
      alignment_conflict_weight_ < 0.0 ||
      alignment_min_score_ < -1.0 ||
      alignment_min_score_ > 1.0 ||
      alignment_min_improvement_ < 0.0 ||
      alignment_agreement_translation_m_ < 0.0 ||
      alignment_agreement_yaw_rad_ < 0.0 ||
      alignment_stable_estimates_required_ < 1 ||
      alignment_control_topic_.empty() ||
      freeze_control_topic_.empty() ||
      alignment_apply_translation_step_m_ <= 0.0 ||
      alignment_apply_yaw_step_rad_ <= 0.0 ||
      alignment_apply_max_total_translation_m_ < 0.0 ||
      alignment_apply_max_total_yaw_rad_ < 0.0 ||
      alignment_boundary_margin_translation_m_ < 0.0 ||
      alignment_boundary_margin_yaw_rad_ < 0.0)
    {
      throw std::invalid_argument("Invalid guarded alignment parameters");
    }
  }

  void map_callback(std::size_t index, OccupancyGrid::SharedPtr message)
  {
    const auto expected = static_cast<std::size_t>(message->info.width) *
      static_cast<std::size_t>(message->info.height);

    std::lock_guard<std::mutex> lock(mutex_);
    auto & source = sources_.at(index);
    ++source.received;

    if (final_map_frozen_) {
      ++dropped_while_final_frozen_;
      return;
    }

    if (source.quarantined) {
      ++source.dropped_quarantine;
      return;
    }

    if (expected == 0 || message->data.size() != expected ||
      message->header.frame_id.empty() || message->info.resolution <= 0.0F)
    {
      ++source.dropped_invalid;
      return;
    }

    source.latest_map = std::move(message);
    source.last_frame = source.latest_map->header.frame_id;
    source.last_receipt = SteadyClock::now();
    source.has_receipt = true;
    ++source.accepted;
    ++source.layer_generation;
    dirty_ = true;
  }

  static std::optional<std::string> json_string_field(
    const std::string & payload,
    const std::string & key)
  {
    const std::string marker = "\"" + key + "\"";
    auto position = payload.find(marker);
    if (position == std::string::npos) {
      return std::nullopt;
    }
    position = payload.find(':', position + marker.size());
    if (position == std::string::npos) {
      return std::nullopt;
    }
    position = payload.find('"', position + 1);
    if (position == std::string::npos) {
      return std::nullopt;
    }

    std::string value;
    bool escaped = false;
    for (std::size_t i = position + 1; i < payload.size(); ++i) {
      const char character = payload[i];
      if (escaped) {
        switch (character) {
          case 'n': value.push_back('\n'); break;
          case 'r': value.push_back('\r'); break;
          case 't': value.push_back('\t'); break;
          default: value.push_back(character); break;
        }
        escaped = false;
      } else if (character == '\\') {
        escaped = true;
      } else if (character == '"') {
        return value;
      } else {
        value.push_back(character);
      }
    }
    return std::nullopt;
  }

  static std::optional<bool> json_bool_field(
    const std::string & payload,
    const std::string & key)
  {
    const std::string marker = "\"" + key + "\"";
    auto position = payload.find(marker);
    if (position == std::string::npos) {
      return std::nullopt;
    }
    position = payload.find(':', position + marker.size());
    if (position == std::string::npos) {
      return std::nullopt;
    }
    ++position;
    while (position < payload.size() && std::isspace(
        static_cast<unsigned char>(payload[position])))
    {
      ++position;
    }
    if (payload.compare(position, 4, "true") == 0) {
      return true;
    }
    if (payload.compare(position, 5, "false") == 0) {
      return false;
    }
    return std::nullopt;
  }

  std::shared_ptr<const std::vector<std::int8_t>>
  rigid_transform_cached_layer(
    const std::vector<std::int8_t> & layer,
    double dx_m,
    double dy_m,
    double yaw_rad) const
  {
    auto transformed = std::make_shared<std::vector<std::int8_t>>(
      static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_),
      static_cast<std::int8_t>(-1));

    const double cosine = std::cos(yaw_rad);
    const double sine = std::sin(yaw_rad);

    // Inverse resampling keeps free and occupied regions dense after a
    // small rigid correction instead of creating forward-mapping holes.
    for (int row = 0; row < height_; ++row) {
      const double target_y =
        origin_y_ + (static_cast<double>(row) + 0.5) * resolution_;

      for (int column = 0; column < width_; ++column) {
        const double target_x =
          origin_x_ + (static_cast<double>(column) + 0.5) * resolution_;

        const double shifted_x = target_x - dx_m;
        const double shifted_y = target_y - dy_m;

        const double source_x =
          cosine * shifted_x + sine * shifted_y;
        const double source_y =
          -sine * shifted_x + cosine * shifted_y;

        const int source_column = static_cast<int>(
          std::floor((source_x - origin_x_) / resolution_));
        const int source_row = static_cast<int>(
          std::floor((source_y - origin_y_) / resolution_));

        if (source_row < 0 || source_row >= height_ ||
          source_column < 0 || source_column >= width_)
        {
          continue;
        }

        const auto source_index =
          static_cast<std::size_t>(source_row) *
          static_cast<std::size_t>(width_) +
          static_cast<std::size_t>(source_column);
        const auto target_index =
          static_cast<std::size_t>(row) *
          static_cast<std::size_t>(width_) +
          static_cast<std::size_t>(column);

        (*transformed)[target_index] = layer[source_index];
      }
    }

    return transformed;
  }

  bool final_alignment_candidate_is_safe(
    const SourceState & source) const
  {
    if (!source.cached_layer ||
      source.quarantined ||
      !source.alignment_evaluated ||
      !source.alignment_stable_candidate ||
      source.alignment_overlap_samples < alignment_min_overlap_samples_ ||
      source.alignment_candidate_score < alignment_min_score_ ||
      source.alignment_score_improvement < alignment_min_improvement_ ||
      source.alignment_agreement_count <
      alignment_stable_estimates_required_)
    {
      return false;
    }

    const double translation_edge = std::max(
      0.0,
      alignment_max_translation_m_ -
      alignment_boundary_margin_translation_m_);
    const double yaw_edge = std::max(
      0.0,
      alignment_max_yaw_rad_ -
      alignment_boundary_margin_yaw_rad_);

    if ((alignment_max_translation_m_ > 0.0 &&
      (std::abs(source.alignment_candidate_dx_m) >= translation_edge ||
      std::abs(source.alignment_candidate_dy_m) >= translation_edge)) ||
      (alignment_max_yaw_rad_ > 0.0 &&
      std::abs(source.alignment_candidate_yaw_rad) >= yaw_edge))
    {
      return false;
    }

    return true;
  }

  void freeze_control_callback(
    const std_msgs::msg::String::SharedPtr message)
  {
    const auto command = json_string_field(message->data, "command");
    const auto reason = json_string_field(message->data, "reason");

    if (!command) {
      RCLCPP_WARN(
        get_logger(),
        "Ignored malformed final-map freeze command: %s",
        message->data.c_str());
      return;
    }

    std::vector<std::int8_t> map_to_publish;
    std::string state_to_publish;
    bool publish_map = false;

    {
      std::lock_guard<std::mutex> lock(mutex_);

      if (*command == "freeze_final_map") {
        if (!final_map_frozen_) {
          final_map_frozen_ = true;
          final_map_freeze_reason_ = reason.value_or("mapping complete");

          // The cached layers are exactly the layers that produced the most
          // recently published /global_map. New local map messages are
          // rejected from this point onward.
          for (std::size_t index = 0; index < sources_.size(); ++index) {
            auto & source = sources_[index];

            // Apply only an already stable, repeatedly agreed final
            // correction. Unstable candidates are intentionally ignored.
            if (index != alignment_reference_index_ &&
              final_alignment_candidate_is_safe(source))
            {
              const double dx = source.alignment_candidate_dx_m;
              const double dy = source.alignment_candidate_dy_m;
              const double yaw = source.alignment_candidate_yaw_rad;

              source.cached_layer = rigid_transform_cached_layer(
                *source.cached_layer, dx, dy, yaw);
              source.applied_alignment_dx_m += dx;
              source.applied_alignment_dy_m += dy;
              source.applied_alignment_yaw_rad = normalize_angle(
                source.applied_alignment_yaw_rad + yaw);
              ++source.alignment_application_count;

              std::ostringstream result;
              result << std::fixed << std::setprecision(6)
                     << "APPLIED_FINAL_FREEZE dx=" << dx
                     << " dy=" << dy
                     << " yaw=" << yaw;
              source.alignment_last_command_result = result.str();

              RCLCPP_WARN(
                get_logger(),
                "Applied stable final frozen-layer alignment for %s: "
                "(%.3f, %.3f, %.4f rad)",
                source.robot.c_str(), dx, dy, yaw);
            }

            source.latest_map.reset();
            source.frozen_layer =
              static_cast<bool>(source.cached_layer);
            source.awaiting_fresh_map = false;
          }

          std::vector<std::int8_t> frozen_grid(
            static_cast<std::size_t>(width_) *
            static_cast<std::size_t>(height_),
            static_cast<std::int8_t>(-1));

          std::size_t frozen_layers = 0;
          for (const auto & source : sources_) {
            if (!source.cached_layer) {
              continue;
            }
            merge_layer_into(*source.cached_layer, frozen_grid);
            ++frozen_layers;
          }

          if (frozen_layers > 0) {
            dilate_occupied(frozen_grid);
            grid_ = frozen_grid;
          }

          ++sequence_;
          frozen_sequence_ = sequence_;
          final_map_frozen_at_ = SteadyClock::now();
          final_map_has_freeze_time_ = true;
          state_ = "FINAL_MAP_FROZEN";
          dirty_ = false;

          RCLCPP_WARN(
            get_logger(),
            "FINAL MAP FROZEN at sequence=%llu using %zu cached layers. "
            "Further local-map updates will be ignored. reason=%s",
            static_cast<unsigned long long>(frozen_sequence_),
            frozen_layers,
            final_map_freeze_reason_.c_str());
        }

        map_to_publish = grid_;
        state_to_publish = "FINAL_MAP_FROZEN";
        publish_map = true;
      } else if (*command == "unfreeze_for_new_mission") {
        final_map_frozen_ = false;
        final_map_freeze_reason_.clear();
        final_map_has_freeze_time_ = false;
        state_ = "MAPPING";
        dirty_ = true;

        RCLCPP_WARN(
          get_logger(),
          "Final-map freeze released. Fresh local maps may replace the "
          "frozen cached layers.");
      } else if (*command == "republish_frozen_map") {
        if (final_map_frozen_) {
          map_to_publish = grid_;
          state_to_publish = "FINAL_MAP_FROZEN";
          publish_map = true;
        }
      } else {
        RCLCPP_WARN(
          get_logger(),
          "Unsupported final-map freeze command: %s",
          command->c_str());
        return;
      }
    }

    if (publish_map) {
      publish_grid(map_to_publish, state_to_publish, false);
    }
    publish_status();
  }

  void alignment_control_callback(
    const std_msgs::msg::String::SharedPtr message)
  {
    const auto command = json_string_field(message->data, "command");
    const auto robot = json_string_field(message->data, "robot");

    if (!command || !robot) {
      RCLCPP_WARN(
        get_logger(),
        "Ignored malformed alignment control command: %s",
        message->data.c_str());
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    const auto iterator = robot_to_source_.find(*robot);
    if (iterator == robot_to_source_.end()) {
      RCLCPP_WARN(
        get_logger(),
        "Alignment control names unknown robot: %s",
        robot->c_str());
      return;
    }

    auto & source = sources_.at(iterator->second);

    auto reject = [this, &source](const std::string & reason) {
        source.alignment_last_command_result = "REJECTED: " + reason;
        RCLCPP_WARN(
          get_logger(),
          "Alignment command rejected for %s: %s",
          source.robot.c_str(),
          reason.c_str());
      };

    if (*command == "rollback_last") {
      if (!source.has_previous_alignment) {
        reject("no previous gradual alignment step exists");
        return;
      }

      source.applied_alignment_dx_m = source.previous_alignment_dx_m;
      source.applied_alignment_dy_m = source.previous_alignment_dy_m;
      source.applied_alignment_yaw_rad = source.previous_alignment_yaw_rad;
      source.has_previous_alignment = false;
      ++source.alignment_application_count;
      source.alignment_last_command_result = "ROLLED_BACK_LAST_STEP";
      source.alignment_agreement_count = 0;
      source.alignment_stable_candidate = false;
      source.has_alignment_evaluation_time = false;
      dirty_ = true;

      RCLCPP_ERROR(
        get_logger(),
        "Rolled back the last fused-layer alignment step for %s",
        source.robot.c_str());
      return;
    }

    if (*command == "reset_alignment") {
      source.previous_alignment_dx_m = source.applied_alignment_dx_m;
      source.previous_alignment_dy_m = source.applied_alignment_dy_m;
      source.previous_alignment_yaw_rad = source.applied_alignment_yaw_rad;
      source.has_previous_alignment = true;
      source.applied_alignment_dx_m = 0.0;
      source.applied_alignment_dy_m = 0.0;
      source.applied_alignment_yaw_rad = 0.0;
      ++source.alignment_application_count;
      source.alignment_last_command_result = "RESET_TO_ZERO";
      source.alignment_agreement_count = 0;
      source.alignment_stable_candidate = false;
      source.has_alignment_evaluation_time = false;
      dirty_ = true;
      return;
    }

    if (*command != "apply_step") {
      reject("unsupported command \"" + *command + "\"");
      return;
    }

    if (!alignment_gradual_apply_enabled_) {
      reject("gradual application is disabled");
      return;
    }
    if (iterator->second == alignment_reference_index_) {
      reject("reference layer cannot be corrected");
      return;
    }
    if (source.quarantined) {
      reject("robot layer is quarantined");
      return;
    }
    if (!source.alignment_evaluated ||
      !source.alignment_stable_candidate)
    {
      reject("candidate is not stable");
      return;
    }
    if (source.alignment_overlap_samples < alignment_min_overlap_samples_) {
      reject("insufficient overlap");
      return;
    }
    if (source.alignment_candidate_score < alignment_min_score_ ||
      source.alignment_score_improvement < alignment_min_improvement_)
    {
      reject("score or improvement below configured guard");
      return;
    }
    if (source.alignment_agreement_count <
      alignment_stable_estimates_required_)
    {
      reject("agreement count below configured guard");
      return;
    }

    const double translation_edge = std::max(
      0.0,
      alignment_max_translation_m_ -
      alignment_boundary_margin_translation_m_);
    const double yaw_edge = std::max(
      0.0,
      alignment_max_yaw_rad_ -
      alignment_boundary_margin_yaw_rad_);

    if ((alignment_max_translation_m_ > 0.0 &&
      (std::abs(source.alignment_candidate_dx_m) >= translation_edge ||
      std::abs(source.alignment_candidate_dy_m) >= translation_edge)) ||
      (alignment_max_yaw_rad_ > 0.0 &&
      std::abs(source.alignment_candidate_yaw_rad) >= yaw_edge))
    {
      reject("candidate lies on or near the bounded search edge");
      return;
    }

    const auto bounded_step = [](double value, double maximum) {
        return std::clamp(value, -maximum, maximum);
      };

    const double requested_dx = bounded_step(
      source.alignment_candidate_dx_m,
      alignment_apply_translation_step_m_);
    const double requested_dy = bounded_step(
      source.alignment_candidate_dy_m,
      alignment_apply_translation_step_m_);
    const double requested_yaw = bounded_step(
      source.alignment_candidate_yaw_rad,
      alignment_apply_yaw_step_rad_);

    const double next_dx = std::clamp(
      source.applied_alignment_dx_m + requested_dx,
      -alignment_apply_max_total_translation_m_,
      alignment_apply_max_total_translation_m_);
    const double next_dy = std::clamp(
      source.applied_alignment_dy_m + requested_dy,
      -alignment_apply_max_total_translation_m_,
      alignment_apply_max_total_translation_m_);
    const double next_yaw = std::clamp(
      normalize_angle(
        source.applied_alignment_yaw_rad + requested_yaw),
      -alignment_apply_max_total_yaw_rad_,
      alignment_apply_max_total_yaw_rad_);

    const double applied_dx = next_dx - source.applied_alignment_dx_m;
    const double applied_dy = next_dy - source.applied_alignment_dy_m;
    const double applied_yaw = normalize_angle(
      next_yaw - source.applied_alignment_yaw_rad);

    if (std::hypot(applied_dx, applied_dy) < 1.0e-9 &&
      std::abs(applied_yaw) < 1.0e-9)
    {
      reject("configured total correction limit has been reached");
      return;
    }

    source.previous_alignment_dx_m = source.applied_alignment_dx_m;
    source.previous_alignment_dy_m = source.applied_alignment_dy_m;
    source.previous_alignment_yaw_rad = source.applied_alignment_yaw_rad;
    source.has_previous_alignment = true;

    source.applied_alignment_dx_m = next_dx;
    source.applied_alignment_dy_m = next_dy;
    source.applied_alignment_yaw_rad = next_yaw;
    ++source.alignment_application_count;

    std::ostringstream result;
    result << std::fixed << std::setprecision(6)
           << "APPLIED_STEP dx=" << applied_dx
           << " dy=" << applied_dy
           << " yaw=" << applied_yaw;
    source.alignment_last_command_result = result.str();

    // A fresh diagnostic cycle must prove the residual after every step.
    source.alignment_agreement_count = 0;
    source.alignment_stable_candidate = false;
    source.has_alignment_evaluation_time = false;
    dirty_ = true;

    RCLCPP_WARN(
      get_logger(),
      "Guarded fused-layer alignment step for %s: "
      "step=(%.4f, %.4f, %.5f), total=(%.4f, %.4f, %.5f)",
      source.robot.c_str(),
      applied_dx,
      applied_dy,
      applied_yaw,
      source.applied_alignment_dx_m,
      source.applied_alignment_dy_m,
      source.applied_alignment_yaw_rad);
  }

  bool is_manual_quarantine_source(const std::string & source) const
  {
    if (manual_quarantine_source_set_.find(source) !=
      manual_quarantine_source_set_.end())
    {
      return true;
    }

    std::string lowered = source;
    std::transform(
      lowered.begin(), lowered.end(), lowered.begin(),
      [](unsigned char character) {
        return static_cast<char>(std::tolower(character));
      });
    return lowered.rfind("manual", 0) == 0;
  }

  void clear_source_layer(SourceState & source)
  {
    source.latest_map.reset();
    source.cached_layer.reset();
    source.frozen_layer = false;
    source.awaiting_fresh_map = false;
    source.transformed_cells = 0;
    source.suppressed_robot_cells = 0;
    source.fused_generation = 0;
  }

  void quarantine_callback(const std_msgs::msg::String::SharedPtr message)
  {
    const auto robot = json_string_field(message->data, "robot");
    const auto quarantined = json_bool_field(message->data, "quarantined");
    const auto reason = json_string_field(message->data, "reason");
    const auto event_source = json_string_field(message->data, "source");

    if (!robot || !quarantined) {
      RCLCPP_WARN(get_logger(), "Ignored malformed quarantine event: %s", message->data.c_str());
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto iterator = robot_to_source_.find(*robot);
    if (iterator == robot_to_source_.end()) {
      RCLCPP_WARN(get_logger(), "Quarantine event names unknown robot: %s", robot->c_str());
      return;
    }

    auto & source = sources_.at(iterator->second);
    const bool changed = source.quarantined != *quarantined;
    source.quarantined = *quarantined;
    source.quarantine_source = event_source.value_or("");
    source.quarantine_reason = reason.value_or("");

    std::string policy = "UNCHANGED";

    if (*quarantined) {
      const bool manual_event =
        is_manual_quarantine_source(source.quarantine_source);

      if (manual_event && clear_layer_on_manual_quarantine_) {
        clear_source_layer(source);
        policy = "MANUAL_CLEAR";
      } else if (
        freeze_last_good_on_automatic_quarantine_
        && source.cached_layer)
      {
        // Freeze the already transformed, previously fused layer. Do not
        // recompute it with the post-jump TF and do not accept new maps while
        // quarantined.
        source.latest_map.reset();
        source.frozen_layer = true;
        source.awaiting_fresh_map = false;
        policy = "FROZEN_LAST_GOOD";
      } else if (clear_layer_on_quarantine_ || !source.cached_layer) {
        clear_source_layer(source);
        policy = "CLEAR_NO_TRUSTED_CACHE";
      }
    } else if (require_fresh_map_after_release_) {
      // Keep the frozen cache visible until a fresh local map is successfully
      // transformed. This avoids another global-map collapse during recovery.
      source.latest_map.reset();
      source.awaiting_fresh_map = true;
      source.frozen_layer = static_cast<bool>(source.cached_layer);
      policy = source.frozen_layer ?
        "RELEASED_KEEPING_FROZEN_UNTIL_FRESH" :
        "RELEASED_WAITING_FOR_FRESH";
    } else {
      source.frozen_layer = false;
      source.awaiting_fresh_map = false;
      policy = "RELEASED";
    }

    dirty_ = true;

    if (changed) {
      RCLCPP_WARN(
        get_logger(),
        "%s quarantine=%s policy=%s source=%s reason=%s",
        source.robot.c_str(),
        source.quarantined ? "true" : "false",
        policy.c_str(),
        source.quarantine_source.empty() ? "unknown" : source.quarantine_source.c_str(),
        source.quarantine_reason.empty() ? "no reason" : source.quarantine_reason.c_str());
    }
  }

  void reset_callback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> request,
    std::shared_ptr<std_srvs::srv::Empty::Response> response)
  {
    (void)request;
    (void)response;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::fill(grid_.begin(), grid_.end(), static_cast<std::int8_t>(-1));
      sequence_ = 0;
      state_ = "WAITING_FOR_MAPS";
      dirty_ = false;
      final_map_frozen_ = false;
      final_map_freeze_reason_.clear();
      final_map_has_freeze_time_ = false;
      frozen_sequence_ = 0;
      dropped_while_final_frozen_ = 0;
      map_load_time_ = static_cast<builtin_interfaces::msg::Time>(now());
      last_fusion_ms_ = 0.0;

      for (auto & source : sources_) {
        source.latest_map.reset();
        source.cached_layer.reset();
        source.frozen_layer = false;
        source.awaiting_fresh_map = false;
        source.quarantine_source.clear();
        source.received = 0;
        source.accepted = 0;
        source.dropped_invalid = 0;
        source.dropped_quarantine = 0;
        source.dropped_tf = 0;
        source.layer_generation = 0;
        source.fused_generation = 0;
        source.transformed_cells = 0;
        source.last_frame.clear();
        source.has_receipt = false;
        source.alignment_evaluated = false;
        source.alignment_baseline_score = 0.0;
        source.alignment_candidate_score = 0.0;
        source.alignment_score_improvement = 0.0;
        source.alignment_candidate_dx_m = 0.0;
        source.alignment_candidate_dy_m = 0.0;
        source.alignment_candidate_yaw_rad = 0.0;
        source.alignment_overlap_samples = 0;
        source.alignment_evaluation_count = 0;
        source.alignment_last_evaluation_ms = 0.0;
        source.alignment_agreement_count = 0;
        source.alignment_stable_candidate = false;
        source.has_alignment_evaluation_time = false;
        source.applied_alignment_dx_m = 0.0;
        source.applied_alignment_dy_m = 0.0;
        source.applied_alignment_yaw_rad = 0.0;
        source.previous_alignment_dx_m = 0.0;
        source.previous_alignment_dy_m = 0.0;
        source.previous_alignment_yaw_rad = 0.0;
        source.has_previous_alignment = false;
        source.alignment_application_count = 0;
        source.alignment_last_command_result = "NONE";
      }
    }

    publish_grid(grid_, "WAITING_FOR_MAPS", false);
    RCLCPP_WARN(get_logger(), "Replaceable fused map reset; waiting for fresh local maps.");
  }

  static double yaw_from_quaternion(double x, double y, double z, double w)
  {
    const double sin_yaw = 2.0 * (w * z + x * y);
    const double cos_yaw = 1.0 - 2.0 * (y * y + z * z);
    return std::atan2(sin_yaw, cos_yaw);
  }

  std::vector<RobotPose2D> lookup_robot_poses()
  {
    std::vector<RobotPose2D> poses;
    if (!robot_footprint_mask_enabled_ ||
      robot_footprint_mask_radius_ <= 0.0)
    {
      return poses;
    }

    poses.reserve(base_frames_.size());
    for (const auto & base_frame : base_frames_) {
      try {
        const auto transform = tf_buffer_->lookupTransform(
          map_frame_,
          base_frame,
          tf2::TimePointZero,
          tf2::durationFromSec(tf_timeout_));
        RobotPose2D pose;
        pose.x = transform.transform.translation.x;
        pose.y = transform.transform.translation.y;
        poses.push_back(pose);
      } catch (const tf2::TransformException & error) {
        RCLCPP_DEBUG(
          get_logger(),
          "Robot pose TF unavailable for %s: %s",
          base_frame.c_str(), error.what());
      }
    }
    return poses;
  }

  TransformResult transform_source_into(
    const SourceSnapshot & snapshot,
    std::vector<std::int8_t> & destination,
    const std::vector<RobotPose2D> & robot_poses)
  {
    TransformResult result;
    const auto & message = *snapshot.map;
    const double source_resolution = static_cast<double>(message.info.resolution);

    if (std::abs(source_resolution - resolution_) > resolution_tolerance_) {
      RCLCPP_ERROR(
        get_logger(),
        "%s resolution %.9f does not match global resolution %.9f",
        snapshot.topic.c_str(), source_resolution, resolution_);
      return result;
    }

    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_->lookupTransform(
        map_frame_,
        message.header.frame_id,
        tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_));
    } catch (const tf2::TransformException & error) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ++sources_.at(snapshot.index).dropped_tf;
      }
      RCLCPP_DEBUG(
        get_logger(),
        "TF unavailable for %s: %s",
        message.header.frame_id.c_str(), error.what());
      return result;
    }

    result.success = true;

    const double source_origin_yaw = yaw_from_quaternion(
      message.info.origin.orientation.x,
      message.info.origin.orientation.y,
      message.info.origin.orientation.z,
      message.info.origin.orientation.w);
    const double source_cos = std::cos(source_origin_yaw);
    const double source_sin = std::sin(source_origin_yaw);

    const double tf_yaw = yaw_from_quaternion(
      transform.transform.rotation.x,
      transform.transform.rotation.y,
      transform.transform.rotation.z,
      transform.transform.rotation.w);
    const double tf_cos = std::cos(tf_yaw);
    const double tf_sin = std::sin(tf_yaw);

    const auto source_width = static_cast<std::size_t>(message.info.width);
    const auto source_height = static_cast<std::size_t>(message.info.height);

    for (std::size_t row = 0; row < source_height; ++row) {
      for (std::size_t column = 0; column < source_width; ++column) {
        const auto source_index = row * source_width + column;
        const auto raw_value = static_cast<int>(message.data[source_index]);
        if (raw_value < 0) {
          continue;
        }

        std::int8_t fused_value = static_cast<std::int8_t>(uncertain_value_);
        if (raw_value <= free_threshold_) {
          fused_value = 0;
        } else if (raw_value >= occupied_threshold_) {
          fused_value = 100;
        }

        const double cell_x = (static_cast<double>(column) + 0.5) * source_resolution;
        const double cell_y = (static_cast<double>(row) + 0.5) * source_resolution;

        const double source_x = message.info.origin.position.x +
          source_cos * cell_x - source_sin * cell_y;
        const double source_y = message.info.origin.position.y +
          source_sin * cell_x + source_cos * cell_y;

        const double uncorrected_global_x =
          transform.transform.translation.x +
          tf_cos * source_x - tf_sin * source_y;
        const double uncorrected_global_y =
          transform.transform.translation.y +
          tf_sin * source_x + tf_cos * source_y;

        const double correction_cos = std::cos(
          snapshot.applied_alignment_yaw_rad);
        const double correction_sin = std::sin(
          snapshot.applied_alignment_yaw_rad);

        const double global_x =
          correction_cos * uncorrected_global_x -
          correction_sin * uncorrected_global_y +
          snapshot.applied_alignment_dx_m;
        const double global_y =
          correction_sin * uncorrected_global_x +
          correction_cos * uncorrected_global_y +
          snapshot.applied_alignment_dy_m;

        if (
          robot_footprint_mask_enabled_
          && fused_value >= occupied_threshold_
          && !robot_poses.empty())
        {
          const double radius_squared =
            robot_footprint_mask_radius_ * robot_footprint_mask_radius_;
          bool suppress = false;
          for (const auto & robot_pose : robot_poses) {
            const double dx = global_x - robot_pose.x;
            const double dy = global_y - robot_pose.y;
            if (dx * dx + dy * dy <= radius_squared) {
              suppress = true;
              break;
            }
          }
          if (suppress) {
            ++result.suppressed_robot_cells;
            continue;
          }
        }

        const int target_column = static_cast<int>(
          std::floor((global_x - origin_x_) / resolution_));
        const int target_row = static_cast<int>(
          std::floor((global_y - origin_y_) / resolution_));

        if (target_column < 0 || target_column >= width_ ||
          target_row < 0 || target_row >= height_)
        {
          continue;
        }

        const auto target_index = static_cast<std::size_t>(target_row) *
          static_cast<std::size_t>(width_) + static_cast<std::size_t>(target_column);
        if (fused_value > destination[target_index]) {
          destination[target_index] = fused_value;
        }
        ++result.transformed_cells;
      }
    }

    return result;
  }

  static void merge_layer_into(
    const std::vector<std::int8_t> & layer,
    std::vector<std::int8_t> & destination)
  {
    if (layer.size() != destination.size()) {
      return;
    }
    for (std::size_t index = 0; index < layer.size(); ++index) {
      if (layer[index] > destination[index]) {
        destination[index] = layer[index];
      }
    }
  }

  void dilate_occupied(std::vector<std::int8_t> & grid) const
  {
    if (occupied_dilation_cells_ <= 0) {
      return;
    }

    std::vector<std::size_t> occupied;
    occupied.reserve(grid.size() / 20);
    for (std::size_t index = 0; index < grid.size(); ++index) {
      if (grid[index] >= occupied_threshold_) {
        occupied.push_back(index);
      }
    }

    for (const auto index : occupied) {
      const int row = static_cast<int>(index / static_cast<std::size_t>(width_));
      const int column = static_cast<int>(index % static_cast<std::size_t>(width_));
      for (int dy = -occupied_dilation_cells_; dy <= occupied_dilation_cells_; ++dy) {
        for (int dx = -occupied_dilation_cells_; dx <= occupied_dilation_cells_; ++dx) {
          const int target_row = row + dy;
          const int target_column = column + dx;
          if (target_row < 0 || target_row >= height_ ||
            target_column < 0 || target_column >= width_)
          {
            continue;
          }
          const auto target_index = static_cast<std::size_t>(target_row) *
            static_cast<std::size_t>(width_) + static_cast<std::size_t>(target_column);
          grid[target_index] = 100;
        }
      }
    }
  }

  static double normalize_angle(double value)
  {
    while (value > 3.14159265358979323846) {
      value -= 2.0 * 3.14159265358979323846;
    }
    while (value < -3.14159265358979323846) {
      value += 2.0 * 3.14159265358979323846;
    }
    return value;
  }

  std::vector<AlignmentPoint2D> collect_alignment_points(
    const std::vector<std::int8_t> & layer) const
  {
    std::size_t occupied_count = 0;
    for (const auto value : layer) {
      if (value >= occupied_threshold_) {
        ++occupied_count;
      }
    }

    const std::size_t stride = std::max<std::size_t>(
      1,
      (occupied_count + alignment_max_samples_ - 1) /
      alignment_max_samples_);

    std::vector<AlignmentPoint2D> points;
    points.reserve(std::min(occupied_count, alignment_max_samples_));

    std::size_t occupied_seen = 0;
    for (std::size_t index = 0; index < layer.size(); ++index) {
      if (layer[index] < occupied_threshold_) {
        continue;
      }

      if ((occupied_seen % stride) == 0) {
        const auto row = index / static_cast<std::size_t>(width_);
        const auto column = index % static_cast<std::size_t>(width_);

        AlignmentPoint2D point;
        point.x = origin_x_ +
          (static_cast<double>(column) + 0.5) * resolution_;
        point.y = origin_y_ +
          (static_cast<double>(row) + 0.5) * resolution_;
        points.push_back(point);
      }
      ++occupied_seen;
    }

    return points;
  }

  bool occupied_near(
    const std::vector<std::int8_t> & layer,
    int row,
    int column) const
  {
    for (int dy = -alignment_match_radius_cells_;
      dy <= alignment_match_radius_cells_; ++dy)
    {
      for (int dx = -alignment_match_radius_cells_;
        dx <= alignment_match_radius_cells_; ++dx)
      {
        const int test_row = row + dy;
        const int test_column = column + dx;
        if (test_row < 0 || test_row >= height_ ||
          test_column < 0 || test_column >= width_)
        {
          continue;
        }

        const auto index = static_cast<std::size_t>(test_row) *
          static_cast<std::size_t>(width_) +
          static_cast<std::size_t>(test_column);
        if (layer[index] >= occupied_threshold_) {
          return true;
        }
      }
    }
    return false;
  }

  AlignmentDirectionScore score_alignment_direction(
    const std::vector<AlignmentPoint2D> & source_points,
    const std::vector<std::int8_t> & target_layer,
    double dx_m,
    double dy_m,
    double yaw_rad) const
  {
    AlignmentDirectionScore score;
    const double cosine = std::cos(yaw_rad);
    const double sine = std::sin(yaw_rad);

    for (const auto & point : source_points) {
      const double transformed_x =
        cosine * point.x - sine * point.y + dx_m;
      const double transformed_y =
        sine * point.x + cosine * point.y + dy_m;

      const int column = static_cast<int>(
        std::floor((transformed_x - origin_x_) / resolution_));
      const int row = static_cast<int>(
        std::floor((transformed_y - origin_y_) / resolution_));

      if (row < 0 || row >= height_ ||
        column < 0 || column >= width_)
      {
        continue;
      }

      const auto index = static_cast<std::size_t>(row) *
        static_cast<std::size_t>(width_) +
        static_cast<std::size_t>(column);
      const auto target_value = target_layer[index];
      if (target_value < 0) {
        continue;
      }

      ++score.considered;
      if (occupied_near(target_layer, row, column)) {
        ++score.matches;
      } else if (target_value <= free_threshold_) {
        ++score.conflicts;
      }
    }

    if (score.considered == 0) {
      return score;
    }

    score.score = (
      static_cast<double>(score.matches) -
      alignment_conflict_weight_ * static_cast<double>(score.conflicts)) /
      static_cast<double>(score.considered);
    return score;
  }

  AlignmentEstimate estimate_alignment_shadow(
    const std::vector<std::int8_t> & reference_layer,
    const std::vector<std::int8_t> & source_layer) const
  {
    AlignmentEstimate estimate;

    const auto reference_points = collect_alignment_points(reference_layer);
    const auto source_points = collect_alignment_points(source_layer);
    if (reference_points.empty() || source_points.empty()) {
      return estimate;
    }

    auto symmetric_score =
      [this, &reference_layer, &source_layer, &reference_points, &source_points](
      double dx_m,
      double dy_m,
      double yaw_rad,
      std::size_t & overlap_out)
      {
        const auto forward = score_alignment_direction(
          source_points, reference_layer, dx_m, dy_m, yaw_rad);

        const double cosine = std::cos(yaw_rad);
        const double sine = std::sin(yaw_rad);
        const double inverse_dx = -(cosine * dx_m + sine * dy_m);
        const double inverse_dy = sine * dx_m - cosine * dy_m;

        const auto reverse = score_alignment_direction(
          reference_points,
          source_layer,
          inverse_dx,
          inverse_dy,
          -yaw_rad);

        overlap_out = std::min(forward.considered, reverse.considered);
        if (forward.score < -0.5 || reverse.score < -0.5) {
          return -1.0;
        }
        return 0.5 * (forward.score + reverse.score);
      };

    std::size_t baseline_overlap = 0;
    estimate.baseline_score = symmetric_score(
      0.0, 0.0, 0.0, baseline_overlap);

    double best_score = estimate.baseline_score;
    double best_dx = 0.0;
    double best_dy = 0.0;
    double best_yaw = 0.0;
    std::size_t best_overlap = baseline_overlap;

    const int translation_steps = static_cast<int>(
      std::floor(
        alignment_max_translation_m_ /
        alignment_translation_step_m_ + 1.0e-9));
    const int yaw_steps = static_cast<int>(
      std::floor(
        alignment_max_yaw_rad_ /
        alignment_yaw_step_rad_ + 1.0e-9));

    for (int yaw_index = -yaw_steps; yaw_index <= yaw_steps; ++yaw_index) {
      const double yaw =
        static_cast<double>(yaw_index) * alignment_yaw_step_rad_;

      for (int x_index = -translation_steps;
        x_index <= translation_steps; ++x_index)
      {
        const double dx =
          static_cast<double>(x_index) * alignment_translation_step_m_;

        for (int y_index = -translation_steps;
          y_index <= translation_steps; ++y_index)
        {
          const double dy =
            static_cast<double>(y_index) * alignment_translation_step_m_;

          std::size_t overlap = 0;
          const double candidate = symmetric_score(
            dx, dy, yaw, overlap);

          if (overlap < alignment_min_overlap_samples_) {
            continue;
          }

          if (candidate > best_score + 1.0e-12) {
            best_score = candidate;
            best_dx = dx;
            best_dy = dy;
            best_yaw = yaw;
            best_overlap = overlap;
          }
        }
      }
    }

    estimate.candidate_score = best_score;
    estimate.improvement = best_score - estimate.baseline_score;
    estimate.dx_m = best_dx;
    estimate.dy_m = best_dy;
    estimate.yaw_rad = best_yaw;
    estimate.overlap_samples = best_overlap;
    estimate.valid =
      best_overlap >= alignment_min_overlap_samples_ &&
      best_score >= alignment_min_score_ &&
      estimate.improvement >= alignment_min_improvement_;

    return estimate;
  }

  void run_alignment_shadow_diagnostics(
    const std::vector<SourceSnapshot> & snapshots,
    const std::vector<std::shared_ptr<const std::vector<std::int8_t>>> &
    new_cached_layers,
    const std::vector<bool> & transformed_ok)
  {
    if (!alignment_shadow_enabled_ ||
      alignment_reference_index_ >= snapshots.size() ||
      !transformed_ok[alignment_reference_index_] ||
      !new_cached_layers[alignment_reference_index_])
    {
      return;
    }

    const auto now_steady = SteadyClock::now();
    const auto & reference_layer =
      *new_cached_layers[alignment_reference_index_];

    for (std::size_t index = 0; index < snapshots.size(); ++index) {
      if (index == alignment_reference_index_ ||
        !transformed_ok[index] ||
        !new_cached_layers[index])
      {
        continue;
      }

      bool due = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto & state = sources_.at(index);
        due = !state.has_alignment_evaluation_time ||
          std::chrono::duration<double>(
          now_steady - state.last_alignment_evaluation).count() >=
          alignment_estimation_period_sec_;
      }

      if (!due) {
        continue;
      }

      const auto evaluation_started = SteadyClock::now();
      const auto estimate = estimate_alignment_shadow(
        reference_layer,
        *new_cached_layers[index]);
      const double evaluation_ms = std::chrono::duration<double, std::milli>(
        SteadyClock::now() - evaluation_started).count();

      std::lock_guard<std::mutex> lock(mutex_);
      auto & state = sources_.at(index);

      const bool agrees_with_previous =
        state.alignment_evaluated &&
        std::hypot(
        estimate.dx_m - state.alignment_candidate_dx_m,
        estimate.dy_m - state.alignment_candidate_dy_m) <=
        alignment_agreement_translation_m_ &&
        std::abs(normalize_angle(
          estimate.yaw_rad - state.alignment_candidate_yaw_rad)) <=
        alignment_agreement_yaw_rad_;

      state.alignment_evaluated = true;
      state.alignment_baseline_score = estimate.baseline_score;
      state.alignment_candidate_score = estimate.candidate_score;
      state.alignment_score_improvement = estimate.improvement;
      state.alignment_candidate_dx_m = estimate.dx_m;
      state.alignment_candidate_dy_m = estimate.dy_m;
      state.alignment_candidate_yaw_rad = estimate.yaw_rad;
      state.alignment_overlap_samples = estimate.overlap_samples;
      ++state.alignment_evaluation_count;
      state.alignment_last_evaluation_ms = evaluation_ms;
      state.last_alignment_evaluation = now_steady;
      state.has_alignment_evaluation_time = true;

      if (estimate.valid) {
        state.alignment_agreement_count =
          agrees_with_previous ? state.alignment_agreement_count + 1 : 1;
      } else {
        state.alignment_agreement_count = 0;
      }

      state.alignment_stable_candidate =
        estimate.valid &&
        state.alignment_agreement_count >=
        alignment_stable_estimates_required_;

      RCLCPP_INFO(
        get_logger(),
        "ALIGNMENT SHADOW %s -> %s | baseline=%.3f candidate=%.3f "
        "improvement=%.3f correction=(%.3f, %.3f, %.3f rad) "
        "overlap=%zu evaluation_ms=%.1f agreement=%d stable=%s",
        state.robot.c_str(),
        alignment_reference_robot_.c_str(),
        estimate.baseline_score,
        estimate.candidate_score,
        estimate.improvement,
        estimate.dx_m,
        estimate.dy_m,
        estimate.yaw_rad,
        estimate.overlap_samples,
        evaluation_ms,
        state.alignment_agreement_count,
        state.alignment_stable_candidate ? "true" : "false");
    }
  }

  void fuse_if_dirty()
  {
    std::vector<SourceSnapshot> snapshots;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (final_map_frozen_) {
        dirty_ = false;
        return;
      }
      if (!dirty_) {
        return;
      }
      dirty_ = false;
      snapshots.reserve(sources_.size());
      for (std::size_t i = 0; i < sources_.size(); ++i) {
        const auto & source = sources_[i];
        SourceSnapshot snapshot;
        snapshot.index = i;
        snapshot.robot = source.robot;
        snapshot.topic = source.topic;
        snapshot.map = source.latest_map;
        snapshot.cached_layer = source.cached_layer;
        snapshot.quarantined = source.quarantined;
        snapshot.frozen_layer = source.frozen_layer;
        snapshot.generation = source.layer_generation;
        snapshot.cached_generation = source.fused_generation;
        snapshot.applied_alignment_dx_m =
          source.applied_alignment_dx_m;
        snapshot.applied_alignment_dy_m =
          source.applied_alignment_dy_m;
        snapshot.applied_alignment_yaw_rad =
          source.applied_alignment_yaw_rad;
        snapshots.push_back(std::move(snapshot));
      }
    }

    const auto started = SteadyClock::now();
    const auto robot_poses = lookup_robot_poses();
    std::vector<std::int8_t> fused(
      static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_),
      static_cast<std::int8_t>(-1));

    std::size_t active_messages = 0;
    std::size_t transformed_sources = 0;
    std::vector<std::size_t> transformed_counts(snapshots.size(), 0);
    std::vector<std::size_t> suppressed_counts(snapshots.size(), 0);
    std::vector<bool> transformed_ok(snapshots.size(), false);
    std::vector<bool> used_cached_layer(snapshots.size(), false);
    std::vector<std::shared_ptr<const std::vector<std::int8_t>>> new_cached_layers(
      snapshots.size());

    for (const auto & snapshot : snapshots) {
      const bool can_transform_fresh = !snapshot.quarantined && snapshot.map;
      const bool can_use_frozen_cache =
        snapshot.cached_layer &&
        (snapshot.frozen_layer || !can_transform_fresh);

      if (!can_transform_fresh && !can_use_frozen_cache) {
        continue;
      }

      ++active_messages;

      if (can_transform_fresh) {
        std::vector<std::int8_t> source_layer(
          static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_),
          static_cast<std::int8_t>(-1));

        const auto result = transform_source_into(
          snapshot, source_layer, robot_poses);

        if (result.success) {
          merge_layer_into(source_layer, fused);
          transformed_ok[snapshot.index] = true;
          transformed_counts[snapshot.index] = result.transformed_cells;
          suppressed_counts[snapshot.index] = result.suppressed_robot_cells;
          new_cached_layers[snapshot.index] =
            std::make_shared<std::vector<std::int8_t>>(
            std::move(source_layer));
          ++transformed_sources;
          continue;
        }
      }

      if (can_use_frozen_cache) {
        merge_layer_into(*snapshot.cached_layer, fused);
        used_cached_layer[snapshot.index] = true;
        ++transformed_sources;
      }
    }

    run_alignment_shadow_diagnostics(
      snapshots, new_cached_layers, transformed_ok);

    if (active_messages > 0 && transformed_sources == 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = "WAITING_FOR_TF";
      dirty_ = true;
      return;
    }

    if (active_messages >= static_cast<std::size_t>(minimum_sources_) &&
      transformed_sources < static_cast<std::size_t>(minimum_sources_))
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = "WAITING_FOR_TF";
      dirty_ = true;
      return;
    }

    dilate_occupied(fused);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      SteadyClock::now() - started).count();

    std::string next_state = active_messages == 0 ? "WAITING_FOR_MAPS" : "MAPPING";
    {
      std::lock_guard<std::mutex> lock(mutex_);
      grid_ = fused;
      ++sequence_;
      state_ = next_state;
      last_fusion_ms_ = elapsed_ms;
      last_robot_pose_count_ = robot_poses.size();
      for (std::size_t i = 0; i < sources_.size(); ++i) {
        if (transformed_ok[i]) {
          sources_[i].cached_layer = new_cached_layers[i];
          sources_[i].transformed_cells = transformed_counts[i];
          sources_[i].suppressed_robot_cells = suppressed_counts[i];
          sources_[i].fused_generation = snapshots[i].generation;
          sources_[i].frozen_layer = false;
          sources_[i].awaiting_fresh_map = false;
        } else if (used_cached_layer[i]) {
          // Preserve the last known-good metrics and generation while its
          // already transformed cache remains in the shared map.
          sources_[i].frozen_layer = true;
        } else if (!snapshots[i].map && !snapshots[i].cached_layer) {
          sources_[i].transformed_cells = 0;
          sources_[i].suppressed_robot_cells = 0;
          sources_[i].fused_generation = 0;
        }
      }
    }

    publish_grid(fused, next_state, false);
  }

  MapMetaData make_metadata() const
  {
    MapMetaData metadata;
    metadata.map_load_time = map_load_time_;
    metadata.resolution = static_cast<float>(resolution_);
    metadata.width = static_cast<std::uint32_t>(width_);
    metadata.height = static_cast<std::uint32_t>(height_);
    metadata.origin.position.x = origin_x_;
    metadata.origin.position.y = origin_y_;
    metadata.origin.position.z = 0.0;
    metadata.origin.orientation.w = 1.0;
    return metadata;
  }

  void publish_grid(
    const std::vector<std::int8_t> & grid,
    const std::string & state,
    bool update_state)
  {
    OccupancyGrid message;
    message.header.stamp = static_cast<builtin_interfaces::msg::Time>(now());
    message.header.frame_id = map_frame_;
    message.info = make_metadata();
    message.data = grid;

    map_publisher_->publish(message);
    metadata_publisher_->publish(message.info);

    if (update_state) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = state;
    }
  }

  static std::string json_escape(const std::string & value)
  {
    std::ostringstream escaped;
    for (const char character : value) {
      switch (character) {
        case '\\': escaped << "\\\\"; break;
        case '"': escaped << "\\\""; break;
        case '\n': escaped << "\\n"; break;
        case '\r': escaped << "\\r"; break;
        case '\t': escaped << "\\t"; break;
        default: escaped << character; break;
      }
    }
    return escaped.str();
  }

  void publish_status()
  {
    const auto steady_now = SteadyClock::now();
    std::ostringstream output;

    std::lock_guard<std::mutex> lock(mutex_);

    const auto observed_cells = static_cast<std::size_t>(std::count_if(
      grid_.begin(), grid_.end(), [](std::int8_t value) {return value >= 0;}));
    const auto occupied_cells = static_cast<std::size_t>(std::count_if(
      grid_.begin(), grid_.end(),
      [this](std::int8_t value) {return value >= occupied_threshold_;}));

    std::size_t active_layers = 0;
    std::size_t ready_layers = 0;
    std::size_t quarantined_layers = 0;
    std::size_t frozen_layers = 0;
    for (const auto & source : sources_) {
      if (source.quarantined) {
        ++quarantined_layers;
      }
      if (source.latest_map) {
        ++ready_layers;
      }
      if (source.cached_layer && (source.latest_map || source.frozen_layer)) {
        ++active_layers;
      }
      if (source.frozen_layer && source.cached_layer) {
        ++frozen_layers;
      }
    }

    output << std::fixed << std::setprecision(3);
    output << '{';
    output << "\"state\":\"" << json_escape(state_) << "\",";
    output << "\"sequence\":" << sequence_ << ',';
    output << "\"backend\":\"cpp_replaceable_layers\",";
    output << "\"fusion_mode\":\"latest_map_with_frozen_last_good_quarantine\",";
    output << "\"historical_scan_accumulation\":false,";
    output << "\"final_map_frozen\":"
           << (final_map_frozen_ ? "true" : "false") << ',';
    output << "\"freeze_control_topic\":\""
           << json_escape(freeze_control_topic_) << "\",";
    output << "\"frozen_sequence\":" << frozen_sequence_ << ',';
    output << "\"dropped_while_final_frozen\":"
           << dropped_while_final_frozen_ << ',';
    if (final_map_freeze_reason_.empty()) {
      output << "\"final_map_freeze_reason\":null,";
    } else {
      output << "\"final_map_freeze_reason\":\""
             << json_escape(final_map_freeze_reason_) << "\",";
    }
    if (final_map_has_freeze_time_) {
      const double frozen_age = std::chrono::duration<double>(
        steady_now - final_map_frozen_at_).count();
      output << "\"final_map_frozen_age_sec\":"
             << std::max(0.0, frozen_age) << ',';
    } else {
      output << "\"final_map_frozen_age_sec\":null,";
    }
    output << "\"map_topic\":\"" << json_escape(map_topic_) << "\",";
    output << "\"frame\":\"" << json_escape(map_frame_) << "\",";
    output << "\"resolution\":" << resolution_ << ',';
    output << "\"width\":" << width_ << ',';
    output << "\"height\":" << height_ << ',';
    output << "\"observed_cells\":" << observed_cells << ',';
    output << "\"occupied_cells\":" << occupied_cells << ',';
    output << "\"canvas_observed_percent\":"
           << (100.0 * static_cast<double>(observed_cells) /
      static_cast<double>(grid_.size())) << ',';
    output << "\"last_fusion_ms\":" << last_fusion_ms_ << ',';
    output << "\"fusion_rate_hz\":" << fusion_rate_ << ',';
    output << "\"worker_alive\":true,";
    output << "\"tf_listener_mode\":\"dedicated_internal_node\",";
    output << "\"robot_footprint_mask_enabled\":"
           << (robot_footprint_mask_enabled_ ? "true" : "false") << ',';
    output << "\"robot_footprint_mask_radius\":"
           << robot_footprint_mask_radius_ << ',';
    output << "\"robot_pose_count\":" << last_robot_pose_count_ << ',';
    output << "\"active_layers\":" << active_layers << ',';
    output << "\"source_maps_ready\":" << ready_layers << ',';
    output << "\"quarantined_layers\":" << quarantined_layers << ',';
    output << "\"frozen_layers\":" << frozen_layers << ',';
    output << "\"clear_layer_on_quarantine\":"
           << (clear_layer_on_quarantine_ ? "true" : "false") << ',';
    output << "\"freeze_last_good_on_automatic_quarantine\":"
           << (freeze_last_good_on_automatic_quarantine_ ? "true" : "false") << ',';
    output << "\"clear_layer_on_manual_quarantine\":"
           << (clear_layer_on_manual_quarantine_ ? "true" : "false") << ',';
    output << "\"require_fresh_map_after_release\":"
           << (require_fresh_map_after_release_ ? "true" : "false") << ',';
    output << "\"alignment_shadow_enabled\":"
           << (alignment_shadow_enabled_ ? "true" : "false") << ',';
    output << "\"alignment_gradual_apply_enabled\":"
           << (alignment_gradual_apply_enabled_ ? "true" : "false") << ',';
    output << "\"alignment_control_topic\":\""
           << json_escape(alignment_control_topic_) << "\",";
    output << "\"alignment_mode\":\"GUARDED_GRADUAL\",";
    output << "\"alignment_reference_robot\":\""
           << json_escape(alignment_reference_robot_) << "\",";
    output << "\"alignment_estimation_period_sec\":"
           << alignment_estimation_period_sec_ << ',';
    output << "\"alignment_max_translation_m\":"
           << alignment_max_translation_m_ << ',';
    output << "\"alignment_max_yaw_rad\":"
           << alignment_max_yaw_rad_ << ',';
    output << "\"alignment_min_score\":"
           << alignment_min_score_ << ',';
    output << "\"alignment_min_improvement\":"
           << alignment_min_improvement_ << ',';
    output << "\"alignment_stable_estimates_required\":"
           << alignment_stable_estimates_required_ << ',';
    output << "\"sources\":{";

    for (std::size_t i = 0; i < sources_.size(); ++i) {
      const auto & source = sources_[i];
      if (i > 0) {
        output << ',';
      }
      output << '"' << json_escape(source.topic) << "\":{";
      output << "\"robot\":\"" << json_escape(source.robot) << "\",";
      output << "\"ready\":" << (source.latest_map ? "true" : "false") << ',';
      output << "\"quarantined\":" << (source.quarantined ? "true" : "false") << ',';
      output << "\"layer_present\":" << (source.cached_layer ? "true" : "false") << ',';
      output << "\"frozen_layer\":" << (source.frozen_layer ? "true" : "false") << ',';
      output << "\"awaiting_fresh_map\":"
             << (source.awaiting_fresh_map ? "true" : "false") << ',';
      if (source.quarantine_source.empty()) {
        output << "\"quarantine_source\":null,";
      } else {
        output << "\"quarantine_source\":\""
               << json_escape(source.quarantine_source) << "\",";
      }
      if (source.quarantine_reason.empty()) {
        output << "\"quarantine_reason\":null,";
      } else {
        output << "\"quarantine_reason\":\""
               << json_escape(source.quarantine_reason) << "\",";
      }
      output << "\"received\":" << source.received << ',';
      output << "\"accepted\":" << source.accepted << ',';
      output << "\"dropped_invalid\":" << source.dropped_invalid << ',';
      output << "\"dropped_quarantine\":" << source.dropped_quarantine << ',';
      output << "\"dropped_tf\":" << source.dropped_tf << ',';
      output << "\"layer_generation\":" << source.layer_generation << ',';
      output << "\"fused_generation\":" << source.fused_generation << ',';
      output << "\"transformed_cells\":" << source.transformed_cells << ',';
      output << "\"suppressed_robot_occupied_cells\":"
             << source.suppressed_robot_cells << ',';
      output << "\"alignment_role\":\""
             << (i == alignment_reference_index_ ? "REFERENCE" : "CANDIDATE")
             << "\",";
      output << "\"alignment_evaluated\":"
             << (source.alignment_evaluated ? "true" : "false") << ',';
      output << "\"alignment_baseline_score\":"
             << source.alignment_baseline_score << ',';
      output << "\"alignment_candidate_score\":"
             << source.alignment_candidate_score << ',';
      output << "\"alignment_score_improvement\":"
             << source.alignment_score_improvement << ',';
      output << "\"alignment_candidate_dx_m\":"
             << source.alignment_candidate_dx_m << ',';
      output << "\"alignment_candidate_dy_m\":"
             << source.alignment_candidate_dy_m << ',';
      output << "\"alignment_candidate_yaw_rad\":"
             << source.alignment_candidate_yaw_rad << ',';
      output << "\"alignment_overlap_samples\":"
             << source.alignment_overlap_samples << ',';
      output << "\"alignment_evaluation_count\":"
             << source.alignment_evaluation_count << ',';
      output << "\"alignment_last_evaluation_ms\":"
             << source.alignment_last_evaluation_ms << ',';
      output << "\"alignment_agreement_count\":"
             << source.alignment_agreement_count << ',';
      output << "\"alignment_stable_candidate\":"
             << (source.alignment_stable_candidate ? "true" : "false") << ',';
      const bool alignment_applied =
        std::abs(source.applied_alignment_dx_m) > 1.0e-9 ||
        std::abs(source.applied_alignment_dy_m) > 1.0e-9 ||
        std::abs(source.applied_alignment_yaw_rad) > 1.0e-9;
      output << "\"alignment_applied\":"
             << (alignment_applied ? "true" : "false") << ',';
      output << "\"alignment_applied_dx_m\":"
             << source.applied_alignment_dx_m << ',';
      output << "\"alignment_applied_dy_m\":"
             << source.applied_alignment_dy_m << ',';
      output << "\"alignment_applied_yaw_rad\":"
             << source.applied_alignment_yaw_rad << ',';
      output << "\"alignment_application_count\":"
             << source.alignment_application_count << ',';
      output << "\"alignment_last_command_result\":\""
             << json_escape(source.alignment_last_command_result) << "\",";
      if (source.last_frame.empty()) {
        output << "\"frame\":null,";
      } else {
        output << "\"frame\":\"" << json_escape(source.last_frame) << "\",";
      }
      if (source.latest_map) {
        output << "\"map_width\":" << source.latest_map->info.width << ',';
        output << "\"map_height\":" << source.latest_map->info.height << ',';
        output << "\"map_resolution\":" << source.latest_map->info.resolution << ',';
      } else {
        output << "\"map_width\":null,\"map_height\":null,\"map_resolution\":null,";
      }
      if (source.has_receipt) {
        const double age = std::chrono::duration<double>(
          steady_now - source.last_receipt).count();
        output << "\"age_sec\":" << std::max(0.0, age);
      } else {
        output << "\"age_sec\":null";
      }
      output << '}';
    }

    output << "}}";

    std_msgs::msg::String message;
    message.data = output.str();
    status_publisher_->publish(message);
  }

  std::mutex mutex_;
  std::vector<SourceState> sources_;
  std::unordered_map<std::string, std::size_t> robot_to_source_;
  std::vector<rclcpp::Subscription<OccupancyGrid>::SharedPtr> map_subscriptions_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<OccupancyGrid>::SharedPtr map_publisher_;
  rclcpp::Publisher<MapMetaData>::SharedPtr metadata_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr quarantine_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
    alignment_control_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
    freeze_control_subscription_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_service_server_;
  rclcpp::TimerBase::SharedPtr fusion_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::string map_frame_;
  std::string map_topic_;
  std::string map_metadata_topic_;
  std::string status_topic_;
  std::string reset_service_;
  std::string quarantine_topic_;
  std::string alignment_control_topic_;
  std::string freeze_control_topic_;
  std::vector<std::string> robot_names_;
  std::vector<std::string> source_map_topics_;
  std::vector<std::string> base_frames_;
  std::vector<std::string> manual_quarantine_sources_;
  std::set<std::string> manual_quarantine_source_set_;

  bool robot_footprint_mask_enabled_{true};
  double robot_footprint_mask_radius_{0.32};
  double resolution_{0.05};
  int width_{600};
  int height_{600};
  double origin_x_{-15.0};
  double origin_y_{-15.0};
  double fusion_rate_{1.0};
  double status_period_sec_{2.0};
  double tf_timeout_{0.20};
  int minimum_sources_{1};
  int free_threshold_{25};
  int occupied_threshold_{65};
  int uncertain_value_{50};
  int occupied_dilation_cells_{0};
  double resolution_tolerance_{1.0e-5};
  bool clear_layer_on_quarantine_{false};
  bool freeze_last_good_on_automatic_quarantine_{true};
  bool clear_layer_on_manual_quarantine_{true};
  bool require_fresh_map_after_release_{true};

  bool alignment_shadow_enabled_{true};
  std::string alignment_reference_robot_{"robot_1"};
  std::size_t alignment_reference_index_{0};
  double alignment_estimation_period_sec_{20.0};
  double alignment_max_translation_m_{0.15};
  double alignment_translation_step_m_{0.05};
  double alignment_max_yaw_rad_{0.01745329252};
  double alignment_yaw_step_rad_{0.00436332313};
  int alignment_match_radius_cells_{1};
  std::size_t alignment_min_overlap_samples_{1000};
  std::size_t alignment_max_samples_{2500};
  double alignment_conflict_weight_{0.50};
  double alignment_min_score_{0.80};
  double alignment_min_improvement_{0.04};
  double alignment_agreement_translation_m_{0.075};
  double alignment_agreement_yaw_rad_{0.00872664626};
  int alignment_stable_estimates_required_{4};

  bool alignment_gradual_apply_enabled_{true};
  double alignment_apply_translation_step_m_{0.025};
  double alignment_apply_yaw_step_rad_{0.00218166156};
  double alignment_apply_max_total_translation_m_{0.15};
  double alignment_apply_max_total_yaw_rad_{0.03490658504};
  double alignment_boundary_margin_translation_m_{0.025};
  double alignment_boundary_margin_yaw_rad_{0.00218166156};

  bool final_map_frozen_{false};
  std::string final_map_freeze_reason_;
  SteadyClock::time_point final_map_frozen_at_{};
  bool final_map_has_freeze_time_{false};
  std::uint64_t frozen_sequence_{0};
  std::uint64_t dropped_while_final_frozen_{0};

  std::vector<std::int8_t> grid_;
  builtin_interfaces::msg::Time map_load_time_;
  std::uint64_t sequence_{0};
  std::string state_{"WAITING_FOR_MAPS"};
  bool dirty_{true};
  double last_fusion_ms_{0.0};
  std::size_t last_robot_pose_count_{0};
};

}  // namespace omokai_map_fusion_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<omokai_map_fusion_cpp::ReplaceableLayerFuser>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
