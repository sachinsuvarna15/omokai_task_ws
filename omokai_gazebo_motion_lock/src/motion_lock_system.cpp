#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>

#include <gz/math/Pose3.hh>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>

#include <gz/plugin/Register.hh>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

#include <gz/sim/components/Name.hh>
#include <gz/sim/components/PoseCmd.hh>

#include <gz/transport/Node.hh>

#include <sdf/Element.hh>


namespace omokai::gazebo
{

class MotionLockSystem final:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm,
    gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(entity);

    if (!this->model.Valid(ecm)) {
      std::cerr
        << "[OmokaiMotionLock] Plugin must be attached "
        << "to a Gazebo model."
        << std::endl;
      return;
    }

    const auto nameComponent =
      ecm.Component<gz::sim::components::Name>(entity);

    if (nameComponent == nullptr) {
      std::cerr
        << "[OmokaiMotionLock] Model name component "
        << "is unavailable."
        << std::endl;
      return;
    }

    this->modelName = nameComponent->Data();
    this->robotId = ResolveRobotId(this->modelName);

    if (sdf && sdf->HasElement("robot_id")) {
      this->robotId = sdf->Get<std::string>("robot_id");
    }

    if (this->robotId.empty()) {
      std::cerr
        << "[OmokaiMotionLock] Could not map model ["
        << this->modelName
        << "] to an Omokai robot ID."
        << std::endl;
      return;
    }

    // These startup parameters are deliberately conservative for the
    // TurtleBot3 model used in the Bookstore world. They may be overridden
    // from the plugin's SDF block if needed.
    this->startupSamplePeriod = ReadDouble(
      sdf, "startup_sample_period", 0.20);
    this->startupMinimumTime = ReadDouble(
      sdf, "startup_minimum_time", 1.00);
    this->startupSettleDuration = ReadDouble(
      sdf, "startup_settle_duration", 0.75);
    this->startupVerticalDeltaTolerance = ReadDouble(
      sdf, "startup_vertical_delta_tolerance", 0.003);
    this->startupMaxRollPitch = ReadDouble(
      sdf, "startup_max_roll_pitch", 0.15);
    this->startupMaxGroundZ = ReadDouble(
      sdf, "startup_max_ground_z", 0.08);

    this->navigationStatusTopic =
      "/omokai/navigation/" + this->robotId + "/status";

    this->physicalStateTopic =
      "/omokai/" + this->robotId + "/physical_stability/state";

    this->lockStateTopic =
      "/omokai/" + this->robotId + "/gazebo_motion_lock/active";

    const bool navSubscribed =
      this->transportNode.Subscribe(
        this->navigationStatusTopic,
        &MotionLockSystem::OnNavigationStatus,
        this);

    const bool physicalSubscribed =
      this->transportNode.Subscribe(
        this->physicalStateTopic,
        &MotionLockSystem::OnPhysicalState,
        this);

    this->lockStatePublisher =
      this->transportNode.Advertise<gz::msgs::Boolean>(
        this->lockStateTopic);

    if (!navSubscribed || !physicalSubscribed) {
      std::cerr
        << "[OmokaiMotionLock] Failed to create "
        << "Gazebo Transport subscriptions for "
        << this->robotId
        << std::endl;
      return;
    }

    this->configured = true;

    std::cout
      << "[OmokaiMotionLock] Started POST_GOAL_GATE_ONLY_V1"
      << " | robot=" << this->robotId
      << " | model=" << this->modelName
      << " | nav=" << this->navigationStatusTopic
      << " | physical=" << this->physicalStateTopic
      << " | startup_max_ground_z=" << this->startupMaxGroundZ
      << std::endl;
  }


  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override
  {
    if (!this->configured) {
      return;
    }

    std::string navigationStatus;
    std::string physicalState;
    bool haveNavigationStatus = false;
    bool havePhysicalState = false;

    {
      std::lock_guard<std::mutex> guard(this->stateMutex);

      navigationStatus = this->navigationStatus;
      physicalState = this->physicalState;
      haveNavigationStatus = this->haveNavigationStatus;
      havePhysicalState = this->havePhysicalState;
    }

    const double simSeconds =
      std::chrono::duration<double>(info.simTime).count();

    const gz::math::Pose3d currentModelPose =
      gz::sim::worldPose(this->model.Entity(), ecm);

    // Reset all local state when simulation time moves backwards.
    if (
      this->firstUpdateSimSeconds >= 0.0
      && simSeconds < this->firstUpdateSimSeconds)
    {
      this->ResetRuntimeState();
    }

    if (this->firstUpdateSimSeconds < 0.0) {
      this->firstUpdateSimSeconds = simSeconds;
      this->startupLastSampleSimSeconds = simSeconds;
      this->startupLastSampleZ = currentModelPose.Pos().Z();
      this->startupSpawnZ = currentModelPose.Pos().Z();
    }

    // -----------------------------------------------------------------
    // STARTUP GROUND SETTLING
    // -----------------------------------------------------------------
    // Do not write any pose, link velocity, or joint velocity command
    // before arming. Gravity and contact physics must be fully free to
    // place the robot on the floor.
    if (!this->armed) {
      this->heldPoseValid = false;
      PublishLockState(info, false);

      // Paused simulation must not contribute to a settling decision.
      if (info.paused) {
        return;
      }

      const bool sampleDue =
        simSeconds < this->startupLastSampleSimSeconds
        || (
          simSeconds - this->startupLastSampleSimSeconds
          >= this->startupSamplePeriod);

      if (sampleDue) {
        const double currentZ = currentModelPose.Pos().Z();
        const double verticalDelta =
          std::abs(currentZ - this->startupLastSampleZ);

        const bool nearlyUpright =
          std::abs(currentModelPose.Rot().Roll())
            <= this->startupMaxRollPitch
          && std::abs(currentModelPose.Rot().Pitch())
            <= this->startupMaxRollPitch;

        // Never arm merely because the model has dropped by a fixed
        // distance. A robot can still be airborne after such a drop.
        // For the Bookstore world, arming is permitted only after the
        // model origin reaches the verified near-floor height.
        const bool plausibleGroundHeight =
          currentZ <= this->startupMaxGroundZ;

        const bool verticallySettled =
          verticalDelta <= this->startupVerticalDeltaTolerance;

        if (
          plausibleGroundHeight
          && verticallySettled
          && nearlyUpright)
        {
          if (this->startupSettledSinceSimSeconds < 0.0) {
            this->startupSettledSinceSimSeconds = simSeconds;
          }
        }
        else
        {
          this->startupSettledSinceSimSeconds = -1.0;
        }

        this->startupLastSampleZ = currentZ;
        this->startupLastSampleSimSeconds = simSeconds;

        const bool startupLogDue =
          this->lastStartupLogSimSeconds < 0.0
          || simSeconds < this->lastStartupLogSimSeconds
          || simSeconds - this->lastStartupLogSimSeconds >= 1.0;

        if (startupLogDue) {
          std::cout
            << "[OmokaiMotionLock] STARTUP_WAIT"
            << " | robot=" << this->robotId
            << " | z=" << currentZ
            << " | required_z<=" << this->startupMaxGroundZ
            << " | vertical_delta=" << verticalDelta
            << " | upright=" << (nearlyUpright ? "true" : "false")
            << " | physical=" << physicalState
            << std::endl;

          this->lastStartupLogSimSeconds = simSeconds;
        }
      }

      const bool minimumStartupTimePassed =
        simSeconds - this->firstUpdateSimSeconds
        >= this->startupMinimumTime;

      const bool settledLongEnough =
        this->startupSettledSinceSimSeconds >= 0.0
        && (
          simSeconds - this->startupSettledSinceSimSeconds
          >= this->startupSettleDuration);

      if (
        havePhysicalState
        && physicalState == "STABLE"
        && minimumStartupTimePassed
        && settledLongEnough)
      {
        this->armed = true;

        std::cout
          << "[OmokaiMotionLock] Armed after verified ground settling"
          << " | robot=" << this->robotId
          << " | spawn_z=" << this->startupSpawnZ
          << " | grounded_z=" << currentModelPose.Pos().Z()
          << " | navigation=" << navigationStatus
          << " | nav_status_seen="
          << (haveNavigationStatus ? "true" : "false")
          << std::endl;
      }
      else
      {
        return;
      }
    }

    // -----------------------------------------------------------------
    // NORMAL LOCK STATE MACHINE
    // -----------------------------------------------------------------
    bool applyLock = false;

    const bool pauseLifecycleUsesVelocityGateOnly =
      PauseLifecycleUsesVelocityGateOnly(navigationStatus);

    const bool postGoalLifecycleUsesVelocityGateOnly =
      PostGoalLifecycleUsesVelocityGateOnly(navigationStatus);

    const bool velocityGateOnlyState =
      pauseLifecycleUsesVelocityGateOnly
      || postGoalLifecycleUsesVelocityGateOnly;

    if (PhysicalRecoveryNeedsPoseControl(physicalState)) {
      // The upright-reset supervisor owns Gazebo pose during these states.
      applyLock = false;
    }
    else
    {
      const bool navigationAllowsMotion =
        NavigationStateAllowsMotion(navigationStatus);

      const bool physicalAllowsMotion =
        PhysicalStateAllowsMotion(physicalState);

      // Fleet pause / resume is already physically stopped by the existing
      // recovery_cmd_vel_gate, which continuously publishes zero velocity.
      // Do not add WorldPoseCmd during this lifecycle. Repeatedly teleporting
      // the root model while wheel and contact physics continue is the source
      // of the long-hold release discontinuity seen on Robot 1.
      //
      // If physical stability becomes unsafe, this bypass is not used and the
      // existing safety ownership remains unchanged.
      if (velocityGateOnlyState && physicalAllowsMotion) {
        applyLock = false;
      }
      else
      {
        applyLock =
          !navigationAllowsMotion
          || !physicalAllowsMotion;
      }
    }

    const bool wasLocked = this->lockApplied;

    if (
      velocityGateOnlyState
      && PhysicalStateAllowsMotion(physicalState)
      && navigationStatus != this->lastPauseBypassNavigationStatus)
    {
      std::cout
        << "[OmokaiMotionLock] "
        << (
          pauseLifecycleUsesVelocityGateOnly
          ? "PAUSE GATE-ONLY PHYSICS"
          : "POST-GOAL GATE-ONLY PHYSICS")
        << " | robot=" << this->robotId
        << " | navigation=" << navigationStatus
        << " | physical=" << physicalState
        << " | WorldPoseCmd=DISABLED"
        << " | stop_owner=recovery_cmd_vel_gate"
        << std::endl;

      this->lastPauseBypassNavigationStatus = navigationStatus;
    }
    else if (!velocityGateOnlyState) {
      this->lastPauseBypassNavigationStatus.clear();
    }

    if (applyLock) {
      if (!this->heldPoseValid) {
        this->heldPose =
          gz::sim::worldPose(this->model.Entity(), ecm);
        this->heldPoseValid = true;

        std::cout
          << "[OmokaiMotionLock] Captured stop pose"
          << " | robot=" << this->robotId
          << " | x=" << this->heldPose.Pos().X()
          << " | y=" << this->heldPose.Pos().Y()
          << " | z=" << this->heldPose.Pos().Z()
          << " | yaw=" << this->heldPose.Rot().Yaw()
          << std::endl;
      }

      // Pose-only lock. Do NOT create wheel JointVelocityCmd components
      // and do NOT create link LinearVelocityCmd / AngularVelocityCmd
      // components. DiffDrive remains the sole owner of wheel commands.
      this->model.SetWorldPoseCmd(ecm, this->heldPose);
      this->poseCommandOwned = true;
    }
    else
    {
      // Clear only a command which still matches the pose written by this
      // plugin. This avoids deleting a fresh pose command from the upright
      // recovery supervisor if both systems transition in the same update.
      if (wasLocked && this->poseCommandOwned && this->heldPoseValid) {
        this->RemoveOwnedPoseCommand(ecm);
      }

      this->poseCommandOwned = false;
      this->heldPoseValid = false;
    }

    PublishLockState(info, applyLock);

    if (applyLock != this->lockApplied) {
      this->lockApplied = applyLock;

      std::cout
        << "[OmokaiMotionLock] "
        << (applyLock ? "LOCKED" : "RELEASED")
        << " | robot=" << this->robotId
        << " | navigation=" << navigationStatus
        << " | physical=" << physicalState
        << std::endl;
    }
  }


private:
  static double ReadDouble(
    const std::shared_ptr<const sdf::Element> & sdf,
    const std::string & elementName,
    const double defaultValue)
  {
    if (sdf && sdf->HasElement(elementName)) {
      return sdf->Get<double>(elementName);
    }

    return defaultValue;
  }


  static std::string ResolveRobotId(
    const std::string & modelName)
  {
    const std::string prefix = "omokai_tb3_rgbd";

    if (modelName == prefix) {
      return "robot_1";
    }

    if (modelName.rfind(prefix, 0) != 0) {
      return "";
    }

    const std::string suffix = modelName.substr(prefix.size());

    if (suffix.empty()) {
      return "robot_1";
    }

    try {
      const int cloneIndex = std::stoi(suffix);

      if (cloneIndex < 1) {
        return "";
      }

      return "robot_" + std::to_string(cloneIndex + 1);
    }
    catch (...) {
      return "";
    }
  }


  static std::string NormalizeState(std::string value)
  {
    const auto separator = value.find('|');

    if (separator != std::string::npos) {
      value = value.substr(0, separator);
    }

    const auto first = value.find_first_not_of(" \t\r\n");

    if (first == std::string::npos) {
      return "UNKNOWN";
    }

    const auto last = value.find_last_not_of(" \t\r\n");
    value = value.substr(first, last - first + 1);

    std::transform(
      value.begin(),
      value.end(),
      value.begin(),
      [](const unsigned char character)
      {
        return static_cast<char>(std::toupper(character));
      });

    return value;
  }


  static bool NavigationStateAllowsMotion(
    const std::string & state)
  {
    // REACHED and transition-only states remain locked. The lock releases
    // only when actual motion has been authorized.
    static const std::unordered_set<std::string> allowedStates
    {
      "NAVIGATING",
      "ESCAPE_ALIGNING",
      "ESCAPING",
    };

    return allowedStates.find(state) != allowedStates.end();
  }


  static bool PauseLifecycleUsesVelocityGateOnly(
    const std::string & state)
  {
    // These states belong to the preserved-front Fleet pause lifecycle.
    // recovery_cmd_vel_gate owns the stop by publishing zero velocity, while
    // Gazebo contact physics remains free.
    static const std::unordered_set<std::string> velocityGateOnlyStates
    {
      "PAUSING",
      "PAUSED",
      "RESUME_WAIT",
      "RESUMING",
    };

    return velocityGateOnlyStates.find(state)
      != velocityGateOnlyStates.end();
  }


  static bool PostGoalLifecycleUsesVelocityGateOnly(
    const std::string & state)
  {
    // Finalization and terminal navigation states are already held at zero by
    // recovery_cmd_vel_gate. Repeated WorldPoseCmd writes in REPLACING / REACHED
    // can separate Gazebo contact pose from wheel odometry and AMCL map->odom.
    // Keep contact physics natural and let the velocity gate own the stop.
    static const std::unordered_set<std::string> velocityGateOnlyStates
    {
      "REPLACING",
      "REACHED",
      "CANCELED",
    };

    return velocityGateOnlyStates.find(state)
      != velocityGateOnlyStates.end();
  }


  static bool PhysicalStateAllowsMotion(
    const std::string & state)
  {
    // Slight and temporary tilt must not activate the hard pose lock.
    static const std::unordered_set<std::string> allowedStates
    {
      "STABLE",
      "TILT_WARNING",
      "MONITORING_UNSTABLE_TILT",
    };

    return allowedStates.find(state) != allowedStates.end();
  }


  static bool PhysicalRecoveryNeedsPoseControl(
    const std::string & state)
  {
    static const std::unordered_set<std::string> bypassStates
    {
      "WAITING_SET_POSE_SERVICE",
      "RESETTING",
      "RESET_PULSE_WAIT",
      "SETTLING",
    };

    return bypassStates.find(state) != bypassStates.end();
  }


  static double WrappedAngleDifference(
    const double first,
    const double second)
  {
    return std::atan2(
      std::sin(first - second),
      std::cos(first - second));
  }


  static bool PoseAlmostEqual(
    const gz::math::Pose3d & first,
    const gz::math::Pose3d & second)
  {
    constexpr double positionTolerance = 1.0e-8;
    constexpr double angleTolerance = 1.0e-8;

    return
      std::abs(first.Pos().X() - second.Pos().X())
        <= positionTolerance
      && std::abs(first.Pos().Y() - second.Pos().Y())
        <= positionTolerance
      && std::abs(first.Pos().Z() - second.Pos().Z())
        <= positionTolerance
      && std::abs(WrappedAngleDifference(
        first.Rot().Roll(), second.Rot().Roll()))
        <= angleTolerance
      && std::abs(WrappedAngleDifference(
        first.Rot().Pitch(), second.Rot().Pitch()))
        <= angleTolerance
      && std::abs(WrappedAngleDifference(
        first.Rot().Yaw(), second.Rot().Yaw()))
        <= angleTolerance;
  }


  void RemoveOwnedPoseCommand(
    gz::sim::EntityComponentManager & ecm)
  {
    const auto * poseCommand =
      ecm.Component<gz::sim::components::WorldPoseCmd>(
        this->model.Entity());

    if (
      poseCommand != nullptr
      && PoseAlmostEqual(poseCommand->Data(), this->heldPose))
    {
      ecm.RemoveComponent<gz::sim::components::WorldPoseCmd>(
        this->model.Entity());
    }
  }


  void ResetRuntimeState()
  {
    this->firstUpdateSimSeconds = -1.0;
    this->startupLastSampleSimSeconds = -1.0;
    this->startupLastSampleZ = 0.0;
    this->startupSpawnZ = 0.0;
    this->startupSettledSinceSimSeconds = -1.0;
    this->lastStartupLogSimSeconds = -1.0;
    this->armed = false;
    this->heldPoseValid = false;
    this->poseCommandOwned = false;
    this->lockApplied = false;
    this->lastPauseBypassNavigationStatus.clear();
    this->lastPublishedLockState = false;
    this->lastPublishSimSeconds = -1.0;
  }


  void OnNavigationStatus(
    const gz::msgs::StringMsg & message)
  {
    std::lock_guard<std::mutex> guard(this->stateMutex);

    this->navigationStatus = NormalizeState(message.data());
    this->haveNavigationStatus = true;
  }


  void OnPhysicalState(
    const gz::msgs::StringMsg & message)
  {
    std::lock_guard<std::mutex> guard(this->stateMutex);

    this->physicalState = NormalizeState(message.data());
    this->havePhysicalState = true;
  }


  void PublishLockState(
    const gz::sim::UpdateInfo & info,
    const bool value)
  {
    const double simSeconds =
      std::chrono::duration<double>(info.simTime).count();

    const bool stateChanged =
      value != this->lastPublishedLockState;

    const bool periodicPublish =
      this->lastPublishSimSeconds < 0.0
      || simSeconds < this->lastPublishSimSeconds
      || (
        simSeconds - this->lastPublishSimSeconds
        >= 0.20);

    if (!stateChanged && !periodicPublish) {
      return;
    }

    gz::msgs::Boolean message;
    message.set_data(value);
    this->lockStatePublisher.Publish(message);

    this->lastPublishedLockState = value;
    this->lastPublishSimSeconds = simSeconds;
  }


private:
  gz::sim::Model model{gz::sim::kNullEntity};

  std::string modelName;
  std::string robotId;

  std::string navigationStatusTopic;
  std::string physicalStateTopic;
  std::string lockStateTopic;

  gz::transport::Node transportNode;
  gz::transport::Node::Publisher lockStatePublisher;

  std::mutex stateMutex;

  std::string navigationStatus{"UNKNOWN"};
  std::string physicalState{"UNKNOWN"};

  bool haveNavigationStatus{false};
  bool havePhysicalState{false};

  double startupSamplePeriod{0.20};
  double startupMinimumTime{1.00};
  double startupSettleDuration{0.75};
  double startupVerticalDeltaTolerance{0.003};
  double startupMaxRollPitch{0.15};
  double startupMaxGroundZ{0.08};

  double firstUpdateSimSeconds{-1.0};
  double startupLastSampleSimSeconds{-1.0};
  double startupLastSampleZ{0.0};
  double startupSpawnZ{0.0};
  double startupSettledSinceSimSeconds{-1.0};
  double lastStartupLogSimSeconds{-1.0};

  bool configured{false};
  bool armed{false};
  bool heldPoseValid{false};
  bool poseCommandOwned{false};

  gz::math::Pose3d heldPose;

  bool lockApplied{false};
  std::string lastPauseBypassNavigationStatus;
  bool lastPublishedLockState{false};
  double lastPublishSimSeconds{-1.0};
};

}  // namespace omokai::gazebo


GZ_ADD_PLUGIN(
  omokai::gazebo::MotionLockSystem,
  gz::sim::System,
  omokai::gazebo::MotionLockSystem::ISystemConfigure,
  omokai::gazebo::MotionLockSystem::ISystemPreUpdate)


GZ_ADD_PLUGIN_ALIAS(
  omokai::gazebo::MotionLockSystem,
  "omokai::gazebo::MotionLockSystem")
