#include <cmath>
#include <string>

#include <gz/plugin/Register.hh>

#include <gz/math/Pose3.hh>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>

#include <sdf/Element.hh>

namespace omokai
{
namespace sim
{

class RobotPoseGuardSystem:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &) override
  {
    this->worldEntity = _entity;

    if (_sdf->HasElement("robot_name"))
    {
      this->robotName = _sdf->Get<std::string>("robot_name");
    }

    if (_sdf->HasElement("max_step_distance"))
    {
      this->maxStepDistance = _sdf->Get<double>("max_step_distance");
    }

    if (_sdf->HasElement("max_step_yaw"))
    {
      this->maxStepYaw = _sdf->Get<double>("max_step_yaw");
    }

    this->FindRobot(_ecm);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
    {
      return;
    }

    if (this->robotEntity == gz::sim::kNullEntity)
    {
      this->FindRobot(_ecm);
      return;
    }

    auto poseComponent =
      _ecm.Component<gz::sim::components::Pose>(
        this->robotEntity
      );

    if (!poseComponent)
    {
      return;
    }

    gz::math::Pose3d currentPose = poseComponent->Data();

    if (!this->hasLastPose)
    {
      this->lastPose = currentPose;
      this->hasLastPose = true;
      return;
    }

    double dx = currentPose.Pos().X() - this->lastPose.Pos().X();
    double dy = currentPose.Pos().Y() - this->lastPose.Pos().Y();
    double dz = currentPose.Pos().Z() - this->lastPose.Pos().Z();

    double distanceJump = std::sqrt(dx * dx + dy * dy + dz * dz);

    double currentYaw = currentPose.Rot().Yaw();
    double lastYaw = this->lastPose.Rot().Yaw();
    double yawJump = std::abs(this->NormalizeAngle(currentYaw - lastYaw));

    // Normal cmd_vel movement is smooth.
    // Manual Gazebo transform dragging usually creates a sudden jump.
    if (distanceJump > this->maxStepDistance || yawJump > this->maxStepYaw)
    {
      auto poseCmd =
        _ecm.Component<gz::sim::components::WorldPoseCmd>(
          this->robotEntity
        );

      if (poseCmd)
      {
        poseCmd->Data() = this->lastPose;
      }
      else
      {
        _ecm.CreateComponent(
          this->robotEntity,
          gz::sim::components::WorldPoseCmd(this->lastPose)
        );
      }

      return;
    }

    this->lastPose = currentPose;
  }

private:
  void FindRobot(gz::sim::EntityComponentManager &_ecm)
  {
    this->robotEntity = _ecm.EntityByComponents(
      gz::sim::components::Name(this->robotName)
    );

    if (this->robotEntity != gz::sim::kNullEntity)
    {
      this->hasLastPose = false;
    }
  }

  double NormalizeAngle(double angle)
  {
    while (angle > M_PI)
    {
      angle -= 2.0 * M_PI;
    }

    while (angle < -M_PI)
    {
      angle += 2.0 * M_PI;
    }

    return angle;
  }

private:
  gz::sim::Entity worldEntity{gz::sim::kNullEntity};
  gz::sim::Entity robotEntity{gz::sim::kNullEntity};

  std::string robotName{"omokai_tb3_rgbd"};

  gz::math::Pose3d lastPose;
  bool hasLastPose{false};

  double maxStepDistance{0.20};
  double maxStepYaw{0.80};
};

}
}

GZ_ADD_PLUGIN(
  omokai::sim::RobotPoseGuardSystem,
  gz::sim::System,
  omokai::sim::RobotPoseGuardSystem::ISystemConfigure,
  omokai::sim::RobotPoseGuardSystem::ISystemPreUpdate
)

GZ_ADD_PLUGIN_ALIAS(
  omokai::sim::RobotPoseGuardSystem,
  "omokai::sim::RobotPoseGuardSystem"
)
