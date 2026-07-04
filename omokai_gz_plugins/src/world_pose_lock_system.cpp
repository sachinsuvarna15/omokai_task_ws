#include <cmath>
#include <set>
#include <string>
#include <unordered_map>

#include <gz/plugin/Register.hh>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>

#include <sdf/Element.hh>

namespace omokai
{
namespace sim
{

class WorldPoseLockSystem:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity &,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &) override
  {
    sdf::Element *sdfElem = const_cast<sdf::Element *>(_sdf.get());

    if (sdfElem && sdfElem->HasElement("allow_model"))
    {
      auto elem = sdfElem->GetElement("allow_model");

      while (elem)
      {
        this->allowedModels.insert(elem->Get<std::string>());
        elem = elem->GetNextElement("allow_model");
      }
    }

    if (_sdf->HasElement("max_step_distance"))
    {
      this->maxStepDistance = _sdf->Get<double>("max_step_distance");
    }

    if (_sdf->HasElement("max_step_rotation"))
    {
      this->maxStepRotation = _sdf->Get<double>("max_step_rotation");
    }
  }

  void PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
    {
      return;
    }

    _ecm.Each<
      gz::sim::components::Name,
      gz::sim::components::Pose>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::Name *_name,
          const gz::sim::components::Pose *_pose) -> bool
      {
        auto modelComp =
          _ecm.Component<gz::sim::components::Model>(_entity);

        if (!modelComp)
        {
          return true;
        }

        const std::string modelName = _name->Data();

        if (this->allowedModels.count(modelName) > 0)
        {
          return true;
        }

        gz::math::Pose3d currentPose = _pose->Data();

        if (this->lockedPoses.count(_entity) == 0)
        {
          this->lockedPoses[_entity] = currentPose;
          return true;
        }

        gz::math::Pose3d lockedPose = this->lockedPoses[_entity];

        double dx = currentPose.Pos().X() - lockedPose.Pos().X();
        double dy = currentPose.Pos().Y() - lockedPose.Pos().Y();
        double dz = currentPose.Pos().Z() - lockedPose.Pos().Z();

        double distanceJump = std::sqrt(dx * dx + dy * dy + dz * dz);

        gz::math::Vector3d currentRpy = currentPose.Rot().Euler();
        gz::math::Vector3d lockedRpy = lockedPose.Rot().Euler();

        double rollJump = std::abs(
          this->NormalizeAngle(currentRpy.X() - lockedRpy.X())
        );

        double pitchJump = std::abs(
          this->NormalizeAngle(currentRpy.Y() - lockedRpy.Y())
        );

        double yawJump = std::abs(
          this->NormalizeAngle(currentRpy.Z() - lockedRpy.Z())
        );

        bool moved =
          distanceJump > this->maxStepDistance;

        bool rotated =
          rollJump > this->maxStepRotation ||
          pitchJump > this->maxStepRotation ||
          yawJump > this->maxStepRotation;

        if (moved || rotated)
        {
          auto poseCmd =
            _ecm.Component<gz::sim::components::WorldPoseCmd>(_entity);

          if (poseCmd)
          {
            poseCmd->Data() = lockedPose;
          }
          else
          {
            _ecm.CreateComponent(
              _entity,
              gz::sim::components::WorldPoseCmd(lockedPose)
            );
          }
        }

        return true;
      });
  }

private:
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
  std::set<std::string> allowedModels;
  std::unordered_map<gz::sim::Entity, gz::math::Pose3d> lockedPoses;

  double maxStepDistance{0.005};
  double maxStepRotation{0.005};
};

}
}

GZ_ADD_PLUGIN(
  omokai::sim::WorldPoseLockSystem,
  gz::sim::System,
  omokai::sim::WorldPoseLockSystem::ISystemConfigure,
  omokai::sim::WorldPoseLockSystem::ISystemPreUpdate
)

GZ_ADD_PLUGIN_ALIAS(
  omokai::sim::WorldPoseLockSystem,
  "omokai::sim::WorldPoseLockSystem"
)
