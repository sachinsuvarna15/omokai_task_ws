#include <string>

#include <gz/plugin/Register.hh>

#include <gz/sim/Actor.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include <gz/sim/components/Name.hh>
#include <gz/sim/components/PoseCmd.hh>

#include <sdf/Element.hh>

namespace omokai
{
namespace sim
{

class HumanCollisionProxySystem:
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

    if (_sdf->HasElement("actor_name"))
    {
      this->actorName = _sdf->Get<std::string>("actor_name");
    }

    if (_sdf->HasElement("proxy_name"))
    {
      this->proxyName = _sdf->Get<std::string>("proxy_name");
    }

    if (_sdf->HasElement("proxy_z"))
    {
      this->proxyZ = _sdf->Get<double>("proxy_z");
    }

    this->FindEntities(_ecm);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo &,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (this->actorEntity == gz::sim::kNullEntity ||
        this->proxyEntity == gz::sim::kNullEntity)
    {
      this->FindEntities(_ecm);
      return;
    }

    gz::sim::Actor actor(this->actorEntity);
    auto actorPoseOpt = actor.WorldPose(_ecm);

    if (!actorPoseOpt.has_value())
    {
      return;
    }

    auto proxyPose = actorPoseOpt.value();

    // Collision cylinder center height.
    proxyPose.Pos().Z(this->proxyZ);

    auto poseCmd =
      _ecm.Component<gz::sim::components::WorldPoseCmd>(
        this->proxyEntity
      );

    if (poseCmd)
    {
      poseCmd->Data() = proxyPose;
    }
    else
    {
      _ecm.CreateComponent(
        this->proxyEntity,
        gz::sim::components::WorldPoseCmd(proxyPose)
      );
    }
  }

private:
  void FindEntities(gz::sim::EntityComponentManager &_ecm)
  {
    // IMPORTANT:
    // Do not search using components::Actor().
    // In Gazebo Sim 8, EntityByComponents(Name, Actor) tries to compare
    // sdf::Actor internally and causes compile error.
    this->actorEntity = _ecm.EntityByComponents(
      gz::sim::components::Name(this->actorName)
    );

    this->proxyEntity = _ecm.EntityByComponents(
      gz::sim::components::Name(this->proxyName)
    );
  }

private:
  gz::sim::Entity worldEntity{gz::sim::kNullEntity};
  gz::sim::Entity actorEntity{gz::sim::kNullEntity};
  gz::sim::Entity proxyEntity{gz::sim::kNullEntity};

  std::string actorName{"walking_person_1"};
  std::string proxyName{"walking_person_collision_1"};

  double proxyZ{0.85};
};

}
}

GZ_ADD_PLUGIN(
  omokai::sim::HumanCollisionProxySystem,
  gz::sim::System,
  omokai::sim::HumanCollisionProxySystem::ISystemConfigure,
  omokai::sim::HumanCollisionProxySystem::ISystemPreUpdate
)

GZ_ADD_PLUGIN_ALIAS(
  omokai::sim::HumanCollisionProxySystem,
  "omokai::sim::HumanCollisionProxySystem"
)
