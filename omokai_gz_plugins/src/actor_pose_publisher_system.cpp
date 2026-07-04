#include <string>

#include <gz/plugin/Register.hh>

#include <gz/math/Pose3.hh>

#include <gz/msgs/pose.pb.h>

#include <gz/sim/Actor.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>

#include <gz/transport/Node.hh>

#include <sdf/Element.hh>


namespace omokai
{
namespace sim
{

class ActorPosePublisherSystem:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
public:
    void Configure(
        const gz::sim::Entity &_entity,
        const std::shared_ptr<const sdf::Element> &_sdf,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &/*_eventMgr*/) override
    {
        (void)_entity;
        (void)_ecm;

        if (_sdf->HasElement("actor_name"))
        {
            this->actorName = _sdf->Get<std::string>("actor_name");
        }

        if (_sdf->HasElement("pose_topic"))
        {
            this->poseTopic = _sdf->Get<std::string>("pose_topic");
        }

        this->posePub = this->node.Advertise<gz::msgs::Pose>(
            this->poseTopic
        );

        gzmsg << "[ActorPosePublisherSystem] Started\n";
        gzmsg << "[ActorPosePublisherSystem] Actor name: "
              << this->actorName << "\n";
        gzmsg << "[ActorPosePublisherSystem] Pose topic: "
              << this->poseTopic << "\n";
    }

    void PostUpdate(
        const gz::sim::UpdateInfo &_info,
        const gz::sim::EntityComponentManager &_ecm) override
    {
        if (_info.paused)
        {
            return;
        }

        // Find actor once by name.
        if (this->actorEntity == gz::sim::kNullEntity)
        {
            this->actorEntity = _ecm.EntityByComponents(
                gz::sim::components::Name(this->actorName)
            );

            if (this->actorEntity == gz::sim::kNullEntity)
            {
                return;
            }

            auto actorComp =
                _ecm.Component<gz::sim::components::Actor>(this->actorEntity);

            if (actorComp == nullptr)
            {
                gzerr << "[ActorPosePublisherSystem] Entity found by name, "
                      << "but it is not an actor: "
                      << this->actorName << "\n";

                this->actorEntity = gz::sim::kNullEntity;
                return;
            }

            this->actor = gz::sim::Actor(this->actorEntity);

            if (!this->actor.Valid(_ecm))
            {
                gzerr << "[ActorPosePublisherSystem] Actor API says entity "
                      << "is not valid: " << this->actorName << "\n";

                this->actorEntity = gz::sim::kNullEntity;
                return;
            }

            gzmsg << "[ActorPosePublisherSystem] Found actor: "
                  << this->actorName << "\n";
        }

        // Get actual visual/world pose of moving actor.
        auto worldPoseOpt = this->actor.WorldPose(_ecm);

        if (!worldPoseOpt.has_value())
        {
            return;
        }

        const gz::math::Pose3d worldPose = worldPoseOpt.value();

        gz::msgs::Pose msg;

        msg.set_name(this->actorName);

        msg.mutable_position()->set_x(worldPose.Pos().X());
        msg.mutable_position()->set_y(worldPose.Pos().Y());
        msg.mutable_position()->set_z(worldPose.Pos().Z());

        msg.mutable_orientation()->set_x(worldPose.Rot().X());
        msg.mutable_orientation()->set_y(worldPose.Rot().Y());
        msg.mutable_orientation()->set_z(worldPose.Rot().Z());
        msg.mutable_orientation()->set_w(worldPose.Rot().W());

        this->posePub.Publish(msg);
    }

private:
    std::string actorName = "walking_person_1";
    std::string poseTopic = "/walking_person_1/pose";

    gz::sim::Entity actorEntity = gz::sim::kNullEntity;
    gz::sim::Actor actor;

    gz::transport::Node node;
    gz::transport::Node::Publisher posePub;
};

}
}


GZ_ADD_PLUGIN(
    omokai::sim::ActorPosePublisherSystem,
    gz::sim::System,
    omokai::sim::ActorPosePublisherSystem::ISystemConfigure,
    omokai::sim::ActorPosePublisherSystem::ISystemPostUpdate
)

GZ_ADD_PLUGIN_ALIAS(
    omokai::sim::ActorPosePublisherSystem,
    "omokai::sim::ActorPosePublisherSystem"
)
