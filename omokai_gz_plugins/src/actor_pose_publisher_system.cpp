#include <chrono>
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

    // ==================================================
    // CONFIGURE
    // ==================================================

    void Configure(
        const gz::sim::Entity &_entity,
        const std::shared_ptr<const sdf::Element> &_sdf,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &/*_eventMgr*/) override
    {
        (void)_entity;
        (void)_ecm;


        // ==================================================
        // ACTOR NAME
        // ==================================================

        if (_sdf->HasElement("actor_name"))
        {
            this->actorName = (
                _sdf->Get<std::string>(
                    "actor_name"
                )
            );
        }


        // ==================================================
        // POSE TOPIC
        // ==================================================

        if (_sdf->HasElement("pose_topic"))
        {
            this->poseTopic = (
                _sdf->Get<std::string>(
                    "pose_topic"
                )
            );
        }


        // ==================================================
        // UPDATE RATE
        // ==================================================
        //
        // This controls ONLY pose publication.
        //
        // It does NOT reduce:
        //
        //     Gazebo physics rate
        //     Actor movement update rate
        //     Actor animation update rate
        //
        // Default:
        //
        //     30 Hz simulation time
        // ==================================================

        if (_sdf->HasElement("update_rate"))
        {
            this->updateRate = (
                _sdf->Get<double>(
                    "update_rate"
                )
            );
        }


        // Reject zero or negative rates.

        if (this->updateRate <= 0.0)
        {
            gzwarn
                << "[ActorPosePublisherSystem] "
                << "Invalid update_rate: "
                << this->updateRate
                << " Hz. Using default 30 Hz.\n";

            this->updateRate = 30.0;
        }


        // ==================================================
        // CALCULATE PUBLISH PERIOD
        // ==================================================
        //
        // Example:
        //
        //     30 Hz
        //
        // becomes:
        //
        //     1 / 30
        //     = 0.033333 seconds
        // ==================================================

        this->publishPeriod = (
            std::chrono::duration_cast<
                std::chrono::steady_clock::duration
            >(
                std::chrono::duration<double>(
                    1.0 / this->updateRate
                )
            )
        );


        // ==================================================
        // RESET TIMING STATE
        // ==================================================

        this->lastPublishTime = (
            std::chrono::steady_clock::duration::zero()
        );

        this->firstPublish = true;


        // ==================================================
        // CREATE GAZEBO TRANSPORT PUBLISHER
        // ==================================================

        this->posePub = (
            this->node.Advertise<
                gz::msgs::Pose
            >(
                this->poseTopic
            )
        );


        // ==================================================
        // STARTUP LOGGING
        // ==================================================

        gzmsg
            << "[ActorPosePublisherSystem] Started\n";

        gzmsg
            << "[ActorPosePublisherSystem] Actor name: "
            << this->actorName
            << "\n";

        gzmsg
            << "[ActorPosePublisherSystem] Pose topic: "
            << this->poseTopic
            << "\n";

        gzmsg
            << "[ActorPosePublisherSystem] Update rate: "
            << this->updateRate
            << " Hz simulation time\n";

        gzmsg
            << "[ActorPosePublisherSystem] Publish period: "
            << (
                std::chrono::duration<double>(
                    this->publishPeriod
                ).count()
            )
            << " seconds simulation time\n";
    }


    // ==================================================
    // POST UPDATE
    // ==================================================

    void PostUpdate(
        const gz::sim::UpdateInfo &_info,
        const gz::sim::EntityComponentManager &_ecm) override
    {
        // ==================================================
        // DO NOTHING WHILE SIMULATION IS PAUSED
        // ==================================================

        if (_info.paused)
        {
            return;
        }


        // ==================================================
        // HANDLE SIMULATION TIME RESET
        // ==================================================
        //
        // Gazebo simulation time can move backwards after:
        //
        //     simulation reset
        //     world restart
        //
        // Reset the rate limiter in that situation.
        // ==================================================

        if (
            !this->firstPublish

            &&

            _info.simTime
            < this->lastPublishTime
        )
        {
            this->lastPublishTime = (
                std::chrono::steady_clock::duration::zero()
            );

            this->firstPublish = true;

            gzmsg
                << "[ActorPosePublisherSystem] "
                << "Simulation time moved backwards. "
                << "Pose publication timer reset.\n";
        }


        // ==================================================
        // SIMULATION-TIME RATE LIMIT
        // ==================================================
        //
        // Important:
        //
        //     This uses _info.simTime.
        //
        // It does NOT use wall-clock time.
        //
        // Therefore:
        //
        // At 30 Hz configured rate:
        //
        //     RTF = 1.0
        //         -> approximately 30 messages/sec wall time
        //
        //     RTF = 0.33
        //         -> approximately 10 messages/sec wall time
        //
        // But in both cases the source remains:
        //
        //     30 Hz simulation time
        // ==================================================

        if (!this->firstPublish)
        {
            const auto elapsed = (
                _info.simTime
                - this->lastPublishTime
            );

            if (elapsed < this->publishPeriod)
            {
                return;
            }
        }


        // ==================================================
        // SAVE PUBLICATION TIME
        // ==================================================
        //
        // This happens before actor processing so even if
        // the actor is temporarily unavailable, the system
        // does not search for it 1000 times per sim second.
        // ==================================================

        this->lastPublishTime = _info.simTime;

        this->firstPublish = false;


        // ==================================================
        // FIND ACTOR ONCE BY NAME
        // ==================================================

        if (
            this->actorEntity
            == gz::sim::kNullEntity
        )
        {
            this->actorEntity = (
                _ecm.EntityByComponents(
                    gz::sim::components::Name(
                        this->actorName
                    )
                )
            );


            if (
                this->actorEntity
                == gz::sim::kNullEntity
            )
            {
                return;
            }


            auto actorComp = (
                _ecm.Component<
                    gz::sim::components::Actor
                >(
                    this->actorEntity
                )
            );


            if (actorComp == nullptr)
            {
                gzerr
                    << "[ActorPosePublisherSystem] "
                    << "Entity found by name, "
                    << "but it is not an actor: "
                    << this->actorName
                    << "\n";


                this->actorEntity = (
                    gz::sim::kNullEntity
                );

                return;
            }


            this->actor = (
                gz::sim::Actor(
                    this->actorEntity
                )
            );


            if (!this->actor.Valid(_ecm))
            {
                gzerr
                    << "[ActorPosePublisherSystem] "
                    << "Actor API says entity "
                    << "is not valid: "
                    << this->actorName
                    << "\n";


                this->actorEntity = (
                    gz::sim::kNullEntity
                );

                return;
            }


            gzmsg
                << "[ActorPosePublisherSystem] "
                << "Found actor: "
                << this->actorName
                << "\n";
        }


        // ==================================================
        // GET ACTUAL ACTOR WORLD POSE
        // ==================================================

        auto worldPoseOpt = (
            this->actor.WorldPose(
                _ecm
            )
        );


        if (!worldPoseOpt.has_value())
        {
            return;
        }


        const gz::math::Pose3d worldPose = (
            worldPoseOpt.value()
        );


        // ==================================================
        // CREATE GAZEBO POSE MESSAGE
        // ==================================================

        gz::msgs::Pose msg;


        msg.set_name(
            this->actorName
        );


        // ==================================================
        // POSITION
        // ==================================================

        msg.mutable_position()->set_x(
            worldPose.Pos().X()
        );

        msg.mutable_position()->set_y(
            worldPose.Pos().Y()
        );

        msg.mutable_position()->set_z(
            worldPose.Pos().Z()
        );


        // ==================================================
        // ORIENTATION
        // ==================================================

        msg.mutable_orientation()->set_x(
            worldPose.Rot().X()
        );

        msg.mutable_orientation()->set_y(
            worldPose.Rot().Y()
        );

        msg.mutable_orientation()->set_z(
            worldPose.Rot().Z()
        );

        msg.mutable_orientation()->set_w(
            worldPose.Rot().W()
        );


        // ==================================================
        // PUBLISH
        // ==================================================

        this->posePub.Publish(
            msg
        );
    }


private:

    // ==================================================
    // ACTOR SETTINGS
    // ==================================================

    std::string actorName = (
        "walking_person_1"
    );

    std::string poseTopic = (
        "/walking_person_1/pose"
    );


    // ==================================================
    // POSE PUBLICATION RATE
    // ==================================================
    //
    // Default:
    //
    //     30 Hz simulation time
    // ==================================================

    double updateRate = 30.0;


    // Time between publications.

    std::chrono::steady_clock::duration publishPeriod = (
        std::chrono::duration_cast<
            std::chrono::steady_clock::duration
        >(
            std::chrono::duration<double>(
                1.0 / 30.0
            )
        )
    );


    // Last Gazebo simulation time at which pose was published.

    std::chrono::steady_clock::duration lastPublishTime = (
        std::chrono::steady_clock::duration::zero()
    );


    // Allows immediate first publication.

    bool firstPublish = true;


    // ==================================================
    // ACTOR ENTITY
    // ==================================================

    gz::sim::Entity actorEntity = (
        gz::sim::kNullEntity
    );

    gz::sim::Actor actor;


    // ==================================================
    // GAZEBO TRANSPORT
    // ==================================================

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
