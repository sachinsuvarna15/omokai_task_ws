#include <chrono>
#include <memory>
#include <string>

#include <gz/common/Console.hh>

#include <gz/msgs/pose.pb.h>

#include <gz/plugin/Register.hh>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

#include <gz/transport/Node.hh>

#include <sdf/Element.hh>


namespace omokai
{
namespace sim
{

class RobotGroundTruthPosePublisherSystem
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPostUpdate
{
public:

    // ==================================================
    // CONFIGURE
    // ==================================================

    void Configure(
        const gz::sim::Entity &,
        const std::shared_ptr<const sdf::Element> &sdf,
        gz::sim::EntityComponentManager &,
        gz::sim::EventManager &) override
    {
        // ==================================================
        // DEFAULT CONFIGURATION
        // ==================================================

        this->modelName =
            "omokai_tb3_rgbd";

        this->topicName =
            "/omokai/robot_ground_truth_pose";

        this->updateRateHz =
            10.0;

        // ==================================================
        // OPTIONAL SDF PARAMETERS
        // ==================================================

        if (sdf)
        {
            if (sdf->HasElement("model_name"))
            {
                this->modelName =
                    sdf->Get<std::string>(
                        "model_name"
                    );
            }

            if (sdf->HasElement("topic"))
            {
                this->topicName =
                    sdf->Get<std::string>(
                        "topic"
                    );
            }

            if (sdf->HasElement("update_rate"))
            {
                this->updateRateHz =
                    sdf->Get<double>(
                        "update_rate"
                    );
            }
        }

        // Protect against an invalid rate.
        if (this->updateRateHz <= 0.0)
        {
            this->updateRateHz =
                10.0;
        }

        this->publishPeriodSec =
            1.0 / this->updateRateHz;

        // ==================================================
        // CREATE GAZEBO TRANSPORT PUBLISHER
        // ==================================================
        //
        // Important:
        // Advertise the topic immediately, even if the robot
        // has not been spawned yet.
        //
        // The robot entity will be discovered lazily inside
        // PostUpdate().
        // ==================================================

        this->publisher =
            this->gzNode.Advertise<
                gz::msgs::Pose
            >(
                this->topicName
            );

        if (!this->publisher)
        {
            gzerr
                << "[RobotGroundTruthPosePublisherSystem] "
                << "Failed to advertise Gazebo topic: "
                << this->topicName
                << std::endl;

            return;
        }

        this->configured = true;

        gzmsg
            << "[RobotGroundTruthPosePublisherSystem] "
            << "Started"
            << std::endl;

        gzmsg
            << "  Waiting for model: "
            << this->modelName
            << std::endl;

        gzmsg
            << "  Gazebo topic: "
            << this->topicName
            << std::endl;

        gzmsg
            << "  Publish rate: "
            << this->updateRateHz
            << " Hz simulation time"
            << std::endl;
    }


    // ==================================================
    // POST UPDATE
    // ==================================================

    void PostUpdate(
        const gz::sim::UpdateInfo &info,
        const gz::sim::EntityComponentManager &ecm
    ) override
    {
        if (!this->configured)
        {
            return;
        }

        if (info.paused)
        {
            return;
        }

        // ==================================================
        // LAZY ROBOT DISCOVERY
        // ==================================================
        //
        // The world plugin may start before the robot is
        // spawned.
        //
        // Therefore, keep searching until the model exists.
        // ==================================================

        if (
            this->robotEntity ==
            gz::sim::kNullEntity
        )
        {
            this->robotEntity =
                ecm.EntityByComponents(
                    gz::sim::components::Name(
                        this->modelName
                    )
                );

            if (
                this->robotEntity ==
                gz::sim::kNullEntity
            )
            {
                // Robot still has not appeared.
                // Do not print every simulation tick.
                return;
            }

            gzmsg
                << "[RobotGroundTruthPosePublisherSystem] "
                << "Robot found successfully"
                << std::endl;

            gzmsg
                << "  Model: "
                << this->modelName
                << std::endl;

            gzmsg
                << "  Entity ID: "
                << this->robotEntity
                << std::endl;
        }

        // ==================================================
        // SIMULATION-TIME RATE LIMIT
        // ==================================================

        const double simTimeSec =
            std::chrono::duration<double>(
                info.simTime
            ).count();

        if (this->hasPublished)
        {
            const double elapsed =
                simTimeSec -
                this->lastPublishTimeSec;

            if (
                elapsed <
                this->publishPeriodSec
            )
            {
                return;
            }
        }

        // ==================================================
        // GET TRUE ROBOT POSE
        // ==================================================

        const auto poseComponent =
            ecm.Component<
                gz::sim::components::Pose
            >(
                this->robotEntity
            );

        if (poseComponent == nullptr)
        {
            return;
        }

        const auto &pose =
            poseComponent->Data();

        // ==================================================
        // BUILD GAZEBO POSE MESSAGE
        // ==================================================

        gz::msgs::Pose msg;

        msg.set_name(
            this->modelName
        );

        msg.set_id(
            static_cast<uint64_t>(
                this->robotEntity
            )
        );

        // ---------------- POSITION ----------------

        msg.mutable_position()->set_x(
            pose.Pos().X()
        );

        msg.mutable_position()->set_y(
            pose.Pos().Y()
        );

        msg.mutable_position()->set_z(
            pose.Pos().Z()
        );

        // ---------------- ORIENTATION ----------------

        msg.mutable_orientation()->set_x(
            pose.Rot().X()
        );

        msg.mutable_orientation()->set_y(
            pose.Rot().Y()
        );

        msg.mutable_orientation()->set_z(
            pose.Rot().Z()
        );

        msg.mutable_orientation()->set_w(
            pose.Rot().W()
        );

        // ==================================================
        // PUBLISH
        // ==================================================

        this->publisher.Publish(msg);

        this->lastPublishTimeSec =
            simTimeSec;

        this->hasPublished =
            true;
    }


private:

    // ==================================================
    // CONFIGURATION
    // ==================================================

    std::string modelName;

    std::string topicName;

    double updateRateHz{
        10.0
    };

    double publishPeriodSec{
        0.1
    };


    // ==================================================
    // ROBOT ENTITY
    // ==================================================

    gz::sim::Entity robotEntity{
        gz::sim::kNullEntity
    };


    // ==================================================
    // GAZEBO TRANSPORT
    // ==================================================

    gz::transport::Node gzNode;

    gz::transport::Node::Publisher publisher;


    // ==================================================
    // TIMING
    // ==================================================

    bool hasPublished{
        false
    };

    double lastPublishTimeSec{
        0.0
    };


    // ==================================================
    // STATE
    // ==================================================

    bool configured{
        false
    };
};

}  // namespace sim
}  // namespace omokai


GZ_ADD_PLUGIN(
    omokai::sim::RobotGroundTruthPosePublisherSystem,
    gz::sim::System,
    omokai::sim::RobotGroundTruthPosePublisherSystem::ISystemConfigure,
    omokai::sim::RobotGroundTruthPosePublisherSystem::ISystemPostUpdate
)

GZ_ADD_PLUGIN_ALIAS(
    omokai::sim::RobotGroundTruthPosePublisherSystem,
    "omokai::sim::RobotGroundTruthPosePublisherSystem"
)
