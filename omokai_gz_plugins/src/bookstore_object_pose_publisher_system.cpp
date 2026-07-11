#include <chrono>
#include <string>
#include <vector>

#include <gz/plugin/Register.hh>

#include <gz/math/Pose3.hh>

#include <gz/msgs/pose.pb.h>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

#include <gz/transport/Node.hh>

#include <sdf/Element.hh>


namespace omokai
{
namespace sim
{

class BookstoreObjectPosePublisherSystem:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
public:

    // ==================================================
    // TARGET OBJECT DATA
    // ==================================================

    struct TrackedObject
    {
        // ==============================================
        // CONSTRUCTOR
        // ==============================================
        //
        // Explicitly initializes the required object name
        // and topic.
        //
        // Remaining members use their default initializers.
        //
        // This removes:
        //
        // warning: missing initializer for member
        // TrackedObject::publisher
        // ==============================================

        TrackedObject(
            const std::string &_name,
            const std::string &_topic
        )
            : name(_name),
              topic(_topic)
        {
        }


        // ==============================================
        // OBJECT NAME
        // ==============================================

        std::string name;


        // ==============================================
        // GAZEBO POSE TOPIC
        // ==============================================

        std::string topic;


        // ==============================================
        // CACHED GAZEBO ENTITY
        // ==============================================

        gz::sim::Entity entity = (
            gz::sim::kNullEntity
        );


        // ==============================================
        // GAZEBO TRANSPORT PUBLISHER
        // ==============================================

        gz::transport::Node::Publisher publisher{};


        // ==============================================
        // OBJECT FOUND STATE
        // ==============================================

        bool found = false;
    };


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
        // UPDATE RATE
        // ==================================================
        //
        // This controls only pose publication.
        //
        // It does NOT change:
        //
        //     Gazebo physics rate
        //     object physics
        //     actor motion
        //     robot motion
        //
        // Default:
        //
        //     10 Hz simulation time
        // ==================================================

        if (_sdf->HasElement("update_rate"))
        {
            this->updateRate = (
                _sdf->Get<double>(
                    "update_rate"
                )
            );
        }


        if (this->updateRate <= 0.0)
        {
            gzwarn
                << "[BookstoreObjectPosePublisherSystem] "
                << "Invalid update_rate: "
                << this->updateRate
                << " Hz. Using default 10 Hz.\n";

            this->updateRate = 10.0;
        }


        // ==================================================
        // PUBLISH PERIOD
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


        this->lastPublishTime = (
            std::chrono::steady_clock::duration::zero()
        );


        this->firstPublish = true;


        // ==================================================
        // CONFIGURE THE THREE TRACKED OBJECTS
        // ==================================================

        this->trackedObjects = {

            TrackedObject(
                "water_bottle_1",
                "/bookstore/water_bottle_1/pose"
            ),

            TrackedObject(
                "lunch_bag_1",
                "/bookstore/lunch_bag_1/pose"
            ),

            TrackedObject(
                "dry_bag_1",
                "/bookstore/dry_bag_1/pose"
            )

        };


        // ==================================================
        // CREATE GAZEBO TRANSPORT PUBLISHERS
        // ==================================================

        for (auto &object : this->trackedObjects)
        {
            object.publisher = (
                this->node.Advertise<
                    gz::msgs::Pose
                >(
                    object.topic
                )
            );
        }


        // ==================================================
        // STARTUP LOGGING
        // ==================================================

        gzmsg
            << "[BookstoreObjectPosePublisherSystem] "
            << "Started\n";


        gzmsg
            << "[BookstoreObjectPosePublisherSystem] "
            << "Update rate: "
            << this->updateRate
            << " Hz simulation time\n";


        gzmsg
            << "[BookstoreObjectPosePublisherSystem] "
            << "Publish period: "
            << (
                std::chrono::duration<double>(
                    this->publishPeriod
                ).count()
            )
            << " seconds simulation time\n";


        for (const auto &object : this->trackedObjects)
        {
            gzmsg
                << "[BookstoreObjectPosePublisherSystem] "
                << "Tracking object: "
                << object.name
                << " -> "
                << object.topic
                << "\n";
        }
    }


    // ==================================================
    // POST UPDATE
    // ==================================================

    void PostUpdate(
        const gz::sim::UpdateInfo &_info,
        const gz::sim::EntityComponentManager &_ecm) override
    {
        // ==================================================
        // IGNORE PAUSED SIMULATION
        // ==================================================

        if (_info.paused)
        {
            return;
        }


        // ==================================================
        // HANDLE SIMULATION RESET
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


            // Force object entities to be found again.

            for (auto &object : this->trackedObjects)
            {
                object.entity = (
                    gz::sim::kNullEntity
                );


                object.found = false;
            }


            gzmsg
                << "[BookstoreObjectPosePublisherSystem] "
                << "Simulation time moved backwards. "
                << "Resetting publication timer and "
                << "cached entities.\n";
        }


        // ==================================================
        // SIMULATION-TIME RATE LIMIT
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


        this->lastPublishTime = (
            _info.simTime
        );


        this->firstPublish = false;


        // ==================================================
        // PROCESS ONLY THE THREE TARGET OBJECTS
        // ==================================================

        for (auto &object : this->trackedObjects)
        {
            // ==============================================
            // FIND ENTITY ONCE
            // ==============================================

            if (
                object.entity
                == gz::sim::kNullEntity
            )
            {
                object.entity = (
                    _ecm.EntityByComponents(

                        gz::sim::components::Name(
                            object.name
                        ),

                        gz::sim::components::Model()
                    )
                );


                if (
                    object.entity
                    == gz::sim::kNullEntity
                )
                {
                    // Object may be spawned later.
                    // Try again on the next publication cycle.

                    continue;
                }


                if (!object.found)
                {
                    gzmsg
                        << "[BookstoreObjectPosePublisherSystem] "
                        << "Found object: "
                        << object.name
                        << " | entity ID: "
                        << object.entity
                        << "\n";


                    object.found = true;
                }
            }


            // ==============================================
            // GET TRUE WORLD POSE
            // ==============================================

            const gz::math::Pose3d worldPose = (
                gz::sim::worldPose(
                    object.entity,
                    _ecm
                )
            );


            // ==============================================
            // BUILD SMALL GAZEBO POSE MESSAGE
            // ==============================================

            gz::msgs::Pose msg;


            msg.set_name(
                object.name
            );


            // ==============================================
            // POSITION
            // ==============================================

            msg.mutable_position()->set_x(
                worldPose.Pos().X()
            );


            msg.mutable_position()->set_y(
                worldPose.Pos().Y()
            );


            msg.mutable_position()->set_z(
                worldPose.Pos().Z()
            );


            // ==============================================
            // ORIENTATION
            // ==============================================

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


            // ==============================================
            // PUBLISH
            // ==============================================

            object.publisher.Publish(
                msg
            );
        }
    }


private:

    // ==================================================
    // TRACKED OBJECTS
    // ==================================================

    std::vector<TrackedObject> trackedObjects;


    // ==================================================
    // PUBLICATION RATE
    // ==================================================

    double updateRate = 10.0;


    // ==================================================
    // TIME BETWEEN PUBLICATIONS
    // ==================================================

    std::chrono::steady_clock::duration publishPeriod = (
        std::chrono::duration_cast<
            std::chrono::steady_clock::duration
        >(
            std::chrono::duration<double>(
                1.0 / 10.0
            )
        )
    );


    // ==================================================
    // LAST GAZEBO SIMULATION TIME PUBLISHED
    // ==================================================

    std::chrono::steady_clock::duration lastPublishTime = (
        std::chrono::steady_clock::duration::zero()
    );


    // ==================================================
    // ALLOW IMMEDIATE FIRST PUBLICATION
    // ==================================================

    bool firstPublish = true;


    // ==================================================
    // GAZEBO TRANSPORT
    // ==================================================

    gz::transport::Node node;
};

}
}


// ==================================================
// REGISTER PLUGIN
// ==================================================

GZ_ADD_PLUGIN(
    omokai::sim::BookstoreObjectPosePublisherSystem,
    gz::sim::System,
    omokai::sim::BookstoreObjectPosePublisherSystem::ISystemConfigure,
    omokai::sim::BookstoreObjectPosePublisherSystem::ISystemPostUpdate
)


GZ_ADD_PLUGIN_ALIAS(
    omokai::sim::BookstoreObjectPosePublisherSystem,
    "omokai::sim::BookstoreObjectPosePublisherSystem"
)
