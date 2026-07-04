#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/plugin/Register.hh>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include <gz/msgs/pose.pb.h>

#include <gz/sim/Actor.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>

#include <gz/transport/Node.hh>

namespace omokai
{
namespace sim
{

class ActorControllerSystem:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &/*_ecm*/,
    gz::sim::EventManager &/*_eventMgr*/) override
  {
    this->worldEntity = _entity;

    if (_sdf->HasElement("actor_name"))
      this->actorName = _sdf->Get<std::string>("actor_name");

    if (_sdf->HasElement("goal_topic"))
      this->goalTopic = _sdf->Get<std::string>("goal_topic");

    if (_sdf->HasElement("pose_topic"))
      this->poseTopic = _sdf->Get<std::string>("pose_topic");

    if (_sdf->HasElement("speed"))
      this->speed = _sdf->Get<double>("speed");

    this->posePub = this->gzNode.Advertise<gz::msgs::Pose>(this->poseTopic);

    this->gzNode.Subscribe(
      this->goalTopic,
      &ActorControllerSystem::OnGoal,
      this
    );

    gzmsg << "[Omokai ActorControllerSystem] Loaded\n";
    gzmsg << "  actor_name: " << this->actorName << "\n";
    gzmsg << "  goal_topic: " << this->goalTopic << "\n";
    gzmsg << "  pose_topic: " << this->poseTopic << "\n";
    gzmsg << "  speed: " << this->speed << "\n";
  }

  void PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;

    if (!this->actor.Valid(_ecm))
    {
      this->FindActor(_ecm);
      return;
    }

    if (!this->initialized)
    {
      auto worldPoseOpt = this->actor.WorldPose(_ecm);

      if (!worldPoseOpt)
        return;

      this->spawnWorldPose = *worldPoseOpt;
      this->controlledWorldPose = this->spawnWorldPose;

      this->initialized = true;

      gzmsg << "[Omokai ActorControllerSystem] Initialized actor at: "
            << this->spawnWorldPose.Pos().X() << ", "
            << this->spawnWorldPose.Pos().Y() << ", "
            << this->spawnWorldPose.Pos().Z() << "\n";
    }

    // IMPORTANT:
    // If no goal has been received, do not touch actor trajectory or animation.
    // This keeps the actor stopped at spawn.
    bool goalActive = false;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      goalActive = this->hasGoal;
    }

    if (!goalActive)
    {
      auto actualPose = this->actor.WorldPose(_ecm);

      if (actualPose)
        this->PublishPose(*actualPose);

      return;
    }

    double dt = 0.001;

    if (this->lastSimTimeInitialized)
    {
      const auto dtDuration = _info.simTime - this->lastSimTime;
      dt = std::chrono::duration<double>(dtDuration).count();

      if (dt <= 0.0 || dt > 1.0)
        dt = 0.001;
    }

    this->lastSimTime = _info.simTime;
    this->lastSimTimeInitialized = true;

    bool movingNow = false;

    {
      std::lock_guard<std::mutex> lock(this->mutex);

      if (this->hasGoal)
      {
        gz::math::Vector3d current = this->controlledWorldPose.Pos();

        gz::math::Vector3d diff(
          this->goal.X() - current.X(),
          this->goal.Y() - current.Y(),
          0.0
        );

        double dist = diff.Length();

        if (dist < this->goalTolerance)
        {
          this->hasGoal = false;
          movingNow = false;
        }
        else
        {
          movingNow = true;

          gz::math::Vector3d direction = diff.Normalized();

          double step = this->speed * dt;
          if (step > dist)
            step = dist;

          gz::math::Vector3d next = current + direction * step;

          double yaw = std::atan2(direction.Y(), direction.X());

          this->controlledWorldPose.Pos().X() = next.X();
          this->controlledWorldPose.Pos().Y() = next.Y();

          // Keep actor height from spawn. Ignore goal z.
          this->controlledWorldPose.Pos().Z() = this->spawnWorldPose.Pos().Z();

          this->controlledWorldPose.Rot() = gz::math::Quaterniond(
            0.0,
            0.0,
            yaw
          );

          this->animationTime += dt;
        }
      }
    }

    double relX =
      this->controlledWorldPose.Pos().X() - this->spawnWorldPose.Pos().X();

    double relY =
      this->controlledWorldPose.Pos().Y() - this->spawnWorldPose.Pos().Y();

    double relYaw =
      this->controlledWorldPose.Rot().Yaw() - this->spawnWorldPose.Rot().Yaw();

    gz::math::Pose3d trajectoryPose(
      relX,
      relY,
      0.0,
      0.0,
      0.0,
      relYaw
    );

    this->actor.SetTrajectoryPose(_ecm, trajectoryPose);

    if (movingNow)
    {
      this->actor.SetAnimationName(_ecm, "walking");

      auto animDuration =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(this->animationTime)
        );

      this->actor.SetAnimationTime(_ecm, animDuration);
    }

    auto actualPoseAfterUpdate = this->actor.WorldPose(_ecm);

    if (actualPoseAfterUpdate)
      this->PublishPose(*actualPoseAfterUpdate);
    else
      this->PublishPose(this->controlledWorldPose);
  }

private:
  void FindActor(gz::sim::EntityComponentManager &_ecm)
  {
    gz::sim::Entity foundEntity = gz::sim::kNullEntity;

    _ecm.Each<gz::sim::components::Name, gz::sim::components::Actor>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::Name *_name,
          const gz::sim::components::Actor *) -> bool
      {
        const std::string name = _name->Data();

        if (name == this->actorName)
        {
          foundEntity = _entity;
          return false;
        }

        return true;
      }
    );

    if (foundEntity != gz::sim::kNullEntity)
    {
      this->actor = gz::sim::Actor(foundEntity);

      gzmsg << "[Omokai ActorControllerSystem] Found actor: "
            << this->actorName << "\n";
    }
  }

  void OnGoal(const gz::msgs::Pose &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);

    this->goal.Set(
      _msg.position().x(),
      _msg.position().y(),
      _msg.position().z()
    );

    this->hasGoal = true;
    this->animationTime = 0.0;

    gzmsg << "[Omokai ActorControllerSystem] New goal: "
          << this->goal.X() << ", "
          << this->goal.Y() << ", "
          << this->goal.Z() << "\n";
  }

  void PublishPose(const gz::math::Pose3d &_pose)
  {
    gz::msgs::Pose msg;

    msg.set_name(this->actorName);

    msg.mutable_position()->set_x(_pose.Pos().X());
    msg.mutable_position()->set_y(_pose.Pos().Y());
    msg.mutable_position()->set_z(_pose.Pos().Z());

    msg.mutable_orientation()->set_x(_pose.Rot().X());
    msg.mutable_orientation()->set_y(_pose.Rot().Y());
    msg.mutable_orientation()->set_z(_pose.Rot().Z());
    msg.mutable_orientation()->set_w(_pose.Rot().W());

    this->posePub.Publish(msg);
  }

private:
  gz::sim::Entity worldEntity{gz::sim::kNullEntity};
  gz::sim::Actor actor{gz::sim::kNullEntity};

  std::string actorName{"walking_person_1"};
  std::string goalTopic{"/human_actor/goal"};
  std::string poseTopic{"/human_actor/pose"};

  double speed{0.4};
  double goalTolerance{0.02};
  double animationTime{0.0};

  bool hasGoal{false};
  bool initialized{false};

  gz::math::Vector3d goal{0.0, 0.0, 0.0};

  gz::math::Pose3d spawnWorldPose;
  gz::math::Pose3d controlledWorldPose;

  std::mutex mutex;

  gz::transport::Node gzNode;
  gz::transport::Node::Publisher posePub;

  std::chrono::steady_clock::duration lastSimTime;
  bool lastSimTimeInitialized{false};
};

}
}

GZ_ADD_PLUGIN(
  omokai::sim::ActorControllerSystem,
  gz::sim::System,
  omokai::sim::ActorControllerSystem::ISystemConfigure,
  omokai::sim::ActorControllerSystem::ISystemPreUpdate
)

GZ_ADD_PLUGIN_ALIAS(
  omokai::sim::ActorControllerSystem,
  "omokai::sim::ActorControllerSystem"
)
