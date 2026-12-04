#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Pose.hh>

#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/pose.pb.h>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>

#include <sdf/sdf.hh>

#include <mutex>
#include <string>

namespace omokai
{
namespace sim
{

class HumanProxyController:
  public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*_eventMgr*/) override
  {
    this->model = gz::sim::Model(_entity);

    if (!this->model.Valid(_ecm))
    {
      gzerr << "[HumanProxyController] Invalid model entity." << std::endl;
      return;
    }

    if (_sdf && _sdf->HasElement("cmd_pose_topic"))
    {
      this->cmdPoseTopic = _sdf->Get<std::string>("cmd_pose_topic");
    }

    if (_sdf && _sdf->HasElement("pose_topic"))
    {
      this->poseTopic = _sdf->Get<std::string>("pose_topic");
    }

    this->node.Subscribe(
      this->cmdPoseTopic,
      &HumanProxyController::OnPoseCmd,
      this
    );

    this->posePub = this->node.Advertise<gz::msgs::Pose>(this->poseTopic);

    auto poseComp = _ecm.Component<gz::sim::components::Pose>(_entity);

    if (poseComp)
    {
      this->currentPose = poseComp->Data();
      this->targetPose = poseComp->Data();
    }
    else
    {
      this->currentPose = gz::math::Pose3d(0, 0, 0.85, 0, 0, 0);
      this->targetPose = this->currentPose;

      _ecm.CreateComponent(
        _entity,
        gz::sim::components::Pose(this->currentPose)
      );
    }

    gzmsg << "[HumanProxyController] Loaded for model: "
          << this->model.Name(_ecm)
          << std::endl;

    gzmsg << "[HumanProxyController] Listening on: "
          << this->cmdPoseTopic
          << std::endl;

    gzmsg << "[HumanProxyController] Publishing on: "
          << this->poseTopic
          << std::endl;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
    {
      return;
    }

    if (!this->model.Valid(_ecm))
    {
      return;
    }

    auto entity = this->model.Entity();

    auto poseComp = _ecm.Component<gz::sim::components::Pose>(entity);

    if (!poseComp)
    {
      _ecm.CreateComponent(
        entity,
        gz::sim::components::Pose(this->currentPose)
      );
      return;
    }

    bool shouldMove = false;
    gz::math::Pose3d poseToSet;

    {
      std::lock_guard<std::mutex> lock(this->mutex);

      if (this->hasTargetPose)
      {
        poseToSet = this->targetPose;
        shouldMove = true;
        this->hasTargetPose = false;
      }
    }

    if (shouldMove)
    {
      // Send real Gazebo model pose command
      this->model.SetWorldPoseCmd(_ecm, poseToSet);

      // Keep internal pose synced for publishing
      this->currentPose = poseToSet;
    }
    else
    {
      this->currentPose = poseComp->Data();
    }

    gz::msgs::Pose msg;

    msg.mutable_position()->set_x(this->currentPose.Pos().X());
    msg.mutable_position()->set_y(this->currentPose.Pos().Y());
    msg.mutable_position()->set_z(this->currentPose.Pos().Z());

    msg.mutable_orientation()->set_x(this->currentPose.Rot().X());
    msg.mutable_orientation()->set_y(this->currentPose.Rot().Y());
    msg.mutable_orientation()->set_z(this->currentPose.Rot().Z());
    msg.mutable_orientation()->set_w(this->currentPose.Rot().W());

    this->posePub.Publish(msg);
  }

private:
  void OnPoseCmd(const gz::msgs::Pose &_msg)
  {
    gz::math::Vector3d pos(
      _msg.position().x(),
      _msg.position().y(),
      _msg.position().z()
    );

    gz::math::Quaterniond rot = gz::math::Quaterniond::Identity;

    if (_msg.has_orientation())
    {
      rot = gz::math::Quaterniond(
        _msg.orientation().w(),
        _msg.orientation().x(),
        _msg.orientation().y(),
        _msg.orientation().z()
      );
    }

    std::lock_guard<std::mutex> lock(this->mutex);

    this->targetPose = gz::math::Pose3d(pos, rot);
    this->hasTargetPose = true;

    gzmsg << "[HumanProxyController] New target pose: "
          << pos.X() << ", "
          << pos.Y() << ", "
          << pos.Z()
          << std::endl;
  }

private:
  gz::sim::Model model{gz::sim::kNullEntity};

  gz::transport::Node node;
  gz::transport::Node::Publisher posePub;

  std::string cmdPoseTopic{"/human_proxy/cmd_pose"};
  std::string poseTopic{"/human_proxy/pose"};

  std::mutex mutex;

  gz::math::Pose3d currentPose{0, 0, 0.85, 0, 0, 0};
  gz::math::Pose3d targetPose{0, 0, 0.85, 0, 0, 0};

  bool hasTargetPose{false};
};

}
}

GZ_ADD_PLUGIN(
  omokai::sim::HumanProxyController,
  gz::sim::System,
  omokai::sim::HumanProxyController::ISystemConfigure,
  omokai::sim::HumanProxyController::ISystemPreUpdate
)

GZ_ADD_PLUGIN_ALIAS(
  omokai::sim::HumanProxyController,
  "omokai::sim::HumanProxyController"
)
