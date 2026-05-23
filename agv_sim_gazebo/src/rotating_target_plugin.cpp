#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <sdf/sdf.hh>

namespace agv_sim_gazebo
{
class RotatingTargetPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;

    const std::string joint_name =
      sdf->HasElement("joint") ? sdf->Get<std::string>("joint") : "turntable_joint";
    angular_velocity_ =
      sdf->HasElement("angular_velocity") ? sdf->Get<double>("angular_velocity") : 0.30;
    max_torque_ =
      sdf->HasElement("max_torque") ? sdf->Get<double>("max_torque") : 60.0;

    joint_ = model_->GetJoint(joint_name);
    if (!joint_)
    {
      gzerr << "[RotatingTargetPlugin] Joint '" << joint_name
            << "' not found in model '" << model_->GetName() << "'.\n";
      return;
    }

    joint_->SetParam("fmax", 0, max_torque_);
    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&RotatingTargetPlugin::OnUpdate, this));
  }

private:
  void OnUpdate()
  {
    if (!joint_)
    {
      return;
    }
    joint_->SetParam("vel", 0, angular_velocity_);
    joint_->SetVelocity(0, angular_velocity_);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::JointPtr joint_;
  gazebo::event::ConnectionPtr update_connection_;
  double angular_velocity_{0.30};
  double max_torque_{60.0};
};
}  // namespace agv_sim_gazebo

GZ_REGISTER_MODEL_PLUGIN(agv_sim_gazebo::RotatingTargetPlugin)
