#include <algorithm>
#include <memory>
#include <string>
#include <thread>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

namespace gazebo
{
class GimbalControllerPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;

    yaw_joint_ = model_->GetJoint(GetParam(sdf, "yaw_joint", "stand_to_yaw"));
    pitch_joint_ = model_->GetJoint(GetParam(sdf, "pitch_joint", "yaw_to_pitch"));
    max_force_ = sdf->HasElement("max_force") ? sdf->Get<double>("max_force") : 20.0;
    p_gain_ = sdf->HasElement("p_gain") ? sdf->Get<double>("p_gain") : 8.0;

    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }

    node_ = std::make_shared<rclcpp::Node>(model_->GetName() + "_gimbal_controller");
    yaw_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      "/et3_lidar/target_yaw", 10,
      [this](std_msgs::msg::Float64::SharedPtr msg) {
        target_yaw_ = Clamp(msg->data, -3.14159, 3.14159);
      });
    pitch_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      "/et3_lidar/target_pitch", 10,
      [this](std_msgs::msg::Float64::SharedPtr msg) {
        target_pitch_ = Clamp(msg->data, -1.57, 1.57);
      });

    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() { executor_.spin(); });

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo &) { OnUpdate(); });
  }

  ~GimbalControllerPlugin() override
  {
    executor_.cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

private:
  static std::string GetParam(const sdf::ElementPtr & sdf, const std::string & name, const std::string & fallback)
  {
    return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
  }

  static double Clamp(double value, double low, double high)
  {
    return std::max(low, std::min(value, high));
  }

  void OnUpdate()
  {
    ApplyPositionControl(yaw_joint_, target_yaw_);
    ApplyPositionControl(pitch_joint_, target_pitch_);
  }

  void ApplyPositionControl(const physics::JointPtr & joint, double target)
  {
    if (!joint) {
      return;
    }

    const double current = joint->Position(0);
    const double force = Clamp((target - current) * p_gain_, -max_force_, max_force_);
    joint->SetForce(0, force);
  }

  physics::ModelPtr model_;
  physics::JointPtr yaw_joint_;
  physics::JointPtr pitch_joint_;
  event::ConnectionPtr update_connection_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr yaw_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_sub_;
  std::thread spin_thread_;

  double target_yaw_{0.0};
  double target_pitch_{0.0};
  double max_force_{20.0};
  double p_gain_{8.0};
};

GZ_REGISTER_MODEL_PLUGIN(GimbalControllerPlugin)
}  // namespace gazebo
