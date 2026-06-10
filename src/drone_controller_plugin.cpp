#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/msg/twist.hpp>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>

namespace gazebo
{
class DroneControllerPlugin : public ModelPlugin
{
  public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    ConfigureKinematicModel();
    node_namespace_ = GetParam(sdf, "namespace", "");
    topic_ = GetParam(sdf, "topic", "cmd_vel");
    linear_speed_scale_ = sdf->HasElement("linear_speed_scale")
                              ? sdf->Get<double>("linear_speed_scale")
                              : 1.0;
    yaw_speed_scale_ = sdf->HasElement("yaw_speed_scale")
                           ? sdf->Get<double>("yaw_speed_scale")
                           : 1.0;
    roll_speed_scale_ = sdf->HasElement("roll_speed_scale")
                            ? sdf->Get<double>("roll_speed_scale")
                            : yaw_speed_scale_;
    command_timeout_ = sdf->HasElement("command_timeout")
                           ? sdf->Get<double>("command_timeout")
                           : command_timeout_;
    last_update_time_ = model_->GetWorld()->SimTime().Double();

    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }

    rclcpp::NodeOptions node_options;
    const auto node_name = model_->GetName() + "_drone_controller";
    node_ = node_namespace_.empty()
                ? std::make_shared<rclcpp::Node>(node_name, node_options)
                : std::make_shared<rclcpp::Node>(node_name, node_namespace_,
                                                 node_options);
    last_command_time_ = node_->now();
    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        topic_, 10,
        [this](geometry_msgs::msg::Twist::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lock(command_mutex_);
          command_ = *msg;
          last_command_time_ = node_->now();
        });

    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() { executor_.spin(); });

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info) { OnUpdate(info); });
  }

  ~DroneControllerPlugin() override
  {
    executor_.cancel();
    if (spin_thread_.joinable())
    {
      spin_thread_.join();
    }
  }

  private:
  static std::string GetParam(const sdf::ElementPtr &sdf,
                              const std::string &name,
                              const std::string &fallback)
  {
    return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
  }

  static double Clamp(double value, double low, double high)
  {
    return std::max(low, std::min(value, high));
  }

  void ConfigureKinematicModel()
  {
    model_->SetGravityMode(false);
    model_->SetSelfCollide(false);
    model_->SetCollideMode("none");

    for (const auto &link : model_->GetLinks())
    {
      if (!link)
      {
        continue;
      }
      link->SetGravityMode(false);
      link->SetSelfCollide(false);
      link->SetKinematic(true);
      link->SetCollideMode("none");
      link->SetLinearVel(ignition::math::Vector3d::Zero);
      link->SetAngularVel(ignition::math::Vector3d::Zero);
    }
  }

  void StopPhysicalMotion()
  {
    model_->SetLinearVel(ignition::math::Vector3d::Zero);
    model_->SetAngularVel(ignition::math::Vector3d::Zero);
    for (const auto &link : model_->GetLinks())
    {
      if (!link)
      {
        continue;
      }
      link->SetLinearVel(ignition::math::Vector3d::Zero);
      link->SetAngularVel(ignition::math::Vector3d::Zero);
    }
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    double dt = info.simTime.Double() - last_update_time_;
    last_update_time_ = info.simTime.Double();
    if (dt <= 0.0 || !std::isfinite(dt))
    {
      return;
    }
    dt = std::min(dt, 0.1);

    geometry_msgs::msg::Twist command;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      const double age = (node_->now() - last_command_time_).seconds();
      if (command_timeout_ <= 0.0 || age <= command_timeout_)
      {
        command = command_;
      }
    }

    const double body_x =
        Clamp(command.linear.x, -1.0, 1.0) * linear_speed_scale_;
    const double body_y =
        Clamp(command.linear.y, -1.0, 1.0) * linear_speed_scale_;
    const double world_z =
        Clamp(command.linear.z, -1.0, 1.0) * linear_speed_scale_;
    const double yaw_rate =
        Clamp(command.angular.z, -1.0, 1.0) * yaw_speed_scale_;
    const double roll_rate =
        Clamp(command.angular.x, -1.0, 1.0) * roll_speed_scale_;

    const double yaw = model_->WorldPose().Rot().Yaw();
    const double cos_yaw = std::cos(yaw);
    const double sin_yaw = std::sin(yaw);
    const double world_x = cos_yaw * body_x - sin_yaw * body_y;
    const double world_y = sin_yaw * body_x + cos_yaw * body_y;

    auto pose = model_->WorldPose();
    pose.Pos() += ignition::math::Vector3d(world_x * dt, world_y * dt,
                                           world_z * dt);
    pose.Rot().Euler(pose.Rot().Roll() + roll_rate * dt, pose.Rot().Pitch(),
                     pose.Rot().Yaw() + yaw_rate * dt);

    model_->SetWorldPose(pose);
    StopPhysicalMotion();
  }

  physics::ModelPtr model_;
  event::ConnectionPtr update_connection_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  std::thread spin_thread_;

  std::mutex command_mutex_;
  geometry_msgs::msg::Twist command_;
  rclcpp::Time last_command_time_;

  std::string node_namespace_;
  std::string topic_{"/drone/cmd_vel"};
  double linear_speed_scale_{1.0};
  double yaw_speed_scale_{1.0};
  double roll_speed_scale_{1.0};
  double command_timeout_{2.0};
  double last_update_time_{0.0};
};

GZ_REGISTER_MODEL_PLUGIN(DroneControllerPlugin)
} // namespace gazebo
