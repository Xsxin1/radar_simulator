#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <gazebo/common/Time.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/msg/twist.hpp>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>

namespace gazebo
{
class Rmua19ControllerPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    node_namespace_ = GetParam(sdf, "namespace", "");
    topic_ = GetParam(sdf, "topic", "cmd_vel");
    linear_speed_scale_ = sdf->HasElement("linear_speed_scale")
                              ? sdf->Get<double>("linear_speed_scale")
                              : 1.0;
    yaw_speed_scale_ = sdf->HasElement("yaw_speed_scale")
                           ? sdf->Get<double>("yaw_speed_scale")
                           : 1.0;
    command_timeout_ = sdf->HasElement("command_timeout")
                           ? sdf->Get<double>("command_timeout")
                           : 0.5;
    linear_accel_ = sdf->HasElement("linear_accel")
                        ? sdf->Get<double>("linear_accel")
                        : 4.0;
    yaw_accel_ = sdf->HasElement("yaw_accel")
                     ? sdf->Get<double>("yaw_accel")
                     : 16.0;

    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }

    rclcpp::NodeOptions node_options;
    const auto node_name = model_->GetName() + "_rmua19_controller";
    node_ = node_namespace_.empty()
                ? std::make_shared<rclcpp::Node>(node_name, node_options)
                : std::make_shared<rclcpp::Node>(node_name, node_namespace_,
                                                 node_options);
    last_command_time_ = node_->now();
    last_update_time_ = model_->GetWorld()->SimTime();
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
        [this](const common::UpdateInfo &) { OnUpdate(); });
  }

  ~Rmua19ControllerPlugin() override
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

  static double Approach(double current, double target, double max_delta)
  {
    if (target > current)
    {
      return std::min(target, current + max_delta);
    }
    return std::max(target, current - max_delta);
  }

  void OnUpdate()
  {
    geometry_msgs::msg::Twist command;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      const double age = (node_->now() - last_command_time_).seconds();
      if (age <= command_timeout_)
      {
        command = command_;
      }
    }

    const auto now = model_->GetWorld()->SimTime();
    double dt = (now - last_update_time_).Double();
    last_update_time_ = now;
    if (dt <= 0.0 || dt > 0.1)
    {
      dt = 0.001;
    }

    const double target_body_x =
        Clamp(command.linear.x, -1.0, 1.0) * linear_speed_scale_;
    const double target_body_y =
        Clamp(command.linear.y, -1.0, 1.0) * linear_speed_scale_;
    const double target_yaw_rate =
        Clamp(command.angular.z, -30.0, 30.0) * yaw_speed_scale_;

    body_x_ = Approach(body_x_, target_body_x, linear_accel_ * dt);
    body_y_ = Approach(body_y_, target_body_y, linear_accel_ * dt);
    yaw_rate_ = Approach(yaw_rate_, target_yaw_rate, yaw_accel_ * dt);

    const double yaw = model_->WorldPose().Rot().Yaw();
    const double cos_yaw = std::cos(yaw);
    const double sin_yaw = std::sin(yaw);
    const double world_x = cos_yaw * body_x_ - sin_yaw * body_y_;
    const double world_y = sin_yaw * body_x_ + cos_yaw * body_y_;
    const double world_z = model_->WorldLinearVel().Z();

    model_->SetLinearVel(ignition::math::Vector3d(world_x, world_y, world_z));
    model_->SetAngularVel(ignition::math::Vector3d(0.0, 0.0, yaw_rate_));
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
  common::Time last_update_time_;

  std::string node_namespace_;
  std::string topic_{"cmd_vel"};
  double linear_speed_scale_{1.0};
  double yaw_speed_scale_{1.0};
  double command_timeout_{0.5};
  double linear_accel_{4.0};
  double yaw_accel_{16.0};
  double body_x_{0.0};
  double body_y_{0.0};
  double yaw_rate_{0.0};
};

GZ_REGISTER_MODEL_PLUGIN(Rmua19ControllerPlugin)
} // namespace gazebo
