#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include <auto_aim_interfaces/msg/control.hpp>
#include <auto_aim_interfaces/msg/motor_info.hpp>
#include <auto_aim_interfaces/msg/motor_infos.hpp>
#include <class_simulator/position_pid_controller.hpp>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace gazebo
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kRadiansToDegrees = 180.0 / kPi;
constexpr double kFeedbackPeriodSeconds = 0.02;
} // namespace

class GimbalControllerPlugin : public ModelPlugin
{
  public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;

    node_namespace_ = GetParam(sdf, "namespace", "");
    mode_ = GetParam(sdf, "mode", "joint");
    yaw_joint_name_ = GetParam(sdf, "yaw_joint", "stand_to_yaw");
    pitch_joint_name_ = GetParam(sdf, "pitch_joint", "yaw_to_pitch");
    yaw_joint_ = model_->GetJoint(yaw_joint_name_);
    pitch_joint_ = model_->GetJoint(pitch_joint_name_);
    tripod_link_ = model_->GetLink(GetParam(sdf, "tripod_link", "tripod_link"));
    gimbal_link_ = model_->GetLink(GetParam(sdf, "gimbal_link", "gimbal_link"));
    camera_link_ = model_->GetLink(GetParam(sdf, "camera_link", "camera_link"));
    const auto pid_config = MakePositionPidConfig(sdf);
    yaw_controller_.SetConfig(pid_config);
    pitch_controller_.SetConfig(pid_config);
    gimbal_yaw_offset_ = sdf->HasElement("gimbal_yaw_offset")
                             ? sdf->Get<double>("gimbal_yaw_offset")
                             : 0.0;
    pivot_in_tripod_ = sdf->HasElement("pivot")
                           ? sdf->Get<ignition::math::Vector3d>("pivot")
                           : ignition::math::Vector3d(0, 0, 0.09);

    if (mode_ == "link_pose" && tripod_link_ && gimbal_link_)
    {
      const auto tripod_pose = tripod_link_->WorldPose();
      const auto gimbal_pose = gimbal_link_->WorldPose();
      const auto tripod_rotation_inv = tripod_pose.Rot().Inverse();
      const auto pivot_world =
          tripod_pose.Pos() + tripod_pose.Rot().RotateVector(pivot_in_tripod_);
      gimbal_offset_from_pivot_ =
          tripod_rotation_inv.RotateVector(gimbal_pose.Pos() - pivot_world);
      gimbal_initial_rotation_ = tripod_rotation_inv * gimbal_pose.Rot();
      if (camera_link_)
      {
        const auto camera_pose = camera_link_->WorldPose();
        const auto gimbal_rotation_inv = gimbal_pose.Rot().Inverse();
        camera_offset_from_gimbal_ = gimbal_rotation_inv.RotateVector(
            camera_pose.Pos() - gimbal_pose.Pos());
        camera_initial_rotation_ = gimbal_rotation_inv * camera_pose.Rot();
        camera_link_->SetKinematic(true);
      }
      gimbal_link_->SetKinematic(true);
    }

    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }

    rclcpp::NodeOptions node_options;
    node_options.append_parameter_override("use_sim_time", true);
    const auto node_name =
        GetParam(sdf, "node_name", model_->GetName() + "_gimbal_controller");
    node_ = node_namespace_.empty()
                ? std::make_shared<rclcpp::Node>(node_name, node_options)
                : std::make_shared<rclcpp::Node>(node_name, node_namespace_,
                                                 node_options);
    node_->declare_parameter("command_source.use_lidar",
                             GetBoolParam(sdf, "use_lidar", true));

    yaw_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
        "et3_lidar/target_yaw", 10,
        [this](std_msgs::msg::Float64::SharedPtr msg)
        { SetTargetAngles(Clamp(msg->data, -kPi, kPi), GetTargetPitch()); });
    pitch_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
        "et3_lidar/target_pitch", 10,
        [this](std_msgs::msg::Float64::SharedPtr msg) {
          SetTargetAngles(GetTargetYaw(),
                          Clamp(msg->data, -kPi / 2.0, kPi / 2.0));
        });
    control_sub_ =
        node_->create_subscription<auto_aim_interfaces::msg::Control>(
            "tracker/control", 10,
            [this](auto_aim_interfaces::msg::Control::SharedPtr msg)
            {
              if (msg->has_target)
              {
                SetLidarAngles(Clamp(msg->yaw * kDegreesToRadians, -kPi, kPi),
                               Clamp(msg->pitch * kDegreesToRadians, -kPi / 2.0,
                                     kPi / 2.0));
              }
              else if (!UseLidarFallback())
              {
                return;
              }

              if (!IsMotorEnabled())
              {
                return;
              }

              const auto [yaw, pitch] = GetLidarAngles();
              SetTargetAngles(yaw, pitch);
            });
    enable_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "controller/enable_motor", 10,
        [this](std_msgs::msg::Bool::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          motor_enabled_ = msg->data;
        });
    const auto lidar_target_topic =
        GetParam(sdf, "lidar_target_topic", "/lidar/tracker/target");
    target_pose_sub_ =
        node_->create_subscription<geometry_msgs::msg::PoseStamped>(
            lidar_target_topic, 10,
            [this](geometry_msgs::msg::PoseStamped::SharedPtr msg)
            {
              SetLidarAngles(
                  Clamp(std::atan2(msg->pose.position.y, msg->pose.position.x),
                        -kPi, kPi),
                  -Clamp(std::atan2(msg->pose.position.z, msg->pose.position.x),
                         -kPi / 2.0, kPi / 2.0));
            });
    motor_infos_pub_ =
        node_->create_publisher<auto_aim_interfaces::msg::MotorInfos>(
            "tracker/motor_info", 10);
    joint_states_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
        "/joint_states", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);

    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() { executor_.spin(); });

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info) { OnUpdate(info); });
  }

  ~GimbalControllerPlugin() override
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

  static double GetDoubleParam(const sdf::ElementPtr &sdf,
                               const std::string &name, double fallback)
  {
    return sdf->HasElement(name) ? sdf->Get<double>(name) : fallback;
  }

  static bool GetBoolParam(const sdf::ElementPtr &sdf, const std::string &name,
                           bool fallback)
  {
    return sdf->HasElement(name) ? sdf->Get<bool>(name) : fallback;
  }

  static class_simulator::PositionPidConfig
  MakePositionPidConfig(const sdf::ElementPtr &sdf)
  {
    class_simulator::PositionPidConfig config;
    config.p_gain = GetDoubleParam(sdf, "p_gain", config.p_gain);
    config.i_gain = GetDoubleParam(sdf, "i_gain", config.i_gain);
    config.d_gain = GetDoubleParam(sdf, "d_gain", config.d_gain);
    config.max_effort = GetDoubleParam(sdf, "max_force", config.max_effort);
    config.integral_limit =
        GetDoubleParam(sdf, "integral_limit", config.integral_limit);
    config.max_dt = GetDoubleParam(sdf, "max_control_dt", config.max_dt);
    return config;
  }

  static double Clamp(double value, double low, double high)
  {
    return std::max(low, std::min(value, high));
  }

  static double ToSeconds(const common::Time &time)
  {
    return static_cast<double>(time.sec) +
           static_cast<double>(time.nsec) * 1e-9;
  }

  static rclcpp::Time ToRosTime(const common::Time &time)
  {
    return rclcpp::Time(time.sec, static_cast<uint32_t>(time.nsec),
                        RCL_ROS_TIME);
  }

  double GetTargetYaw()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return target_yaw_;
  }

  double GetTargetPitch()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return target_pitch_;
  }

  bool IsMotorEnabled()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return motor_enabled_;
  }

  bool UseLidarFallback()
  {
    return node_->get_parameter("command_source.use_lidar").as_bool();
  }

  void SetLidarAngles(double yaw, double pitch)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    lidar_yaw_angle_ = yaw;
    lidar_pitch_angle_ = pitch;
  }

  std::pair<double, double> GetLidarAngles()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return {lidar_yaw_angle_, lidar_pitch_angle_};
  }

  void SetTargetAngles(double yaw, double pitch)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    target_yaw_ = yaw;
    target_pitch_ = pitch;
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double control_dt = CalculateControlDt(info.simTime);
    double target_yaw = 0.0;
    double target_pitch = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      target_yaw = target_yaw_;
      target_pitch = target_pitch_;
    }

    if (mode_ == "link_pose")
    {
      ApplyLinkPoseControl(target_yaw, target_pitch);
    }
    else
    {
      ApplyPositionControl(yaw_joint_, yaw_controller_, target_yaw, control_dt);
      ApplyPositionControl(pitch_joint_, pitch_controller_, target_pitch,
                           control_dt);
      UpdateJointState(target_yaw, target_pitch);
    }

    PublishFeedbackAndJointStates(ToRosTime(info.simTime));
  }

  double CalculateControlDt(const common::Time &sim_time)
  {
    const double sim_time_seconds = ToSeconds(sim_time);
    double dt = 0.0;
    if (has_last_update_time_)
    {
      dt = sim_time_seconds - last_update_time_seconds_;
      if (!std::isfinite(dt) || dt < 0.0)
      {
        yaw_controller_.Reset();
        pitch_controller_.Reset();
        dt = 0.0;
      }
    }

    last_update_time_seconds_ = sim_time_seconds;
    has_last_update_time_ = true;
    return dt;
  }

  void ApplyPositionControl(const physics::JointPtr &joint,
                            class_simulator::PositionPidController &controller,
                            double target, double dt)
  {
    if (!joint)
    {
      return;
    }

    const double current = joint->Position(0);
    const double force = controller.Update(target, current, dt);
    joint->SetForce(0, force);
  }

  void ApplyLinkPoseControl(double target_yaw, double target_pitch)
  {
    if (!tripod_link_ || !gimbal_link_)
    {
      return;
    }

    const auto tripod_pose = tripod_link_->WorldPose();
    const auto pivot_world =
        tripod_pose.Pos() + tripod_pose.Rot().RotateVector(pivot_in_tripod_);
    const ignition::math::Quaterniond command_rotation(0.0, target_pitch,
                                                       target_yaw);
    const ignition::math::Quaterniond gimbal_yaw_offset_rotation(
        0.0, 0.0, gimbal_yaw_offset_);
    const auto world_rotation = tripod_pose.Rot() * command_rotation;
    const auto gimbal_rotation =
        world_rotation * gimbal_yaw_offset_rotation * gimbal_initial_rotation_;
    const auto gimbal_position =
        pivot_world + world_rotation.RotateVector(gimbal_offset_from_pivot_);
    const ignition::math::Pose3d gimbal_pose(gimbal_position, gimbal_rotation);

    gimbal_link_->SetWorldPose(gimbal_pose);
    gimbal_link_->SetLinearVel(ignition::math::Vector3d::Zero);
    gimbal_link_->SetAngularVel(ignition::math::Vector3d::Zero);

    if (camera_link_)
    {
      const auto camera_position =
          gimbal_position +
          gimbal_rotation.RotateVector(camera_offset_from_gimbal_);
      camera_link_->SetWorldPose(ignition::math::Pose3d(
          camera_position, gimbal_rotation * camera_initial_rotation_));
      camera_link_->SetLinearVel(ignition::math::Vector3d::Zero);
      camera_link_->SetAngularVel(ignition::math::Vector3d::Zero);
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    current_yaw_ = target_yaw;
    current_pitch_ = target_pitch;
  }

  void UpdateJointState(double target_yaw, double target_pitch)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_yaw_ = yaw_joint_ ? yaw_joint_->Position(0) : target_yaw;
    current_pitch_ = pitch_joint_ ? pitch_joint_->Position(0) : target_pitch;
  }

  void PublishFeedbackAndJointStates(const rclcpp::Time &now)
  {
    if (last_feedback_time_.nanoseconds() != 0 &&
        (now - last_feedback_time_).seconds() < kFeedbackPeriodSeconds)
    {
      return;
    }
    last_feedback_time_ = now;

    double current_yaw = 0.0;
    double current_pitch = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      current_yaw = current_yaw_;
      current_pitch = current_pitch_;
    }

    PublishMotorInfo(now, current_yaw, current_pitch);
    PublishJointStates(now, current_yaw, current_pitch);
    PublishTransforms(now, current_yaw, current_pitch);
  }

  void PublishMotorInfo(const rclcpp::Time &stamp, double yaw, double pitch)
  {
    auto motor_infos_msg = auto_aim_interfaces::msg::MotorInfos();
    motor_infos_msg.header.stamp = stamp;

    auto yaw_msg = auto_aim_interfaces::msg::MotorInfo();
    yaw_msg.name = "yaw";
    yaw_msg.current = 0.0F;
    yaw_msg.speed = 0.0F;
    yaw_msg.angle = static_cast<float>(yaw * kRadiansToDegrees);
    motor_infos_msg.motors.push_back(yaw_msg);

    auto pitch_msg = auto_aim_interfaces::msg::MotorInfo();
    pitch_msg.name = "pitch";
    pitch_msg.current = 0.0F;
    pitch_msg.speed = 0.0F;
    pitch_msg.angle = static_cast<float>(pitch * kRadiansToDegrees);
    motor_infos_msg.motors.push_back(pitch_msg);

    motor_infos_pub_->publish(motor_infos_msg);
  }

  void PublishJointStates(const rclcpp::Time &stamp, double yaw, double pitch)
  {
    auto joint_state_msg = sensor_msgs::msg::JointState();
    joint_state_msg.header.stamp = stamp;
    joint_state_msg.name = {yaw_joint_name_, pitch_joint_name_};
    joint_state_msg.position = {yaw, pitch};
    joint_states_pub_->publish(joint_state_msg);
  }

  void PublishTransforms(const rclcpp::Time &stamp, double yaw, double pitch)
  {
    if (!tf_broadcaster_)
    {
      return;
    }

    geometry_msgs::msg::TransformStamped yaw_transform;
    yaw_transform.header.stamp = stamp;
    yaw_transform.header.frame_id = "tripod_link";
    yaw_transform.child_frame_id = "gimbal_yaw_link";
    yaw_transform.transform.translation.z = pivot_in_tripod_.Z();
    SetYawRotation(yaw_transform, yaw);

    geometry_msgs::msg::TransformStamped pitch_transform;
    pitch_transform.header.stamp = stamp;
    pitch_transform.header.frame_id = "gimbal_yaw_link";
    pitch_transform.child_frame_id = "gimbal_link";
    SetPitchRotation(pitch_transform, pitch);

    tf_broadcaster_->sendTransform({yaw_transform, pitch_transform});
  }

  static void SetYawRotation(geometry_msgs::msg::TransformStamped &transform,
                             double yaw)
  {
    transform.transform.rotation.z = std::sin(yaw * 0.5);
    transform.transform.rotation.w = std::cos(yaw * 0.5);
  }

  static void SetPitchRotation(geometry_msgs::msg::TransformStamped &transform,
                               double pitch)
  {
    transform.transform.rotation.y = std::sin(pitch * 0.5);
    transform.transform.rotation.w = std::cos(pitch * 0.5);
  }

  physics::ModelPtr model_;
  physics::JointPtr yaw_joint_;
  physics::JointPtr pitch_joint_;
  physics::LinkPtr tripod_link_;
  physics::LinkPtr gimbal_link_;
  physics::LinkPtr camera_link_;
  ignition::math::Pose3d tripod_to_gimbal_pose_;
  ignition::math::Pose3d gimbal_to_camera_pose_;
  ignition::math::Vector3d pivot_in_tripod_;
  ignition::math::Vector3d gimbal_offset_from_pivot_;
  ignition::math::Vector3d camera_offset_from_gimbal_;
  ignition::math::Quaterniond gimbal_initial_rotation_;
  ignition::math::Quaterniond camera_initial_rotation_;
  event::ConnectionPtr update_connection_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr yaw_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pitch_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Control>::SharedPtr
      control_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      target_pose_sub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::MotorInfos>::SharedPtr
      motor_infos_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::thread spin_thread_;
  std::mutex state_mutex_;

  std::string mode_{"joint"};
  std::string node_namespace_;
  std::string yaw_joint_name_{"stand_to_yaw"};
  std::string pitch_joint_name_{"yaw_to_pitch"};
  double target_yaw_{0.0};
  double target_pitch_{0.0};
  double lidar_yaw_angle_{0.0};
  double lidar_pitch_angle_{0.0};
  double current_yaw_{0.0};
  double current_pitch_{0.0};
  class_simulator::PositionPidController yaw_controller_;
  class_simulator::PositionPidController pitch_controller_;
  double gimbal_yaw_offset_{0.0};
  double last_update_time_seconds_{0.0};
  bool has_last_update_time_{false};
  bool motor_enabled_{true};
  rclcpp::Time last_feedback_time_{0, 0, RCL_ROS_TIME};
};

GZ_REGISTER_MODEL_PLUGIN(GimbalControllerPlugin)
} // namespace gazebo
