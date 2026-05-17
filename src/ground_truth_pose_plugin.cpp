#include <memory>
#include <string>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <ignition/math/Quaternion.hh>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace gazebo
{
class GroundTruthPosePlugin : public ModelPlugin
{
  public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    node_namespace_ = GetParam(sdf, "namespace", model_->GetName());
    topic_ = GetParam(sdf, "topic", "ground_truth_pose");
    marker_topic_ = GetParam(sdf, "marker_topic", "bounding_box");
    frame_id_ = GetParam(sdf, "frame_id", "world");
    reference_model_name_ = GetParam(sdf, "reference_model", "");
    reference_link_name_ = GetParam(sdf, "reference_link", "");
    update_rate_ =
        sdf->HasElement("update_rate") ? sdf->Get<double>("update_rate") : 50.0;
    z_offset_ = sdf->HasElement("z_offset") ? sdf->Get<double>("z_offset") : 0.0;
    box_alpha_ = sdf->HasElement("box_alpha") ? sdf->Get<double>("box_alpha") : 0.8;
    box_line_width_ = sdf->HasElement("box_line_width") ? sdf->Get<double>("box_line_width") : 0.03;

    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }

    rclcpp::NodeOptions node_options;
    node_ = node_namespace_.empty()
                ? std::make_shared<rclcpp::Node>(
                      model_->GetName() + "_ground_truth_pose", node_options)
                : std::make_shared<rclcpp::Node>(model_->GetName() +
                                                     "_ground_truth_pose",
                                                 node_namespace_, node_options);
    pose_pub_ =
        node_->create_publisher<geometry_msgs::msg::PoseStamped>(topic_, 10);
    marker_pub_ =
        node_->create_publisher<visualization_msgs::msg::Marker>(marker_topic_, 10);

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info) { OnUpdate(info); });
  }

  private:
  static std::string GetParam(const sdf::ElementPtr &sdf,
                              const std::string &name,
                              const std::string &fallback)
  {
    return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    const double now = info.simTime.Double();
    if (update_rate_ > 0.0 && last_publish_time_ >= 0.0 &&
        now - last_publish_time_ < 1.0 / update_rate_)
    {
      return;
    }
    last_publish_time_ = now;

    auto pose = model_->WorldPose();
    pose.Pos().Z() += z_offset_;

    const auto bounding_box = model_->BoundingBox();
    auto reference_pose = ignition::math::Pose3d::Zero;
    auto reference_rotation_inv = ignition::math::Quaterniond::Identity;
    const bool has_reference = !reference_model_name_.empty() && !reference_link_name_.empty();

    if (has_reference)
    {
      const auto reference_model = model_->GetWorld()->ModelByName(reference_model_name_);
      if (!reference_model)
      {
        return;
      }

      const auto reference_link = reference_model->GetLink(reference_link_name_);
      if (!reference_link)
      {
        return;
      }

      reference_pose = reference_link->WorldPose();
      reference_rotation_inv = reference_pose.Rot().Inverse();
      pose.Pos() = reference_rotation_inv.RotateVector(pose.Pos() - reference_pose.Pos());
      pose.Rot() = reference_rotation_inv * pose.Rot();
    }

    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = frame_id_;
    msg.header.stamp.sec = static_cast<int32_t>(info.simTime.sec);
    msg.header.stamp.nanosec = static_cast<uint32_t>(info.simTime.nsec);
    msg.pose.position.x = pose.Pos().X();
    msg.pose.position.y = pose.Pos().Y();
    msg.pose.position.z = pose.Pos().Z();
    msg.pose.orientation.x = pose.Rot().X();
    msg.pose.orientation.y = pose.Rot().Y();
    msg.pose.orientation.z = pose.Rot().Z();
    msg.pose.orientation.w = pose.Rot().W();
    pose_pub_->publish(msg);

    visualization_msgs::msg::Marker marker;
    marker.header = msg.header;
    marker.ns = model_->GetName();
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = box_line_width_;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker.color.a = box_alpha_;

    const double x_min = bounding_box.Min().X();
    const double y_min = bounding_box.Min().Y();
    const double z_min = bounding_box.Min().Z() + z_offset_;
    const double x_max = bounding_box.Max().X();
    const double y_max = bounding_box.Max().Y();
    const double z_max = bounding_box.Max().Z() + z_offset_;
    const ignition::math::Vector3d corners[] = {
        {x_min, y_min, z_min}, {x_max, y_min, z_min},
        {x_max, y_max, z_min}, {x_min, y_max, z_min},
        {x_min, y_min, z_max}, {x_max, y_min, z_max},
        {x_max, y_max, z_max}, {x_min, y_max, z_max}};
    constexpr int edges[][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0},
                                {4, 5}, {5, 6}, {6, 7}, {7, 4},
                                {0, 4}, {1, 5}, {2, 6}, {3, 7}};

    for (const auto &edge : edges)
    {
      for (const int corner_index : edge)
      {
        auto point = corners[corner_index];
        if (has_reference)
        {
          point = reference_rotation_inv.RotateVector(point - reference_pose.Pos());
        }
        geometry_msgs::msg::Point ros_point;
        ros_point.x = point.X();
        ros_point.y = point.Y();
        ros_point.z = point.Z();
        marker.points.push_back(ros_point);
      }
    }

    marker_pub_->publish(marker);
  }

  physics::ModelPtr model_;
  event::ConnectionPtr update_connection_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

  std::string node_namespace_;
  std::string topic_;
  std::string marker_topic_;
  std::string frame_id_;
  std::string reference_model_name_;
  std::string reference_link_name_;
  double update_rate_{50.0};
  double z_offset_{0.0};
  double box_alpha_{0.8};
  double box_line_width_{0.03};
  double last_publish_time_{-1.0};
};

GZ_REGISTER_MODEL_PLUGIN(GroundTruthPosePlugin)
} // namespace gazebo
