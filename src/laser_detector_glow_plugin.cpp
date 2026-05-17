#include <algorithm>
#include <cctype>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace gazebo
{
class LaserDetectorGlowPlugin : public ModelPlugin
{
  enum class GlowState
  {
    Off,
    Red,
    Blue,
    Purple,
  };

  struct Color
  {
    double r;
    double g;
    double b;
    double a;
  };

  struct MaterialColors
  {
    Color ambient;
    Color diffuse;
    Color emissive;
  };

  public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    node_namespace_ = GetParam(sdf, "namespace", "/drone");
    topic_ = GetParam(sdf, "topic", "laser_detector_glow");
    link_name_ = GetParam(sdf, "link_name", "laserdetector_Link");
    visual_name_ = GetParam(sdf, "visual_name", "laserdetector_visual");
    republish_rate_ = sdf->HasElement("republish_rate")
                          ? sdf->Get<double>("republish_rate")
                          : 1.0;

    const auto initial_state = ParseState(GetParam(sdf, "initial_state", "off"))
                                   .value_or(GlowState::Off);
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_ = initial_state;
      dirty_ = true;
    }

    scoped_link_name_ = model_->GetScopedName() + "::" + link_name_;
    scoped_visual_name_ = scoped_link_name_ + "::" + visual_name_;

    gazebo_node_ = transport::NodePtr(new transport::Node());
    gazebo_node_->Init(model_->GetWorld()->Name());
    visual_pub_ = gazebo_node_->Advertise<msgs::Visual>("~/visual");

    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }

    rclcpp::NodeOptions node_options;
    const auto node_name = model_->GetName() + "_laser_detector_glow";
    node_ = node_namespace_.empty()
                ? std::make_shared<rclcpp::Node>(node_name, node_options)
                : std::make_shared<rclcpp::Node>(node_name, node_namespace_,
                                                 node_options);
    state_sub_ = node_->create_subscription<std_msgs::msg::String>(
        topic_, 10,
        [this](std_msgs::msg::String::SharedPtr msg)
        {
          const auto parsed = ParseState(msg->data);
          if (!parsed.has_value())
          {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "Ignoring laser detector glow state '%s'; "
                                 "expected off, false, red, blue, or purple",
                                 msg->data.c_str());
            return;
          }

          std::lock_guard<std::mutex> lock(state_mutex_);
          if (state_ != parsed.value())
          {
            state_ = parsed.value();
            dirty_ = true;
          }
        });

    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() { executor_.spin(); });

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info) { OnUpdate(info); });
  }

  ~LaserDetectorGlowPlugin() override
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

  static std::optional<GlowState> ParseState(std::string value)
  {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return std::tolower(c); });

    if (value == "off" || value == "false" || value == "0" || value == "none" ||
        value == "unlit" || value == "black")
    {
      return GlowState::Off;
    }
    if (value == "on" || value == "true" || value == "1")
    {
      return GlowState::Blue;
    }
    if (value == "red")
    {
      return GlowState::Red;
    }
    if (value == "blue")
    {
      return GlowState::Blue;
    }
    if (value == "purple")
    {
      return GlowState::Purple;
    }
    return std::nullopt;
  }

  static MaterialColors ColorsForState(GlowState state)
  {
    switch (state)
    {
    case GlowState::Red:
      return {{0.2, 0.0, 0.0, 1.0}, {1.0, 0.0, 0.0, 1.0}, {1.0, 0.0, 0.0, 1.0}};
    case GlowState::Blue:
      return {
          {0.0, 0.05, 0.2, 1.0}, {0.0, 0.2, 1.0, 1.0}, {0.0, 0.35, 1.0, 1.0}};
    case GlowState::Purple:
      return {
          {0.15, 0.0, 0.2, 1.0}, {0.6, 0.0, 1.0, 1.0}, {0.8, 0.0, 1.0, 1.0}};
    case GlowState::Off:
    default:
      return {{0.08, 0.08, 0.08, 1.0},
              {0.18, 0.18, 0.18, 1.0},
              {0.1, 0.1, 0.1, 1.0}};
    }
  }

  static void SetColor(msgs::Color *target, const Color &color)
  {
    target->set_r(color.r);
    target->set_g(color.g);
    target->set_b(color.b);
    target->set_a(color.a);
  }

  void OnUpdate(const common::UpdateInfo &info)
  {
    GlowState state;
    bool should_publish = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const double now = info.simTime.Double();
      const double interval =
          republish_rate_ > 0.0 ? 1.0 / republish_rate_ : 0.0;
      should_publish =
          dirty_ || (interval > 0.0 && now - last_publish_time_ >= interval);
      if (!should_publish)
      {
        return;
      }

      state = state_;
      dirty_ = false;
      last_publish_time_ = now;
    }

    PublishVisual(state);
  }

  void PublishVisual(GlowState state)
  {
    if (!visual_pub_)
    {
      return;
    }

    const auto colors = ColorsForState(state);
    msgs::Visual visual_msg;
    visual_msg.set_name(scoped_visual_name_);
    visual_msg.set_parent_name(scoped_link_name_);
    visual_msg.set_visible(true);

    auto *material = visual_msg.mutable_material();
    SetColor(material->mutable_ambient(), colors.ambient);
    SetColor(material->mutable_diffuse(), colors.diffuse);
    SetColor(material->mutable_emissive(), colors.emissive);

    visual_pub_->Publish(visual_msg);
  }

  physics::ModelPtr model_;
  event::ConnectionPtr update_connection_;

  transport::NodePtr gazebo_node_;
  transport::PublisherPtr visual_pub_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  std::thread spin_thread_;

  std::mutex state_mutex_;
  GlowState state_{GlowState::Off};
  bool dirty_{true};
  double last_publish_time_{0.0};

  std::string node_namespace_{"/drone"};
  std::string topic_{"laser_detector_glow"};
  std::string link_name_{"laserdetector_Link"};
  std::string visual_name_{"laserdetector_visual"};
  std::string scoped_link_name_;
  std::string scoped_visual_name_;
  double republish_rate_{1.0};
};

GZ_REGISTER_MODEL_PLUGIN(LaserDetectorGlowPlugin)
} // namespace gazebo
