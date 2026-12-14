// Drives an actor from a geometry_msgs/Twist on cmd_vel (world-frame x/y).
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

#include "gazebo_sfm_plugin/actor_utils.hpp"

namespace gazebo_sfm_plugin
{

class ActorVelocitySubscriberPlugin
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    if (!ecm.Component<gz::sim::components::Actor>(entity)) {
      gzerr << "ActorVelocitySubscriberPlugin must be attached to an <actor>.\n";
      return;
    }
    entity_ = entity;
    initActorPose(ecm, entity);
    gz::sim::Actor(entity).SetAnimationName(
      ecm, sdf->Get<std::string>("animation_name", "walking").first);
    animation_factor_ = sdf->Get<double>("animation_factor", 5.1).first;
    period_ = updatePeriod(sdf);
    node_ = makeNode(sdf, "velocity_subscriber_" + std::to_string(entity));
    sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(1),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        vx_ = msg->linear.x;
        vy_ = msg->linear.y;
      });
    // Kept for the plugin's lifetime: building an executor on every step is costly.
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!node_) {
      return;
    }
    executor_->spin_some();  // The callback runs on this thread, so no locking
    if (info.paused) {
      return;
    }
    const double now = std::chrono::duration<double>(info.simTime).count();
    const double dt = now - last_time_;
    if (dt <= 0.0 || dt < period_) {
      return;
    }
    last_time_ = now;
    if (vx_ == 0.0 && vy_ == 0.0) {
      return;
    }
    const auto pose = actorPose(ecm, entity_);
    setActorPose(
      ecm, entity_, pose.Pos().X() + vx_ * dt, pose.Pos().Y() + vy_ * dt,
      std::atan2(vy_, vx_));
    advanceAnimation(
      ecm, entity_, animation_time_, std::hypot(vx_, vy_) * dt * animation_factor_);
  }

private:
  gz::sim::Entity entity_{gz::sim::kNullEntity};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::chrono::steady_clock::duration animation_time_{0};
  double vx_{0.0};
  double vy_{0.0};
  double animation_factor_{5.1};
  double last_time_{0.0};
  double period_{0.0};
};

}  // namespace gazebo_sfm_plugin

GZ_ADD_PLUGIN(
  gazebo_sfm_plugin::ActorVelocitySubscriberPlugin, gz::sim::System,
  gazebo_sfm_plugin::ActorVelocitySubscriberPlugin::ISystemConfigure,
  gazebo_sfm_plugin::ActorVelocitySubscriberPlugin::ISystemPreUpdate)
