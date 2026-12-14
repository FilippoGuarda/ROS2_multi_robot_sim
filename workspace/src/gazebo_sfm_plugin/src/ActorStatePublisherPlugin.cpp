// Publishes an actor's ground-truth pose and velocity as nav_msgs/Odometry.
#include <cmath>
#include <memory>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <nav_msgs/msg/odometry.hpp>

#include "gazebo_sfm_plugin/actor_utils.hpp"

namespace gazebo_sfm_plugin
{

class ActorStatePublisherPlugin
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPostUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    if (!ecm.Component<gz::sim::components::Actor>(entity)) {
      gzerr << "ActorStatePublisherPlugin must be attached to an <actor>.\n";
      return;
    }
    entity_ = entity;
    name_ = gz::sim::scopedName(entity, ecm, "::", false);
    name_ = name_.substr(name_.rfind("::") == std::string::npos ? 0 : name_.rfind("::") + 2);
    initActorPose(ecm, entity);
    node_ = makeNode(sdf, sanitize(name_) + "_state_publisher");
    period_ = updatePeriod(sdf);
    pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS().reliable());
  }

  void PostUpdate(
    const gz::sim::UpdateInfo & info, const gz::sim::EntityComponentManager & ecm) override
  {
    if (!node_ || info.paused) {
      return;
    }
    const double now = std::chrono::duration<double>(info.simTime).count();
    const double dt = now - last_time_;
    if (dt <= 0.0 || dt < period_) {
      return;
    }
    const auto pose = actorPose(ecm, entity_);
    const auto velocity = initialised_ ?
      (pose.Pos() - last_pose_.Pos()) / dt : gz::math::Vector3d::Zero;
    const double yaw_rate = initialised_ ?
      std::remainder(pose.Rot().Yaw() - last_pose_.Rot().Yaw(), 2.0 * M_PI) / dt : 0.0;
    last_time_ = now;
    last_pose_ = pose;
    initialised_ = true;

    nav_msgs::msg::Odometry msg;
    msg.header.frame_id = "world";
    msg.header.stamp = rclcpp::Time(
      std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count(), RCL_ROS_TIME);
    msg.child_frame_id = name_;
    msg.pose.pose.position.x = pose.Pos().X();
    msg.pose.pose.position.y = pose.Pos().Y();
    msg.pose.pose.position.z = pose.Pos().Z();
    msg.pose.pose.orientation.z = std::sin(pose.Rot().Yaw() / 2.0);
    msg.pose.pose.orientation.w = std::cos(pose.Rot().Yaw() / 2.0);
    msg.twist.twist.linear.x = velocity.X();
    msg.twist.twist.linear.y = velocity.Y();
    msg.twist.twist.linear.z = velocity.Z();
    msg.twist.twist.angular.z = yaw_rate;
    pub_->publish(msg);
  }

private:
  gz::sim::Entity entity_{gz::sim::kNullEntity};
  std::string name_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  gz::math::Pose3d last_pose_;
  double last_time_{0.0};
  double period_{0.0};
  bool initialised_{false};
};

}  // namespace gazebo_sfm_plugin

GZ_ADD_PLUGIN(
  gazebo_sfm_plugin::ActorStatePublisherPlugin, gz::sim::System,
  gazebo_sfm_plugin::ActorStatePublisherPlugin::ISystemConfigure,
  gazebo_sfm_plugin::ActorStatePublisherPlugin::ISystemPostUpdate)
