// Helpers shared by the Gazebo Sim systems in this package.
#ifndef GAZEBO_SFM_PLUGIN__ACTOR_UTILS_HPP_
#define GAZEBO_SFM_PLUGIN__ACTOR_UTILS_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/sim/Actor.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Pose.hh>
#include <rclcpp/rclcpp.hpp>

namespace gazebo_sfm_plugin
{

// An actor's world pose is (origin pose) * (trajectory pose). We leave only the
// height in the origin and drive x, y and heading through the trajectory pose.
// Safe to call from several systems attached to the same actor.
inline void initActorPose(gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity)
{
  if (ecm.Component<gz::sim::components::TrajectoryPose>(entity)) {
    return;  // Already initialised (this also stops the SDF script from playing)
  }
  gz::math::Pose3d initial;
  if (auto pose = ecm.Component<gz::sim::components::Pose>(entity)) {
    initial = pose->Data();
    *pose = gz::sim::components::Pose(
      gz::math::Pose3d(0, 0, initial.Pos().Z(), 0, 0, 0));
  }
  ecm.CreateComponent(
    entity, gz::sim::components::TrajectoryPose(
      gz::math::Pose3d(initial.Pos().X(), initial.Pos().Y(), 0, 0, 0, initial.Rot().Yaw())));
}

inline gz::math::Pose3d actorPose(
  const gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity)
{
  gz::math::Pose3d origin, trajectory;
  if (auto c = ecm.Component<gz::sim::components::Pose>(entity)) {
    origin = c->Data();
  }
  if (auto c = ecm.Component<gz::sim::components::TrajectoryPose>(entity)) {
    trajectory = c->Data();
  }
  return gz::math::Pose3d(
    trajectory.Pos().X(), trajectory.Pos().Y(), origin.Pos().Z(),
    0, 0, trajectory.Rot().Yaw());
}

inline void setActorPose(
  gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity,
  double x, double y, double yaw)
{
  gz::sim::Actor actor(entity);
  actor.SetTrajectoryPose(ecm, gz::math::Pose3d(x, y, 0, 0, 0, yaw));
  ecm.SetChanged(
    entity, gz::sim::components::TrajectoryPose::typeId,
    gz::sim::ComponentState::OneTimeChange);
}

// Advance the walking animation in proportion to the distance covered.
inline void advanceAnimation(
  gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity,
  std::chrono::steady_clock::duration & animation_time, double seconds)
{
  animation_time += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(seconds));
  gz::sim::Actor actor(entity);
  actor.SetAnimationTime(ecm, animation_time);
  ecm.SetChanged(
    entity, gz::sim::components::AnimationTime::typeId,
    gz::sim::ComponentState::OneTimeChange);
}

// Build an rclcpp node from the <ros><namespace/><remapping/></ros> SDF block,
// the same syntax the Gazebo Classic plugins used.
inline rclcpp::Node::SharedPtr makeNode(
  const std::shared_ptr<const sdf::Element> & sdf, const std::string & node_name)
{
  std::vector<std::string> args = {"--ros-args"};
  std::string ns;
  auto element = std::const_pointer_cast<sdf::Element>(sdf);
  if (element->HasElement("ros")) {
    auto ros = element->GetElement("ros");
    if (ros->HasElement("namespace")) {
      ns = ros->Get<std::string>("namespace");
    }
    if (ros->HasElement("remapping")) {
      for (auto r = ros->GetElement("remapping"); r; r = r->GetNextElement("remapping")) {
        args.push_back("-r");
        args.push_back(r->Get<std::string>());
      }
    }
  }
  if (!ns.empty() && ns.front() != '/') {
    ns = "/" + ns;
  }
  if (!rclcpp::ok()) {
    // Gazebo owns SIGINT/SIGTERM: rclcpp must not shut its context down under us.
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  }
  rclcpp::NodeOptions options;
  options.arguments(args);
  options.use_global_arguments(false);
  return std::make_shared<rclcpp::Node>(node_name, ns, options);
}

inline double updatePeriod(const std::shared_ptr<const sdf::Element> & sdf)
{
  const double rate = sdf->Get<double>("update_rate", 0.0).first;
  return rate > 0.0 ? 1.0 / rate : 0.0;
}

// Node names only allow [A-Za-z0-9_].
inline std::string sanitize(std::string name)
{
  for (auto & c : name) {
    if (!std::isalnum(static_cast<unsigned char>(c))) {
      c = '_';
    }
  }
  return name;
}

}  // namespace gazebo_sfm_plugin

#endif  // GAZEBO_SFM_PLUGIN__ACTOR_UTILS_HPP_
