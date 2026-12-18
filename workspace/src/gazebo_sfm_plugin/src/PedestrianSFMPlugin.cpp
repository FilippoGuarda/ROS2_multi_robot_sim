/***********************************************************************/
/** PedestrianSFMPlugin.cpp                                            */
/**                                                                    */
/** Copyright (c) 2022, Service Robotics Lab (SRL).                    */
/**                     http://robotics.upo.es                         */
/** Author: Noé Pérez-Higueras (noeperez@upo.es)                       */
/** Ported from Gazebo Classic to Gazebo Sim.                          */
/**                                                                    */
/** BSD 3-Clause License, see the LICENSE file for details.            */
/***********************************************************************/
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <lightsfm/sfm.hpp>

#include "gazebo_sfm_plugin/actor_utils.hpp"

namespace gazebo_sfm_plugin
{

class PedestrianSFMPlugin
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
      gzerr << "PedestrianSFMPlugin must be attached to an <actor>.\n";
      return;
    }
    entity_ = entity;
    initActorPose(ecm, entity);

    const auto pose = actorPose(ecm, entity);
    agent_.id = static_cast<int>(entity);
    agent_.position.set(pose.Pos().X(), pose.Pos().Y());
    agent_.yaw = utils::Angle::fromRadian(pose.Rot().Yaw());

    agent_.desiredVelocity = sdf->Get<double>("velocity", 0.8).first;
    agent_.params.forceFactorDesired = sdf->Get<double>("goal_weight", 2.0).first;
    agent_.params.forceFactorObstacle = sdf->Get<double>("obstacle_weight", 80.0).first;
    agent_.params.forceFactorSocial = sdf->Get<double>("social_weight", 15.0).first;
    agent_.params.forceFactorGroupGaze = sdf->Get<double>("group_gaze_weight", 3.0).first;
    agent_.params.forceFactorGroupCoherence = sdf->Get<double>("group_coh_weight", 2.0).first;
    agent_.params.forceFactorGroupRepulsion = sdf->Get<double>("group_rep_weight", 1.0).first;
    animation_factor_ = sdf->Get<double>("animation_factor", 5.1).first;
    people_distance_ = sdf->Get<double>("people_distance", 6.0).first;

    auto element = std::const_pointer_cast<sdf::Element>(sdf);
    group_names_ = readList(element, "group");
    agent_.groupId = element->HasElement("group") ? agent_.id : -1;
    ignore_names_ = readList(element, "ignore_obstacles");

    if (element->HasElement("trajectory")) {
      auto trajectory = element->GetElement("trajectory");
      if (trajectory->HasElement("cyclic")) {
        agent_.cyclicGoals = trajectory->Get<bool>("cyclic");
      }
      if (trajectory->HasElement("waypoint")) {
        for (auto w = trajectory->GetElement("waypoint"); w; w = w->GetNextElement("waypoint")) {
          const auto point = w->Get<gz::math::Vector3d>();
          sfm::Goal goal;
          goal.center.set(point.X(), point.Y());
          goal.radius = 0.3;
          agent_.goals.push_back(goal);
        }
      }
    }

    gz::sim::Actor(entity).SetAnimationName(
      ecm, sdf->Get<std::string>("animation_name", "walking").first);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (entity_ == gz::sim::kNullEntity || info.paused) {
      return;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt <= 0.0) {
      return;
    }

    const auto pose = actorPose(ecm, entity_);
    handleObstacles(ecm, pose);
    auto others = otherPedestrians(ecm, pose);

    sfm::SFM.computeForces(agent_, others);
    sfm::SFM.updatePosition(agent_, dt);

    // Turn gradually instead of snapping when the heading changes sharply.
    double yaw = agent_.yaw.toRadian();
    const double diff = std::remainder(yaw - pose.Rot().Yaw(), 2.0 * M_PI);
    if (std::fabs(diff) > 10.0 * M_PI / 180.0) {
      yaw = pose.Rot().Yaw() + diff * 0.005;
    }

    const double travelled = std::hypot(
      agent_.position.getX() - pose.Pos().X(), agent_.position.getY() - pose.Pos().Y());
    setActorPose(ecm, entity_, agent_.position.getX(), agent_.position.getY(), yaw);
    advanceAnimation(ecm, entity_, animation_time_, travelled * animation_factor_);
  }

private:
  static std::vector<std::string> readList(sdf::ElementPtr element, const std::string & tag)
  {
    std::vector<std::string> names;
    if (element->HasElement(tag) && element->GetElement(tag)->HasElement("model")) {
      for (auto m = element->GetElement(tag)->GetElement("model"); m;
        m = m->GetNextElement("model"))
      {
        names.push_back(m->Get<std::string>());
      }
    }
    return names;
  }

  // Closest point of any non-ignored model's collision box.
  void handleObstacles(gz::sim::EntityComponentManager & ecm, const gz::math::Pose3d & pose)
  {
    agent_.obstacles1.clear();
    double min_distance = 10000.0;
    gz::math::Vector3d closest;

    ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
      [&](const gz::sim::Entity & model, const gz::sim::components::Model *,
      const gz::sim::components::Name * name) -> bool
      {
        if (std::find(ignore_names_.begin(), ignore_names_.end(), name->Data()) !=
        ignore_names_.end())
        {
          return true;
        }
        for (const auto link_entity : gz::sim::Model(model).Links(ecm)) {
          gz::sim::Link link(link_entity);
          auto box = link.WorldAxisAlignedBox(ecm);
          if (!box) {
            link.EnableBoundingBoxChecks(ecm);  // Filled in by the next step
            continue;
          }
          const auto origin = gz::sim::worldPose(link_entity, ecm).Pos();
          // Same ray as the original plugin: the actor position is passed as direction.
          const auto hit = box->Intersect(origin, pose.Pos(), 0.05, 8.0);
          if (std::get<0>(hit)) {
            const double distance = (std::get<2>(hit) - pose.Pos()).Length();
            if (distance < min_distance) {
              min_distance = distance;
              closest = std::get<2>(hit);
            }
          }
        }
        return true;
      });

    if (min_distance <= 10.0) {
      agent_.obstacles1.push_back(utils::Vector2d(closest.X(), closest.Y()));
    }
  }

  std::vector<sfm::Agent> otherPedestrians(
    gz::sim::EntityComponentManager & ecm, const gz::math::Pose3d & pose)
  {
    std::vector<sfm::Agent> others;
    ecm.Each<gz::sim::components::Actor, gz::sim::components::Name>(
      [&](const gz::sim::Entity & other, const gz::sim::components::Actor *,
      const gz::sim::components::Name * name) -> bool
      {
        if (other == entity_) {
          return true;
        }
        const auto other_pose = actorPose(ecm, other);
        if ((other_pose.Pos() - pose.Pos()).Length() < people_distance_) {
          sfm::Agent ped;
          ped.id = static_cast<int>(other);
          ped.position.set(other_pose.Pos().X(), other_pose.Pos().Y());
          ped.yaw = utils::Angle::fromRadian(other_pose.Rot().Yaw());
          ped.radius = agent_.radius;
          // Actors are moved kinematically and have no physics velocity, as before.
          ped.velocity.set(0.0, 0.0);
          ped.linearVelocity = 0.0;
          ped.angularVelocity = 0.0;
          const bool in_group = agent_.groupId != -1 &&
          std::find(group_names_.begin(), group_names_.end(), name->Data()) != group_names_.end();
          ped.groupId = in_group ? agent_.groupId : -1;
          others.push_back(ped);
        }
        return true;
      });
    return others;
  }

  gz::sim::Entity entity_{gz::sim::kNullEntity};
  sfm::Agent agent_;
  std::vector<std::string> group_names_;
  std::vector<std::string> ignore_names_;
  std::chrono::steady_clock::duration animation_time_{0};
  double animation_factor_{5.1};
  double people_distance_{6.0};
};

}  // namespace gazebo_sfm_plugin

GZ_ADD_PLUGIN(
  gazebo_sfm_plugin::PedestrianSFMPlugin, gz::sim::System,
  gazebo_sfm_plugin::PedestrianSFMPlugin::ISystemConfigure,
  gazebo_sfm_plugin::PedestrianSFMPlugin::ISystemPreUpdate)
