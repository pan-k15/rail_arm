// Gazebo systems of the rail station: the vacuum tool, the walking person and a slower clock.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>

namespace robot_simulation
{
namespace gs = gz::sim;
namespace gc = gz::sim::components;

// With the valve open, a fixed DetachableJoint holds the first item whose flat top is at the cups.
// Nothing is attached at start. Topics: /vacuum/valve (Boolean) in, /vacuum/item (StringMsg) out, with <robot> in front.
class VacuumTool : public gs::System, public gs::ISystemConfigure, public gs::ISystemPreUpdate
{
public:
  void Configure(
    const gs::Entity &, const std::shared_ptr<const sdf::Element> & sdf, gs::EntityComponentManager &,
    gs::EventManager &) override
  {
    model_name_ = sdf->Get<std::string>("model", "rail_arm").first;
    parent_name_ = sdf->Get<std::string>("parent_link", "link6").first;
    tcp_offset_ = sdf->Get<double>("tcp_offset", 0.173).first;
    reach_ = sdf->Get<double>("reach", 0.005).first;
    min_patch_ = sdf->Get<double>("min_patch", 0.06).first;
    const auto robot = sdf->Get<std::string>("robot", "").first;
    const std::string prefix = robot.empty() ? "" : "/" + robot;
    node_.Subscribe(prefix + "/vacuum/valve", &VacuumTool::on_valve, this);
    publisher_ = node_.Advertise<gz::msgs::StringMsg>(prefix + "/vacuum/item");
  }

  void PreUpdate(const gs::UpdateInfo & info, gs::EntityComponentManager & ecm) override
  {
    if (info.paused) {
      return;
    }
    bool valve;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      valve = valve_;
    }
    if (parent_ == gs::kNullEntity) {
      const auto model = ecm.EntityByComponents(gc::Model(), gc::Name(model_name_));
      if (model == gs::kNullEntity) {
        return;
      }
      parent_ = ecm.EntityByComponents(gc::Link(), gc::Name(parent_name_), gc::ParentEntity(model));
      if (parent_ == gs::kNullEntity) {
        return;
      }
    }
    if (!valve && joint_ != gs::kNullEntity) {
      ecm.RequestRemoveEntity(joint_);
      joint_ = gs::kNullEntity;
      item_.clear();
    } else if (valve && joint_ == gs::kNullEntity) {
      attach(ecm);
    }
    if (info.simTime - published_ >= std::chrono::milliseconds(20) || info.simTime < published_) {
      published_ = info.simTime;
      gz::msgs::StringMsg msg;
      msg.set_data(item_);
      publisher_.Publish(msg);
    }
  }

private:
  void on_valve(const gz::msgs::Boolean & msg)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    valve_ = msg.data();
  }

  void attach(gs::EntityComponentManager & ecm)
  {
    const auto tool = gs::worldPose(parent_, ecm);
    const auto down = tool.Rot().RotateVector(gz::math::Vector3d::UnitZ);
    const auto tcp = tool.Pos() + down * tcp_offset_;
    ecm.Each<gc::Model, gc::Name>(
      [&](const gs::Entity & model, const gc::Model *, const gc::Name * name) {
        if (name->Data().rfind("item_", 0) != 0) {
          return true;
        }
        const auto links = ecm.ChildrenByComponents(model, gc::Link());
        if (links.empty() || !reaches(ecm, links.front(), tcp, down)) {
          return true;
        }
        joint_ = ecm.CreateEntity();
        ecm.CreateComponent(joint_, gc::DetachableJoint({parent_, links.front(), "fixed"}));
        item_ = name->Data();
        return false;
      });
  }

  // True when the cups touch the upward face of a box and that face is large enough.
  bool reaches(
    const gs::EntityComponentManager & ecm, gs::Entity link, const gz::math::Vector3d & tcp,
    const gz::math::Vector3d & down) const
  {
    const auto pose = gs::worldPose(link, ecm);
    const auto p = pose.Rot().RotateVectorReverse(tcp - pose.Pos());
    for (const auto & c : ecm.ChildrenByComponents(link, gc::Collision())) {
      const auto * geometry = ecm.Component<gc::Geometry>(c);
      if (!geometry || !geometry->Data().BoxShape()) {
        continue;
      }
      const auto half = geometry->Data().BoxShape()->Size() / 2.0;
      const auto up = pose.Rot().RotateVectorReverse(-down);
      for (int k = 0; k < 3; ++k) {
        if (std::abs(up[k]) < 0.985) {                 // tool square to the face within 10 degrees
          continue;
        }
        const int i = (k + 1) % 3, j = (k + 2) % 3;
        const double gap = std::copysign(1.0, up[k]) * p[k] - half[k];
        const double edge = 0.02;                       // the TCP is at least this far inside the face
        return std::abs(gap) <= reach_ && 2 * half[i] >= min_patch_ && 2 * half[j] >= min_patch_ &&
               std::abs(p[i]) <= half[i] - edge && std::abs(p[j]) <= half[j] - edge && down.Z() < -0.9;
      }
    }
    return false;
  }

  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_;
  std::mutex mutex_;
  bool valve_ = false;
  std::string model_name_, parent_name_, item_;
  double tcp_offset_ = 0.0, reach_ = 0.0, min_patch_ = 0.0;
  gs::Entity parent_ = gs::kNullEntity, joint_ = gs::kNullEntity;
  std::chrono::steady_clock::duration published_{0};
};

// Moves its model along waypoints at constant speed, stops at each one, and starts again.
class WalkingPerson : public gs::System, public gs::ISystemConfigure, public gs::ISystemPreUpdate
{
public:
  void Configure(
    const gs::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf, gs::EntityComponentManager &,
    gs::EventManager &) override
  {
    model_ = gs::Model(entity);
    speed_ = std::max(0.01, sdf->Get<double>("speed", 0.8).first);
    pause_ = sdf->Get<double>("pause", 2.0).first;
    for (auto e = sdf->FindElement("waypoint"); e; e = e->GetNextElement("waypoint")) {
      path_.push_back(e->Get<gz::math::Vector2d>());
    }
  }

  void PreUpdate(const gs::UpdateInfo & info, gs::EntityComponentManager & ecm) override
  {
    if (info.paused || path_.size() < 2) {
      return;
    }
    double total = 0.0;
    for (std::size_t i = 1; i < path_.size(); ++i) {
      total += path_[i].Distance(path_[i - 1]) / speed_ + pause_;
    }
    double t = std::fmod(std::chrono::duration<double>(info.simTime).count(), total);
    gz::math::Vector2d p = path_.back();
    for (std::size_t i = 1; i < path_.size(); ++i) {
      const double walk = path_[i].Distance(path_[i - 1]) / speed_;
      if (t < walk + pause_) {
        p = path_[i - 1] + (path_[i] - path_[i - 1]) * std::min(1.0, walk > 0 ? t / walk : 1.0);
        break;
      }
      t -= walk + pause_;
    }
    model_.SetWorldPoseCmd(ecm, gz::math::Pose3d(p.X(), p.Y(), 0, 0, 0, 0));
  }

private:
  gs::Model model_{gs::kNullEntity};
  double speed_ = 0.8, pause_ = 2.0;
  std::vector<gz::math::Vector2d> path_;
};
// The simulation time on /clock_100hz. Gazebo's own clock comes with every step, which is much work for many nodes.
class SlowClock : public gs::System, public gs::ISystemPostUpdate
{
public:
  SlowClock() : publisher_(node_.Advertise<gz::msgs::Clock>("/clock_100hz")) {}

  void PostUpdate(const gs::UpdateInfo & info, const gs::EntityComponentManager &) override
  {
    if (info.simTime - published_ < std::chrono::milliseconds(10) && info.simTime >= published_) {
      return;
    }
    published_ = info.simTime;
    gz::msgs::Clock msg;
    msg.mutable_sim()->CopyFrom(gz::msgs::Convert(info.simTime));
    publisher_.Publish(msg);
  }

private:
  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_;
  std::chrono::steady_clock::duration published_{std::chrono::steady_clock::duration::min() / 2};
};

}  // namespace robot_simulation

GZ_ADD_PLUGIN(
  robot_simulation::VacuumTool, gz::sim::System, robot_simulation::VacuumTool::ISystemConfigure,
  robot_simulation::VacuumTool::ISystemPreUpdate)
GZ_ADD_PLUGIN(
  robot_simulation::WalkingPerson, gz::sim::System, robot_simulation::WalkingPerson::ISystemConfigure,
  robot_simulation::WalkingPerson::ISystemPreUpdate)

GZ_ADD_PLUGIN(robot_simulation::SlowClock, gz::sim::System, robot_simulation::SlowClock::ISystemPostUpdate)
